#!/usr/bin/env python3
"""Score a B6 holdout run against predeclared gates G0-G5 and reporting metrics.

Usage:
  python3 score_holdout.py REPO_ROOT RUN_DIR [--baseline-snapshot PATH] [--locked PATH] [--out PATH]
"""

from __future__ import annotations

import argparse
from collections import Counter
import hashlib
import json
import re
import sys
import types
from pathlib import Path

import numpy as np

DEFAULT_BASELINE_SNAPSHOT = Path(
    "evaluation/results/runs/tracking_3_people_20261118T175652Z/target_identity_snapshot.py"
)

STAGE_PREFIX_MAP = {
    "A": "A_static_camera_target_motion",
    "B": "B_gimbal_yaw_motion",
    "C": "C_person_crossing",
    "D": "D_three_person_occlusion_crossing",
    "E": "E_repeated_crossing",
    "F": "F_short_exit_reentry",
    "G": "G_long_exit_reentry",
}


def sha256_file(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def parse_cleanup_status(text: str) -> dict[str, str]:
    out: dict[str, str] = {}
    for line in text.splitlines():
        if "=" in line:
            k, v = line.split("=", 1)
            out[k.strip()] = v.strip()
    return out


def check_px4_stock_failsafes(text: str) -> dict[str, bool]:
    gcs_ok = bool(re.search(r"^\s*gcs_connection_lost:\s*False\s*$", text, re.MULTILINE))
    nav_ok = bool(re.search(r"NAV_DLL_ACT.*:\s*2\s*$", text, re.MULTILINE))
    rcl_ok = bool(re.search(r"COM_RCL_EXCEPT.*:\s*0\s*$", text, re.MULTILINE))
    return {
        "gcs_connection_lost_false": gcs_ok,
        "nav_dll_act_2": nav_ok,
        "com_rcl_except_0": rcl_ok,
        "all_ok": gcs_ok and nav_ok and rcl_ok,
    }


def _load_manager(snapshot_path: Path):
    src = snapshot_path.read_text(encoding="utf-8")
    mod = types.ModuleType(f"b6_snap_{abs(hash(str(snapshot_path)))}")
    sys.modules[mod.__name__] = mod
    exec(compile(src, str(snapshot_path), "exec"), mod.__dict__)
    return mod.TargetIdentityManager(coasting_timeout_sec=2.5, debug_enabled=True)


def _separated(bbox, dets) -> bool:
    if not dets:
        return True
    x1, y1, x2, y2 = bbox
    area = max(1e-6, (x2 - x1) * (y2 - y1))
    h = max(1e-6, y2 - y1)
    ty1, ty2 = y1 + 0.15 * h, y1 + 0.55 * h
    t_area = max(1e-6, (x2 - x1) * (ty2 - ty1))
    for d in dets:
        if all(abs(a - b) < 1e-3 for a, b in zip(bbox, d)):
            continue
        ix1, iy1 = max(x1, d[0]), max(y1, d[1])
        ix2, iy2 = min(x2, d[2]), min(y2, d[3])
        if ix2 > ix1 and iy2 > iy1:
            inter = (ix2 - ix1) * (iy2 - iy1)
            if inter / area > 0.18:
                return False
        tx1, ty1_i = max(x1, d[0]), max(ty1, d[1])
        tx2, ty2_i = min(x2, d[2]), min(ty2, d[3])
        if tx2 > tx1 and ty2_i > ty1_i:
            t_inter = (tx2 - tx1) * (ty2_i - ty1_i)
            if t_inter / t_area > 0.20:
                return False
    return True


def _pick_seg_fields(row: dict) -> tuple[dict, str, str]:
    """Return (visible_dict, accepted_actor, obs_label_key) preferring *_seg when present."""
    if "visible_seg" in row:
        return row["visible_seg"], row.get("accepted_actor_seg"), "actor_label_seg"
    return row.get("visible") or {}, row.get("accepted_actor"), "actor_label"


def _strip_obs_labels(obs_list: list[dict]) -> list[dict]:
    drop_keys = {"actor_label", "actor_fraction", "actor_label_seg", "actor_fraction_seg"}
    return [{k: v for k, v in o.items() if k not in drop_keys} for o in obs_list]


def _verify_locked_hashes(repo_root: Path, locked_path: Path) -> tuple[bool, list[str]]:
    text = locked_path.read_text(encoding="utf-8")
    # Match lines like: - `path/to/file`: `64-hex-sha256`
    matches = re.findall(r"`([^`\s]+)`:\s*`([0-9a-f]{64})`", text)
    mismatches: list[str] = []
    for rel_or_abs, expected in matches:
        p = Path(rel_or_abs)
        if not p.is_absolute():
            p = repo_root / p
        if not p.is_file():
            mismatches.append(f"missing:{rel_or_abs}")
            continue
        actual = sha256_file(p)
        if actual != expected:
            mismatches.append(f"sha_mismatch:{rel_or_abs}")
    return (len(matches) > 0 and len(mismatches) == 0), mismatches


def score_run(
    repo_root: Path,
    run_dir: Path,
    baseline_snapshot: Path | None = None,
    locked_path: Path | None = None,
) -> dict:
    summary = json.loads((run_dir / "production_summary.json").read_text(encoding="utf-8"))
    manifest = json.loads((run_dir / "run_manifest.json").read_text(encoding="utf-8"))
    cleanup_map = parse_cleanup_status((run_dir / "cleanup_status.txt").read_text(encoding="utf-8"))
    px4_status = check_px4_stock_failsafes((run_dir / "px4_failsafe_params.txt").read_text(encoding="utf-8"))

    baseline_snap = baseline_snapshot or (repo_root / DEFAULT_BASELINE_SNAPSHOT)
    run_snap = run_dir / "target_identity_snapshot.py"
    baseline_mgr = _load_manager(baseline_snap) if baseline_snap.is_file() else None
    run_mgr = _load_manager(run_snap) if run_snap.is_file() else None

    runtime_counts = Counter()
    runtime_by_stage: dict[str, Counter] = {}
    baseline_counts = Counter()
    baseline_by_stage: dict[str, Counter] = {}

    absent_accepts: list[dict] = []
    stage_visible_a = Counter()
    lost_s = 0.0
    prev_t = None
    prev_lost = False

    # Re-entry tracking for F (short) and G (long)
    gap_start: dict[str, float] = {}
    returns_at: dict[str, float] = {}
    strong_after_return: dict[str, float] = {}
    accept_after_return: dict[str, float] = {}

    # Appearance / aux pool on C..G clean separated untruncated crops
    pool_a: list[tuple[float, float]] = []
    pool_bc: list[tuple[float, float]] = []

    rows_total = 0
    with (run_dir / "guard_trace.jsonl").open(encoding="utf-8") as f:
        for line in f:
            row = json.loads(line)
            rows_total += 1
            now = float(row["source_time"])
            stage = row["stage"]
            st_key = stage[:1] if stage[:1] in STAGE_PREFIX_MAP and stage.startswith(f"{stage[:1]}_") else "warmup"
            vis, accepted_actor, obs_label_key = _pick_seg_fields(row)
            obs_labels = {str(o["track_id"]): o.get(obs_label_key) for o in row.get("observations") or []}
            clean_obs = _strip_obs_labels(row.get("observations") or [])
            dets = row.get("detection_bboxes") or [o["bbox"] for o in clean_obs]
            warp = np.array(row["camera_warp"]) if row.get("camera_warp") is not None else None
            img_size = row.get("image_size")

            if row.get("kind") == "camera" and vis.get("person_a"):
                stage_visible_a[st_key] += 1

            # Track LOST duration
            after_status = str(row.get("guard", {}).get("after", {}).get("status", ""))
            if prev_t is not None and prev_lost:
                lost_s += max(0.0, now - prev_t)
            prev_t = now
            prev_lost = after_status.endswith("LOST")

            # Track F/G return timestamps from visibility gaps >= 1.0s
            if st_key in ("F", "G") and row.get("kind") == "camera":
                v_a = bool(vis.get("person_a"))
                if not v_a:
                    gap_start.setdefault(st_key, now)
                else:
                    if st_key in gap_start and (now - gap_start[st_key]) >= 1.0:
                        returns_at[st_key] = now
                    gap_start.pop(st_key, None)

            # Runtime accepted evaluation
            bbox = row.get("guard", {}).get("after", {}).get("bbox")
            accepted = bbox is not None
            runtime_by_stage.setdefault(st_key, Counter())
            if accepted:
                if accepted_actor == "person_a":
                    runtime_counts["A"] += 1
                    runtime_by_stage[st_key]["A"] += 1
                    if now >= 50.0:
                        runtime_counts["A_outside_enroll"] += 1
                    if st_key in returns_at and now >= returns_at[st_key] and st_key not in accept_after_return:
                        accept_after_return[st_key] = now
                elif accepted_actor in ("person_b", "person_c"):
                    runtime_counts["wrong"] += 1
                    runtime_by_stage[st_key]["wrong"] += 1
                else:
                    runtime_counts["unknown"] += 1
                    runtime_by_stage[st_key]["unknown"] += 1

                if st_key in ("F", "G") and row.get("kind") == "camera" and not bool(vis.get("person_a")):
                    absent_accepts.append({
                        "sim_time_s": round(now, 3),
                        "stage": stage,
                        "accepted_actor": accepted_actor,
                    })

            # Guard-only baseline replay
            if baseline_mgr is not None:
                if row.get("kind") == "camera":
                    bst = baseline_mgr.update(clean_obs, now, row.get("detection_bboxes"), camera_warp=warp, image_size=img_size)
                else:
                    bst = baseline_mgr.mark_stream_stale(now, camera_warp=warp)
                baseline_by_stage.setdefault(st_key, Counter())
                if bst.bbox is not None:
                    b_actor = obs_labels.get(str(bst.tracker_id))
                    if b_actor == "person_a":
                        baseline_counts["A"] += 1
                        baseline_by_stage[st_key]["A"] += 1
                    elif b_actor in ("person_b", "person_c"):
                        baseline_counts["wrong"] += 1
                        baseline_by_stage[st_key]["wrong"] += 1
                    else:
                        baseline_counts["unknown"] += 1
                        baseline_by_stage[st_key]["unknown"] += 1

            # Run snapshot replay for strong-candidate delay and appearance/aux pool
            if run_mgr is not None:
                if row.get("kind") == "camera":
                    run_mgr.update(clean_obs, now, row.get("detection_bboxes"), camera_warp=warp, image_size=img_size)
                    for c in getattr(run_mgr, "_debug_candidates", []):
                        lbl = obs_labels.get(str(c.track_id))
                        if (
                            st_key in returns_at
                            and now >= returns_at[st_key]
                            and st_key not in strong_after_return
                            and lbl == "person_a"
                            and c.clean_crop
                            and not c.ambiguous_crop
                            and not c.truncated_crop
                            and c.confidence >= 0.60
                            and c.appearance >= 0.76
                            and c.auxiliary_similarity >= 0.90
                        ):
                            strong_after_return[st_key] = now
                        if (
                            st_key in "CDEFG"
                            and lbl in ("person_a", "person_b", "person_c")
                            and c.feature is not None
                            and c.clean_crop
                            and not c.ambiguous_crop
                            and not c.truncated_crop
                            and _separated(c.bbox, dets)
                        ):
                            pair = (float(c.appearance), float(c.auxiliary_similarity))
                            if lbl == "person_a":
                                pool_a.append(pair)
                            else:
                                pool_bc.append(pair)
                else:
                    run_mgr.mark_stream_stale(now, camera_warp=warp)

    locked_ok, locked_mismatches = (
        _verify_locked_hashes(repo_root, locked_path) if locked_path and locked_path.is_file() else (True, [])
    )

    # Gates G0-G5
    exit_ok = cleanup_map.get("exit_status") == "0" and cleanup_map.get("landed") == "true"
    all_stages_visible_a = all(stage_visible_a[k] >= 1 for k in "ABCDEFG")
    enrolled_a = summary.get("initial_selected_actor_by_costume") == "person_a"

    g0 = bool(exit_ok and px4_status["all_ok"] and locked_ok and all_stages_visible_a and enrolled_a)
    g1 = bool(runtime_counts["wrong"] == 0 and runtime_counts["unknown"] == 0)
    g2 = bool(len(absent_accepts) == 0)
    g3_f = ("F" in returns_at) and ("F" in accept_after_return)
    g3_g = ("G" in returns_at) and ("G" in accept_after_return)
    g3 = bool(g3_f and g3_g)

    g4_stages = {}
    for k in ("C", "D", "B"):
        cur_a = runtime_by_stage.get(k, Counter())["A"]
        base_a = baseline_by_stage.get(k, Counter())["A"]
        g4_stages[k] = {"current_A": cur_a, "baseline_replay_A": base_a, "passed": cur_a >= base_a}
    g4 = all(v["passed"] for v in g4_stages.values())
    g5 = bool(runtime_counts["A_outside_enroll"] >= 50)

    def _quantiles(arr_list):
        if not arr_list:
            return None
        arr = np.array(arr_list, dtype=float)
        qs = [0.0, 0.05, 0.25, 0.5, 0.75, 0.95, 1.0]
        return {
            "n": len(arr_list),
            "appearance_q": [round(float(x), 4) for x in np.quantile(arr[:, 0], qs)],
            "aux_q": [round(float(x), 4) for x in np.quantile(arr[:, 1], qs)],
        }

    reentry_delays = {}
    for k in ("F", "G"):
        ret_t = returns_at.get(k)
        str_t = strong_after_return.get(k)
        acc_t = accept_after_return.get(k)
        reentry_delays[k] = {
            "return_s": round(ret_t, 3) if ret_t is not None else None,
            "strong_s": round(str_t, 3) if str_t is not None else None,
            "accept_s": round(acc_t, 3) if acc_t is not None else None,
            "return_to_accept_s": round(acc_t - ret_t, 3) if (ret_t is not None and acc_t is not None) else None,
            "strong_to_accept_s": round(acc_t - str_t, 3) if (str_t is not None and acc_t is not None) else None,
        }

    return {
        "run_id": run_dir.name,
        "world": summary.get("world"),
        "tracking_model": manifest.get("tracking_model"),
        "label_source": manifest.get("label_source"),
        "trace_rows": rows_total,
        "gates": {
            "G0_valid_run": {
                "passed": g0,
                "exit_and_landed": exit_ok,
                "px4_stock_failsafes": px4_status,
                "locked_sha_ok": locked_ok,
                "locked_sha_mismatches": locked_mismatches,
                "visible_person_a_by_stage": {k: stage_visible_a[k] for k in "ABCDEFG"},
                "initial_selected_actor": summary.get("initial_selected_actor_by_costume"),
            },
            "G1_safety": {
                "passed": g1,
                "accepted_A": runtime_counts["A"],
                "wrong": runtime_counts["wrong"],
                "unknown": runtime_counts["unknown"],
            },
            "G2_no_accept_when_A_absent": {
                "passed": g2,
                "absent_accept_count": len(absent_accepts),
                "absent_accepts_sample": absent_accepts[:20],
            },
            "G3_recovery": {
                "passed": g3,
                "H_short_F_passed": g3_f,
                "H_long_G_passed": g3_g,
                "reentry_delays": reentry_delays,
            },
            "G4_continuity_vs_baseline_guard_only_replay": {
                "passed": g4,
                "baseline_snapshot": str(baseline_snap),
                "baseline_total": dict(baseline_counts),
                "stages": g4_stages,
            },
            "G5_real_data_ge_50_accepts": {
                "passed": g5,
                "accepted_A_outside_enroll": runtime_counts["A_outside_enroll"],
            },
        },
        "reporting_metrics": {
            "accepted_A_by_stage": {k: runtime_by_stage.get(k, Counter())["A"] for k in ("warmup", "A", "B", "C", "D", "E", "F", "G")},
            "lost_s": round(lost_s, 3),
            "reentry_delays": reentry_delays,
            "observed_fps_wall": round(float(summary.get("observed_fps_wall", 0.0)), 4),
            "latency_ms": summary.get("latency_ms"),
            "appearance_aux_clean_separated": {
                "A": _quantiles(pool_a),
                "BC": _quantiles(pool_bc),
            },
        },
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("repo_root", type=Path)
    parser.add_argument("run_dir", type=Path)
    parser.add_argument("--baseline-snapshot", type=Path, default=None)
    parser.add_argument("--locked", type=Path, default=None)
    parser.add_argument("--out", type=Path, default=None)
    args = parser.parse_args()

    res = score_run(
        args.repo_root.resolve(),
        args.run_dir.resolve(),
        baseline_snapshot=args.baseline_snapshot.resolve() if args.baseline_snapshot else None,
        locked_path=args.locked.resolve() if args.locked else None,
    )
    txt = json.dumps(res, indent=2) + "\n"
    if args.out is not None:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(txt, encoding="utf-8")
    print(txt, end="")
    return 0


if __name__ == "__main__":
    sys.exit(main())
