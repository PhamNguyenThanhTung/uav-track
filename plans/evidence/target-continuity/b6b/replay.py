#!/usr/bin/env python3
"""Shared offline replay helper for B6b distractor diagnosis (read-only on captures)."""

from __future__ import annotations

from collections import Counter
import hashlib
import json
import sys
import types
from pathlib import Path

import numpy as np

CAPTURES = (
    ("holdout_run1", "segmentation", "evaluation/results/runs/tracking_3_people_20261125T045424Z", "plans/evidence/target-continuity/b6/p4/run1/score.json"),
    ("holdout_run2", "segmentation", "evaluation/results/runs/tracking_3_people_20261127T013012Z", "plans/evidence/target-continuity/b6/p4/run2/score.json"),
    ("holdout_run3", "segmentation", "evaluation/results/runs/tracking_3_people_20261127T013457Z", "plans/evidence/target-continuity/b6/p4/run3/score.json"),
    ("color_a6", "hsv", "evaluation/results/runs/tracking_3_people_20261125T015148Z", None),
    ("color_r3", "hsv", "evaluation/results/runs/tracking_3_people_20261125T022152Z", None),
    ("color_b6p1", "both", "evaluation/results/runs/tracking_3_people_20261125T033438Z", None),
)

LABEL_DROP_KEYS = frozenset({"actor_label", "actor_fraction", "actor_label_seg", "actor_fraction_seg"})


def strip_observation_labels(observations: list[dict]) -> list[dict]:
    """Return observation dicts with all ground-truth actor label fields removed."""
    return [{k: v for k, v in obs.items() if k not in LABEL_DROP_KEYS} for obs in observations]


def load_snapshot_module(snapshot_path: Path, tag: str | None = None):
    """Compile and load a capture's target_identity_snapshot.py into an isolated module."""
    src = snapshot_path.read_text(encoding="utf-8")
    digest = hashlib.sha256(src.encode("utf-8")).hexdigest()[:10]
    mod_name = f"b6b_snap_{tag or digest}"
    mod = types.ModuleType(mod_name)
    sys.modules[mod_name] = mod
    exec(compile(src, str(snapshot_path), "exec"), mod.__dict__)
    return mod


def load_manager(snapshot_path: Path, manager_cls=None, **kwargs):
    """Instantiate TargetIdentityManager from snapshot (or a subclass thereof)."""
    mod = load_snapshot_module(snapshot_path)
    cls = manager_cls if manager_cls is not None else mod.TargetIdentityManager
    opts = dict(coasting_timeout_sec=2.5, debug_enabled=True)
    opts.update(kwargs)
    return cls(**opts), mod


def extract_labels(row: dict, label_mode: str = "auto") -> tuple[dict, str | None, str]:
    """Extract (visible_dict, accepted_actor, obs_label_key) without leaking into manager."""
    use_seg = (label_mode == "seg") or (label_mode == "auto" and "visible_seg" in row)
    if use_seg and "visible_seg" in row:
        return row["visible_seg"], row.get("accepted_actor_seg"), "actor_label_seg"
    return row.get("visible") or {}, row.get("accepted_actor"), "actor_label"


def replay_capture(
    capture_dir: Path,
    manager_cls=None,
    label_mode: str = "auto",
    on_step=None,
    manager_kwargs: dict | None = None,
) -> dict:
    """Replay guard_trace.jsonl through the capture's snapshot (or subclass)."""
    mgr, mod = load_manager(capture_dir / "target_identity_snapshot.py", manager_cls=manager_cls, **(manager_kwargs or {}))
    runtime_counts = Counter()
    replay_counts = Counter()
    reason_matches = 0
    camera_frames = 0
    reason_mismatches: list[dict] = []

    with (capture_dir / "guard_trace.jsonl").open(encoding="utf-8") as f:
        for idx, line in enumerate(f):
            row = json.loads(line)
            now = float(row["source_time"])
            kind = row.get("kind")
            vis, rt_accepted_actor, obs_key = extract_labels(row, label_mode=label_mode)
            obs_labels = {str(o["track_id"]): o.get(obs_key) for o in (row.get("observations") or [])}
            clean_obs = strip_observation_labels(row.get("observations") or [])
            warp = np.array(row["camera_warp"]) if row.get("camera_warp") is not None else None
            img_size = tuple(row["image_size"]) if row.get("image_size") is not None else None

            # Runtime counts from trace
            rt_bbox = row.get("guard", {}).get("after", {}).get("bbox")
            if rt_bbox is not None:
                if rt_accepted_actor == "person_a":
                    runtime_counts["A"] += 1
                elif rt_accepted_actor in ("person_b", "person_c"):
                    runtime_counts["wrong"] += 1
                else:
                    runtime_counts["unknown"] += 1

            before_status = str(mgr.tracking_status)
            if kind == "camera":
                camera_frames += 1
                state = mgr.update(clean_obs, now, row.get("detection_bboxes"), camera_warp=warp, image_size=img_size)
                rt_reason = row.get("guard", {}).get("reason")
                rp_reason = (mgr.last_debug or {}).get("reason")
                if rt_reason == rp_reason:
                    reason_matches += 1
                elif len(reason_mismatches) < 20:
                    reason_mismatches.append({
                        "frame_idx": idx,
                        "source_time": round(now, 3),
                        "runtime_reason": rt_reason,
                        "replay_reason": rp_reason,
                    })
            else:
                state = mgr.mark_stream_stale(now, camera_warp=warp)

            if state.bbox is not None:
                rp_actor = obs_labels.get(str(state.tracker_id))
                if rp_actor == "person_a":
                    replay_counts["A"] += 1
                elif rp_actor in ("person_b", "person_c"):
                    replay_counts["wrong"] += 1
                else:
                    replay_counts["unknown"] += 1
            else:
                rp_actor = None

            if on_step is not None:
                on_step(
                    idx=idx,
                    row=row,
                    mgr=mgr,
                    mod=mod,
                    before_status=before_status,
                    state=state,
                    rp_actor=rp_actor,
                    vis=vis,
                    obs_labels=obs_labels,
                )

    return {
        "capture": capture_dir.name,
        "camera_frames": camera_frames,
        "reason_matches": reason_matches,
        "reason_match_rate": round(reason_matches / camera_frames, 6) if camera_frames else 0.0,
        "reason_mismatches_sample": reason_mismatches,
        "runtime_from_trace": {k: runtime_counts[k] for k in ("A", "wrong", "unknown")},
        "replay": {k: replay_counts[k] for k in ("A", "wrong", "unknown")},
    }


def check_p0_fidelity(repo_root: Path) -> dict:
    """Run P0 replay fidelity gate across all 6 captures."""
    results = []
    all_passed = True
    for name, label_src, rel_cap, rel_score in CAPTURES:
        cap_dir = repo_root / rel_cap
        # For color_b6p1, check default HSV (and also note seg)
        lmode = "hsv" if name == "color_b6p1" else "auto"
        res = replay_capture(cap_dir, label_mode=lmode)
        rt_ref = dict(res["runtime_from_trace"])
        if rel_score is not None:
            sc = json.loads((repo_root / rel_score).read_text(encoding="utf-8"))
            g1 = sc["gates"]["G1_safety"]
            rt_ref = {"A": g1["accepted_A"], "wrong": g1["wrong"], "unknown": g1["unknown"]}

        diffs = {}
        count_ok = True
        for k in ("A", "wrong", "unknown"):
            rv = rt_ref[k]
            pv = res["replay"][k]
            abs_diff = abs(pv - rv)
            rel_diff = (abs_diff / rv) if rv > 0 else (0.0 if pv == 0 else 1.0)
            diffs[k] = {"runtime": rv, "replay": pv, "abs_diff": abs_diff, "rel_diff": round(rel_diff, 6)}
            if rel_diff > 0.01:
                count_ok = False

        reason_ok = res["reason_match_rate"] >= 0.99
        passed = count_ok and reason_ok
        all_passed = all_passed and passed
        results.append({
            "name": name,
            "label_source": label_src,
            "capture": rel_cap,
            "camera_frames": res["camera_frames"],
            "reason_matches": res["reason_matches"],
            "reason_match_rate": res["reason_match_rate"],
            "reason_mismatches_sample": res["reason_mismatches_sample"],
            "counts_vs_runtime": diffs,
            "count_gate_le_1pct": count_ok,
            "reason_gate_ge_99pct": reason_ok,
            "passed": passed,
        })

    return {"all_passed": all_passed, "captures": results}


if __name__ == "__main__":
    root = Path(".")
    out_dir = root / "plans/evidence/target-continuity/b6b/p0"
    out_dir.mkdir(parents=True, exist_ok=True)
    report = check_p0_fidelity(root)
    (out_dir / "replay_fidelity.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(report, indent=2))
    sys.exit(0 if report["all_passed"] else 1)
