#!/usr/bin/env python3
"""B6b P2: Reference gallery contamination analysis across holdout and color captures."""

from __future__ import annotations

from collections import Counter, deque
import csv
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from replay import CAPTURES, extract_labels, load_manager, strip_observation_labels


class TrackedDeque(deque):
    """Deque wrapper recording every append event without altering TargetIdentityManager logic."""

    def __init__(self, iterable=(), maxlen=None, on_append=None):
        super().__init__(iterable, maxlen=maxlen)
        self._on_append = on_append

    def append(self, x):
        super().append(x)
        if self._on_append is not None:
            self._on_append(x)


def _unit_cos(a: np.ndarray | None, b: np.ndarray | None) -> float | None:
    if a is None or b is None:
        return None
    na, nb = float(np.linalg.norm(a)), float(np.linalg.norm(b))
    if na < 1e-8 or nb < 1e-8:
        return None
    return float(np.dot(a, b) / (na * nb))


def analyze_capture_references(cap_name: str, cap_dir: Path, label_mode: str) -> tuple[list[dict], dict]:
    mgr, _ = load_manager(cap_dir / "target_identity_snapshot.py")
    writes: list[dict] = []
    pending_writes_in_step: list[np.ndarray] = []

    def _on_append(feat):
        pending_writes_in_step.append(np.array(feat, dtype=np.float32))

    mgr._references = TrackedDeque(maxlen=mgr._references.maxlen, on_append=_on_append)

    prev_anchor_set = False
    first_wrong_t: float | None = None
    first_contaminated_t: float | None = None
    app_diffs_after_contam: list[float] = []
    gallery_apps_after_contam: list[float] = []
    anchor_apps_after_contam: list[float] = []

    with (cap_dir / "guard_trace.jsonl").open(encoding="utf-8") as f:
        for line in f:
            row = json.loads(line)
            now = float(row["source_time"])
            kind = row.get("kind")
            _, _, obs_key = extract_labels(row, label_mode=label_mode)
            frac_key = "actor_fraction_seg" if obs_key == "actor_label_seg" else "actor_fraction"
            obs_info = {
                str(o["track_id"]): (o.get(obs_key, "unknown"), o.get(frac_key))
                for o in (row.get("observations") or [])
            }
            clean_obs = strip_observation_labels(row.get("observations") or [])
            warp = np.array(row["camera_warp"]) if row.get("camera_warp") is not None else None
            img_size = tuple(row["image_size"]) if row.get("image_size") is not None else None

            pending_writes_in_step.clear()
            if kind == "camera":
                state = mgr.update(clean_obs, now, row.get("detection_bboxes"), camera_warp=warp, image_size=img_size)
                reason = (mgr.last_debug or {}).get("reason")
                if not prev_anchor_set and mgr._anchor_feature is not None:
                    prev_anchor_set = True
                    actor, frac = obs_info.get(str(state.tracker_id), ("unknown", None))
                    writes.append({
                        "run": cap_name,
                        "sim_time_s": round(now, 3),
                        "stage": row["stage"],
                        "write_path": "enrollment_anchor",
                        "tracker_id": state.tracker_id,
                        "actor_label": actor,
                        "actor_fraction": round(float(frac), 4) if frac is not None else None,
                    })

                if pending_writes_in_step:
                    path = "reacquisition" if reason == "reacquired_enrolled_identity" else "continuation"
                    actor, frac = obs_info.get(str(state.tracker_id), ("unknown", None))
                    if path == "reacquisition" and actor == "unknown":
                        # Attribute to the observation of the reacquired track
                        actor, frac = obs_info.get(str(state.tracker_id), ("unknown", None))
                    writes.append({
                        "run": cap_name,
                        "sim_time_s": round(now, 3),
                        "stage": row["stage"],
                        "write_path": path,
                        "tracker_id": state.tracker_id,
                        "actor_label": actor,
                        "actor_fraction": round(float(frac), 4) if frac is not None else None,
                    })
                    if actor in ("person_b", "person_c") and first_contaminated_t is None:
                        first_contaminated_t = now

                if state.bbox is not None:
                    acc_actor, _ = obs_info.get(str(state.tracker_id), ("unknown", None))
                    if acc_actor in ("person_b", "person_c"):
                        if first_wrong_t is None:
                            first_wrong_t = now
                        if first_contaminated_t is not None and now >= first_contaminated_t:
                            win_c = next((c for c in mgr._debug_candidates if str(c.track_id) == str(state.tracker_id)), None)
                            if win_c is not None and win_c.feature is not None and mgr._anchor_feature is not None:
                                anc_sim = _unit_cos(win_c.feature, mgr._anchor_feature)
                                if anc_sim is not None:
                                    gal_sim = float(win_c.appearance)
                                    gallery_apps_after_contam.append(gal_sim)
                                    anchor_apps_after_contam.append(anc_sim)
                                    app_diffs_after_contam.append(gal_sim - anc_sim)
            else:
                mgr.mark_stream_stale(now, camera_warp=warp)

    by_actor = Counter(w["actor_label"] for w in writes)
    total_w = len(writes)
    bc_w = by_actor["person_b"] + by_actor["person_c"]

    # Contamination fraction over 50s time bins
    bins = [(0, 62), (62, 102), (102, 162), (162, 188), (188, 240)]
    by_window = {}
    for lo, hi in bins:
        sub = [w for w in writes if lo <= w["sim_time_s"] < hi]
        sub_bc = sum(1 for w in sub if w["actor_label"] in ("person_b", "person_c"))
        by_window[f"{lo}_{hi}s"] = {
            "total": len(sub),
            "bc_writes": sub_bc,
            "bc_fraction": round(sub_bc / len(sub), 4) if sub else 0.0,
        }

    order = None
    if first_wrong_t is not None and first_contaminated_t is not None:
        if first_contaminated_t < first_wrong_t:
            order = "contaminated_before_first_wrong"
        elif first_contaminated_t == first_wrong_t:
            order = "same_frame_as_first_wrong"
        else:
            order = "contaminated_after_first_wrong"
    elif first_contaminated_t is None:
        order = "no_contamination"

    summary = {
        "total_writes": total_w,
        "by_actor": dict(by_actor),
        "bc_fraction": round(bc_w / total_w, 4) if total_w else 0.0,
        "first_wrong_t": round(first_wrong_t, 3) if first_wrong_t is not None else None,
        "first_contaminated_t": round(first_contaminated_t, 3) if first_contaminated_t is not None else None,
        "contamination_vs_first_wrong": order,
        "by_time_window": by_window,
        "wrong_accept_after_contam_appearance_delta": {
            "n": len(app_diffs_after_contam),
            "gallery_median": round(float(np.median(gallery_apps_after_contam)), 4) if gallery_apps_after_contam else None,
            "anchor_median": round(float(np.median(anchor_apps_after_contam)), 4) if anchor_apps_after_contam else None,
            "delta_median": round(float(np.median(app_diffs_after_contam)), 4) if app_diffs_after_contam else None,
            "delta_p90": round(float(np.quantile(app_diffs_after_contam, 0.90)), 4) if app_diffs_after_contam else None,
            "delta_max": round(float(np.max(app_diffs_after_contam)), 4) if app_diffs_after_contam else None,
            "anchor_below_0p76_rescued_by_gallery": sum(
                1 for g, a in zip(gallery_apps_after_contam, anchor_apps_after_contam) if g >= 0.76 and a < 0.76
            ),
        },
    }
    return writes, summary


def main() -> int:
    root = Path(".")
    out_dir = root / "plans/evidence/target-continuity/b6b/p2"
    out_dir.mkdir(parents=True, exist_ok=True)
    all_writes: list[dict] = []
    summaries = {}
    for name, _, rel_cap, _ in CAPTURES:
        lmode = "hsv" if name == "color_b6p1" else "auto"
        writes, summary = analyze_capture_references(name, root / rel_cap, lmode)
        all_writes.extend(writes)
        summaries[name] = summary

    with (out_dir / "reference_writes.csv").open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(all_writes[0].keys()))
        writer.writeheader()
        writer.writerows(all_writes)
    (out_dir / "summary.json").write_text(json.dumps(summaries, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(summaries, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
