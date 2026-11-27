#!/usr/bin/env python3
"""B6b P4: Candidate rule evaluation via subclassing target_identity_snapshot.py."""

from __future__ import annotations

from collections import Counter
import json
import math
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from replay import CAPTURES, extract_labels, load_snapshot_module, strip_observation_labels

RULE_SPECS = (
    ("R0_baseline", {}),
    ("R1", {"r1_anchor_only_switch": True}),
    ("R2", {"r2_no_write_crowded": True}),
    ("R3_m0.03", {"r3_compatible_margin": 0.03}),
    ("R3_m0.05", {"r3_compatible_margin": 0.05}),
    ("R3_m0.08", {"r3_compatible_margin": 0.08}),
    ("R4_d0.05", {"r4_swap_drop": 0.05}),
    ("R4_d0.10", {"r4_swap_drop": 0.10}),
    ("R5_T2", {"r5_edge_cooldown_s": 2.0}),
    ("R5_T5", {"r5_edge_cooldown_s": 5.0}),
    ("R6", {"r6_no_coasting_spatial": True}),
    ("R1+R6", {"r1_anchor_only_switch": True, "r6_no_coasting_spatial": True}),
    ("R1+R3_m0.05+R6", {"r1_anchor_only_switch": True, "r3_compatible_margin": 0.05, "r6_no_coasting_spatial": True}),
    ("R2+R3_m0.05+R6", {"r2_no_write_crowded": True, "r3_compatible_margin": 0.05, "r6_no_coasting_spatial": True}),
    ("R2+R4_d0.05+R5_T5+R6", {"r2_no_write_crowded": True, "r4_swap_drop": 0.05, "r5_edge_cooldown_s": 5.0, "r6_no_coasting_spatial": True}),
    ("R1+R2+R3_m0.05+R4_d0.05+R5_T5+R6", {
        "r1_anchor_only_switch": True,
        "r2_no_write_crowded": True,
        "r3_compatible_margin": 0.05,
        "r4_swap_drop": 0.05,
        "r5_edge_cooldown_s": 5.0,
        "r6_no_coasting_spatial": True,
    }),
)


def _unit_cos(a: np.ndarray | None, b: np.ndarray | None) -> float | None:
    if a is None or b is None:
        return None
    na, nb = float(np.linalg.norm(a)), float(np.linalg.norm(b))
    if na < 1e-8 or nb < 1e-8:
        return None
    return float(np.dot(a, b) / (na * nb))


def _near_edge(bbox, image_size, margin_px: float = 30.0) -> bool:
    if image_size is None or bbox is None:
        return False
    w, h = float(image_size[0]), float(image_size[1])
    x1, y1, x2, y2 = bbox
    return x1 <= margin_px or y1 <= margin_px or x2 >= (w - margin_px) or y2 >= (h - margin_px)


def make_rule_manager_class(mod, rule_kwargs: dict):
    """Build a TargetIdentityManager subclass implementing the specified B6b P4 rule flags."""
    TrackingStatus = mod.TrackingStatus

    class CandidateRuleManager(mod.TargetIdentityManager):
        def __init__(self, **kwargs):
            super().__init__(**kwargs)
            self.r1_anchor_only_switch = bool(rule_kwargs.get("r1_anchor_only_switch", False))
            self.r2_no_write_crowded = bool(rule_kwargs.get("r2_no_write_crowded", False))
            self.r3_compatible_margin = rule_kwargs.get("r3_compatible_margin")
            self.r4_swap_drop = rule_kwargs.get("r4_swap_drop")
            self.r5_edge_cooldown_s = rule_kwargs.get("r5_edge_cooldown_s")
            self.r6_no_coasting_spatial = bool(rule_kwargs.get("r6_no_coasting_spatial", False))

            self._rule_now = 0.0
            self._r4_tid = None
            self._r4_anchor_sims: list[tuple[float, float]] = []
            self._r4_prev_box = None
            self._r4_prev_t = None
            self._r4_force_reassoc = False
            self._r5_last_box_near_edge = False
            self._r5_edge_lost_time: float | None = None

        def _transform_motion_history(self, camera_warp):
            super()._transform_motion_history(camera_warp)
            if self._r4_prev_box is None:
                return
            try:
                warp = np.asarray(camera_warp, dtype=np.float32)
            except (TypeError, ValueError):
                return
            if warp.shape != (2, 3) or not np.isfinite(warp).all():
                return
            x1, y1, x2, y2 = self._r4_prev_box
            corners = np.asarray([[x1, y1], [x2, y1], [x2, y2], [x1, y2]], dtype=np.float32)
            points = corners @ warp[:, :2].T + warp[:, 2]
            self._r4_prev_box = [
                float(points[:, 0].min()),
                float(points[:, 1].min()),
                float(points[:, 0].max()),
                float(points[:, 1].max()),
            ]

        def update(self, active_tracks, current_time, detection_bboxes=None, camera_warp=None, image_size=None):
            self._rule_now = float(current_time)
            self._r4_force_reassoc = False
            state = super().update(
                active_tracks,
                current_time,
                detection_bboxes=detection_bboxes,
                camera_warp=camera_warp,
                image_size=image_size,
            )
            if self._r4_force_reassoc:
                self._state.tracker_id = None
                self._pending_tracker_id = None
                self._pending_switch_count = 0
                self._r4_anchor_sims.clear()
                self._r4_prev_box = None
                self._r4_prev_t = None
                if self.last_debug is not None:
                    self.last_debug["reason"] = "r4_tracker_swap_detected"
            if self._state.status == TrackingStatus.LOST:
                self._r5_edge_lost_time = None
                self._r5_last_box_near_edge = False
            return self._state

        def _motion_consistent(self, candidate, now):
            if self.r1_anchor_only_switch and candidate.feature is not None and self._anchor_feature is not None:
                same_active_id = (
                    self._state.status == TrackingStatus.TRACKING
                    and self._state.tracker_id is not None
                    and str(candidate.track_id) == str(self._state.tracker_id)
                )
                if not same_active_id:
                    anc = _unit_cos(candidate.feature, self._anchor_feature)
                    if anc is not None:
                        candidate.appearance = anc
            return super()._motion_consistent(candidate, now)

        def _evaluate_reacquisition(self, candidates, now, require_spatial: bool = False):
            if self.r6_no_coasting_spatial and require_spatial and self._state.status != TrackingStatus.LOST:
                self._decision_reason = "no_candidate_passes_gates"
                self._pending_tracker_id = None
                self._pending_switch_count = 0
                self._abstain(now, uncertain=bool(candidates))
                return self._state
            return super()._evaluate_reacquisition(candidates, now, require_spatial=require_spatial)

        def _select_candidate(self, viable):
            if self.r3_compatible_margin is not None:
                compat = [
                    c for c in self._debug_candidates
                    if c.feature is not None
                    and c.appearance >= self.min_appearance_similarity
                    and c.auxiliary_similarity >= self.min_auxiliary_similarity
                ]
                if len(compat) >= 2:
                    apps = sorted([float(c.appearance) for c in compat], reverse=True)
                    if (apps[0] - apps[1]) < float(self.r3_compatible_margin):
                        return None

            best = super()._select_candidate(viable)
            if best is None:
                return None

            now = self._rule_now
            old_tid = self._state.tracker_id

            if self.r5_edge_cooldown_s is not None and old_tid is not None:
                old_present = any(str(c.track_id) == str(old_tid) for c in self._debug_candidates)
                if old_present:
                    self._r5_edge_lost_time = None
                elif self._r5_last_box_near_edge and self._r5_edge_lost_time is None:
                    self._r5_edge_lost_time = now
                if (
                    self._r5_edge_lost_time is not None
                    and (now - self._r5_edge_lost_time) < float(self.r5_edge_cooldown_s)
                    and str(best.track_id) != str(old_tid)
                ):
                    return None

            if (
                self.r4_swap_drop is not None
                and self._state.status == TrackingStatus.TRACKING
                and old_tid is not None
                and str(best.track_id) == str(old_tid)
            ):
                anc = _unit_cos(best.feature, self._anchor_feature)
                recent = [s for t, s in self._r4_anchor_sims if (now - 1.0) <= t < now]
                if len(recent) >= 3 and anc is not None:
                    if (sum(recent) / len(recent) - anc) > float(self.r4_swap_drop):
                        self._r4_force_reassoc = True
                        return None
                if self._r4_prev_box is not None and self._r4_prev_t is not None:
                    dt = now - self._r4_prev_t
                    if 0.0 < dt <= 0.15:
                        prev_h = max(1e-6, self._r4_prev_box[3] - self._r4_prev_box[1])
                        pcx = 0.5 * (self._r4_prev_box[0] + self._r4_prev_box[2])
                        pcy = 0.5 * (self._r4_prev_box[1] + self._r4_prev_box[3])
                        cx = 0.5 * (best.bbox[0] + best.bbox[2])
                        cy = 0.5 * (best.bbox[1] + best.bbox[3])
                        if math.hypot(cx - pcx, cy - pcy) > 0.65 * prev_h:
                            self._r4_force_reassoc = True
                            return None

            return best

        def _accept(self, candidate, now, update_reference: bool = True):
            if self.r2_no_write_crowded and update_reference:
                compat = sum(
                    1
                    for c in self._debug_candidates
                    if c.feature is not None
                    and c.appearance >= self.min_appearance_similarity
                    and c.auxiliary_similarity >= self.min_auxiliary_similarity
                )
                if compat >= 2:
                    update_reference = False
            super()._accept(candidate, now, update_reference=update_reference)
            if self._r4_tid != str(candidate.track_id):
                self._r4_tid = str(candidate.track_id)
                self._r4_anchor_sims = []
            anc = _unit_cos(candidate.feature, self._anchor_feature)
            if anc is not None:
                self._r4_anchor_sims.append((now, anc))
                self._r4_anchor_sims = [(t, s) for t, s in self._r4_anchor_sims if now - t <= 1.2]
            self._r4_prev_box = list(candidate.bbox)
            self._r4_prev_t = now
            self._r5_last_box_near_edge = _near_edge(candidate.bbox, self._frame_size)
            self._r5_edge_lost_time = None

    return CandidateRuleManager


def load_preparsed_trace(cap_dir: Path, label_mode: str) -> list[tuple]:
    rows = []
    with (cap_dir / "guard_trace.jsonl").open(encoding="utf-8") as f:
        for line in f:
            row = json.loads(line)
            now = float(row["source_time"])
            kind = row.get("kind")
            stage = row["stage"]
            st_key = stage[:1] if stage[:1] in "ABCDEFG" and stage.startswith(f"{stage[:1]}_") else "warmup"
            vis, _, obs_key = extract_labels(row, label_mode=label_mode)
            obs_labels = {str(o["track_id"]): o.get(obs_key) for o in (row.get("observations") or [])}
            clean_obs = strip_observation_labels(row.get("observations") or [])
            det_bboxes = row.get("detection_bboxes")
            warp = np.array(row["camera_warp"]) if row.get("camera_warp") is not None else None
            img_size = tuple(row["image_size"]) if row.get("image_size") is not None else None
            rows.append((now, kind, st_key, bool(vis.get("person_a")), obs_labels, clean_obs, det_bboxes, warp, img_size))
    return rows


def evaluate_rule_on_capture(cap_dir: Path, label_mode: str, rule_kwargs: dict, preparsed_rows: list[tuple] | None = None) -> dict:
    mod = load_snapshot_module(cap_dir / "target_identity_snapshot.py")
    cls = make_rule_manager_class(mod, rule_kwargs)
    mgr = cls(coasting_timeout_sec=2.5, debug_enabled=True)

    counts = Counter()
    by_stage = {k: Counter() for k in ("warmup", "A", "B", "C", "D", "E", "F", "G")}
    absent_accept = 0
    lost_s = 0.0
    prev_t = None
    prev_lost = False

    gap_start: dict[str, float] = {}
    returns_at: dict[str, float] = {}
    accept_after_return: dict[str, float] = {}

    trace_rows = preparsed_rows if preparsed_rows is not None else load_preparsed_trace(cap_dir, label_mode)
    for now, kind, st_key, vis_a, obs_labels, clean_obs, det_bboxes, warp, img_size in trace_rows:
        if kind == "camera":
            state = mgr.update(clean_obs, now, det_bboxes, camera_warp=warp, image_size=img_size)
            if st_key in ("F", "G"):
                if not vis_a:
                    gap_start.setdefault(st_key, now)
                else:
                    if st_key in gap_start and (now - gap_start[st_key]) >= 1.0:
                        returns_at[st_key] = now
                    gap_start.pop(st_key, None)
        else:
            state = mgr.mark_stream_stale(now, camera_warp=warp)

        if prev_t is not None and prev_lost:
            lost_s += max(0.0, now - prev_t)
        prev_t = now
        prev_lost = str(state.status).endswith("LOST")

        if state.bbox is not None:
            actor = obs_labels.get(str(state.tracker_id))
            if actor == "person_a":
                counts["A"] += 1
                by_stage[st_key]["A"] += 1
                if st_key in returns_at and now >= returns_at[st_key] and st_key not in accept_after_return:
                    accept_after_return[st_key] = now
            elif actor in ("person_b", "person_c"):
                counts["wrong"] += 1
                by_stage[st_key]["wrong"] += 1
            else:
                counts["unknown"] += 1
                by_stage[st_key]["unknown"] += 1
            if kind == "camera" and st_key in ("F", "G") and not vis_a:
                absent_accept += 1

    g3_f = ("F" in returns_at) and ("F" in accept_after_return)
    g3_g = ("G" in returns_at) and ("G" in accept_after_return)
    return {
        "accepted_A": counts["A"],
        "wrong": counts["wrong"],
        "unknown": counts["unknown"],
        "absent_accept": absent_accept,
        "lost_s": round(lost_s, 2),
        "accepted_A_by_stage": {k: by_stage[k]["A"] for k in ("warmup", "A", "B", "C", "D", "E", "F", "G")},
        "return_to_accept_F_s": round(accept_after_return["F"] - returns_at["F"], 3) if g3_f else None,
        "return_to_accept_G_s": round(accept_after_return["G"] - returns_at["G"], 3) if g3_g else None,
        "g3_passed": bool(g3_f and g3_g),
    }


def main() -> int:
    root = Path(".")
    out_dir = root / "plans/evidence/target-continuity/b6b/p4"
    out_dir.mkdir(parents=True, exist_ok=True)

    preparsed = {}
    for cap_name, _, rel_cap, _ in CAPTURES:
        lmode = "hsv" if cap_name == "color_b6p1" else "auto"
        preparsed[cap_name] = load_preparsed_trace(root / rel_cap, lmode)

    results = {}
    for rule_name, rule_kwargs in RULE_SPECS:
        per_cap = {}
        for cap_name, _, rel_cap, _ in CAPTURES:
            lmode = "hsv" if cap_name == "color_b6p1" else "auto"
            per_cap[cap_name] = evaluate_rule_on_capture(root / rel_cap, lmode, rule_kwargs, preparsed_rows=preparsed[cap_name])
        results[rule_name] = per_cap

    base = results["R0_baseline"]
    holdouts = ("holdout_run1", "holdout_run2", "holdout_run3")
    colors = ("color_a6", "color_r3", "color_b6p1")

    summary_rows = []
    for rule_name, _ in RULE_SPECS:
        r = results[rule_name]
        wrong_red = {
            h: round(1.0 - (r[h]["wrong"] / base[h]["wrong"]), 4) if base[h]["wrong"] else 1.0
            for h in holdouts
        }
        absent_red = {
            h: round(1.0 - (r[h]["absent_accept"] / base[h]["absent_accept"]), 4) if base[h]["absent_accept"] else 1.0
            for h in holdouts
        }
        color_ret = {
            c: round(r[c]["accepted_A"] / base[c]["accepted_A"], 4) if base[c]["accepted_A"] else 0.0
            for c in colors
        }
        g3_count = sum(1 for h in holdouts if r[h]["g3_passed"])
        promising = (
            all(v >= 0.90 for v in wrong_red.values())
            and all(v >= 0.90 for v in absent_red.values())
            and all(r[c]["wrong"] == 0 and r[c]["unknown"] == 0 and color_ret[c] >= 0.80 for c in colors)
            and g3_count >= 2
        )
        summary_rows.append({
            "rule": rule_name,
            "promising": promising,
            "holdout_wrong_reduction": wrong_red,
            "holdout_absent_reduction": absent_red,
            "holdout_g3_passed_count": g3_count,
            "color_accepted_ratio_vs_base": color_ret,
            "color_wrong_total": sum(r[c]["wrong"] for c in colors),
            "color_unknown_total": sum(r[c]["unknown"] for c in colors),
            "unseen_holdout_run3": r["holdout_run3"],
        })

    payload = {"summary": summary_rows, "by_rule": results}
    (out_dir / "results.json").write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(summary_rows, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
