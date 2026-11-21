#!/usr/bin/env python3
"""Replay the preserved T0 trace and emit read-only T2A yaw diagnostics."""

from __future__ import annotations

import csv
from collections import Counter, deque
import importlib.util
import json
import math
from pathlib import Path
import sys

import numpy as np


ROOT = Path(__file__).resolve().parents[4]
RUN = ROOT / "evaluation/results/runs/tracking_3_people_20261118T014217Z"
T1 = RUN / "continuity_analysis_duration_corrected_rerun"
OUTPUT = RUN / "t2a"
EVIDENCE = Path(__file__).resolve().parent
YAW_STAGE = "B_gimbal_yaw_motion"
TARGET = "person_a"
CONTEXT_RANGE = range(700, 851)
TOLERANCE = 1e-6


def clean(value):
    if isinstance(value, dict):
        return {str(k): clean(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [clean(v) for v in value]
    if isinstance(value, np.ndarray):
        return clean(value.tolist())
    if isinstance(value, np.generic):
        return clean(value.item())
    if hasattr(value, "value"):
        return clean(value.value)
    if isinstance(value, float) and not math.isfinite(value):
        return None
    return value


def dump_json(path: Path, value):
    path.write_text(json.dumps(clean(value), indent=2, allow_nan=False) + "\n")


def same_float(a, b):
    if a is None or b is None:
        return a is b
    try:
        af, bf = float(a), float(b)
    except (TypeError, ValueError):
        return a == b
    if math.isnan(af) or math.isnan(bf):
        return math.isnan(af) and math.isnan(bf)
    return math.isclose(af, bf, rel_tol=TOLERANCE, abs_tol=TOLERANCE)


def status(value):
    return value.value if hasattr(value, "value") else str(value)


def pending_snapshot(manager):
    return {
        "switch_tracker_id": manager._pending_tracker_id,
        "switch_confirmation_count": manager._pending_switch_count,
        "reacquisition_started_time": manager._pending_reacquisition_started,
        "reacquisition_confirmation_count": len(manager._pending_reacquisition_features),
        "reacquisition_last_time": manager._pending_reacquisition_time,
        "reacquisition_tracker_id": manager._pending_tracker_id
        if manager._pending_reacquisition_box is not None else None,
        "reacquisition_box": manager._pending_reacquisition_box,
    }


def manager_snapshot(manager):
    return {
        "status": status(manager._state.status),
        "tracker_id": manager._state.tracker_id,
        "last_seen_time": manager._state.last_seen_time,
        "reference_count": manager.appearance_reference_count,
        "anchor": None if manager._anchor_feature is None else manager._anchor_feature.copy(),
        "auxiliary_anchor_present": manager._auxiliary_anchor is not None,
        "history": [(t, list(box)) for t, box in manager._history],
        "overlap_unresolved": manager._overlap_unresolved,
        "pending": pending_snapshot(manager),
    }


def history_as_json(history):
    return [{"source_time": t, "bbox_xyxy_px": list(box)} for t, box in history]


class TaggedReferences(deque):
    """Same deque operations as production, with source-event tags for replay."""

    def __init__(self, maxlen, active):
        super().__init__(maxlen=maxlen)
        self.tags = []
        self.active = active

    def append(self, value):
        evicted = self.tags.pop(0) if self.maxlen and len(self) == self.maxlen else None
        super().append(value)
        ctx = self.active.get("context") or {}
        tag = {
            "event_index": self.active.get("event_index"),
            "source_time": self.active.get("source_time"),
            "track_id": self.active.get("target_raw_id"),
            "path": self.active.get("path", "continuation"),
        }
        self.tags.append(tag)
        if ctx:
            ctx["reference_updates"].append({"action": "append", "tag": tag, "evicted": evicted})

    def clear(self):
        old = list(self.tags)
        super().clear()
        self.tags.clear()
        ctx = self.active.get("context") or {}
        if ctx:
            ctx["reference_updates"].append({"action": "clear", "removed": old})


def candidate_state(candidate):
    return {
        "track_id": candidate.track_id,
        "confidence": candidate.confidence,
        "feature_present": candidate.feature is not None,
        "appearance": candidate.appearance,
        "auxiliary_similarity": candidate.auxiliary_similarity,
        "clean_crop": candidate.clean_crop,
        "ambiguous_crop": candidate.ambiguous_crop,
        "motion_valid": candidate.motion_valid,
        "motion_error": candidate.motion_error,
        "motion_limit": candidate.motion_limit,
        "motion_reason": candidate.motion_reason,
        "extent_ratio": candidate.extent_ratio,
        "truncated_crop": candidate.truncated_crop,
        "bbox": list(candidate.bbox),
    }


def recovery_predicates(manager, candidates, require_spatial, target_raw_id):
    aux_anchor = manager._auxiliary_anchor is not None
    appearance_minimum = (manager.min_appearance_similarity if aux_anchor
                          else max(0.90, manager.min_appearance_similarity))
    eligible = []
    for c in candidates:
        predicates = {
            "clean_crop": c.clean_crop,
            "not_ambiguous_crop": not c.ambiguous_crop,
            "feature_present": c.feature is not None,
            "confidence_minimum": c.confidence >= manager.reacquisition_min_confidence,
            "spatial_residual": (not require_spatial or c.motion_error <= c.motion_limit),
            "auxiliary_anchor": (not aux_anchor or
                                 c.auxiliary_similarity >= manager.reacquisition_min_auxiliary_similarity),
            "appearance_minimum": c.appearance >= appearance_minimum,
        }
        if all(predicates.values()):
            eligible.append({
                "track_id": c.track_id,
                "rank_score": c.appearance + 0.25 * c.auxiliary_similarity,
            })
    eligible.sort(key=lambda x: x["rank_score"], reverse=True)
    margin = None
    ambiguous = False
    if len(eligible) > 1:
        margin = eligible[0]["rank_score"] - eligible[1]["rank_score"]
        ambiguous = margin < manager.min_appearance_margin
    return {
        "require_spatial": require_spatial,
        "auxiliary_anchor_present": aux_anchor,
        "appearance_minimum": appearance_minimum,
        "eligible_candidates_ranked": eligible,
        "top_margin": margin,
        "ambiguous_top_margin": ambiguous,
        "target_candidate_eligible": any(x["track_id"] == target_raw_id for x in eligible),
    }


def install_hooks(manager, active):
    def context():
        return active.get("context")

    original = manager._transform_motion_history

    def transform_hook(warp, _original=original):
        before = [(t, list(box)) for t, box in manager._history]
        result = _original(warp)
        ctx = context()
        if ctx:
            ctx["history_transform"] = {
                "before": history_as_json(before),
                "after": history_as_json(manager._history),
            }
        return result

    manager._transform_motion_history = transform_hook

    original = manager._motion_consistent

    def motion_hook(candidate, now, _original=original):
        history_used = [(t, list(box)) for t, box in manager._history]
        result = _original(candidate, now)
        ctx = context()
        if ctx and str(candidate.track_id) == str(active.get("target_raw_id")):
            ctx["target_motion_call"] = {
                "history_used": history_as_json(history_used),
                "result": result,
                "candidate": candidate_state(candidate),
            }
        return result

    manager._motion_consistent = motion_hook

    original = manager._select_candidate

    def select_hook(viable, _original=original):
        result = _original(viable)
        ctx = context()
        if ctx:
            ctx["continuation_selection"] = {
                "viable_candidate_ids": [c.track_id for c in viable],
                "selected_candidate_id": None if result is None else result.track_id,
                "competition_reason": result is None and len(viable) > 1,
            }
        return result

    manager._select_candidate = select_hook

    original = manager._evaluate_reacquisition

    def recovery_hook(candidates, now, require_spatial=False, _original=original):
        ctx = context()
        details = {
            "entry_status": status(manager._state.status),
            "time_since_last_accept_s": now - manager._state.last_seen_time,
            "require_spatial": bool(require_spatial),
            "candidate_predicates": recovery_predicates(
                manager, candidates, bool(require_spatial), active.get("target_raw_id")
            ),
        }
        old_path = active.get("path", "continuation")
        active["path"] = "reacquisition"
        result = _original(candidates, now, require_spatial)
        active["path"] = old_path
        details["decision_reason"] = manager._decision_reason
        details["exit_status"] = status(manager._state.status)
        if ctx:
            ctx["reacquisition_call"] = details
        return result

    manager._evaluate_reacquisition = recovery_hook

    original = manager._hold_reacquisition_evidence

    def hold_hook(candidates, now, minimum_appearance, _original=original):
        result = _original(candidates, now, minimum_appearance)
        ctx = context()
        if ctx:
            ctx["reacquisition_hold"] = {
                "result": result,
                "minimum_appearance": minimum_appearance,
                "pending_after": pending_snapshot(manager),
            }
        return result

    manager._hold_reacquisition_evidence = hold_hook

    original = manager._clear_reacquisition_pending

    def pending_clear_hook(_original=original):
        before = pending_snapshot(manager)
        result = _original()
        ctx = context()
        if ctx:
            ctx["reacquisition_pending_clear"] = {
                "before": before,
                "after": pending_snapshot(manager),
            }
        return result

    manager._clear_reacquisition_pending = pending_clear_hook

    original = manager._accept

    def accept_hook(candidate, now, update_reference=True, _original=original):
        geometry_trusted = True
        if manager._history:
            previous_bbox = manager._history[-1][1]
            top_step = candidate.bbox[1] - previous_bbox[1]
            bottom_step = candidate.bbox[3] - previous_bbox[3]
            height = previous_bbox[3] - previous_bbox[1]
            extent_noise = 0.02 * height + 2.0 * min(abs(top_step), abs(bottom_step))
            geometry_trusted = abs(top_step - bottom_step) <= extent_noise
        ctx = context()
        if ctx:
            ctx["accept_call"] = {
                "track_id": candidate.track_id,
                "update_reference_argument": update_reference,
                "geometry_trusted_reconstructed": geometry_trusted,
                "clean_crop": candidate.clean_crop,
                "ambiguous_crop": candidate.ambiguous_crop,
                "confidence": candidate.confidence,
                "appearance": candidate.appearance,
                "motion_error": candidate.motion_error,
                "motion_limit": candidate.motion_limit,
            }
        return _original(candidate, now, update_reference)

    manager._accept = accept_hook


def compare_candidates(recorded, replayed, event_index, mismatches):
    fields = (
        "track_id", "clean_crop", "ambiguous_crop", "motion_valid", "motion_reason",
        "truncated_crop", "bbox", "confidence", "appearance", "auxiliary_similarity",
        "motion_error", "motion_limit", "extent_ratio",
    )
    if len(recorded) != len(replayed):
        mismatches.append({"event_index": event_index, "field": "candidate_count",
                           "recorded": len(recorded), "replayed": len(replayed)})
        return
    by_recorded = {str(c["track_id"]): c for c in recorded}
    by_replayed = {str(c["track_id"]): c for c in replayed}
    if set(by_recorded) != set(by_replayed):
        mismatches.append({"event_index": event_index, "field": "candidate_ids",
                           "recorded": sorted(by_recorded), "replayed": sorted(by_replayed)})
        return
    for tid in by_recorded:
        for field in fields:
            a, b = by_recorded[tid].get(field), by_replayed[tid].get(field)
            equal = (np.allclose(a, b, rtol=TOLERANCE, atol=TOLERANCE)
                     if field == "bbox" and a is not None and b is not None
                     else same_float(a, b) if field not in (
                         "track_id", "clean_crop", "ambiguous_crop", "motion_valid",
                         "motion_reason", "truncated_crop")
                     else a == b)
            if not equal:
                mismatches.append({"event_index": event_index,
                                   "field": f"candidate[{tid}].{field}",
                                   "recorded": clean(a), "replayed": clean(b)})


def reference_probe(manager, refs, anchor_source, feature):
    if feature is None:
        return {"anchor_score": None, "rolling_scores": [], "maximum_score": None,
                "maximum_sources": []}
    anchor_score = (None if manager._anchor_feature is None else
                    float(np.dot(manager._anchor_feature, feature)))
    rolling = []
    for ref, tag in zip(refs, refs.tags):
        rolling.append({"source": tag, "score": float(np.dot(ref, feature))})
    all_scores = []
    if anchor_score is not None:
        all_scores.append(("anchor", anchor_source, anchor_score))
    all_scores.extend(("rolling", x["source"], x["score"]) for x in rolling)
    if not all_scores:
        return {"anchor_score": anchor_score, "rolling_scores": rolling,
                "maximum_score": None, "maximum_sources": []}
    maximum = max(x[2] for x in all_scores)
    sources = [{"kind": kind, "source": tag, "score": value}
               for kind, tag, value in all_scores
               if math.isclose(value, maximum, rel_tol=1e-7, abs_tol=1e-7)]
    return {"anchor_score": anchor_score, "rolling_scores": rolling,
            "maximum_score": maximum, "maximum_sources": sources}


def read_inputs():
    trace_path = RUN / "guard_trace.jsonl"
    frames_path = T1 / "frames.csv"
    summary_path = T1 / "summary.json"
    rows = [json.loads(line) for line in trace_path.read_text().splitlines()]
    with frames_path.open(newline="") as stream:
        frames = list(csv.DictReader(stream))
    summary = json.loads(summary_path.read_text())
    if not rows or len(rows) != len(frames):
        raise RuntimeError("trace and T1 frame counts do not agree")
    t1_by_index = {int(r["event_index"]): r for r in frames}
    if len(t1_by_index) != len(frames):
        raise RuntimeError("T1 event_index is not unique")
    return rows, t1_by_index, summary


def fresh_actor_observations(row):
    observations = row.get("observations", [])
    fresh = [o for o in observations if o.get("time_since_update", 0) == 0]
    if not observations or not all("actor_label" in o for o in fresh):
        return fresh, "unknown", None
    actor_a = [o for o in fresh if o.get("actor_label") == TARGET]
    if len(actor_a) == 1:
        return fresh, "yes", actor_a[0]
    if len(actor_a) == 0:
        return fresh, "no", None
    return fresh, "unknown", None


def gate(value, threshold, comparison="ge"):
    if value is None or value == "unknown":
        return "unknown"
    if comparison == "ge":
        return "pass" if value >= threshold else "fail"
    return "pass" if value <= threshold else "fail"


def exclusive_gate_category(row):
    reason = row["guard_reason"]
    if "pending" in reason:
        return "pending confirmation"
    if reason in ("competing_candidates", "reacquisition_ambiguous"):
        return "competing candidates"
    if reason in ("crowded_or_ambiguous_target_crop", "unresolved_overlap_single_candidate"):
        return "overlap / ambiguity"
    branch = row["executed_branch"]
    if branch.startswith("reacquisition"):
        failures = [name for name, result in row["recovery_predicates"].get("target_predicates", {}).items()
                    if result == "fail"]
    else:
        failures = [name for name in row["active_continuation_predicates"]
                    if name.endswith("_fail")]
    if len(failures) > 1:
        return "multiple active gates fail"
    if len(failures) == 1:
        return {
            "appearance_fail": "appearance",
            "auxiliary_fail": "auxiliary appearance",
            "motion_fail": "motion",
            "crop_quality_fail": "crop quality",
            "overlap_fail": "overlap / ambiguity",
            "recovery_appearance_fail": "appearance",
            "recovery_spatial_fail": "motion",
            "recovery_auxiliary_fail": "auxiliary appearance",
            "recovery_crop_fail": "crop quality",
            "recovery_confidence_fail": "other",
        }.get(failures[0], "other")
    if row["candidate_A_raw_id"] == "unknown":
        return "insufficient evidence / unresolved"
    return "other"


def build_clusters(rows, t1_by_index, yaw_indices, row_by_index):
    def is_visible_abstain(i):
        row = rows[i - 1]
        t1 = t1_by_index[i]
        visible = row.get("visible", {}).get(TARGET)
        return row.get("kind") == "camera" and visible is True and t1["outcome"] != "accepted_correct"

    yaw_runs = []
    current = []
    for i in yaw_indices:
        if current and i != current[-1] + 1:
            yaw_runs.append(current)
            current = []
        current.append(i)
    if current:
        yaw_runs.append(current)

    out = []
    for cluster_id, yaw_run in enumerate(yaw_runs, 1):
        full_start, full_end = yaw_run[0], yaw_run[-1]
        while full_start > 1 and is_visible_abstain(full_start - 1):
            full_start -= 1
        while full_end < len(rows) and is_visible_abstain(full_end + 1):
            full_end += 1
        full_indices = list(range(full_start, full_end + 1))
        previous_accept = next((i for i in range(full_start - 1, 0, -1)
                                if t1_by_index[i]["outcome"] == "accepted_correct"), None)
        next_accept = next((i for i in range(full_end + 1, len(rows) + 1)
                            if t1_by_index[i]["outcome"] == "accepted_correct"), None)
        raw_reasons = Counter(rows[i - 1]["guard"]["reason"] for i in yaw_run)
        statuses = rows[full_start - 1]["guard"]["before"]["status"]
        end_status = rows[full_end - 1]["guard"]["after"]["status"]
        yaw_raw_ids = [row_by_index[i]["target_raw_id"] for i in yaw_run]
        pending = []
        for i in full_indices:
            reason = rows[i - 1]["guard"]["reason"]
            if "pending" in reason:
                info = row_by_index.get(i, {})
                pending.append({
                    "event_index": i,
                    "source_time": rows[i - 1]["source_time"],
                    "stage": rows[i - 1]["stage"],
                    "reason": reason,
                    "inside_yaw_subset": i in yaw_run,
                    "switch_state_before": info.get("pending_replay_before", {}).get("switch_confirmation_count"),
                    "switch_state_after": info.get("pending_replay_after", {}).get("switch_confirmation_count"),
                    "reacquisition_state_before": info.get("pending_replay_before", {}).get("reacquisition_confirmation_count"),
                    "reacquisition_state_after": info.get("pending_replay_after", {}).get("reacquisition_confirmation_count"),
                })
        out.append({
            "cluster_id": cluster_id,
            "yaw_event_indices": yaw_run,
            "yaw_frame_count": len(yaw_run),
            "yaw_start_source_time": rows[yaw_run[0] - 1]["source_time"],
            "yaw_end_source_time": rows[yaw_run[-1] - 1]["source_time"],
            "contiguous_visible_abstain_run": {
                "start_event_index": full_start,
                "end_event_index": full_end,
                "frame_count": len(full_indices),
                "start_source_time": rows[full_start - 1]["source_time"],
                "end_source_time": rows[full_end - 1]["source_time"],
                "stages": sorted({rows[i - 1]["stage"] for i in full_indices}),
                "pre_yaw_context_event_indices": [i for i in full_indices if i < yaw_run[0]],
                "post_yaw_context_event_indices": [i for i in full_indices if i > yaw_run[-1]],
                "status_before": statuses,
                "status_after_last_abstain": end_status,
            },
            "raw_id_changes_within_yaw_subset": len(set(yaw_raw_ids)) > 1,
            "raw_ids": sorted({v for v in yaw_raw_ids if v != "unknown"}),
            "fresh_A_throughout_yaw_subset": all(row_by_index[i]["fresh_observation_A"] == "yes" for i in yaw_run),
            "first_guard_reason": rows[yaw_run[0] - 1]["guard"]["reason"],
            "dominant_guard_reason": raw_reasons.most_common(1)[0][0],
            "guard_reason_counts": dict(raw_reasons),
            "accepted_correct_closest_before": None if previous_accept is None else {
                "event_index": previous_accept,
                "source_time": rows[previous_accept - 1]["source_time"],
                "raw_id": rows[previous_accept - 1]["guard"]["after"].get("tracker_id"),
            },
            "accepted_correct_first_after": None if next_accept is None else {
                "event_index": next_accept,
                "source_time": rows[next_accept - 1]["source_time"],
                "raw_id": rows[next_accept - 1]["guard"]["after"].get("tracker_id"),
            },
            "pending_events_in_full_run": pending,
            "history_reference_at_cluster_start": row_by_index[yaw_run[0]].get("history_reference_context"),
            "history_reference_at_cluster_end": row_by_index[yaw_run[-1]].get("history_reference_context"),
        })
    return out


def main():
    if OUTPUT.exists():
        raise SystemExit(f"Refusing to overwrite existing T2A output: {OUTPUT}")
    trace_path = RUN / "guard_trace.jsonl"
    snapshot_path = RUN / "target_identity_snapshot.py"
    source_path = ROOT / "src/uav_perception/uav_perception/target_identity.py"
    if snapshot_path.read_bytes() != source_path.read_bytes():
        raise RuntimeError("current manager differs from the recorded capture snapshot")

    rows, t1_by_index, t1_summary = read_inputs()
    if len(rows) != 5127 or set(t1_by_index) != set(range(1, 5128)):
        raise RuntimeError("unexpected T0 event count or event_index range")
    if any(row.get("kind") != "camera" for row in rows):
        raise RuntimeError("T0 trace contains non-camera events; replay parity path must be extended")

    yaw_events = [i for i, row in enumerate(rows, 1) if row.get("stage") == YAW_STAGE]
    yaw_abstain_indices = [i for i in yaw_events if t1_by_index[i]["target_visible"] == "visible"
                           and t1_by_index[i]["outcome"] != "accepted_correct"]
    if len(yaw_events) != 117 or (yaw_events[0], yaw_events[-1]) != (722, 838):
        raise RuntimeError("yaw event window differs from T1 baseline")
    if len(yaw_abstain_indices) != 61:
        raise RuntimeError("expected exactly 61 yaw abstentions")

    spec = importlib.util.spec_from_file_location("t2a_t0_target_identity", snapshot_path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    manager = module.TargetIdentityManager(coasting_timeout_sec=2.5, debug_enabled=True)
    active = {"event_index": None, "source_time": None, "target_raw_id": None,
              "context": None, "path": "continuation"}
    ref_queue = TaggedReferences(manager._references.maxlen, active)
    manager._references = ref_queue
    install_hooks(manager, active)

    contexts = {i: {"reference_updates": [], "history_transform": None,
                    "target_motion_call": None, "continuation_selection": None,
                    "reacquisition_call": None, "reacquisition_hold": None,
                    "reacquisition_pending_clear": None, "accept_call": None}
                for i in CONTEXT_RANGE}
    replay_states = {}
    row_details = {}
    mismatches = []
    anchor_source = None
    auxiliary_anchor_source = None
    last_accepted = None
    source_time_to_event = {float(row["source_time"]): i for i, row in enumerate(rows, 1)}

    for event_index, row in enumerate(rows, 1):
        recorded = row["guard"]
        active["event_index"] = event_index
        active["source_time"] = float(row["source_time"])
        fresh, fresh_a, target_obs = fresh_actor_observations(row)
        target_raw_id = None if target_obs is None else str(target_obs.get("track_id", "unknown"))
        active["target_raw_id"] = target_raw_id
        active["path"] = "continuation"
        active["context"] = contexts.get(event_index)
        ref_queue.event_index = event_index
        ref_queue.source_time = active["source_time"]
        pre = manager_snapshot(manager)
        anchor_source_before = anchor_source
        auxiliary_anchor_source_before = auxiliary_anchor_source
        last_reference_before = ref_queue.tags[-1] if ref_queue.tags else None
        similarity_probe = None
        if event_index in yaw_abstain_indices and target_obs is not None:
            feature = module.TargetIdentityManager._unit_feature(target_obs.get("feature"))
            similarity_probe = reference_probe(manager, ref_queue, anchor_source, feature)
        if event_index in CONTEXT_RANGE:
            replay_states[event_index] = {
                "before": pre,
                "last_rolling_reference_before": last_reference_before,
                "anchor_source_event_before": anchor_source_before,
                "auxiliary_anchor_source_event_before": auxiliary_anchor_source_before,
                "last_accepted_before": last_accepted,
            }

        observations = [{k: v for k, v in o.items() if k not in ("actor_label", "actor_fraction")}
                        for o in row.get("observations", [])]
        old_tid = manager.active_tracker_id
        old_last_seen = manager.last_track_seen_time
        if row.get("kind") == "watchdog" and hasattr(manager, "mark_stream_stale"):
            manager._transform_motion_history(np.asarray(row["camera_warp"]))
            state = manager.mark_stream_stale(row["source_time"])
        else:
            state = manager.update(observations, row["source_time"], row.get("detection_bboxes"),
                                   camera_warp=np.asarray(row["camera_warp"]),
                                   image_size=row.get("image_size"))
        debug = manager.last_debug
        post = manager_snapshot(manager)

        if debug["source_time"] != row["source_time"]:
            mismatches.append({"event_index": event_index, "field": "source_time"})
        for key in ("status", "tracker_id", "reference_count", "overlap_unresolved"):
            if debug["before"][key] != recorded["before"].get(key):
                mismatches.append({"event_index": event_index, "field": f"before.{key}"})
        if not same_float(debug["before"]["last_seen_time"], recorded["before"].get("last_seen_time")):
            mismatches.append({"event_index": event_index, "field": "before.last_seen_time"})
        before_anchor = debug["before"].get("anchor")
        recorded_anchor = recorded["before"].get("anchor")
        if ((before_anchor is None) != (recorded_anchor is None)
                or (before_anchor is not None and not np.allclose(before_anchor, recorded_anchor,
                                                                  rtol=TOLERANCE, atol=TOLERANCE))):
            mismatches.append({"event_index": event_index, "field": "before.anchor"})
        before_history = debug["before"].get("history", [])
        recorded_history = recorded["before"].get("history", [])
        if len(before_history) != len(recorded_history) or any(
            not same_float(a[0], b[0]) or not np.allclose(a[1], b[1], rtol=TOLERANCE, atol=TOLERANCE)
            for a, b in zip(before_history, recorded_history)
        ):
            mismatches.append({"event_index": event_index, "field": "before.history"})
        if debug["reason"] != recorded["reason"]:
            mismatches.append({"event_index": event_index, "field": "reason",
                               "recorded": recorded["reason"], "replayed": debug["reason"]})
        compare_candidates(recorded.get("candidates", []), debug.get("candidates", []),
                           event_index, mismatches)
        after = recorded["after"]
        if status(state.status) != after["status"]:
            mismatches.append({"event_index": event_index, "field": "after.status"})
        if state.tracker_id != after.get("tracker_id"):
            mismatches.append({"event_index": event_index, "field": "after.tracker_id"})
        if ((state.bbox is None) != (after.get("bbox") is None)
                or (state.bbox is not None and not np.allclose(state.bbox, after["bbox"],
                                                               rtol=TOLERANCE, atol=TOLERANCE))):
            mismatches.append({"event_index": event_index, "field": "after.bbox"})
        if manager.appearance_reference_count != after.get("reference_count"):
            mismatches.append({"event_index": event_index, "field": "after.reference_count"})
        if not same_float(state.last_seen_time, after.get("last_seen_time")):
            mismatches.append({"event_index": event_index, "field": "after.last_seen_time"})

        if anchor_source is None and manager._anchor_feature is not None:
            anchor_source = {"event_index": event_index, "source_time": row["source_time"],
                             "tracker_id": manager.active_tracker_id}
        elif anchor_source is not None and manager._anchor_feature is None:
            anchor_source = None
        if auxiliary_anchor_source is None and manager._auxiliary_anchor is not None:
            auxiliary_anchor_source = {"event_index": event_index, "source_time": row["source_time"],
                                       "tracker_id": manager.active_tracker_id}
        elif auxiliary_anchor_source is not None and manager._auxiliary_anchor is None:
            auxiliary_anchor_source = None

        if event_index in CONTEXT_RANGE:
            replay_states[event_index]["after"] = post
            replay_states[event_index]["anchor_source_event_after"] = anchor_source
            replay_states[event_index]["auxiliary_anchor_source_event_after"] = auxiliary_anchor_source
            replay_states[event_index]["reference_updates"] = contexts[event_index]["reference_updates"]
            replay_states[event_index]["history_update_this_frame"] = bool(
                manager._history and same_float(manager._history[-1][0], row["source_time"])
            )

        if t1_by_index[event_index]["outcome"] == "accepted_correct":
            last_accepted = {"event_index": event_index, "source_time": row["source_time"],
                             "raw_id": after.get("tracker_id"), "actor": row.get("accepted_actor")}

        if event_index not in yaw_abstain_indices:
            continue

        trace_candidates = recorded.get("candidates", [])
        candidate = next((c for c in trace_candidates
                          if target_raw_id is not None and str(c.get("track_id")) == target_raw_id), None)
        candidate = {} if candidate is None else candidate
        ctx = contexts[event_index]
        branch = "continuation_no_viable_candidate"
        recovery = ctx.get("reacquisition_call")
        if recovery:
            if recovery["entry_status"] == "LOST" and not recovery["require_spatial"]:
                branch = "reacquisition_after_lost"
            else:
                branch = "reacquisition_fallback_require_spatial"
        elif recorded["reason"] == "pending_two_frame_confirmation":
            branch = "continuation_two_frame_confirmation"
        continuation_selection = ctx.get("continuation_selection")
        viable_ids = ([] if continuation_selection is None else
                      continuation_selection["viable_candidate_ids"])
        recovery_predicates = {}
        if recovery:
            details = recovery["candidate_predicates"]
            recovery_ranked = details["eligible_candidates_ranked"]
            target_rank = next((x for x in recovery_ranked if x["track_id"] == target_raw_id), None)
            target_gate = {}
            eligible_raw = next((c for c in manager._debug_candidates
                                 if str(c.track_id) == target_raw_id), None)
            if eligible_raw is not None:
                aux_min = manager.reacquisition_min_auxiliary_similarity
                app_min = details["appearance_minimum"]
                target_gate = {
                    "clean_crop": "pass" if eligible_raw.clean_crop else "fail",
                    "not_ambiguous_crop": "pass" if not eligible_raw.ambiguous_crop else "fail",
                    "feature_present": "pass" if eligible_raw.feature is not None else "fail",
                    "confidence_minimum": gate(eligible_raw.confidence, manager.reacquisition_min_confidence),
                    "spatial_residual": ("pass" if not recovery["require_spatial"] else
                                         gate(eligible_raw.motion_error, eligible_raw.motion_limit, "le")),
                    "auxiliary_anchor": ("pass" if not details["auxiliary_anchor_present"] else
                                         gate(eligible_raw.auxiliary_similarity, aux_min)),
                    "appearance_minimum": gate(eligible_raw.appearance, app_min),
                }
            recovery_predicates = {
                "target_candidate_rank": target_rank,
                "target_predicates": target_gate,
                "other_eligible_ids": [x["track_id"] for x in recovery_ranked
                                        if x["track_id"] != target_raw_id],
            }
        active_continuation = []
        if branch.startswith("continuation"):
            if candidate.get("appearance") is not None and candidate["appearance"] < manager.min_appearance_similarity:
                active_continuation.append("appearance_fail")
            if (candidate.get("auxiliary_similarity") is not None
                    and candidate["auxiliary_similarity"] < manager.min_auxiliary_similarity):
                active_continuation.append("auxiliary_fail")
            if candidate.get("motion_valid") is False or (
                candidate.get("motion_error") is not None and candidate.get("motion_limit") is not None
                and candidate["motion_error"] > candidate["motion_limit"]
            ):
                active_continuation.append("motion_fail")
            if candidate.get("ambiguous_crop") is True or recorded["before"].get("overlap_unresolved"):
                active_continuation.append("overlap_fail")

        evidence_flags = []
        if candidate.get("appearance") is not None and candidate["appearance"] < manager.min_appearance_similarity:
            evidence_flags.append("appearance_below_0.76")
        if candidate.get("auxiliary_similarity") is not None and candidate["auxiliary_similarity"] < manager.min_auxiliary_similarity:
            evidence_flags.append("auxiliary_below_0.75")
        if candidate.get("motion_valid") is False:
            evidence_flags.append("recorded_motion_valid_false")
        if candidate.get("clean_crop") is False:
            evidence_flags.append("crop_not_clean")
        if candidate.get("ambiguous_crop") is True or recorded["before"].get("overlap_unresolved"):
            evidence_flags.append("overlap_or_ambiguity")
        if "pending" in recorded["reason"]:
            evidence_flags.append("pending_confirmation")
        if recovery_predicates.get("other_eligible_ids"):
            evidence_flags.append("eligible_recovery_competitor")
        if any(tid != target_raw_id for tid in viable_ids):
            evidence_flags.append("viable_continuation_competitor")
        if len(active_continuation) > 1:
            evidence_flags.append("multiple_active_continuation_gates_fail")
        if not candidate:
            evidence_flags.append("candidate_A_join_unknown")

        motion_call = ctx.get("target_motion_call") or {}
        motion_history = motion_call.get("history_used", [])
        latest_history = motion_history[-1] if motion_history else None
        bbox = candidate.get("bbox")
        measured_height = None if bbox is None else bbox[3] - bbox[1]
        history_height = (None if latest_history is None else
                          latest_history["bbox_xyxy_px"][3] - latest_history["bbox_xyxy_px"][1])
        history_context = replay_states[event_index].get("before", {})
        last_history_time = (None if not history_context.get("history") else
                             history_context["history"][-1][0])
        last_history_event = (None if last_history_time is None else
                              source_time_to_event.get(float(last_history_time)))
        ref_probe = similarity_probe or {"anchor_score": None, "rolling_scores": [],
                                         "maximum_score": None, "maximum_sources": []}
        raw_ids = [str(c.get("track_id")) for c in trace_candidates]
        other_viable = [tid for tid in viable_ids if tid != target_raw_id]
        active_aux_threshold = (manager.reacquisition_min_auxiliary_similarity if recovery else
                                manager.min_auxiliary_similarity)
        active_app_threshold = (recovery["candidate_predicates"]["appearance_minimum"] if recovery else
                                manager.min_appearance_similarity)
        executed_branch = branch
        detail = {
            "event_index": event_index,
            "source_line": event_index,
            "stamp_ns": row["stamp_ns"],
            "source_time": row["source_time"],
            "stage": row["stage"],
            "before_status": recorded["before"]["status"],
            "after_status": recorded["after"]["status"],
            "before_last_seen_time": recorded["before"].get("last_seen_time"),
            "target_raw_id": target_raw_id or "unknown",
            "current_raw_id": recorded["after"].get("tracker_id") or "unknown",
            "last_accepted_event_before": None if last_accepted is None else last_accepted["event_index"],
            "last_accepted_source_time_before": None if last_accepted is None else last_accepted["source_time"],
            "last_accepted_raw_id_before": "unknown" if last_accepted is None else last_accepted["raw_id"],
            "same_raw_id_as_last_accepted": ("unknown" if last_accepted is None or target_raw_id is None
                                               else str(last_accepted["raw_id"]) == target_raw_id),
            "fresh_observation_A": fresh_a,
            "candidate_A_raw_id": candidate.get("track_id", "unknown"),
            "candidate_count": len(trace_candidates),
            "candidate_raw_ids": raw_ids,
            "guard_reason": recorded["reason"],
            "t1_outcome": t1_by_index[event_index]["outcome"],
            "accepted_or_abstain": "accepted_correct" if t1_by_index[event_index]["outcome"] == "accepted_correct" else "abstain",
            "accepted_actor": row.get("accepted_actor") if row.get("accepted_actor") is not None else "unknown",
            "executed_branch": executed_branch,
            "appearance_score": candidate.get("appearance", "unknown"),
            "appearance_threshold": active_app_threshold,
            "appearance_gate": gate(candidate.get("appearance"), active_app_threshold),
            "auxiliary_appearance_score": candidate.get("auxiliary_similarity", "unknown"),
            "auxiliary_threshold": active_aux_threshold,
            "auxiliary_gate": gate(candidate.get("auxiliary_similarity"), active_aux_threshold),
            "clean_crop": candidate.get("clean_crop", "unknown"),
            "ambiguous_crop": candidate.get("ambiguous_crop", "unknown"),
            "truncated_crop": candidate.get("truncated_crop", "unknown"),
            "candidate_confidence": candidate.get("confidence", "unknown"),
            "candidate_A_bbox_px": candidate.get("bbox", "unknown"),
            "motion_valid": candidate.get("motion_valid", "unknown"),
            "motion_error_px": candidate.get("motion_error", "unknown"),
            "motion_limit_px": candidate.get("motion_limit", "unknown"),
            "motion_reason": candidate.get("motion_reason", "unknown"),
            "extent_ratio": candidate.get("extent_ratio", "unknown"),
            "gmc_warp": row.get("camera_warp", "unknown"),
            "recorded_motion_history_before_current_warp": recorded["before"].get("history", "unknown"),
            "motion_history_used_by_gate": motion_history or "unknown",
            "motion_history_latest_source_time": None if latest_history is None else latest_history["source_time"],
            "motion_history_latest_event_index": last_history_event,
            "motion_history_latest_bbox_after_gmc_px": None if latest_history is None else latest_history["bbox_xyxy_px"],
            "motion_history_height_px": history_height,
            "measured_A_height_px": measured_height,
            "measured_A_to_history_height_ratio": (None if not history_height else measured_height / history_height),
            "guard_overlap_unresolved_before": recorded["before"].get("overlap_unresolved", "unknown"),
            "continuation_viable_ids": viable_ids,
            "other_viable_candidate_ids": other_viable,
            "recovery_branch": recovery,
            "recovery_predicates": recovery_predicates,
            "active_continuation_predicates": active_continuation,
            "reference_count_before": replay_states[event_index]["before"]["reference_count"],
            "reference_count_after": post["reference_count"],
            "appearance_anchor_source_event": anchor_source_before,
            "appearance_anchor_similarity": ref_probe["anchor_score"],
            "rolling_reference_similarity_scores": ref_probe["rolling_scores"],
            "appearance_max_similarity_sources": ref_probe["maximum_sources"],
            "appearance_max_replay_score": ref_probe["maximum_score"],
            "last_rolling_reference_update_before": last_reference_before,
            "rolling_reference_updates_this_frame": ctx["reference_updates"],
            "last_history_update_before_event": last_history_event,
            "history_update_this_frame": replay_states[event_index]["history_update_this_frame"],
            "last_history_update_after_event": (event_index if replay_states[event_index]["history_update_this_frame"]
                                                else last_history_event),
            "history_reference_context": {
                "last_rolling_reference_update": last_reference_before,
                "last_history_update_event": last_history_event,
                "last_history_update_source_time": last_history_time,
                "history_used_by_motion_gate": motion_history,
                "measured_A_height_px": measured_height,
                "history_height_px": history_height,
            },
            "pending_fields_in_trace": "unknown_not_serialized",
            "pending_replay_before": replay_states[event_index]["before"]["pending"],
            "pending_replay_after": post["pending"],
            "reacquisition_hold": ctx.get("reacquisition_hold", "unknown"),
            "reacquisition_pending_clear": ctx.get("reacquisition_pending_clear", "unknown"),
            "evidence_flags": evidence_flags,
        }
        row_details[event_index] = detail

    if mismatches:
        raise RuntimeError(f"full replay parity failed ({len(mismatches)} mismatches): {mismatches[:8]}")

    yaw_rows = [row_details[i] for i in yaw_abstain_indices]
    if len(yaw_rows) != 61 or any(row["fresh_observation_A"] != "yes" for row in yaw_rows):
        raise RuntimeError("yaw abstention join or fresh-A evidence is incomplete")
    if any(row["same_raw_id_as_last_accepted"] is not True for row in yaw_rows):
        raise RuntimeError("yaw abstentions do not all match the prior accepted raw ID")
    if any(row["accepted_or_abstain"] != "abstain" for row in yaw_rows):
        raise RuntimeError("selected yaw row unexpectedly accepted")

    OUTPUT.mkdir(parents=True)
    csv_fields = list(yaw_rows[0])
    with (OUTPUT / "yaw_abstain_frames.csv").open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=csv_fields)
        writer.writeheader()
        for row in yaw_rows:
            writer.writerow({k: json.dumps(clean(v), separators=(",", ":"), allow_nan=False)
                             if isinstance(v, (dict, list, tuple)) else clean(v)
                             for k, v in row.items()})

    clusters = build_clusters(rows, t1_by_index, yaw_abstain_indices, row_details)
    if sum(c["yaw_frame_count"] for c in clusters) != 61:
        raise RuntimeError("cluster partition does not conserve the 61 yaw abstentions")
    dump_json(OUTPUT / "yaw_clusters.json", {
        "capture": str(RUN),
        "source_trace": str(trace_path),
        "source_t1_frames": str(T1 / "frames.csv"),
        "yaw_stage": YAW_STAGE,
        "yaw_event_window": {"first": yaw_events[0], "last": yaw_events[-1], "count": len(yaw_events)},
        "yaw_abstention_event_indices": yaw_abstain_indices,
        "cluster_definition": "consecutive camera events with visible person_a and T1 outcome != accepted_correct; full run may include adjacent pre/post-yaw stage context",
        "clusters": clusters,
    })

    summary = build_summary(yaw_rows, clusters, rows, t1_by_index, t1_summary, mismatches,
                            ref_queue, anchor_source)
    (OUTPUT / "yaw_diagnosis.md").write_text(render_report(summary))
    dump_json(EVIDENCE / "verification.json", {
        "status": "PASS",
        "cwd": str(Path.cwd()),
        "command": "../software/venvs/yolo26/bin/python plans/evidence/target-continuity/t2a/diagnose_yaw.py",
        "capture": str(RUN),
        "capture_manifest_project_commit": "c11deb1",
        "snapshot_equals_current_manager": True,
        "replay_manager_parameters": {"coasting_timeout_sec": 2.5, "debug_enabled": True},
        "trace_rows": len(rows),
        "replay_mismatches": len(mismatches),
        "yaw_stage_rows": len(yaw_events),
        "yaw_abstention_rows": len(yaw_rows),
        "cluster_count": len(clusters),
        "outcome_sum": sum(t1_summary["outcomes"].values()),
        "stage_event_sum": sum(s["total_events"] for s in t1_summary["stage_summaries"].values()),
        "output_files": [str(OUTPUT / x) for x in
                         ("yaw_abstain_frames.csv", "yaw_clusters.json", "yaw_diagnosis.md")],
        "sitl_or_simulation_run": False,
    })
    (EVIDENCE / "README.md").write_text(render_readme(summary))
    print(f"PASS: replay parity across {len(rows)} events; emitted {len(yaw_rows)} yaw rows in {len(clusters)} clusters")


def build_summary(yaw_rows, clusters, rows, t1_by_index, t1_summary, mismatches, refs, anchor_source):
    reasons = Counter(row["guard_reason"] for row in yaw_rows)
    outcomes = Counter(row["t1_outcome"] for row in yaw_rows)
    score_rows = [row for row in yaw_rows if isinstance(row["appearance_score"], (int, float))]
    aux_rows = [row for row in yaw_rows if isinstance(row["auxiliary_appearance_score"], (int, float))]
    appearance_fail = sum(row["appearance_gate"] == "fail" for row in yaw_rows)
    auxiliary_fail = sum(row["auxiliary_gate"] == "fail" for row in yaw_rows)
    motion_invalid = sum(row["motion_valid"] is False for row in yaw_rows)
    active_motion_fail = sum("motion_fail" in row["active_continuation_predicates"] for row in yaw_rows)
    active_both = sum(len(row["active_continuation_predicates"]) > 1 for row in yaw_rows)
    pending_count = sum("pending" in row["guard_reason"] for row in yaw_rows)
    clean_fail = sum(row["clean_crop"] is False for row in yaw_rows)
    ambiguous_count = sum(row["ambiguous_crop"] is True or row["guard_overlap_unresolved_before"] is True
                          for row in yaw_rows)
    competitor_count = sum(bool(row["other_viable_candidate_ids"]) or
                           row["guard_reason"] in ("competing_candidates", "reacquisition_ambiguous")
                           for row in yaw_rows)
    pattern_count = sum(
        row["same_raw_id_as_last_accepted"] is True
        and row["fresh_observation_A"] == "yes"
        and row["clean_crop"] is True
        and row["motion_valid"] is True
        and row["ambiguous_crop"] is False
        and row["guard_overlap_unresolved_before"] is False
        and not row["other_viable_candidate_ids"]
        and row["appearance_gate"] == "fail"
        and row["auxiliary_gate"] == "pass"
        for row in yaw_rows
    )
    recovery_rows = [row for row in yaw_rows if row["executed_branch"].startswith("reacquisition")]
    recovery_app_fail = sum(row["appearance_gate"] == "fail" for row in recovery_rows)
    recovery_spatial_fail = sum(
        row.get("recovery_predicates", {}).get("target_predicates", {}).get("spatial_residual") == "fail"
        for row in recovery_rows
    )
    active_categories = Counter(exclusive_gate_category(row) for row in yaw_rows)
    yaw_summary = t1_summary["stage_summaries"][YAW_STAGE]
    return {
        "yaw_frames": yaw_summary["camera_events"],
        "fresh_a_frames": yaw_summary["fresh_track_target_counts"].get("yes", 0),
        "accepted_correct": yaw_summary["accepted_correct"],
        "abstentions": len(yaw_rows),
        "wrong_accepted": yaw_summary["accepted_wrong"],
        "unknown_accepted": yaw_summary["accepted_unknown"],
        "raw_reasons": dict(reasons),
        "t1_outcomes": dict(outcomes),
        "appearance_fail_count": appearance_fail,
        "appearance_range": [min(r["appearance_score"] for r in score_rows), max(r["appearance_score"] for r in score_rows)],
        "auxiliary_fail_count": auxiliary_fail,
        "auxiliary_range": [min(r["auxiliary_appearance_score"] for r in aux_rows), max(r["auxiliary_appearance_score"] for r in aux_rows)],
        "motion_invalid_field_count": motion_invalid,
        "active_motion_fail_count": active_motion_fail,
        "active_multi_gate_count": active_both,
        "clean_crop_fail_count": clean_fail,
        "ambiguity_count": ambiguous_count,
        "competitor_count": competitor_count,
        "pending_count": pending_count,
        "recovery_branch_frames": len(recovery_rows),
        "recovery_appearance_fail_count": recovery_app_fail,
        "recovery_spatial_fail_count": recovery_spatial_fail,
        "same_id_candidate_pattern_count": pattern_count,
        "exclusive_gate_categories": dict(active_categories),
        "motion_reason_counts": dict(Counter(row["motion_reason"] for row in yaw_rows)),
        "extent_ratio_known_count": sum(row["extent_ratio"] != "unknown" and row["extent_ratio"] is not None for row in yaw_rows),
        "extent_ratio_unknown_count": sum(row["extent_ratio"] == "unknown" or row["extent_ratio"] is None for row in yaw_rows),
        "cluster_count": len(clusters),
        "clusters": clusters,
        "ref_count_during_yaw": sorted({row["reference_count_before"] for row in yaw_rows}),
        "anchor_source_event": anchor_source,
        "last_rolling_reference_after_capture_replay": refs.tags[-1] if refs.tags else None,
        "full_trace_event_count": len(rows),
        "t1_outcome_total": sum(t1_summary["outcomes"].values()),
        "t1_stage_event_total": sum(s["total_events"] for s in t1_summary["stage_summaries"].values()),
        "replay_mismatches": len(mismatches),
        "t1_total_summary": t1_summary,
        "_yaw_rows": yaw_rows,
    }


def percent(count, total=61):
    return f"{100.0 * count / total:.1f}%"


def render_report(s):
    lines = [
        "# T2A yaw abstention diagnosis",
        "",
        "## Verdict",
        "",
        "**T2A PASS — mechanism sufficiently identified.** The executed guard rejects a fresh, same-ID A observation on the appearance threshold in 53/61 abstentions. The trace supports GMC/history geometry drift in the first long interruption, but that does not explain every later appearance failure.",
        "",
        "## Scope and baseline",
        "",
        f"Capture: `{RUN}`. Read-only source: `guard_trace.jsonl`; T1 labels: `{T1 / 'frames.csv'}`. The capture snapshot matches the current manager byte-for-byte. Full replay used the existing replay parameter `coasting_timeout_sec=2.5`; status, raw ID, output bbox/presence, reason and all serialized candidate diagnostics matched across {s['full_trace_event_count']} events (0 mismatches). No SITL or simulation was run.",
        "",
        "| Yaw measure | Frames |",
        "|---|---:|",
        f"| Visible A | {s['yaw_frames']} |",
        f"| Fresh A observation | {s['fresh_a_frames']} |",
        f"| Accepted correct A | {s['accepted_correct']} |",
        f"| Abstain | {s['abstentions']} |",
        f"| Wrong accepted | {s['wrong_accepted']} |",
        f"| Unknown accepted | {s['unknown_accepted']} |",
        "",
        "## Reason and gate evidence",
        "",
        "Gate rows are multi-label evidence, so percentages can overlap. `motion_valid=false` is a recorded diagnostic flag; whether motion actually rejects depends on the executed branch.",
        "",
        "| Reason / gate | Frames | % of 61 |",
        "|---|---:|---:|",
        f"| Appearance below 0.76 | {s['appearance_fail_count']} | {percent(s['appearance_fail_count'])} |",
        f"| Auxiliary appearance below active minimum | {s['auxiliary_fail_count']} | {percent(s['auxiliary_fail_count'])} |",
        f"| `motion_valid=false` field | {s['motion_invalid_field_count']} | {percent(s['motion_invalid_field_count'])} |",
        f"| Motion hard gate fails in executed continuation branch | {s['active_motion_fail_count']} | {percent(s['active_motion_fail_count'])} |",
        f"| Recovery spatial residual fails (`error > limit`) | {s['recovery_spatial_fail_count']} | {percent(s['recovery_spatial_fail_count'])} |",
        f"| Clean-crop failure | {s['clean_crop_fail_count']} | {percent(s['clean_crop_fail_count'])} |",
        f"| Crop ambiguity / overlap latch | {s['ambiguity_count']} | {percent(s['ambiguity_count'])} |",
        f"| Pending-confirmation reason | {s['pending_count']} | {percent(s['pending_count'])} |",
        f"| Viable competing candidate | {s['competitor_count']} | {percent(s['competitor_count'])} |",
        f"| Multiple active continuation gates fail | {s['active_multi_gate_count']} | {percent(s['active_multi_gate_count'])} |",
        f"| Same-ID + fresh + clean + motion-valid + unambiguous + no viable competitor + appearance fail | {s['same_id_candidate_pattern_count']} | {percent(s['same_id_candidate_pattern_count'])} |",
        "",
        f"Appearance score range: {s['appearance_range'][0]:.6f}–{s['appearance_range'][1]:.6f}. Auxiliary score range: {s['auxiliary_range'][0]:.6f}–{s['auxiliary_range'][1]:.6f}. The 0.76 appearance and 0.75 continuation auxiliary minima come from the capture snapshot; in recovery, the auxiliary-anchor path uses 0.76 appearance and 0.90 auxiliary minima. The auxiliary anchor was present throughout yaw, and all 61 auxiliary scores exceed the active threshold.",
        "",
        "| Executed exclusive gate evidence | Frames | % of 61 |",
        "|---|---:|---:|",
    ]
    for label in ("appearance", "auxiliary appearance", "motion", "crop quality", "overlap / ambiguity",
                  "pending confirmation", "competing candidates", "multiple active gates fail",
                  "insufficient evidence / unresolved", "other"):
        count = s["exclusive_gate_categories"].get(label, 0)
        lines.append(f"| {label} | {count} | {percent(count)} |")
    lines.extend([
        "",
        "T1 outcome buckets remain exactly as recorded: " + ", ".join(
            f"`{k}` {v}" for k, v in sorted(s["t1_outcomes"].items())) +
        ". The 21 `guard_multiple_or_unresolved` rows resolve on replay into four continuation frames with both appearance and motion gates failing, plus 17 fallback-recovery frames where appearance fails but recovery's spatial residual predicate passes. T1 labels are preserved in the CSV.",
        "",
        "Raw guard reasons: " + ", ".join(f"`{k}` {v}" for k, v in sorted(s["raw_reasons"].items())) + ".",
        "",
        "## Temporal clusters",
        "",
        "| Cluster | Yaw frames | Source-time span | Full continuous abstain run | State before → end | Accepted immediately before → first after |",
        "|---:|---:|---|---|---|---|",
    ])
    for c in s["clusters"]:
        full = c["contiguous_visible_abstain_run"]
        before = c["accepted_correct_closest_before"]
        after = c["accepted_correct_first_after"]
        b = "unknown" if before is None else f"{before['event_index']} @ {before['source_time']:.3f}s"
        a = "unknown" if after is None else f"{after['event_index']} @ {after['source_time']:.3f}s"
        lines.append(
            f"| {c['cluster_id']} | {c['yaw_frame_count']} | {c['yaw_start_source_time']:.3f}–{c['yaw_end_source_time']:.3f}s | "
            f"{full['start_event_index']}–{full['end_event_index']} ({full['frame_count']} frames) | "
            f"{full['status_before']} → {full['status_after_last_abstain']} | {b} → {a} |"
        )
    lines.extend(["", "Cluster detail, dominant native reason, and pending-event states are in `yaw_clusters.json`.", "",
                  "## Reference and geometry timeline", "",
                  "The replay reconstructs rolling-reference provenance and the exact history state used by the gates. The table reports the latest refresh before each yaw cluster; `history` is the manager's GMC-transformed motion/extent history, not a raw detector measurement.", "",
                  "| Cluster start | Last appearance-reference append before cluster | Last motion-history append before cluster | A measured height / history height used |", "|---|---|---|---|"])
    for c in s["clusters"]:
        start = c["yaw_event_indices"][0]
        row = next(x for x in s["_yaw_rows"] if x["event_index"] == start)
        ref = row["last_rolling_reference_update_before"]
        ref_str = "unknown" if ref is None else f"event {ref['event_index']} @ {ref['source_time']:.3f}s ({ref['path']})"
        hist_event = row["last_history_update_before_event"]
        hist_t = row["motion_history_latest_source_time"]
        hist_str = "unknown" if hist_event is None else f"event {hist_event} @ {hist_t:.3f}s"
        h = row["motion_history_height_px"]
        m = row["measured_A_height_px"]
        geom = "unknown" if h is None or m is None else f"{m:.1f}px / {h:.1f}px"
        lines.append(f"| {start} @ {row['source_time']:.3f}s | {ref_str} | {hist_str} | {geom} |")
    lines.extend([
        "",
        "The first yaw interruption inherits a visible abstention run that began in stage A at event 712; the last accepted A before that run was event 711 at 61.636 s. The rolling appearance reference and motion history were last appended at event 678 (60.300 s). During the first two yaw clusters, the latest history timestamp remains 60.300 s while successive GMC warps transform its stored box; fresh A measurements remain roughly 314–329 px tall while the transformed history shrinks. The first two candidates carry `vertical_path`, followed by `height_ratio` rejections. This is direct evidence of stale/transformed geometry coinciding with the early interruption.",
        "",
        "The second cluster recovers at event 767. Recovery clears/reseeds motion history and appends a confirmed appearance descriptor; regular appearance-reference updates then continue through event 793. At cluster 3 start (event 796), the last rolling reference append is only 0.100 s old (event 793), and history was updated at event 795. Cluster 4 starts after reference event 825 and history event 826. Both later clusters still show below-threshold appearance scores. Therefore the frozen GMC history/reference hypothesis fits the early clusters but does not by itself explain all 61 frames.",
        "",
        "Reference count stays at 8 because the gallery is full; count alone was not used to infer an update. The replay identified actual append/eviction events from the stateful snapshot. Each CSV row also shows anchor and rolling-reference similarities and which stored descriptor(s) supplied the maximum appearance score.",
        "",
        "## Same-ID continuation and pending confirmation",
        "",
        f"The requested same-ID candidate pattern occurs in {s['same_id_candidate_pattern_count']}/61 frames. All 61 target observations are fresh raw ID `1`, equal to the last accepted target ID; all A crops are clean and unambiguous, and no competing candidate is viable. In the 38-frame pattern, the only active continuation identity predicate failing is appearance similarity below 0.76.",
        "",
        "Pending reasons account for 7 yaw frames: five `pending_two_frame_confirmation` and two `pending_reacquisition_confirmation`. Replay state shows three continuation pending sequences reset on the next frame when appearance falls below threshold (events 724→725, 797→798, 829→830); two continuation sequences confirm on the next fresh frame (732→733, 808→809); the two-frame recovery sequence 765–766 confirms as the third recovery observation at 767. Pending counters are reconstructed from replay; they are not serialized in the trace. Confirmation counts/policy were not changed.",
        "",
        "## Supported conclusion and remaining limits",
        "",
        "1. Dominant executed rejection mechanism: the appearance similarity gate rejects 53/61 fresh A observations. The strongest T2B candidate subset is the 38 same-ID, fresh, clean, motion-valid, unambiguous frames without a viable competitor where appearance alone is below threshold.",
        "2. Secondary executed mechanism: five continuation frames fail motion validity (two `vertical_path`, three `height_ratio`); four of those also fail appearance. Their residual error is still within the numeric limit, so the rejection is the motion model's path/extent predicate, not `motion_error > motion_limit`.",
        "3. Seventeen fallback-recovery gate rows have `motion_valid=false` due to `height_ratio`, but the recovery branch evaluates `motion_error <= motion_limit` instead; all 17 pass that spatial predicate and fail its appearance minimum. They are not 17 motion-gate rejections.",
        "4. Crop quality, overlap, auxiliary appearance, and competing candidates do not explain these 61 frames.",
        "5. The trace plus replay proves which measured similarity was compared with which retained appearance descriptor. It does not establish the physical cause of low feature similarity (view pose, descriptor invariance, or another source); no image/pose ablation was run. GMC/history drift is supported as a contributor to the first two interruptions, not a universal cause or proof that changing history would safely restore acceptance.",
        "",
        "### Unknown / not logged",
        "",
        "- Two early `extent_ratio` values are unavailable because motion evaluation returns before that diagnostic; CSV retains `unknown`.",
        "- Pending state is not in the observer trace; values shown are from the parity-checked offline replay.",
        "- Per-reference insertion times, rolling vectors, and feature provenance are not direct trace fields; the table uses a replay of the exact recorded snapshot/input and labels those values as reconstructed. No source code or runtime policy was changed.",
        "",
        "## T2A verdict",
        "",
        "**T2A PASS — mechanism sufficiently identified**",
        "",
        "No T2B or production policy change was started.",
    ])
    return "\n".join(lines) + "\n"


def render_readme(summary):
    return f"""# T2A evidence index

Source capture: `{RUN}` (`guard_trace.jsonl`, project commit `c11deb1`).

The evidence-local runner loads the capture's `target_identity_snapshot.py`, strips observer-only actor labels before guard replay, uses the preserved replay setting `coasting_timeout_sec=2.5`, and compares the full 5,127-event output and serialized candidate diagnostics before writing the detailed yaw report. The runner's output contains exactly 61 yaw abstention rows in four temporal clusters.

## Artifacts

- Detailed frame records: `{OUTPUT / 'yaw_abstain_frames.csv'}`
- Temporal clusters: `{OUTPUT / 'yaw_clusters.json'}`
- Diagnosis: `{OUTPUT / 'yaw_diagnosis.md'}`
- Replay self-check: `{EVIDENCE / 'verification.json'}`
- Reproducer: `{EVIDENCE / 'diagnose_yaw.py'}`

## Reproduction

From repository root:

```bash
PYTHONPATH="$PWD/src/uav_perception:$PWD/evaluation${{PYTHONPATH:+:$PYTHONPATH}}" \\
  ../software/venvs/yolo26/bin/python plans/evidence/target-continuity/t2a/diagnose_yaw.py
```

Successful run reports `PASS`, 5,127 replay matches, 61 yaw rows, and four clusters. The output directory is intentionally create-once; the script refuses to overwrite existing T2A output. No SITL, tracker rerun, simulation, or source-policy change is part of this evidence.
"""


if __name__ == "__main__":
    main()
