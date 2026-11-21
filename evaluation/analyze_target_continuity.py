#!/usr/bin/env python3
"""Offline target continuity and attribution analyzer.

Analyzes guard_trace.jsonl to attribute target loss along the pipeline:
visibility -> detector -> BoT-SORT -> guard -> accepted.
"""

import argparse
import csv
import json
import math
from collections import Counter, defaultdict
from pathlib import Path
from typing import Any, Dict, List, Optional, Sequence

PEOPLE = ("person_a", "person_b", "person_c")

OUTCOMES = [
    "watchdog_or_expired",
    "accepted_correct",
    "accepted_wrong",
    "accepted_unknown",
    "time_or_session",
    "visibility_unknown",
    "visibility_conflict",
    "target_not_visible",
    "no_target_detection",
    "no_target_track",
    "detector_or_tracker_unknown",
    "guard_candidate_missing",
    "guard_overlap",
    "guard_competition",
    "guard_pending",
    "guard_reid_missing",
    "guard_crop",
    "guard_appearance",
    "guard_aux",
    "guard_motion",
    "guard_multiple_or_unresolved",
]


def sanitize_json(val: Any) -> Any:
    if isinstance(val, dict):
        return {k: sanitize_json(v) for k, v in val.items()}
    if isinstance(val, list):
        return [sanitize_json(v) for v in val]
    if isinstance(val, float):
        return val if math.isfinite(val) else None
    return val


def is_feature_valid(raw: Any) -> bool:
    if raw is None:
        return False
    try:
        arr = __import__("numpy").asarray(raw, dtype=__import__("numpy").float32).reshape(-1)
    except (TypeError, ValueError):
        return False
    if arr.size == 0 or not __import__("numpy").all(__import__("numpy").isfinite(arr)):
        return False
    norm = float(__import__("numpy").linalg.norm(arr))
    return math.isfinite(norm) and norm > 1e-12


def parse_args(args: Optional[Sequence[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Offline attribution and target continuity analyzer.")
    parser.add_argument("--capture", type=Path, required=True, help="Path to capture directory containing guard_trace.jsonl")
    parser.add_argument("--target-actor", type=str, default="person_a", help="Target actor identifier (default: person_a)")
    parser.add_argument("--output-dir", type=Path, required=True, help="Output directory for analysis results (must not exist)")
    return parser.parse_args(args)


def validate_trace_file(trace_file: Path) -> List[tuple]:
    if not trace_file.exists():
        raise SystemExit(f"Missing guard_trace.jsonl in capture directory: {trace_file}")
    lines = trace_file.read_text(encoding="utf-8").splitlines()
    if not lines:
        raise SystemExit(f"Trace rỗng: {trace_file}")

    events = []
    for line_idx, line in enumerate(lines, start=1):
        stripped = line.strip()
        if not stripped:
            continue
        try:
            row = json.loads(stripped)
        except Exception as exc:
            raise SystemExit(f"JSON lỗi tại {trace_file}:{line_idx}: {exc}")
        if not isinstance(row, dict):
            raise SystemExit(f"Thiếu field cấu trúc tại {trace_file}:{line_idx}: row không phải dict")
        for req in ("source_time", "guard", "observations"):
            if req not in row:
                raise SystemExit(f"Thiếu field cấu trúc tại {trace_file}:{line_idx}: thiếu '{req}'")
        guard = row["guard"]
        if not isinstance(guard, dict) or not isinstance(row["observations"], list):
            raise SystemExit(f"Thiếu field cấu trúc tại {trace_file}:{line_idx}: guard hoặc observations sai kiểu")
        for req in ("before", "after", "reason"):
            if req not in guard:
                raise SystemExit(f"Thiếu field cấu trúc tại {trace_file}:{line_idx}: guard thiếu '{req}'")
        if not isinstance(guard["before"], dict) or not isinstance(guard["after"], dict):
            raise SystemExit(f"Thiếu field cấu trúc tại {trace_file}:{line_idx}: guard.before/after không phải dict")
        events.append((line_idx, row))

    if not events:
        raise SystemExit(f"Trace rỗng: không có event hợp lệ trong {trace_file}")
    return events


def process_event(event_index: int, row: Dict[str, Any], target_actor: str) -> Dict[str, Any]:
    source_time = row["source_time"]
    time_valid = isinstance(source_time, (int, float)) and math.isfinite(source_time)
    source_time_f = float(source_time) if time_valid else float("nan")
    stamp_ns = row.get("stamp_ns")
    if stamp_ns is None and time_valid:
        stamp_ns = int(round(source_time_f * 1e9))

    kind = str(row.get("kind", "camera"))
    stage = str(row.get("stage", "unknown"))
    guard = row["guard"]
    guard_before = guard["before"]
    guard_after = guard["after"]
    guard_reason = str(guard["reason"])
    guard_candidates = guard.get("candidates") or []
    observations = row.get("observations") or []
    detection_bboxes = row.get("detection_bboxes")
    detection_actor_labels = row.get("detection_actor_labels")

    after_status = guard_after.get("status", "SEARCHING")
    after_tid = guard_after.get("tracker_id")
    after_bbox = guard_after.get("bbox")
    is_accepted = bool(after_bbox is not None and len(after_bbox) == 4)
    before_status = guard_before.get("status", "SEARCHING")
    before_tid = guard_before.get("tracker_id")
    overlap_latch = guard_before.get("overlap_unresolved")

    accepted_actor = row.get("accepted_actor")
    raw_id_actor = "unknown"
    if is_accepted and after_tid is not None:
        norm_tid = str(after_tid)
        for obs in observations:
            if str(obs.get("track_id")) == norm_tid:
                raw_id_actor = obs.get("actor_label") or "unknown"
                break

    flags = set()
    if kind == "watchdog" and is_accepted:
        flags.add("watchdog_with_bbox_output")
    if is_accepted and accepted_actor not in (None, "unknown") and raw_id_actor not in (None, "unknown"):
        if accepted_actor != raw_id_actor:
            flags.add("safety_mismatch_with_replay_id")

    # Visibility assessment
    visible_dict = row.get("visible")
    proxy_val = visible_dict.get(target_actor) if isinstance(visible_dict, dict) else None

    # Upstream detector state for target_actor
    if detection_bboxes is not None and len(detection_bboxes) == 0:
        det_state = "no"
    elif detection_actor_labels is not None and len(detection_actor_labels) == len(detection_bboxes or []):
        d_labels = [d.get("actor_label") for d in detection_actor_labels]
        if any(l == target_actor for l in d_labels):
            det_state = "yes"
        elif all(l in PEOPLE and l != target_actor for l in d_labels) and len(d_labels) > 0:
            det_state = "no"
        else:
            det_state = "unknown"
    else:
        det_state = "unknown"

    # Upstream tracker fresh observations for target_actor
    target_fresh_obs = []
    other_fresh_obs = []
    unknown_fresh_obs = []
    for o in observations:
        if o.get("time_since_update", 0) == 0:
            lbl = o.get("actor_label", "unknown")
            if lbl == target_actor:
                target_fresh_obs.append(o)
            elif lbl in PEOPLE and lbl != target_actor:
                other_fresh_obs.append(o)
            else:
                unknown_fresh_obs.append(o)

    if target_fresh_obs:
        track_state = "yes"
    elif not unknown_fresh_obs:
        track_state = "no"
    else:
        track_state = "unknown"

    has_target_evidence = (det_state == "yes" or track_state == "yes" or (is_accepted and accepted_actor == target_actor))

    if proxy_val is True:
        visibility_state = "visible"
        flags.add("target_visible_proxy")
    elif proxy_val is False:
        if has_target_evidence:
            visibility_state = "conflict"
            flags.add("visibility_conflict")
        else:
            visibility_state = "not_visible"
    else:
        visibility_state = "unknown"

    contradiction = (det_state == "no" and track_state == "yes")
    if contradiction:
        flags.add("detector_tracker_contradiction")

    # Candidate joining
    target_cand = None
    target_cand_id = ""
    cand_ambiguity = False
    fresh_a_tids = {str(o.get("track_id")) for o in target_fresh_obs if o.get("track_id") is not None}
    if len(target_fresh_obs) > 1 or len(fresh_a_tids) > 1:
        cand_ambiguity = True
        flags.add("candidate_ambiguous_for_diagnosis")
        target_cand_id = ",".join(sorted(list(fresh_a_tids)))
    elif len(target_fresh_obs) == 1 and len(fresh_a_tids) == 1:
        target_cand_id = next(iter(fresh_a_tids))
        matching_cands = [c for c in guard_candidates if str(c.get("track_id")) == target_cand_id]
        if len(matching_cands) > 1:
            cand_ambiguity = True
            flags.add("candidate_ambiguous_for_diagnosis")
        elif len(matching_cands) == 1:
            target_cand = matching_cands[0]
            flags.add("candidate_joined")

    # Gate diagnostics on target candidate
    gate_app_res = "unknown"
    gate_aux_res = "unknown"
    gate_mot_res = "unknown"
    gate_crop_res = "unknown"
    cand_app = cand_aux = cand_clean = cand_ambiguous = cand_mot_valid = cand_mot_error = cand_mot_limit = None
    cand_mot_reason = ""
    reid_valid = False

    if target_cand is not None:
        cand_app = target_cand.get("appearance")
        cand_aux = target_cand.get("auxiliary_similarity")
        cand_clean = target_cand.get("clean_crop")
        cand_ambiguous = target_cand.get("ambiguous_crop")
        cand_mot_valid = target_cand.get("motion_valid")
        cand_mot_error = target_cand.get("motion_error")
        cand_mot_limit = target_cand.get("motion_limit")
        cand_mot_reason = target_cand.get("motion_reason", "")

        raw_feat = target_fresh_obs[0].get("feature") if target_fresh_obs else None
        reid_valid = is_feature_valid(raw_feat)
        if not reid_valid:
            flags.add("reid_missing_or_invalid")
            gate_app_res = "fail"
        elif cand_app is not None and math.isfinite(cand_app):
            if cand_app < 0.76:
                flags.add("appearance_low")
                gate_app_res = "fail"
            else:
                gate_app_res = "pass"

        if cand_aux is not None and math.isfinite(cand_aux):
            if cand_aux < 0.75:
                flags.add("aux_low")
                gate_aux_res = "fail"
            else:
                gate_aux_res = "pass"

        if cand_mot_reason == "not_evaluated":
            gate_mot_res = "unknown"
        elif cand_mot_valid is not None:
            mot_ok = bool(cand_mot_valid and cand_mot_error is not None and cand_mot_limit is not None and cand_mot_error <= cand_mot_limit)
            if mot_ok:
                gate_mot_res = "pass"
            else:
                flags.add("motion_invalid" if not cand_mot_valid else "motion_over_limit")
                gate_mot_res = "fail"

        if cand_clean is False:
            flags.add("crop_unclean")
        if cand_ambiguous is True:
            flags.add("crop_ambiguous")
        if target_cand.get("truncated_crop") is True:
            flags.add("crop_truncated")

        # Crop continuation predicate:
        # Outside overlap latch: clean_crop=False alone is NOT a continuation gate; only ambiguous_crop is!
        if overlap_latch is True:
            if cand_ambiguous is True:
                gate_crop_res = "fail"
            elif cand_clean is True or (cand_aux is not None and cand_aux >= 0.90):
                gate_crop_res = "pass"
            else:
                gate_crop_res = "fail"
        elif overlap_latch is False:
            if cand_ambiguous is True:
                gate_crop_res = "fail"
            elif cand_ambiguous is False:
                gate_crop_res = "pass"
            else:
                gate_crop_res = "unknown"
        else:
            gate_crop_res = "fail" if cand_ambiguous is True else "unknown"

    # Outcome assignment by priority order
    if kind != "camera":
        outcome = "watchdog_or_expired"
    elif is_accepted:
        if accepted_actor == target_actor:
            outcome = "accepted_correct"
        elif accepted_actor in PEOPLE and accepted_actor != target_actor:
            outcome = "accepted_wrong"
        else:
            outcome = "accepted_unknown"
    elif not time_valid or guard_reason in ("invalid_time", "nonmonotonic_time", "invalidated_identity_session"):
        outcome = "time_or_session"
    elif visibility_state == "conflict":
        outcome = "visibility_conflict"
    elif visibility_state == "unknown":
        outcome = "visibility_unknown"
    elif visibility_state == "not_visible":
        outcome = "target_not_visible"
    elif contradiction:
        outcome = "detector_or_tracker_unknown"
    elif det_state == "no" and not target_fresh_obs:
        outcome = "no_target_detection"
    elif det_state == "yes" and not target_fresh_obs and not unknown_fresh_obs:
        outcome = "no_target_track"
    elif not target_fresh_obs:
        outcome = "detector_or_tracker_unknown"
    elif cand_ambiguity:
        outcome = "guard_multiple_or_unresolved"
    elif target_cand is None:
        outcome = "guard_candidate_missing"
    elif guard_reason in ("crowded_or_ambiguous_target_crop", "unresolved_overlap_single_candidate"):
        outcome = "guard_overlap"
    elif guard_reason in ("competing_candidates", "reacquisition_ambiguous"):
        outcome = "guard_competition"
    elif guard_reason in ("pending_two_frame_confirmation", "pending_reacquisition_confirmation"):
        outcome = "guard_pending"
    elif guard_reason == "no_candidate_passes_gates":
        fails = []
        if not reid_valid:
            fails.append("guard_reid_missing")
        elif gate_app_res == "fail":
            fails.append("guard_appearance")
        if gate_crop_res == "fail":
            fails.append("guard_crop")
        if gate_aux_res == "fail":
            fails.append("guard_aux")
        if gate_mot_res == "fail":
            fails.append("guard_motion")

        has_unk = any(res == "unknown" for res in (gate_app_res, gate_aux_res, gate_mot_res, gate_crop_res))
        if len(fails) == 1 and not has_unk:
            outcome = fails[0]
        else:
            outcome = "guard_multiple_or_unresolved"
    else:
        outcome = "guard_multiple_or_unresolved"

    return {
        "event_index": event_index,
        "stamp_ns": stamp_ns,
        "source_time": source_time_f,
        "source_time_valid": time_valid,
        "kind": kind,
        "stage": stage,
        "target_visible": visibility_state,
        "raw_detection_count": len(detection_bboxes) if detection_bboxes is not None else "",
        "fresh_observation_count": len(target_fresh_obs) + len(other_fresh_obs) + len(unknown_fresh_obs),
        "target_candidate_id": target_cand_id,
        "before_status": before_status,
        "before_tracker_id": before_tid if before_tid is not None else "",
        "after_status": after_status,
        "after_tracker_id": after_tid if after_tid is not None else "",
        "accepted_actor": accepted_actor if accepted_actor is not None else "",
        "raw_id_actor": raw_id_actor,
        "outcome": outcome,
        "guard_reason": guard_reason,
        "appearance": cand_app,
        "auxiliary_similarity": cand_aux,
        "clean_crop": cand_clean,
        "ambiguous_crop": cand_ambiguous,
        "motion_valid": cand_mot_valid,
        "motion_error": cand_mot_error,
        "motion_limit": cand_mot_limit,
        "motion_reason": cand_mot_reason,
        "evidence_flags": flags,
        "det_state": det_state,
        "track_state": track_state,
        "gate_res": {"appearance": gate_app_res, "auxiliary": gate_aux_res, "motion": gate_mot_res, "crop": gate_crop_res},
        "candidate_joined": "candidate_joined" in flags,
    }


def add_duration_contributions(records: Sequence[Dict[str, Any]]) -> None:
    previous_sample = None
    previous_record = None
    interruption_active = False

    for record in records:
        record["lost_duration_contribution_s"] = 0.0
        record["invalid_lost_intervals"] = 0
        record["lost_to_tracking_transition"] = 0
        record["visible_interruption_duration_contribution_s"] = 0.0
        record["visible_interruption_started"] = 0

        time_valid = record["source_time_valid"]
        is_camera = record["kind"] == "camera"
        invalid_time_reason = record["guard_reason"] in (
            "invalid_time", "nonmonotonic_time", "invalidated_identity_session",
        )
        session_reset = (
            record["guard_reason"] == "invalidated_identity_session"
            or (previous_record is not None
                and record["before_status"] == "SEARCHING"
                and previous_record["after_status"] != "SEARCHING")
        )
        current_time = record["source_time"]
        ordered = (
            previous_sample is None
            or current_time > previous_sample["source_time"]
        )
        interval_valid = (
            previous_sample is not None
            and time_valid
            and is_camera
            and not invalid_time_reason
            and not session_reset
            and ordered
        )
        sample_valid = time_valid and is_camera and not invalid_time_reason and ordered

        if not sample_valid or session_reset:
            interruption_active = False

        if record["after_status"] == "LOST" and (
            not time_valid or not is_camera or invalid_time_reason or not ordered
        ):
            record["invalid_lost_intervals"] = 1

        if interval_valid:
            delta = current_time - previous_sample["source_time"]
            if record["after_status"] == "LOST":
                record["lost_duration_contribution_s"] = delta
            if (previous_sample["after_status"] == "LOST"
                    and record["after_status"] == "TRACKING"):
                record["lost_to_tracking_transition"] = 1

            if interruption_active:
                if (record["outcome"] == "accepted_correct"
                        or record["target_visible"] in ("visible", "not_visible")):
                    record["visible_interruption_duration_contribution_s"] = delta
                    if (record["outcome"] == "accepted_correct"
                            or record["target_visible"] == "not_visible"):
                        interruption_active = False
                else:
                    interruption_active = False

        if sample_valid and record["target_visible"] == "visible" and record["outcome"] != "accepted_correct":
            if not interruption_active:
                record["visible_interruption_started"] = 1
            interruption_active = True
        elif not interval_valid and not session_reset:
            interruption_active = False

        if sample_valid:
            previous_sample = record
        else:
            previous_sample = None
        previous_record = record


def summarize_records(records: Sequence[Dict[str, Any]], target_actor: str) -> Dict[str, Any]:
    vis_counts = Counter()
    outcome_counts = Counter()
    raw_reasons = Counter()
    det_counts = Counter()
    track_counts = Counter()
    gate_diags = {"denominator": 0, "appearance": Counter(), "auxiliary": Counter(), "motion": Counter(), "crop": Counter()}

    camera_events = 0
    watchdog_events = 0
    accepted_correct = 0
    accepted_correct_on_visible = 0
    accepted_wrong = 0
    accepted_unknown = 0

    lost_duration_s = sum(rec["lost_duration_contribution_s"] for rec in records)
    invalid_lost_intervals = sum(rec["invalid_lost_intervals"] for rec in records)
    lost_transitions = sum(rec["lost_to_tracking_transition"] for rec in records)
    interruption_count = sum(rec["visible_interruption_started"] for rec in records)
    interruption_duration_s = sum(
        rec["visible_interruption_duration_contribution_s"] for rec in records
    )

    for rec in records:
        kind = rec["kind"]
        vis = rec["target_visible"]
        outcome = rec["outcome"]

        outcome_counts[outcome] += 1
        raw_reasons[rec["guard_reason"]] += 1

        if kind == "camera":
            camera_events += 1
            vis_counts[vis] += 1
            if vis == "visible":
                det_counts[rec["det_state"]] += 1
                track_counts[rec["track_state"]] += 1
        else:
            watchdog_events += 1

        if outcome == "accepted_correct":
            accepted_correct += 1
            if vis == "visible":
                accepted_correct_on_visible += 1
        elif outcome == "accepted_wrong":
            accepted_wrong += 1
        elif outcome == "accepted_unknown":
            accepted_unknown += 1

        if rec["candidate_joined"]:
            gate_diags["denominator"] += 1
            for g_name, g_val in rec["gate_res"].items():
                gate_diags[g_name][g_val] += 1

    vis_known = vis_counts["visible"]
    cov_camera = ((accepted_correct + accepted_wrong + accepted_unknown) / camera_events) if camera_events > 0 else None
    cov_visible = (accepted_correct_on_visible / vis_known) if vis_known > 0 else None

    return {
        "target_actor": target_actor,
        "total_events": len(records),
        "camera_events": camera_events,
        "watchdog_events": watchdog_events,
        "visibility_states": {
            "visible": vis_counts["visible"],
            "not_visible": vis_counts["not_visible"],
            "unknown": vis_counts["unknown"],
            "conflict": vis_counts["conflict"],
        },
        "accepted_correct": accepted_correct,
        "accepted_correct_on_visible": accepted_correct_on_visible,
        "accepted_wrong": accepted_wrong,
        "accepted_unknown": accepted_unknown,
        "coverage_accepted_on_camera_events": cov_camera,
        "coverage_accepted_correct_on_visible": cov_visible,
        "lost_duration_s": lost_duration_s,
        "invalid_lost_intervals": invalid_lost_intervals,
        "lost_to_tracking_transitions": lost_transitions,
        "visible_interruption_count": interruption_count,
        "visible_interruption_duration_s": interruption_duration_s,
        "detection_target_counts": dict(det_counts),
        "fresh_track_target_counts": dict(track_counts),
        "gate_diagnostics": {
            "denominator": gate_diags["denominator"],
            "appearance": dict(gate_diags["appearance"]),
            "auxiliary": dict(gate_diags["auxiliary"]),
            "motion": dict(gate_diags["motion"]),
            "crop": dict(gate_diags["crop"]),
        },
        "outcomes": {k: outcome_counts[k] for k in OUTCOMES if outcome_counts[k] > 0},
        "raw_reasons": dict(raw_reasons),
    }


def write_csv(records: Sequence[Dict[str, Any]], out_file: Path) -> None:
    fieldnames = [
        "event_index", "stamp_ns", "source_time", "kind", "stage", "target_visible",
        "raw_detection_count", "fresh_observation_count", "target_candidate_id",
        "before_status", "before_tracker_id", "after_status", "after_tracker_id",
        "accepted_actor", "outcome", "guard_reason", "appearance",
        "auxiliary_similarity", "clean_crop", "ambiguous_crop", "motion_valid",
        "motion_error", "motion_limit", "motion_reason", "evidence_flags",
    ]
    with out_file.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        for r in records:
            writer.writerow({
                "event_index": r["event_index"],
                "stamp_ns": r["stamp_ns"] if r["stamp_ns"] is not None else "",
                "source_time": f"{r['source_time']:.9f}" if r["source_time_valid"] else "null",
                "kind": r["kind"],
                "stage": r["stage"],
                "target_visible": r["target_visible"],
                "raw_detection_count": r["raw_detection_count"],
                "fresh_observation_count": r["fresh_observation_count"],
                "target_candidate_id": r["target_candidate_id"],
                "before_status": r["before_status"],
                "before_tracker_id": r["before_tracker_id"],
                "after_status": r["after_status"],
                "after_tracker_id": r["after_tracker_id"],
                "accepted_actor": r["accepted_actor"],
                "outcome": r["outcome"],
                "guard_reason": r["guard_reason"],
                "appearance": f"{r['appearance']:.4f}" if r["appearance"] is not None and math.isfinite(r["appearance"]) else ("null" if r["appearance"] is not None else ""),
                "auxiliary_similarity": f"{r['auxiliary_similarity']:.4f}" if r["auxiliary_similarity"] is not None and math.isfinite(r["auxiliary_similarity"]) else ("null" if r["auxiliary_similarity"] is not None else ""),
                "clean_crop": int(r["clean_crop"]) if r["clean_crop"] is not None else "",
                "ambiguous_crop": int(r["ambiguous_crop"]) if r["ambiguous_crop"] is not None else "",
                "motion_valid": int(r["motion_valid"]) if r["motion_valid"] is not None else "",
                "motion_error": f"{r['motion_error']:.2f}" if r["motion_error"] is not None and math.isfinite(r["motion_error"]) else ("null" if r["motion_error"] is not None else ""),
                "motion_limit": f"{r['motion_limit']:.2f}" if r["motion_limit"] is not None and math.isfinite(r["motion_limit"]) else ("null" if r["motion_limit"] is not None else ""),
                "motion_reason": r["motion_reason"],
                "evidence_flags": ";".join(sorted(list(r["evidence_flags"]))),
            })


def print_cli_summary(stage_summaries: Dict[str, Any], overall: Dict[str, Any]) -> None:
    headers = [
        ("stage", 34), ("camera_frames", 13), ("visible", 7), ("no_target_detection", 19),
        ("no_target_track", 15), ("appearance", 10), ("motion", 6), ("overlap", 7),
        ("pending", 7), ("other_guard", 11), ("unknown", 7), ("accepted_correct", 16),
        ("wrong", 5), ("unknown_accepted", 16),
    ]
    sep = "-+-".join("-" * w for _, w in headers)
    print("\n" + sep)
    print(" | ".join(name.ljust(w) for name, w in headers))
    print(sep)

    def print_row(label: str, d: Dict[str, Any]):
        oc = d["outcomes"]
        other_g = sum(oc.get(k, 0) for k in ("guard_reid_missing", "guard_crop", "guard_aux", "guard_candidate_missing", "guard_competition"))
        unk = oc.get("detector_or_tracker_unknown", 0) + oc.get("guard_multiple_or_unresolved", 0)
        vals = [
            label[:34].ljust(34),
            str(d["camera_events"]).rjust(13),
            str(d["visibility_states"]["visible"]).rjust(7),
            str(oc.get("no_target_detection", 0)).rjust(19),
            str(oc.get("no_target_track", 0)).rjust(15),
            str(oc.get("guard_appearance", 0)).rjust(10),
            str(oc.get("guard_motion", 0)).rjust(6),
            str(oc.get("guard_overlap", 0)).rjust(7),
            str(oc.get("guard_pending", 0)).rjust(7),
            str(other_g).rjust(11),
            str(unk).rjust(7),
            str(d["accepted_correct"]).rjust(16),
            str(d["accepted_wrong"]).rjust(5),
            str(d["accepted_unknown"]).rjust(16),
        ]
        print(" | ".join(vals))

    for st in sorted(stage_summaries.keys()):
        print_row(st, stage_summaries[st])
    print(sep)
    print_row("TOTAL", overall)
    print(sep + "\n")

    cov_cam = f"{overall['coverage_accepted_on_camera_events']*100:.1f}%" if overall["coverage_accepted_on_camera_events"] is not None else "null"
    cov_vis = f"{overall['coverage_accepted_correct_on_visible']*100:.1f}%" if overall["coverage_accepted_correct_on_visible"] is not None else "null"
    print(f"Coverage (accepted / camera): {cov_cam} | Correct on visible: {cov_vis} ({overall['accepted_correct_on_visible']}/{overall['visibility_states']['visible']})")
    print(f"LOST -> TRACKING: {overall['lost_to_tracking_transitions']} | LOST duration: {overall['lost_duration_s']:.3f} s")
    print(f"Visible interruptions: {overall['visible_interruption_count']} | Interruption duration: {overall['visible_interruption_duration_s']:.3f} s\n")


def analyze_trace(capture_dir: Path, output_dir: Path, target_actor: str = "person_a") -> Dict[str, Any]:
    trace_file = capture_dir / "guard_trace.jsonl"
    events = validate_trace_file(trace_file)

    if output_dir.exists():
        raise SystemExit(f"Refusing to overwrite existing output directory: {output_dir}")
    output_dir.mkdir(parents=True, exist_ok=False)

    records = [process_event(idx, row, target_actor) for idx, row in events]
    add_duration_contributions(records)
    write_csv(records, output_dir / "frames.csv")

    records_by_stage = defaultdict(list)
    for r in records:
        records_by_stage[r["stage"]].append(r)

    overall_summary = summarize_records(records, target_actor)
    stage_summaries = {st: summarize_records(st_recs, target_actor) for st, st_recs in records_by_stage.items()}

    unresolved_or_unknown = [
        {
            "event_index": r["event_index"],
            "source_time": r["source_time"] if r["source_time_valid"] else None,
            "stage": r["stage"],
            "outcome": r["outcome"],
            "reason": r["guard_reason"],
            "flags": sorted(list(r["evidence_flags"])),
        }
        for r in records if r["outcome"] in ("detector_or_tracker_unknown", "guard_multiple_or_unresolved", "visibility_conflict", "visibility_unknown")
    ]

    safety_mismatches = [
        {
            "event_index": r["event_index"],
            "source_time": r["source_time"] if r["source_time_valid"] else None,
            "stage": r["stage"],
            "accepted_actor": r["accepted_actor"],
            "raw_id_actor": r["raw_id_actor"],
            "tracker_id": r["after_tracker_id"],
        }
        for r in records if "safety_mismatch_with_replay_id" in r["evidence_flags"]
    ]

    summary = {
        **overall_summary,
        "stage_summaries": stage_summaries,
        "unresolved_or_unknown_events": unresolved_or_unknown,
        "safety_mismatches": safety_mismatches,
    }

    sanitized = sanitize_json(summary)
    (output_dir / "summary.json").write_text(json.dumps(sanitized, indent=2) + "\n", encoding="utf-8")
    print_cli_summary(stage_summaries, sanitized)
    return sanitized


def main() -> None:
    args = parse_args()
    analyze_trace(args.capture, args.output_dir, args.target_actor)


if __name__ == "__main__":
    main()
