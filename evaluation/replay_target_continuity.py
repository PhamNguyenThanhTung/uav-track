"""Run isolated T2B counterfactuals on the complete T0 guard trace."""

import argparse
from collections import Counter, defaultdict, deque
import csv
import hashlib
import json
import math
from pathlib import Path
import sys
from types import ModuleType

import numpy as np

from analyze_target_continuity import add_duration_contributions, sanitize_json
from replay_target_reacquisition import load_manager

TARGET = "person_a"
PEOPLE = {TARGET, "person_b", "person_c"}
STAGES = {
    "A": "A_static_camera_target_motion", "B": "B_gimbal_yaw_motion",
    "C": "C_person_crossing", "D": "D_three_person_occlusion_crossing",
    "E": "E_repeated_crossing", "F": "F_short_exit_reentry", "G": "G_long_exit_reentry",
}
T1 = "continuity_analysis_duration_corrected_rerun"
MAX_DIP_S = .100
GEOMETRY_LINE = "geometry_is_trusted = abs(top_step - bottom_step) <= extent_noise"
APPEARANCE_LINE = "and candidate.appearance >= self.min_appearance_similarity"
RESET_LINES = '''self._decision_reason = "no_candidate_passes_gates"
            self._pending_tracker_id = None
            self._pending_switch_count = 0'''
PENDING_START = 'old_tid = self._state.tracker_id\n        if old_tid is not None and ('


def manager_for(snapshot, mode):
    if mode == "Baseline":
        return load_manager(snapshot, "t2b_baseline_snapshot")
    source = snapshot.read_text()
    substitutions = []
    if "A" in mode:
        substitutions.append((GEOMETRY_LINE, GEOMETRY_LINE + " or self._t2b.refresh_geometry(candidate, now)"))
    if "B" in mode:
        substitutions.append((APPEARANCE_LINE, "and (candidate.appearance >= self.min_appearance_similarity\n"
                              "                 or self._t2b.allow_continuation(candidate))"))
    if mode == "C":
        substitutions.append((RESET_LINES, '''self._decision_reason = "no_candidate_passes_gates"
            if not self._t2b.hold_pending(candidates, now):
                self._pending_tracker_id = None
                self._pending_switch_count = 0'''))
        substitutions.append((PENDING_START, 'self._t2b.validate_held_confirmation(best)\n        ' + PENDING_START))
    for original, variant in substitutions:
        if source.count(original) != 1:
            raise ValueError(f"Snapshot lacks the unique T2B hook for {mode}: {original}")
        source = source.replace(original, variant)
    name = f"t2b_snapshot_{mode.replace('+', '')}"
    module = ModuleType(name)
    sys.modules[name] = module
    exec(compile(source, str(snapshot), "exec"), module.__dict__)
    return module.TargetIdentityManager(coasting_timeout_sec=2.5, debug_enabled=True)


def pending(manager):
    return dict(raw_id=manager._pending_tracker_id, count=manager._pending_switch_count,
                recovery_count=len(manager._pending_reacquisition_features),
                recovery_started=manager._pending_reacquisition_started,
                recovery_last=manager._pending_reacquisition_time)


class ReferenceLog(deque):
    def __init__(self, references):
        super().__init__(references, maxlen=references.maxlen)
        self.changes = []

    def append(self, feature):
        super().append(feature)
        self.changes.append({"action": "append", "feature_sha256": hashlib.sha256(feature.tobytes()).hexdigest()})

    def clear(self):
        super().clear()
        self.changes.append({"action": "clear"})


class Experiment:
    def __init__(self, manager):
        self.manager = manager
        self.enabled = True
        self.raw_history = {}
        self.last_continuation_positive = None
        self.hold_at = None

    def begin(self, index, time, observations, detections):
        self.index = index
        self.time = time
        ids = Counter(str(o["track_id"]) for o in observations)
        self.fresh = {str(o["track_id"]) for o in observations
                      if o.get("time_since_update") == 0 and ids[str(o["track_id"])] == 1}
        self.detections = detections
        self.actions = []
        if self.hold_at and time - self.hold_at > MAX_DIP_S:
            self.manager._pending_tracker_id = None
            self.manager._pending_switch_count = 0
            self.hold_at = None
            self.actions.append("pending_hold_expired")

    def clean_same_id(self, candidate):
        m = self.manager
        if not (m._state.status in ("TRACKING", "UNCERTAIN") and not m._overlap_unresolved
                and candidate.track_id == m._state.tracker_id and candidate.track_id in self.fresh
                and candidate.clean_crop and not candidate.ambiguous_crop and not candidate.truncated_crop
                and candidate.feature is not None and candidate.motion_valid
                and math.isfinite(candidate.motion_error) and candidate.motion_error <= candidate.motion_limit
                and m._auxiliary_anchor is not None
                and candidate.auxiliary_similarity >= m.reacquisition_min_auxiliary_similarity):
            return False
        return not any(
            other is not candidate and other.feature is not None
            and other.auxiliary_similarity >= m.min_auxiliary_similarity
            and (other.appearance >= m.min_appearance_similarity
                 or (other.motion_valid and other.motion_error <= other.motion_limit))
            for other in m._debug_candidates
        )

    def refresh_geometry(self, candidate, now):
        # The previous trusted raw size provides an independent check on the warped extent.
        if not self.enabled or not self.clean_same_id(candidate) or not self.manager._history:
            return False
        previous = self.raw_history.get(self.manager._history[-1][0])
        if previous is None or self.detections is None:
            return False
        x1, y1, x2, y2 = candidate.bbox
        width, height = x2-x1, y2-y1
        old_width, old_height = previous[2]-previous[0], previous[3]-previous[1]
        if not (.75*old_width <= width <= 1.25*old_width and .90*old_height <= height <= 1.10*old_height):
            return False
        supporting = 0
        for a, b, c, d in self.detections:
            intersection = max(0., min(x2, c)-max(x1, a)) * max(0., min(y2, d)-max(y1, b))
            union = width*height + (c-a)*(d-b) - intersection
            supporting += int(union > 0 and intersection/union > .90)
        if supporting != 1:
            return False
        self.actions.append("raw_extent_refresh")
        return True

    def continuation_dip(self, candidate):
        m = self.manager
        return (0. <= candidate.appearance < m.min_appearance_similarity
                and 0 < self.time - m._state.last_seen_time < .5
                and self.clean_same_id(candidate))

    def allow_continuation(self, candidate):
        if not self.enabled or not self.continuation_dip(candidate):
            return False
        self.actions.append("same_id_appearance_bypass")
        return True

    def hold_pending(self, candidates, now):
        m = self.manager
        last = self.last_continuation_positive
        if (not self.hold_at and last and last[0] == self.index-1 and 0 < now-last[1] <= MAX_DIP_S
                and m._state.status == "UNCERTAIN" and m._pending_tracker_id == last[2]
                and last[2] == m._state.tracker_id and m._pending_switch_count == 1
                and m._pending_reacquisition_started is None
                and any(self.continuation_dip(c) for c in candidates)):
            self.hold_at = now
            self.actions.append("pending_held_one_dip")
            return True
        return False

    def validate_held_confirmation(self, candidate):
        if self.hold_at and not self.clean_same_id(candidate):
            self.manager._pending_tracker_id = None
            self.manager._pending_switch_count = 0
            self.actions.append("pending_hold_cancelled")


def score_output(row, state):
    if state.bbox is None:
        return {"outcome": "abstain", "actor": None, "actor_fraction": None,
                "recorded_bbox_actor": None, "identity_evidence": "no_output"}
    original = row["guard"]["after"]["bbox"]
    same_box = original is not None and list(original) == list(state.bbox)
    recorded = row.get("accepted_actor") if same_box else None
    id_matches = [o for o in row["observations"] if str(o["track_id"]) == state.tracker_id]
    match = (id_matches[0] if len(id_matches) == 1 and id_matches[0].get("time_since_update") == 0
             and list(id_matches[0]["bbox"]) == list(state.bbox) else {})
    actor = match.get("actor_label") or "unknown"
    if actor in PEOPLE - {TARGET} or recorded in PEOPLE - {TARGET}:
        outcome = "accepted_wrong"
    elif actor == TARGET and (not same_box or recorded == TARGET):
        outcome = "accepted_correct"
    else:
        outcome = "accepted_unknown"
    return dict(outcome=outcome, actor=actor, actor_fraction=match.get("actor_fraction"),
                recorded_bbox_actor=recorded, identity_evidence=(
                    "measurement_and_recorded_output_bbox" if same_box and match else
                    "exact_fresh_measurement_bbox" if match else "missing_unique_fresh_bbox_match"))


def same_diagnostics(a, b):
    if isinstance(a, dict):
        return isinstance(b, dict) and a.keys() == b.keys() and all(same_diagnostics(a[k], b[k]) for k in a)
    if isinstance(a, (list, tuple)):
        return isinstance(b, (list, tuple)) and len(a) == len(b) and all(
            same_diagnostics(x, y) for x, y in zip(a, b))
    if isinstance(a, float):
        return isinstance(b, (int, float)) and math.isclose(a, b, abs_tol=1e-6, rel_tol=1e-6)
    return a == b


def capture_inputs(capture):
    with (capture / "guard_trace.jsonl").open() as stream:
        rows = [json.loads(line) for line in stream]
    with (capture / T1 / "frames.csv").open(newline="") as stream:
        t1 = list(csv.DictReader(stream))
    if len(rows) != 5127 or len(rows) != len(t1) or rows[0]["guard"]["before"]["status"] != "SEARCHING":
        raise ValueError("Expected the complete 5,127-event T0 capture from enrollment and its T1 CSV")
    if any(current["source_time"] <= previous["source_time"] or current["stamp_ns"] <= previous["stamp_ns"]
           for previous, current in zip(rows, rows[1:])):
        raise ValueError("Nonmonotonic source keys")
    for index, (row, attr) in enumerate(zip(rows, t1), 1):
        if (row["kind"] != "camera" or row["stamp_ns"] != int(attr["stamp_ns"])
                or row["source_time"] != float(attr["source_time"]) or row["stage"] != attr["stage"]
                or index != int(attr["event_index"])):
            raise ValueError(f"T0/T1 source key mismatch at event {index}")
    return rows, t1


def source_evidence(measurement, debug, overlap, competitor):
    return dict(actor=measurement.get("actor_label", "unknown"), actor_fraction=measurement.get("actor_fraction"),
                clean_crop=debug.get("clean_crop"), ambiguous_crop=debug.get("ambiguous_crop"),
                truncated_crop=debug.get("truncated_crop"), overlap_before=overlap,
                competing_evidence=competitor)


def replay(rows, t1, snapshot, mode, *, active=None, before_update=None, observe=None):
    """Optionally switch A/B hooks per event and inspect the same manager across the boundary."""
    if active is not None and mode not in ("A", "B", "A+B"):
        raise ValueError("Only the A/B experiments support switching")
    manager = manager_for(snapshot, mode)
    manager._references = references = ReferenceLog(manager._references)
    manager._t2b = experiment = Experiment(manager)
    records, parity = [], []
    recovery_sources = []
    for index, (row, attr) in enumerate(zip(rows, t1), 1):
        now = row["source_time"]
        if active is not None:
            experiment.enabled = active(index)
        if before_update is not None:
            before_update(index, manager)
        observations = [{k: v for k, v in o.items() if k not in ("actor_label", "actor_fraction")}
                        for o in row["observations"]]
        before_pending = pending(manager)
        experiment.begin(index, now, observations, row["detection_bboxes"])
        pending_at_update = pending(manager)
        references.changes.clear()
        anchor_before = manager._anchor_feature
        state = manager.update(observations, now, row["detection_bboxes"],
                               camera_warp=np.asarray(row["camera_warp"]), image_size=row["image_size"])
        debug = manager.last_debug
        if mode == "Baseline" and not same_diagnostics(debug, row["guard"]):
            parity.append(index)
        reason = debug["reason"]
        after_pending = pending(manager)
        if (mode == "C" and reason == "pending_two_frame_confirmation"
                and any(c.track_id == after_pending["raw_id"] and experiment.clean_same_id(c)
                        for c in manager._debug_candidates)):
            experiment.last_continuation_positive = (index, now, after_pending["raw_id"])
        if "pending_held_one_dip" not in experiment.actions:
            experiment.hold_at = None
        history_append = bool(manager._history and manager._history[-1][0] == now)
        if history_append:
            experiment.raw_history[now] = list(state.bbox)
        candidates = {c["track_id"]: c for c in debug["candidates"]}
        fresh_a = [o for o in row["observations"] if str(o["track_id"]) in experiment.fresh
                   and o.get("actor_label") == TARGET]
        a = candidates.get(str(fresh_a[0]["track_id"]), {}) if len(fresh_a) == 1 else {}
        chosen = state.tracker_id if state.bbox is not None else after_pending["raw_id"]
        observation = next((o for o in row["observations"] if str(o["track_id"]) == chosen
                            and chosen in experiment.fresh), {})
        competitors = [
            c["track_id"] for c in candidates.values()
            if c["track_id"] != chosen and c["auxiliary_similarity"] >= manager.min_auxiliary_similarity
            and (c["appearance"] >= manager.min_appearance_similarity
                 or (c["motion_valid"] and c["motion_error"] <= c["motion_limit"]))]
        current_ref_source = dict(event_index=index, track_id=chosen, **source_evidence(
            observation, candidates.get(chosen, {}), debug["before"]["overlap_unresolved"], bool(competitors)))
        if reason == "pending_reacquisition_confirmation":
            if after_pending["recovery_count"] == 1:
                recovery_sources = []
            recovery_sources.append(current_ref_source)
            if after_pending["recovery_count"] != len(recovery_sources):
                raise ValueError(f"Recovery descriptor provenance mismatch at {mode} event {index}")
        changes = list(references.changes)
        if anchor_before is None and manager._anchor_feature is not None:
            changes.insert(0, {"action": "enrollment", "sources": [current_ref_source]})
        for change in changes:
            if change["action"] == "append":
                if reason == "reacquired_enrolled_identity":
                    change["sources"] = [*recovery_sources, current_ref_source]
                    if len(change["sources"]) != manager.reacquisition_confirmation_frames:
                        raise ValueError(f"Wrong confirmed gallery input count at {mode} event {index}")
                else:
                    change["sources"] = [current_ref_source]
        if after_pending["recovery_count"] == 0:
            recovery_sources = []
        scored = score_output(row, state)
        records.append(dict(
            event_index=index, source_time=now, stamp_ns=row["stamp_ns"], kind=row["kind"], stage=row["stage"],
            source_time_valid=True, target_visible=attr["target_visible"], t1_outcome=attr["outcome"],
            before_status=debug["before"]["status"], after_status=state.status, guard_reason=reason,
            raw_id=state.tracker_id, bbox=state.bbox, **scored, fresh_A=len(fresh_a),
            candidate_A_raw_id=a.get("track_id"), appearance_A=a.get("appearance") if a.get("appearance", -1) >= 0 else None,
            auxiliary_A=a.get("auxiliary_similarity") if a.get("auxiliary_similarity", -1) >= 0 else None,
            clean_crop_A=a.get("clean_crop"), ambiguous_crop_A=a.get("ambiguous_crop"),
            truncated_crop_A=a.get("truncated_crop"), motion_valid_A=a.get("motion_valid"),
            motion_error_A=a.get("motion_error"), motion_limit_A=a.get("motion_limit"),
            motion_reason_A=a.get("motion_reason"), candidate_A_bbox=a.get("bbox"),
            overlap_before=debug["before"]["overlap_unresolved"], actions=experiment.actions,
            pending_before=before_pending, pending_at_update=pending_at_update, pending_after=after_pending,
            reference_updates=changes, reference_count=manager.appearance_reference_count,
            history_append=history_append, current_history_time=manager._history[-1][0] if manager._history else None))
        if observe is not None:
            observe(index, manager, records[-1])
    add_duration_contributions(records)
    return records, parity


def metrics(records):
    counts = Counter(r["outcome"] for r in records)
    reasons = Counter(r["guard_reason"] for r in records)
    return dict(
        frames=len(records), visible_A=sum(r["target_visible"] == "visible" for r in records),
        fresh_A=sum(r["fresh_A"] > 0 for r in records),
        accepted_correct=counts["accepted_correct"], wrong=counts["accepted_wrong"],
        unknown=counts["accepted_unknown"], abstain=counts["abstain"],
        lost_duration_s=round(sum(r["lost_duration_contribution_s"] for r in records), 9),
        visible_interruption_s=round(sum(r["visible_interruption_duration_contribution_s"] for r in records), 9),
        lost_to_tracking=sum(r["lost_to_tracking_transition"] for r in records),
        appearance_below_threshold=sum(r["appearance_A"] is not None and r["appearance_A"] < .76 for r in records),
        appearance_below_threshold_abstain=sum(r["appearance_A"] is not None and r["appearance_A"] < .76
                                               and r["outcome"] == "abstain" for r in records),
        continuation_pending=reasons["pending_two_frame_confirmation"],
        recovery_pending=reasons["pending_reacquisition_confirmation"],
        continuation_aborted=sum(
            r["guard_reason"] != "pending_two_frame_confirmation" and r["outcome"] == "abstain"
            and r["pending_before"]["count"] > 0 and r["pending_before"]["recovery_count"] == 0
            and r["pending_after"]["count"] == 0 for r in records),
        reference_appends=sum(c["action"] == "append" for r in records for c in r["reference_updates"]),
        history_appends=sum(r["history_append"] for r in records),
        experimental_actions=dict(Counter(a for r in records for a in r["actions"])))


def summarize(records):
    groups = defaultdict(list)
    for r in records:
        groups[r["stage"]].append(r)
    result = dict(total=metrics(records), stages={stage: metrics(group) for stage, group in groups.items()})
    for stage, start, name in (("F", 3648, "short"), ("G", 4745, "long")):
        post = [r for r in groups[STAGES[stage]] if r["event_index"] >= start]
        first = next((r for r in post if r["outcome"] == "accepted_correct"), None)
        result[name+"_reentry"] = metrics(post) | {
            "first_sustained_visible_event": start, "first_sustained_visible_time": post[0]["source_time"],
            "first_accepted_event": first["event_index"] if first else None,
            "delay_to_first_accepted_s": round(first["source_time"]-post[0]["source_time"], 9) if first else None}
    return result


def assess(result, baseline):
    failures = []
    total = result["total"]
    yaw = result["stages"][STAGES["B"]]
    baseline_yaw = baseline["stages"][STAGES["B"]]
    if total["wrong"] or total["unknown"]:
        failures.append("identity_safety")
    if yaw["accepted_correct"] <= baseline_yaw["accepted_correct"]:
        failures.append("yaw_accepted_not_improved")
    if yaw["visible_interruption_s"] >= baseline_yaw["visible_interruption_s"]:
        failures.append("yaw_visible_interruption_not_reduced")
    if total["visible_interruption_s"] >= baseline["total"]["visible_interruption_s"]:
        failures.append("total_visible_interruption_not_reduced")
    if total["lost_duration_s"] > baseline["total"]["lost_duration_s"]:
        failures.append("total_lost_duration_increased")
    if total["accepted_correct"] < baseline["total"]["accepted_correct"]:
        failures.append("total_accepted_regression")
    for letter, stage in STAGES.items():
        for key in ("accepted_correct", "lost_duration_s", "visible_interruption_s"):
            if key == "visible_interruption_s" and letter == "B":
                continue
            delta = result["stages"][stage][key] - baseline["stages"][stage][key]
            if delta < 0 if key == "accepted_correct" else delta > 0:
                failures.append(f"{letter}_{key}_regression")
    for name in ("short_reentry", "long_reentry"):
        current, base = result[name], baseline[name]
        if current["accepted_correct"] < base["accepted_correct"]:
            failures.append(f"{name}_accepted_regression")
        delay, previous = current["delay_to_first_accepted_s"], base["delay_to_first_accepted_s"]
        if delay is None or (previous is not None and delay > previous):
            failures.append(f"{name}_first_accept_regression")
    return failures


def serialize(value):
    return json.dumps(sanitize_json(value), allow_nan=False, separators=(",", ":"))


def write_lines(path, rows):
    with path.open("x") as stream:
        for r in rows:
            stream.write(serialize(r) + "\n")


def write_evidence(destination, observations, baseline):
    destination.mkdir()
    write_lines(destination / "frames.jsonl", observations)
    key_fields = ("outcome", "raw_id", "bbox", "after_status", "guard_reason",
                  "appearance_A", "auxiliary_A", "motion_valid_A", "motion_reason_A",
                  "actions", "pending_before", "pending_at_update", "pending_after",
                  "reference_updates", "history_append", "current_history_time",
                  "actor", "actor_fraction", "recorded_bbox_actor", "identity_evidence")
    diff, reference_diff, contamination = [], [], []
    for old, new in zip(baseline, observations):
        location = {k: new[k] for k in ("event_index", "stamp_ns", "source_time", "stage")}
        if any(old[k] != new[k] for k in ("outcome", "raw_id", "bbox", "after_status", "guard_reason")):
            diff.append(location | {"baseline": {k: old[k] for k in key_fields},
                                    "candidate": {k: new[k] for k in key_fields}})
        if old["reference_updates"] != new["reference_updates"]:
            reference_diff.append(location | {"baseline": old["reference_updates"], "candidate": new["reference_updates"],
                                             "actions": new["actions"]})
            for change in new["reference_updates"]:
                for source in change.get("sources", []):
                    if (source["actor"] != TARGET or source["clean_crop"] is not True
                            or source["ambiguous_crop"] is not False or source["truncated_crop"] is not False
                            or source["overlap_before"] or source["competing_evidence"]):
                        contamination.append(location | {"reference_input": source, "actions": new["actions"]})
    write_lines(destination / "changed_decisions.jsonl", diff)
    write_lines(destination / "reference_update_differences.jsonl", reference_diff)
    write_lines(destination / "reference_risk_flags.jsonl", contamination)
    safety = [r for r in observations if r["outcome"] in ("accepted_wrong", "accepted_unknown")]
    write_lines(destination / "safety_mismatches.jsonl", safety)
    return dict(changed_decisions=len(diff), reference_events_changed=len(reference_diff),
                candidate_reference_risk_flags=len(contamination),
                risk_flags_by_stage=dict(Counter(r["stage"] for r in contamination)),
                direct_refresh_risk_flags=sum("raw_extent_refresh" in r["actions"] for r in contamination),
                safety_events=[r["event_index"] for r in safety])


def write_matrix(destination, results):
    baseline = results["Baseline"]
    entries = []
    for mode, data in results.items():
        total, stages = data["total"], data["stages"]
        old = baseline["stages"][STAGES["B"]]["accepted_correct"]
        yaw = stages[STAGES["B"]]["accepted_correct"]
        short, long = (data[f"{x}_reentry"]["accepted_correct"] - baseline[f"{x}_reentry"]["accepted_correct"]
                       for x in ("short", "long"))
        entries.append(dict(
            candidate=mode, verdict=data["verdict"], total_accepted=total["accepted_correct"], yaw_accepted=yaw,
            yaw_delta=yaw-old, yaw_relative_delta_pct=round(100*(yaw-old)/old, 4),
            wrong=total["wrong"], unknown=total["unknown"], lost_duration_s=total["lost_duration_s"],
            visible_interruption_s=total["visible_interruption_s"],
            yaw_visible_interruption_s=stages[STAGES["B"]]["visible_interruption_s"],
            lost_to_tracking=total["lost_to_tracking"],
            **{f"{k}_accepted": stages[v]["accepted_correct"] for k, v in STAGES.items() if k != "B"},
            **{f"{k}_delta": stages[v]["accepted_correct"] - baseline["stages"][v]["accepted_correct"]
               for k, v in STAGES.items() if k != "B"},
            short_reentry_delta=short, long_reentry_delta=long, reentry_delta=short+long,
            failed_gates=";".join(data["failed_gates"])))
    with (destination / "matrix.csv").open("x", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=entries[0].keys())
        writer.writeheader()
        writer.writerows(entries)


def verify_baseline(records, parity, baseline, capture):
    if parity:
        raise ValueError(f"Baseline debug parity mismatches: {parity[:20]} ({len(parity)} total)")
    expected = json.loads((capture / T1 / "summary.json").read_text())
    for row in records:
        if ((row["outcome"] == "accepted_correct") != (row["t1_outcome"] == "accepted_correct")
                or row["outcome"] in ("accepted_wrong", "accepted_unknown")):
            raise ValueError(f"Baseline identity parity failed at event {row['event_index']}")
    for actual, target in [(baseline["total"], expected)] + [
        (baseline["stages"][k], v) for k, v in expected["stage_summaries"].items()
    ]:
        for left, right in (("accepted_correct", "accepted_correct"), ("lost_duration_s", "lost_duration_s"),
                            ("visible_interruption_s", "visible_interruption_duration_s"),
                            ("lost_to_tracking", "lost_to_tracking_transitions")):
            if not math.isclose(actual[left], target[right], abs_tol=1e-8, rel_tol=0.0):
                raise ValueError(f"Baseline metrics differ from T1: {left}: {actual[left]} vs {target[right]}")
    yaw = [r for r in records if r["stage"] == STAGES["B"]]
    if (len(yaw), sum(r["target_visible"] == "visible" for r in yaw), sum(r["fresh_A"] == 1 for r in yaw),
            sum(r["outcome"] == "accepted_correct" for r in yaw),
            sum(r["outcome"] == "abstain" and r["candidate_A_raw_id"] == "1" for r in yaw)) != (117,117,117,56,61):
        raise ValueError("Baseline yaw differs from the T0/T2A contract")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--capture", type=Path, required=True)
    parser.add_argument("--output-dir", type=Path, required=True)
    args = parser.parse_args()
    if args.output_dir.exists():
        raise SystemExit("Refusing to overwrite T2B evidence")
    rows, t1 = capture_inputs(args.capture)
    snapshot = args.capture / "target_identity_snapshot.py"
    baseline_frames, parity = replay(rows, t1, snapshot, "Baseline")
    baseline = summarize(baseline_frames)
    verify_baseline(baseline_frames, parity, baseline, args.capture)
    args.output_dir.mkdir(parents=True)
    baseline.update(write_evidence(args.output_dir / "Baseline", baseline_frames, baseline_frames),
                    verdict="PASS (parity)", failed_gates=[], parity_mismatches=parity)
    print(f"Baseline PASS, {len(baseline_frames)} events, yaw 56/117, zero parity mismatches", flush=True)
    results = {"Baseline": baseline}
    for mode in ("A", "B", "C", "A+B"):
        if mode == "A+B" and any("identity_safety" in results[k]["failed_gates"] for k in ("A", "B")):
            print("A+B skipped because A or B failed identity safety", flush=True)
            continue
        frames, _ = replay(rows, t1, snapshot, mode)
        data = summarize(frames)
        data.update(write_evidence(args.output_dir / mode, frames, baseline_frames))
        failed_gates = assess(data, baseline)
        if data["direct_refresh_risk_flags"]:
            failed_gates.append("unsafe_direct_reference_refresh")
        data.update(verdict="FAIL" if failed_gates else "PASS", failed_gates=failed_gates)
        results[mode] = data
        print(f"{mode} {data['verdict']}, yaw {data['stages'][STAGES['B']]['accepted_correct']}/117, "
              f"wrong {data['total']['wrong']}, unknown {data['total']['unknown']}, {', '.join(failed_gates)}",
              flush=True)
    write_matrix(args.output_dir, results)
    provenance = {"capture": str(args.capture), "snapshot_sha256": hashlib.sha256(snapshot.read_bytes()).hexdigest(),
                  "coasting_timeout_sec": 2.5, "event_count": len(rows), "candidates": results,
                  "skipped_candidates": [m for m in ("A+B",) if m not in results]}
    (args.output_dir / "summary.json").write_text(json.dumps(provenance, indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    main()
