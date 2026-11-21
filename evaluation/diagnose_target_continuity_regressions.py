"""Diagnose T2B state carry-over using the unchanged T0 replay inputs."""

import argparse
from collections import Counter
import csv
import hashlib
from itertools import groupby
import json
from pathlib import Path

import numpy as np

from replay_target_continuity import (
    STAGES, TARGET, capture_inputs, metrics, replay, same_diagnostics, serialize,
    summarize, verify_baseline, write_lines,
)

MODES = ("A", "B", "A+B")
F_RETURN = 3648
STATE_FIELDS = (
    "after_status", "raw_id", "bbox", "last_seen", "pending_after", "pending_bbox",
    "pending_features", "overlap_after", "gallery_sha", "anchor_sha", "aux_anchor_sha",
    "history_state", "motion_warmup", "lost_count", "id_switch_count", "previous_detection_count",
)
DECISION = ("outcome", "after_status", "raw_id", "bbox", "guard_reason")
SHORT_FIELDS = (
    "outcome", "actor", "guard_reason", "before_status", "after_status", "raw_id",
    "candidate_A_raw_id", "clean_crop_A", "ambiguous_crop_A", "truncated_crop_A",
    "appearance_A", "auxiliary_A", "motion_valid_A", "motion_error_A", "motion_limit_A",
    "motion_reason_A", "pending_before", "pending_after", "overlap_before", "overlap_after",
    "last_correct_before", "last_reference_before", "reference_age", "anchor_age",
    "current_history_time", "recovery", "reference_score_against_baseline_bank",
)


def feature_hash(feature):
    return None if feature is None else hashlib.sha256(feature.tobytes()).hexdigest()


def best_score(feature, references):
    if feature is None:
        return None
    return max((float(np.dot(feature, ref)) for ref in references
                if ref is not None and ref.shape == feature.shape), default=None)


class StateTrace:
    """Read state and the actual recovery entry without changing their values."""

    def __init__(self):
        self.banks = []
        self.features = []
        self.last_correct = self.last_reference = self.anchor_source = None

    def before_update(self, index, manager):
        self.recovery = None
        if index != 1:
            return
        original = manager._evaluate_reacquisition

        def reacquire(candidates, now, require_spatial=False):
            anchored = manager._auxiliary_anchor is not None
            minimum = (manager.min_appearance_similarity if anchored
                       else max(.90, manager.min_appearance_similarity))
            evidence = []
            for c in candidates:
                failures = []
                for condition, name in (
                    (c.clean_crop, "clean_crop"), (not c.ambiguous_crop, "ambiguity"),
                    (c.feature is not None, "missing_feature"),
                    (c.confidence >= manager.reacquisition_min_confidence, "confidence"),
                    (not require_spatial or c.motion_error <= c.motion_limit, "spatial_residual"),
                    (not anchored or c.auxiliary_similarity >= manager.reacquisition_min_auxiliary_similarity, "auxiliary"),
                ):
                    if not condition:
                        failures.append(name)
                evidence.append(dict(raw_id=c.track_id, failed_eligibility=failures, appearance=c.appearance,
                                     rank=c.appearance+.25*c.auxiliary_similarity))
            ranked = sorted((c for c in evidence if not c["failed_eligibility"]),
                            key=lambda c: c["rank"], reverse=True)
            margin = ranked[0]["rank"]-ranked[1]["rank"] if len(ranked)>1 else None
            self.recovery = dict(require_spatial=require_spatial, entry_status=manager._state.status,
                                 appearance_minimum=minimum, eligible_ranked_ids=[c["raw_id"] for c in ranked],
                                 top_id=ranked[0]["raw_id"] if ranked else None,
                                 top_appearance=ranked[0]["appearance"] if ranked else None,
                                 margin=margin, ambiguous=margin is not None and margin < manager.min_appearance_margin,
                                 candidates=evidence)
            return original(candidates, now, require_spatial)

        manager._evaluate_reacquisition = reacquire

    def observe(self, index, manager, row):
        before_reference = self.last_reference
        now = row["source_time"]
        for change in row["reference_updates"]:
            if change["action"] == "enrollment":
                self.anchor_source = dict(event=index, time=now)
            elif change["action"] == "append":
                self.last_reference = dict(event=index, time=now)
            elif change["action"] == "clear":
                self.last_reference = None
        if manager._anchor_feature is None:
            self.anchor_source = None
        bank = (manager._anchor_feature, *manager._references)
        self.banks.append(bank)
        a = next((c.feature for c in manager._debug_candidates if c.track_id == row["candidate_A_raw_id"]), None)
        self.features.append(a)
        row.update(
            last_seen=manager._state.last_seen_time, overlap_after=manager._overlap_unresolved,
            pending_bbox=manager._pending_reacquisition_box,
            pending_features=[feature_hash(f) for f in manager._pending_reacquisition_features],
            gallery_sha=[feature_hash(f) for f in manager._references], anchor_sha=feature_hash(bank[0]),
            aux_anchor_sha=feature_hash(manager._auxiliary_anchor),
            history_state=[[time, list(box)] for time, box in manager._history],
            motion_warmup=manager._recovery_motion_warmup, lost_count=manager._state.lost_count,
            id_switch_count=manager._state.id_switch_count, previous_detection_count=manager._previous_detection_count,
            recovery=self.recovery, last_correct_before=self.last_correct, last_reference_before=before_reference,
            last_reference_after=self.last_reference, anchor_source=self.anchor_source,
            reference_age=round(now-before_reference["time"], 9) if before_reference else None,
            anchor_age=round(now-self.anchor_source["time"], 9) if self.anchor_source else None,
        )
        if row["outcome"] == "accepted_correct":
            self.last_correct = dict(event=index, time=now, raw_id=row["raw_id"])


def write_csv(path, rows):
    with path.open("x", newline="") as f:
        writer = csv.DictWriter(f, list(rows[0]))
        writer.writeheader()
        for row in rows:
            writer.writerow({k: serialize(v) if isinstance(v, (dict, list, tuple)) else v for k,v in row.items()})


def location(row):
    return {k: row[k] for k in ("event_index", "stamp_ns", "source_time", "stage")}


def prefix_check(records, expected, end):
    for a,b in zip(records[:end], expected[:end]):
        if any(a[k] != b[k] for k in (*DECISION, "pending_after", "appearance_A",
                                      "history_append", "reference_updates", "overlap_before")):
            raise ValueError(f"Phase switch lost prefix parity at event {a['event_index']}")


def classify(baseline, full, on, off, *, lower_is_worse):
    def worse(result):
        return result < baseline if lower_is_worse else result > baseline
    if not worse(full):
        return ""
    if worse(off):
        return "CARRY_OVER"
    if worse(on):
        return "DIRECT"
    return "MIXED"


def stage_switches(rows, t1, snapshot, policy, full, baseline, boundary, out, stages="CDEFG"):
    def run(name, active, expected, until):
        result, _ = replay(rows, t1, snapshot, policy, active=active)
        prefix_check(result, expected, until)
        safety = [r for r in result if r["outcome"] in ("accepted_wrong", "accepted_unknown")]
        out["safety"].extend(dict(run=name, candidate=policy, **r) for r in safety)
        out["runs"][name] = summarize(result)
        return result

    for stage in stages:
        start = boundary[stage]
        on_name, off_name = f"{policy}_{stage}_ON", f"{policy}_{stage}_OFF"
        on = run(on_name, lambda i: i >= start, baseline, start-1)
        off = run(off_name, lambda i: i < start, full, start-1)
        eligible = [i for i,row in enumerate(rows) if row["stage"] == STAGES[stage]]
        compare_keys = (*DECISION, "before_status", "candidate_A_raw_id", "appearance_A", "auxiliary_A",
                        "motion_valid_A", "motion_reason_A", "clean_crop_A", "pending_after",
                        "overlap_before", "history_append", "current_history_time", "reference_updates", "actions")
        for name, chosen in ((on_name,on),(off_name,off)):
            def witness(i):
                return None if i is None else location(chosen[i]) | {
                    prefix:{k:source[i][k] for k in compare_keys}
                    for prefix,source in (("baseline",baseline),("switch",chosen))}
            out["witnesses"][name] = {
                "first_experimental_hook": witness(next((i for i in eligible if chosen[i]["actions"]),None)),
                "first_lost_accept": witness(next((i for i in eligible if baseline[i]["outcome"]=="accepted_correct"
                                                     and chosen[i]["outcome"]!="accepted_correct"),None)),
                "first_extra_LOST": witness(next((i for i in eligible if baseline[i]["after_status"]!="LOST"
                                                    and chosen[i]["after_status"]=="LOST"),None)),
            }
            if stage=="F":
                out["witnesses"][name].update(
                    last_reference_before_return=witness(next((i for i in reversed(range(F_RETURN-1))
                         if any(r["action"]=="append" for r in chosen[i]["reference_updates"])),None)),
                    last_accept_before_return=witness(next((i for i in reversed(range(F_RETURN-1))
                         if chosen[i]["outcome"]=="accepted_correct"),None)),
                    baseline_first_recovery=witness(next(i for i in eligible if i>=F_RETURN-1
                                                         and baseline[i]["outcome"]=="accepted_correct")))
        windows = [(stage, eligible)]
        if stage == "F":
            f_only_name = f"{policy}_F_ONLY"
            f_only = run(f_only_name, lambda i: start <= i < boundary["G"], baseline, start-1)
            prefix_check(f_only, on, boundary["G"]-1)
            windows.append(("F_after_return", [i for i in eligible if i+1 >= F_RETURN]))
            out["f_switches"][policy] = (f_only, off)
        for name, indices in windows:
            sources = (baseline, full, on, off)
            values = [metrics([r[i] for i in indices]) for r in sources]
            record = dict(candidate=policy, stage=name, start_event=start, start_source_time=rows[start-1]["source_time"],
                          on_run=on_name, off_run=off_name, f_only_run=f"{policy}_F_ONLY" if stage=="F" else "")
            for key in ("accepted_correct", "lost_duration_s", "visible_interruption_s", "lost_to_tracking"):
                base, always, direct, carried = [v[key] for v in values]
                record.update({f"{label}_{key}": v for label,v in zip(("baseline","always","switch_on","switch_off"),
                                                                      (base,always,direct,carried))})
                if key != "lost_to_tracking":
                    lower = key == "accepted_correct"
                    record[key+"_classification"] = classify(base, always, direct, carried, lower_is_worse=lower)
                    record[key+"_direct_also_worse"] = direct < base if lower else direct > base
                    record[key+"_carry_also_worse"] = carried < base if lower else carried > base
            for label,run_name in (("switch_on",on_name),("switch_off",off_name)):
                total=out["runs"][run_name]["total"]
                record.update({f"{label}_wrong": total["wrong"], f"{label}_unknown": total["unknown"]})
            out["matrix"].append(record)
        for i in eligible:
            a,b,d,c = (r[i] for r in (baseline, full, on, off))
            metrics_here = (
                ("accepted_loss", a["outcome"]=="accepted_correct", b["outcome"]=="accepted_correct",
                 d["outcome"]=="accepted_correct", c["outcome"]=="accepted_correct", True),
                ("additional_LOST", a["after_status"]=="LOST", b["after_status"]=="LOST",
                 d["after_status"]=="LOST", c["after_status"]=="LOST", False),
            )
            for metric, ba, ca, di, co, lower in metrics_here:
                label = classify(ba,ca,di,co,lower_is_worse=lower)
                if label:
                    out["attribution"][policy][(i+1,metric)] = (label, di < ba if lower else di > ba,
                                                               co < ba if lower else co > ba)
        print(f"{policy} boundary {stage}: accepted ON {values[2]['accepted_correct']} "
              f"OFF {values[3]['accepted_correct']}", flush=True)


def changes(full, baseline, attribution):
    result, first, first_internal = [], None, None
    for base, row in zip(baseline, full):
        state = [k for k in STATE_FIELDS if base[k]!=row[k]]
        writes = [k for k in ("history_append","reference_updates") if base[k]!=row[k]]
        diagnostic = [k for k in ("appearance_A","auxiliary_A","motion_valid_A","motion_reason_A","guard_reason")
                      if base[k]!=row[k]]
        incoming = [k for k in ("before_status","pending_before","overlap_before") if base[k]!=row[k]]
        b_accept, c_accept = (r["bbox"] is not None for r in (base,row))
        if c_accept and not b_accept:
            change = "abstain_to_accepted"
        elif b_accept and not c_accept:
            change = "accepted_to_abstain"
        elif b_accept and c_accept and (writes or any(k in state for k in ("raw_id","bbox"))):
            change = "accepted_to_accepted_different_write"
        elif state or writes or diagnostic or incoming:
            change = "state_only_divergence"
        else:
            change = "unchanged"
        event = row["event_index"]
        label, direct, carried = attribution.get((event,"accepted_loss"), ("",None,None))
        if b_accept and not c_accept and not label:
            label = "UNKNOWN"
        lost_label, lost_direct, lost_carried = attribution.get((event,"additional_LOST"), ("",None,None))
        result.append(location(row) | dict(
            change_class=change, baseline=base["outcome"], candidate=row["outcome"],
            baseline_actor=base["actor"], candidate_actor=row["actor"],
            baseline_reason=base["guard_reason"], candidate_reason=row["guard_reason"],
            baseline_selected_id=base["raw_id"], candidate_selected_id=row["raw_id"],
            persistent_fields=state, write_fields=writes, diagnostic_fields=diagnostic, incoming_fields=incoming,
            accepted_loss_attribution=label, direct_also_reproduced=direct, carry_also_reproduced=carried,
            extra_lost_attribution=lost_label, extra_lost_direct=lost_direct, extra_lost_carry=lost_carried,
            baseline_state={k:base[k] for k in state+writes}, candidate_state={k:row[k] for k in state+writes}))
        if first_internal is None and (state or writes):
            first_internal = result[-1]
        if first is None and any(base[k]!=row[k] for k in DECISION):
            first = result[-1]
    return result, first_internal, first


def reference_diff(mode, baseline, full, base_trace, candidate_trace, raw_rows):
    for j,(base,row) in enumerate(zip(baseline, full)):
        new_ref, old_ref = row["reference_updates"], base["reference_updates"]
        if new_ref == old_ref and row["history_append"] == base["history_append"]:
            continue
        previous_bank = base_trace.banks[j-1] if j else ()
        new_metadata = []
        for action in new_ref:
            if action["action"] != "append":
                continue
            descriptor = candidate_trace.banks[j][-1]
            source_debug = []
            for source in action["sources"]:
                i = source["event_index"]-1
                source_raw = next((o for o in raw_rows[i]["observations"]
                                   if str(o["track_id"]) == source["track_id"]), {})
                source_debug.append(source | {k:full[i][k] for k in (
                    "appearance_A","auxiliary_A","motion_valid_A","motion_reason_A",
                    "motion_error_A","motion_limit_A")} | {"fresh":source_raw.get("time_since_update")==0,
                                                            "bbox":source_raw.get("bbox")})
            new_metadata.append(dict(
                feature_sha=feature_hash(descriptor), sources=source_debug,
                max_similarity_baseline_bank_before=best_score(descriptor, previous_bank),
                max_similarity_baseline_bank_after=best_score(descriptor, base_trace.banks[j]),
                similarity_baseline_anchor=best_score(descriptor, base_trace.banks[j][:1])))
        yield dict(candidate=mode, **location(row), actor=row["actor"], raw_id=row["raw_id"],
                   candidate_appearance_A=row["appearance_A"], clean_crop=row["clean_crop_A"],
                   ambiguous_crop=row["ambiguous_crop_A"], truncated_crop=row["truncated_crop_A"],
                   candidate_motion_valid=row["motion_valid_A"], candidate_motion_reason=row["motion_reason_A"],
                   candidate_motion_error=row["motion_error_A"], candidate_motion_limit=row["motion_limit_A"],
                   baseline_outcome=base["outcome"], candidate_outcome=row["outcome"], actions=row["actions"],
                   baseline_history_append=base["history_append"], candidate_history_append=row["history_append"],
                   baseline_history_latest=base["current_history_time"], candidate_history_latest=row["current_history_time"],
                   baseline_reference_updates=old_ref, candidate_reference_updates=new_ref,
                   candidate_appearance_references_compared=new_metadata)


def lost_ranges(frames):
    bounds = {}
    for is_lost, group in groupby(frames, lambda r:r["after_status"]=="LOST"):
        run = list(group)
        if is_lost:
            span = (run[0]["event_index"],run[-1]["event_index"])
            bounds.update({r["event_index"]:span for r in run})
    return bounds


def lost_cause(base,row):
    entered = row["after_status"]=="LOST" and row["before_status"]!="LOST"
    onset = "coasting timeout; " if entered else ""
    recovery = row.get("recovery")
    if recovery:
        if not recovery["eligible_ranked_ids"]:
            return onset + "recovery eligibility rejected all; see failed_eligibility"
        if recovery["top_appearance"] < recovery["appearance_minimum"]:
            return onset + "top-ranked eligible appearance below recovery minimum"
        if recovery["ambiguous"]:
            return "recovery rank margin ambiguous"
        if row["guard_reason"] == "pending_reacquisition_confirmation":
            return "fresh confirmation pending"
    if entered:
        return "coasting timer reached without accepted refresh"
    return row["guard_reason"] if row["after_status"]=="LOST" else base["guard_reason"]


def lost_segments(mode, baseline, full, attribution):
    base_segments, candidate_segments = lost_ranges(baseline),lost_ranges(full)
    def status_key(pair):
        a,b = pair
        return (a["stage"],base_segments.get(a["event_index"]),candidate_segments.get(b["event_index"]))
    def compare(pairs, kind):
        old, new = pairs[0]
        _, last = pairs[-1]
        return dict(candidate=mode, **location(new), row_type=kind, end_event=last["event_index"],
                    end_time=last["source_time"], baseline_continuous_LOST=base_segments.get(old["event_index"]),
                    candidate_continuous_LOST=candidate_segments.get(new["event_index"]),
                    baseline_duration_s=round(sum(a["lost_duration_contribution_s"] for a,_ in pairs),9),
                    candidate_duration_s=round(sum(b["lost_duration_contribution_s"] for _,b in pairs),9),
                    baseline_reason=old["guard_reason"], candidate_reason=new["guard_reason"],
                    candidate_last_accepted_A=new["last_correct_before"], baseline_last_accepted_A=old["last_correct_before"],
                    candidate_appearance=new["appearance_A"], baseline_appearance=old["appearance_A"],
                    candidate_recovery=new["recovery"], cause=lost_cause(old,new),
                    attribution_histogram=dict(Counter(
                        attribution.get((r["event_index"],"additional_LOST"),("UNKNOWN",))[0]
                        for a,r in pairs if r["after_status"]=="LOST" and a["after_status"]!="LOST")))
    for (_,a_span,b_span), items in groupby(zip(baseline,full),status_key):
        if a_span or b_span:
            kind = "both" if a_span and b_span else "candidate_only" if b_span else "baseline_only"
            yield compare(list(items),kind)
    for a,b in zip(baseline,full):
        if a["lost_to_tracking_transition"] and b["outcome"]!="accepted_correct":
            yield compare([(a,b)],"baseline_recovery_missed")


def input_evidence(row):
    detections, labels = row.get("detection_bboxes"),row.get("detection_actor_labels")
    if detections == []:
        detection = "no"
    elif labels is None or detections is None or len(detections) != len(labels):
        detection = "unknown"
    elif any(x["actor_label"]==TARGET for x in labels):
        detection = "yes"
    else:
        detection = "no" if all(x["actor_label"] in ("person_b","person_c") for x in labels) else "unknown"
    fresh = [o for o in row["observations"] if o.get("time_since_update")==0 and o.get("actor_label")==TARGET]
    return dict(detection_A=detection, fresh_A=len(fresh), fresh_A_raw_ids=[str(o["track_id"]) for o in fresh],
                visibility_proxy=row["visible"].get(TARGET), detection_count=len(detections) if detections is not None else None)


def strong_in_recovery(row):
    recovery = row["recovery"]
    return bool(recovery and recovery["top_id"] is not None and recovery["top_id"]==row["candidate_A_raw_id"]
                and not recovery["ambiguous"] and recovery["top_appearance"] >= recovery["appearance_minimum"])


def short_reentry(mode, rows, baseline, full, base_trace, trace):
    result = []
    milestones = {}
    for b,c,raw in zip(baseline,full,rows):
        if b["stage"] != STAGES["F"]:
            continue
        i = b["event_index"]-1
        previous_bank = base_trace.banks[i-1] if i else ()
        b["reference_score_against_baseline_bank"] = best_score(base_trace.features[i],previous_bank)
        c["reference_score_against_baseline_bank"] = best_score(trace.features[i],previous_bank)
        upstream = input_evidence(raw)
        loc = location(b)
        result.append(dict(candidate=mode, **loc, **upstream, **{
             f"{prefix}_{k}": r[k] for prefix,r in (("baseline",b),("candidate",c)) for k in SHORT_FIELDS}))
        if i+1 >= F_RETURN:
            for prefix,r in (("baseline",b),("candidate",c)):
                series = milestones.setdefault(prefix,{})
                tests = (
                    ("visible",upstream["visibility_proxy"] is True), ("detection",upstream["detection_A"]=="yes"),
                    ("fresh",upstream["fresh_A"]>0), ("clean",bool(r["clean_crop_A"] and not r["ambiguous_crop_A"])),
                    ("strong_recovery",strong_in_recovery(r)),
                    ("pending_recovery",r["guard_reason"]=="pending_reacquisition_confirmation"),
                    ("accepted",r["outcome"]=="accepted_correct"))
                for name,met in tests:
                    if met:
                        series.setdefault(name,loc | {"raw_A":r["candidate_A_raw_id"]})
    milestones["first_F_state_difference"] = next((location(b) for b,c in zip(baseline,full)
        if b["stage"]==STAGES["F"] and any(b[k]!=c[k] for k in STATE_FIELDS)),None)
    milestones["first_F_decision_difference"] = next((location(b) for b,c in zip(baseline,full)
        if b["stage"]==STAGES["F"] and any(b[k]!=c[k] for k in DECISION)),None)
    return result,milestones


def had_safety_failure(row):
    return row["outcome"] in ("accepted_wrong","accepted_unknown")


def gallery_probe(rows, t1, snapshot, mode, active, baseline_trace, expected, name, out):
    """At visible return, change the rolling bank alone while keeping the replay's guard state."""
    def restore(index, manager):
        if index == F_RETURN:
            bank = baseline_trace.banks[index-2]
            if feature_hash(manager._anchor_feature) != feature_hash(bank[0]):
                raise ValueError(f"{name}: enrollment anchor differs")
            manager._references.clear()
            manager._references.extend(bank[1:])
    frames,_ = replay(rows,t1,snapshot,mode,active=active,before_update=restore)
    prefix_check(frames,expected,F_RETURN-1)
    out["safety"].extend(dict(run=name,candidate=mode,**r) for r in frames if had_safety_failure(r))
    out["runs"][name] = summarize(frames)
    return [dict(run=name, **location(r), outcome=r["outcome"], reason=r["guard_reason"],
                 status=r["after_status"], raw_id=r["raw_id"], appearance_A=r["appearance_A"],
                 auxiliary_A=r["auxiliary_A"], pending=r["pending_after"])
            for r in frames if r["stage"]==STAGES["F"]]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--capture",type=Path,required=True)
    parser.add_argument("--output-dir",type=Path,required=True)
    args = parser.parse_args()
    if args.output_dir.exists():
        raise SystemExit("Refusing to overwrite regression evidence")
    rows,t1 = capture_inputs(args.capture)
    snapshot = args.capture/"target_identity_snapshot.py"
    previous = args.capture/"t2b"
    boundaries = {k:next(i for i,r in enumerate(rows,1) if r["stage"]==v) for k,v in STAGES.items()}
    traces,full = {},{}
    out = dict(matrix=[],runs={},safety=[],f_switches={},witnesses={},attribution={m:{} for m in MODES})

    def process(mode):
        trace = traces[mode] = StateTrace()
        records,parity = replay(rows,t1,snapshot,mode,before_update=trace.before_update,observe=trace.observe)
        full[mode] = records
        out["runs"][mode] = summarize(records)
        if mode=="Baseline":
            verify_baseline(records,parity,out["runs"][mode],args.capture)
        with (previous/mode/"frames.jsonl").open() as original:
            for before,event in zip(original,records,strict=True):
                captured = json.loads(before)
                if not same_diagnostics({k:event[k] for k in captured},captured):
                    # The T2B writer represents infinite numeric diagnostics as JSON null.
                    if json.loads(serialize({k:event[k] for k in captured})) != captured:
                        raise ValueError(f"{mode}: existing T2B evidence parity failed at event {event['event_index']}")
        out["safety"].extend(dict(run=mode,candidate=mode,**r) for r in records if had_safety_failure(r))
        print(f"{mode}: parity against preserved T2B confirmed",flush=True)
        return records

    baseline=process("Baseline")
    for mode in ("A","B"):
        candidate=process(mode)
        stage_switches(rows,t1,snapshot,mode,candidate,baseline,boundaries,out)
    combo=process("A+B")
    stage_switches(rows,t1,snapshot,"A+B",combo,baseline,boundaries,out,stages="CDEF")

    # These three probes target the two observed paths to a short-return failure.
    gallery_frames = []
    for mode in MODES:
        _,off=out["f_switches"][mode]
        gallery_frames.extend(gallery_probe(
            rows,t1,snapshot,mode,lambda i:i<boundaries["F"],traces["Baseline"],off,
            f"{mode}_F_OFF_restore_baseline_gallery",out))
    only,_=out["f_switches"]["B"]
    gallery_frames.extend(gallery_probe(
        rows,t1,snapshot,"B",lambda i:boundaries["F"]<=i<boundaries["G"],traces["Baseline"],only,
        "B_F_ONLY_restore_baseline_gallery",out))

    changes_rows,reference_rows,lost_rows,short_rows = [],[],[],[]
    first,milestones,audits = {},{},{}
    for mode in MODES:
        candidate,trace=full[mode],traces[mode]
        table,internal,decision=changes(candidate,baseline,out["attribution"][mode])
        first[mode] = dict(first_internal_mutation=internal,first_decision_difference=decision,
                           first_LOST_duration_difference=next((location(c) for b,c in zip(baseline,candidate)
                               if b["lost_duration_contribution_s"]!=c["lost_duration_contribution_s"]),None),
                           first_additional_LOST=next((location(c) for b,c in zip(baseline,candidate)
                               if b["lost_duration_contribution_s"]<c["lost_duration_contribution_s"]),None))
        changes_rows.extend(dict(policy=mode,**r) for r in table)
        reference=list(reference_diff(mode,baseline,candidate,traces["Baseline"],trace,rows))
        reference_rows.extend(reference)
        lost_rows.extend(lost_segments(mode,baseline,candidate,out["attribution"][mode]))
        short,marks=short_reentry(mode,rows,baseline,candidate,traces["Baseline"],trace)
        short_rows.extend(short)
        milestones[mode]=marks
        def stage_count(items,field):
            return {stage:dict(Counter(r[field] for r in items if r["stage"]==stage and r[field]))
                    for stage in {r["stage"] for r in items}}
        audits[mode] = dict(change_counts=stage_count(table,"change_class"),
                            accepted_loss_attribution=stage_count(table,"accepted_loss_attribution"),
                            extra_LOST_attribution=stage_count(table,"extra_lost_attribution"),
                            added_history_by_stage=dict(Counter(r["stage"] for r in reference
                                if r["candidate_history_append"] and not r["baseline_history_append"])),
                            added_gallery_by_stage=dict(Counter(r["stage"] for r in reference
                                if r["candidate_appearance_references_compared"] and not any(
                                    a["action"]=="append" for a in r["baseline_reference_updates"]))),
                            additional_yaw_accepts_with_gallery_append=[r["event_index"] for r in reference
                                if r["stage"]==STAGES["B"] and r["baseline_outcome"]=="abstain"
                                and r["candidate_outcome"]=="accepted_correct" and r["candidate_appearance_references_compared"]])

    args.output_dir.mkdir(parents=True)
    for name, data in (("stage_switch_matrix",out["matrix"]),("state_divergence",changes_rows),
                       ("lost_segments",lost_rows),("short_reentry_comparison",short_rows),
                       ("reference_update_diff",reference_rows),("gallery_probes",gallery_frames)):
        write_csv(args.output_dir/f"{name}.csv",data)
    write_lines(args.output_dir/"safety_mismatches.jsonl",out["safety"])
    for name,data in (("first_divergence",first),("stage_switch_witnesses",out["witnesses"]),("summary",dict(
        event_count=len(rows),boundaries=boundaries,runs=out["runs"],milestones=milestones,audit=audits,
        safety_mismatches=len(out["safety"]),capture=str(args.capture),snapshot_sha256=hashlib.sha256(snapshot.read_bytes()).hexdigest()))):
        (args.output_dir/f"{name}.json").write_text(json.dumps(json.loads(serialize(data)),indent=2)+"\n")
    print(f"Wrote regression evidence with {len(out['safety'])} identity safety mismatches",flush=True)


if __name__=="__main__":
    main()
