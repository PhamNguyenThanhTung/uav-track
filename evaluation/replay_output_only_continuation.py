"""Measure provisional continuation outputs against independent baseline guard state."""

import argparse
from collections import deque
from dataclasses import is_dataclass
from enum import Enum
import hashlib
import json
import math
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from diagnose_target_continuity_regressions import F_RETURN, input_evidence, location, write_csv
from replay_target_continuity import (
    STAGES, add_duration_contributions, capture_inputs, replay, same_diagnostics,
    score_output, serialize, summarize, verify_baseline, write_lines,
)

PROVISIONAL = "provisional_same_id_continuation"
BASELINE = "Baseline"
OLD = "B old"
FULL = "O1"
C_ONLY = "O1 C only"
YAW_TO_F = "O1 yaw through F"
F_ONLY = "O1 F only"


def within_motion(candidate):
    return (candidate.motion_valid and math.isfinite(candidate.motion_error)
            and math.isfinite(candidate.motion_limit) and candidate.motion_error <= candidate.motion_limit)


def provisional(manager):
    """Return an immutable output proposal after a native continuation rejection."""
    debug = manager.last_debug
    before = debug["before"]
    track_id = before["tracker_id"]
    if (debug["reason"] != "no_candidate_passes_gates"
            or before["status"] not in ("TRACKING", "UNCERTAIN")
            or before["overlap_unresolved"] or manager._overlap_unresolved
            or manager._state.bbox is not None or track_id not in manager._t2b.fresh):
        return None
    candidates = manager._debug_candidates
    matching = [c for c in candidates if c.track_id == track_id]
    if len(matching) != 1:
        return None
    target = matching[0]
    min_appearance = manager.min_appearance_similarity
    min_auxiliary = manager.min_auxiliary_similarity
    if not (target.feature is not None and target.clean_crop and not target.ambiguous_crop
            and not target.truncated_crop and within_motion(target)
            and math.isfinite(target.appearance) and target.appearance != -1.
            and target.appearance < min_appearance
            and target.auxiliary_similarity >= min_auxiliary):
        return None
    if any(c is not target and c.feature is not None and c.auxiliary_similarity >= min_auxiliary
           and (c.appearance >= min_appearance or within_motion(c)) for c in candidates):
        return None
    return track_id, tuple(target.bbox)


def canonical(value):
    if isinstance(value, Enum):
        return canonical(value.value)
    if isinstance(value, (np.ndarray, np.generic)):
        return {"dtype": value.dtype.str, "shape": value.shape,
                "bytes": hashlib.sha256(value.tobytes()).hexdigest()}
    if isinstance(value, float):
        return {"float": value.hex()}
    if value is None or isinstance(value, (bool, int, str)):
        return value
    if isinstance(value, dict):
        return {k:canonical(v) for k,v in value.items()}
    if isinstance(value, deque):
        return {"maxlen":value.maxlen, "items":[canonical(x) for x in value],
                "attributes":canonical(getattr(value, "__dict__", {}))}
    if isinstance(value, (list, tuple)):
        return {type(value).__name__:[canonical(x) for x in value]}
    if is_dataclass(value) or isinstance(value, SimpleNamespace):
        return canonical(vars(value))
    raise TypeError(f"State audit cannot encode {type(value).__name__}")


def digest(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, separators=(",",":"), allow_nan=False).encode()).hexdigest()


def state_fingerprints(manager):
    # The evaluator attachment is outside the guard. All manager fields and TargetState leaves are checked.
    fields = {k:v for k,v in vars(manager).items() if k not in ("_state","_t2b")}
    fields.update({f"_state.{k}":v for k,v in vars(manager._state).items()})
    return {k:digest(canonical(v)) for k,v in fields.items()}


def changed_fields(baseline, candidate):
    return {k:[baseline.get(k),candidate.get(k)] for k in sorted(baseline.keys() | candidate.keys())
            if baseline.get(k) != candidate.get(k)}


class OutputReplay:
    def __init__(self, raw_rows, active=None, baseline_fields=None):
        self.raw_rows = raw_rows
        self.active = active
        self.baseline_fields = baseline_fields
        self.fields = []
        self.audit = []
        self.proposals = {}
        self.last_gallery = self.last_geometry = self.anchor_source = None
        self.previous_gallery_hash = None

    def observe(self, index, manager, row):
        before = state_fingerprints(manager)
        active = self.active is not None and self.active(index)
        proposal = provisional(manager) if active else None
        after = state_fingerprints(manager) if active else before
        if proposal is not None:
            raw_id,bbox = proposal
            scored = score_output(self.raw_rows[index-1],SimpleNamespace(tracker_id=raw_id,bbox=bbox))
            self.proposals[index] = dict(raw_id=raw_id,bbox=bbox,reason=PROVISIONAL,**scored)
        if self.baseline_fields is None:
            self.fields.append(after)
        else:
            expected = self.baseline_fields[index-1]
            self.audit.append(dict(
                **location(row), active=active, provisional_output=proposal is not None,
                as_if_bbox=proposal[1] if proposal else None, as_if_raw_id=proposal[0] if proposal else None,
                baseline_sha256=digest(expected), before_proposal_sha256=digest(before),
                after_proposal_sha256=digest(after), equal=expected==before==after,
                differences_vs_baseline=changed_fields(expected,after),
                differences_during_proposal=changed_fields(before,after),
                field_count=len(after)))
        gallery_hash = digest(canonical(tuple(manager._references)))
        gallery_before, geometry_before = self.last_gallery, self.last_geometry
        for update in row["reference_updates"]:
            if update["action"]=="enrollment":
                self.anchor_source = index
            elif update["action"]=="append":
                self.last_gallery = index
            elif update["action"]=="clear":
                self.last_gallery = None
        if manager._anchor_feature is None:
            self.anchor_source = None
        if row["history_append"]:
            self.last_geometry = index
        row["reference_evidence"] = dict(
            last_gallery_append_before=gallery_before, last_gallery_append_after=self.last_gallery,
            gallery_count=len(manager._references), gallery_sha_before=self.previous_gallery_hash,
            gallery_sha_after=gallery_hash, appearance_anchor_sha=after["_anchor_feature"],
            auxiliary_anchor_sha=after["_auxiliary_anchor"], anchor_update_event=self.anchor_source,
            gallery_changes=row["reference_updates"], last_geometry_append_before=geometry_before,
            last_geometry_append_after=self.last_geometry, history_sha=after["_history"],
            history_times=[t for t,_ in manager._history], native_last_seen=manager.last_track_seen_time,
            overlap_after=manager._overlap_unresolved)
        self.previous_gallery_hash = gallery_hash

    def scored_outputs(self, native):
        result = []
        for row in native:
            proposal = self.proposals.get(row["event_index"])
            scored = row.copy()
            scored["native_outcome"] = row["outcome"]
            scored["native_bbox"] = row["bbox"]
            scored["native_raw_id"] = row["raw_id"]
            scored["output_reason"] = row["guard_reason"]
            if proposal is not None:
                scored.update(proposal)
                scored["output_reason"] = scored.pop("reason")
            scored["provisional_output"] = proposal is not None
            result.append(scored)
        add_duration_contributions(result)
        return result


def prior_parity(path, records):
    with path.open() as stream:
        for line,row in zip(stream,records,strict=True):
            old = json.loads(line)
            selected = {k:row[k] for k in old}
            if not same_diagnostics(json.loads(serialize(selected)),old):
                raise ValueError(f"Prior T2B replay differs at {path.parent.name} event {row['event_index']}")


def recovery_strength(row):
    if row["guard_reason"] == "pending_reacquisition_confirmation":
        return row["candidate_A_raw_id"] is not None and row["pending_after"]["raw_id"] == row["candidate_A_raw_id"]
    return row["guard_reason"] == "reacquired_enrolled_identity" and row["native_outcome"]=="accepted_correct"


OUTPUT_FIELDS = (
    "native_outcome","native_bbox","native_raw_id","outcome","bbox","raw_id","actor","provisional_output",
    "guard_reason","output_reason","before_status","after_status","candidate_A_raw_id","appearance_A",
    "auxiliary_A","motion_valid_A","motion_error_A","motion_limit_A","motion_reason_A","clean_crop_A",
    "ambiguous_crop_A","truncated_crop_A","pending_before","pending_after","reference_evidence",
)


def comparison(raw_rows, results, modes, stage):
    records = []
    milestones = {m:{} for m in modes}
    for j,raw in enumerate(raw_rows):
        if raw["stage"] != STAGES[stage]:
            continue
        at = results[BASELINE][j]
        source = input_evidence(raw)
        row = location(at) | source
        for mode in modes:
            frame = results[mode][j]
            row.update({f"{mode}_{k}":frame[k] for k in OUTPUT_FIELDS})
            if stage=="F" and j+1>=F_RETURN:
                checkpoints = {
                    "first_visible":source["visibility_proxy"] is True,
                    "first_detection":source["detection_A"]=="yes",
                    "first_fresh":bool(source["fresh_A"]),
                    "first_clean":bool(frame["clean_crop_A"] and not frame["ambiguous_crop_A"]),
                    "first_clean_strong_recovery":recovery_strength(frame),
                    "first_recovery_pending":frame["guard_reason"]=="pending_reacquisition_confirmation",
                    "first_native_accept":frame["native_outcome"]=="accepted_correct",
                    "first_output":frame["outcome"]=="accepted_correct",
                }
                for key,met in checkpoints.items():
                    if met:
                        milestones[mode].setdefault(key,location(at)|dict(
                            raw_A=frame["candidate_A_raw_id"],appearance_A=frame["appearance_A"],
                            after_status=frame["after_status"],pending=frame["pending_after"],
                            guard_reason=frame["guard_reason"],output_reason=frame["output_reason"]))
        records.append(row)
    return records,milestones


def matrix(summaries, native_summaries, audits):
    def table(s,n,audit):
        total = s["total"]
        stages = s["stages"]
        return {
            "total accepted correct":total["accepted_correct"],
            "wrong accepted":total["wrong"], "unknown accepted":total["unknown"],
            "yaw accepted":stages[STAGES["B"]]["accepted_correct"],
            "yaw visible interruption s":stages[STAGES["B"]]["visible_interruption_s"],
            "static accepted":stages[STAGES["A"]]["accepted_correct"],
            "crossing accepted":stages[STAGES["C"]]["accepted_correct"],
            "occlusion accepted":stages[STAGES["D"]]["accepted_correct"],
            "repeated crossing accepted":stages[STAGES["E"]]["accepted_correct"],
            "short stage F accepted":stages[STAGES["F"]]["accepted_correct"],
            "long stage G accepted":stages[STAGES["G"]]["accepted_correct"],
            "short re-entry accepted":s["short_reentry"]["accepted_correct"],
            "short re-entry native accepted":n["short_reentry"]["accepted_correct"],
            "long re-entry accepted":s["long_reentry"]["accepted_correct"],
            "long re-entry native accepted":n["long_reentry"]["accepted_correct"],
            "first short re-entry accept event":s["short_reentry"]["first_accepted_event"],
            "first long re-entry accept event":s["long_reentry"]["first_accepted_event"],
            "LOST duration s":total["lost_duration_s"],
            "visible interruption s":total["visible_interruption_s"],
            "LOST to TRACKING":total["lost_to_tracking"],
            "non-parity events":sum(not x["equal"] for x in audit) if audit is not None else "",
        }
    columns = {name:table(summary,native_summaries[name],audits.get(name)) for name,summary in summaries.items()}
    return [dict(metric=k, **{n:t[k] for n,t in columns.items() if n in (BASELINE,OLD,FULL)},
                 O2="NOT RUN", **{n:t[k] for n,t in columns.items() if n not in (BASELINE,OLD,FULL)})
            for k in columns[BASELINE]]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--capture",type=Path,required=True)
    parser.add_argument("--output-dir",type=Path,required=True)
    args=parser.parse_args()
    if args.output_dir.exists():
        raise SystemExit("Refusing to overwrite output-only continuation evidence")
    raw,attribution = capture_inputs(args.capture)
    snapshot = args.capture/"target_identity_snapshot.py"
    previous = args.capture/"t2b"
    stages = {letter:next(i for i,r in enumerate(raw,1) if r["stage"]==stage)
              for letter,stage in STAGES.items()}
    schedules={
        FULL:lambda i: True,
        C_ONLY:lambda i: stages["C"]<=i<stages["D"],
        YAW_TO_F:lambda i: stages["B"]<=i<stages["G"],
        F_ONLY:lambda i: stages["F"]<=i<stages["G"],
    }
    observers, results, summaries, native_summaries, audits, trace_mismatches = {},{},{},{},{},{}
    for name in (BASELINE, OLD, *schedules):
        observer = OutputReplay(raw,schedules.get(name),observers[BASELINE].fields if name in schedules else None)
        observers[name] = observer
        native, parity = replay(raw,attribution,snapshot,"B" if name==OLD else "Baseline",observe=observer.observe)
        native_summaries[name] = summarize(native)
        if name != OLD:
            trace_mismatches[name] = parity
        if name==BASELINE:
            verify_baseline(native,parity,native_summaries[name],args.capture)
            prior_parity(previous/"Baseline"/"frames.jsonl",native)
        elif name==OLD:
            prior_parity(previous/"B"/"frames.jsonl",native)
        else:
            audits[name] = observer.audit
        results[name]=observer.scored_outputs(native)
        summaries[name]=summarize(results[name])
        total=summaries[name]["total"]
        print(f"{name}: {len(observer.proposals)} provisional, yaw "
              f"{summaries[name]['stages'][STAGES['B']]['accepted_correct']}/117, "
              f"short {summaries[name]['short_reentry']['accepted_correct']}, "
              f"wrong {total['wrong']}, unknown {total['unknown']}, "
              f"non-parity {sum(not v['equal'] for v in observer.audit)}",flush=True)
    crossing,_ = comparison(raw,results,(BASELINE,OLD,FULL,C_ONLY),"C")
    short,milestones = comparison(raw,results,(BASELINE,OLD,FULL,YAW_TO_F,F_ONLY),"F")
    mismatches=[dict(run=name,**r) for name,frames in results.items() for r in frames
                if r["outcome"] in ("accepted_wrong","accepted_unknown")]
    gallery=[dict(run=name,**location(r),provisional_output=r["provisional_output"],
                  appearance_A=r["appearance_A"],guard_reason=r["guard_reason"],**r["reference_evidence"])
             for name,frames in results.items() for r in frames]
    args.output_dir.mkdir(parents=True)
    for filename,data in (("output_only_matrix",matrix(summaries,native_summaries,audits)),
                          ("state_parity",[dict(run=name,**r) for name,audit in audits.items() for r in audit]),
                          ("gallery_reference_timeline",gallery),
                          ("crossing_comparison",crossing),("short_reentry_output_only",short)):
        write_csv(args.output_dir/f"{filename}.csv",data)
    write_lines(args.output_dir/"safety_mismatches.jsonl",mismatches)
    data=dict(capture=str(args.capture),events=len(raw),stage_boundaries=stages,state_fields=sorted(observers[BASELINE].fields[0]),
              summaries=summaries,native=native_summaries,milestones=milestones,
              proposal_events={name:list(observers[name].proposals) for name in schedules},
              state_mismatches={name:sum(not r["equal"] for r in audit) for name,audit in audits.items()},
              native_capture_mismatch_events=trace_mismatches,
              snapshot_sha256=hashlib.sha256(snapshot.read_bytes()).hexdigest(),o2="NOT RUN")
    (args.output_dir/"summary.json").write_text(json.dumps(data,indent=2,allow_nan=False)+"\n")


if __name__=="__main__":
    main()
