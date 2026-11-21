"""Audit evaluation SHADOW routing and compare independent runtime inputs."""
import argparse
from bisect import bisect_right
from collections import Counter
import json
from pathlib import Path

from analyze_matched_provisional import native_capture, totals, timeline, F, G
from diagnose_target_continuity_regressions import location, write_csv
from replay_target_continuity import write_lines

MODES=("OFF","SHADOW","ON")


def analyze_run(manifest):
    run=Path(manifest["run"])
    records,mismatches,safety=native_capture(run)
    audit_failures=[]
    state_audits=0
    with (run/"guard_trace.jsonl").open() as f:
        for row,line in zip(records,f,strict=True):
            raw=json.loads(line)
            candidate=raw.get("provisional_candidate")
            audit=raw.get("provisional_state_audit")
            row["mode"]=raw["evaluation_mode"]
            row["provisional_eligible"]=candidate is not None
            row["provisional_record"]=candidate
            row["provisional_actor"]=raw.get("provisional_candidate_actor") if candidate else None
            row["provisional_used_for_gimbal"]=raw["provisional_used_for_gimbal"]
            row["state_equal_during_predicate"]=audit["state_equal"] if audit else None
            state_audits += int(audit is not None)
            if audit and not audit["state_equal"]:
                audit_failures.append(dict(event=row["event_index"],field="predicate_state_mutation"))
            if row["mode"] in ("OFF","SHADOW") and (row["provisional"] or row["provisional_used_for_gimbal"]):
                audit_failures.append(dict(event=row["event_index"],field="forbidden_gimbal_route"))
            if candidate and row["provisional_actor"]!="person_a":
                safety.append(dict(event=row["event_index"],time=row["source_time"],type="shadow_or_on_candidate",
                                   actor=row["provisional_actor"]))
    # On a native abstention SHADOW cannot change the node's stored gimbal command.
    for before,now in zip(records,records[1:]):
        if now["mode"]=="SHADOW" and now["provisional_eligible"]:
            if now["trusted"] or now["gimbal_command"]!=before["gimbal_command"]:
                audit_failures.append(dict(event=now["event_index"],field="shadow_command_changed"))
    stats=totals(records)
    stats["eligible"]=sum(r["provisional_eligible"] for r in records)
    stats["used_for_gimbal"]=sum(r["provisional_used_for_gimbal"] for r in records)
    stats["eligible_actor_counts"]=dict(Counter(r["provisional_actor"] for r in records if r["provisional_eligible"]))
    stages={}
    for stage in dict.fromkeys(r["stage"] for r in records):
        subset=[r for r in records if r["stage"]==stage]
        stages[stage]=totals(subset)|dict(
            eligible=sum(r["provisional_eligible"] for r in subset),
            used_for_gimbal=sum(r["provisional_used_for_gimbal"] for r in subset),
            eligible_actor_counts=dict(Counter(r["provisional_actor"] for r in subset if r["provisional_eligible"])))
    return records,dict(status="COMPLETED",provenance=manifest,enrollment=location(records[0]),
                        total=stats,stages=stages,short=timeline(records,F),long=timeline(records,G),
                        native_replay_mismatch_events=mismatches,safety_events=safety,
                        routing_and_state_audit_failures=audit_failures, state_audits_checked=state_audits)


def compare(left,right,a,b):
    times=[r["source_time"] for r in a]
    pairs=[]
    for row in b:
        j=bisect_right(times,row["source_time"])
        choices=[k for k in (j-1,j) if 0<=k<len(a)]
        at=min(choices,key=lambda k:abs(a[k]["source_time"]-row["source_time"]))
        base=a[at]
        pair=dict(pair=left+"_"+right,source_time=row["source_time"],left_time=base["source_time"],
                  dt_s=row["source_time"]-base["source_time"],stage=row["stage"],
                  left_event=base["event_index"],right_event=row["event_index"])
        for label,frame in (("left",base),("right",row)):
            pair.update({label+"_"+k:frame[k] for k in
                ("gimbal_command","camera_yaw_logged_pose","bbox_A","center_x","center_y","width","height",
                 "raw_id_A","guard_reason","trusted","appearance","auxiliary","fresh_A","detection_A",
                 "provisional_eligible","provisional_used_for_gimbal")})
        pairs.append(pair)
    first={}
    for key in ("gimbal_command","camera_yaw_logged_pose","bbox_A","raw_id_A","guard_reason"):
        first[key]=next((r for r in pairs if abs(r["dt_s"])<=.05 and r["left_"+key]!=r["right_"+key]),None)
    first.update(left_start=location(a[0]),right_start=location(b[0]),
                 first_right_provisional=next((location(r) for r in b if r["provisional_eligible"]),None),
                 alignment="nearest source timestamp within 50 ms; no assertion of equal input")
    return pairs,first


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("--evidence",type=Path,required=True)
    parser.add_argument("--output",type=Path,required=True)
    args=parser.parse_args()
    if args.output.exists():
        raise SystemExit("Refusing to overwrite feedback evidence")
    data={};summaries={}
    for mode in MODES:
        path=args.evidence/f"{mode.lower()}_provenance.json"
        if not path.exists():
            summaries[mode]=dict(status="NOT RUN",reason="OFF/SHADOW equivalence gate pending")
        else:
            manifest=json.loads(path.read_text())
            data[mode],summaries[mode]=analyze_run(manifest)
            print(mode,summaries[mode]["enrollment"],summaries[mode]["total"],
                  "audit",summaries[mode]["routing_and_state_audit_failures"],flush=True)
    completed=[summaries[m]["provenance"]["provenance"] for m in data]
    assert all(p==completed[0] for p in completed)
    args.output.mkdir(parents=True)
    for mode in MODES:
        (args.output/f"{mode.lower()}_summary.json").write_text(json.dumps(summaries[mode],indent=2)+"\n")
    comparisons=[]
    for left,right in (("OFF","SHADOW"),("SHADOW","ON")):
        if left in data and right in data:
            pairs,first=compare(left,right,data[left],data[right])
            comparisons.extend(pairs)
        else:
            first=dict(status="NOT RUN",reason="ON awaits OFF/SHADOW equivalence gate")
        (args.output/f"first_divergence_{left.lower()}_{right.lower()}.json").write_text(json.dumps(first,indent=2)+"\n")
    write_csv(args.output/"pairwise_input_comparison.csv",comparisons)
    f=[dict(evaluation_mode=m,**r) for m,records in data.items() for r in records if r["stage"]==F]
    write_csv(args.output/"short_reentry_three_way.csv",f)
    write_lines(args.output/"audit_failures.jsonl",[
        dict(mode=m,**r) for m in data for r in summaries[m]["routing_and_state_audit_failures"]])
    print("Evidence complete",args.output,flush=True)


if __name__=="__main__":
    main()
