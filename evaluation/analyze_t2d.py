"""Compare canonical OFF repetitions without changing gates after capture."""
import argparse
import csv
from collections import Counter
from itertools import combinations
import json
import math
from pathlib import Path

from analyze_matched_provisional import native_capture,totals
from diagnose_target_continuity_regressions import write_csv
from scenario_contract import STAGES,FRAME_TOLERANCE,nearest_index,first_difference


def distance(a,b):
    return math.sqrt(sum((x-y)**2 for x,y in zip(a,b)))


def angle(a,b):
    dot=abs(sum(x*y for x,y in zip(a,b)))
    return 2*math.acos(min(1.,dot))


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("--evidence",type=Path,required=True)
    parser.add_argument("--output",type=Path,required=True)
    args=parser.parse_args()
    if args.output.exists():
        raise SystemExit("Refusing to overwrite T2D analysis")
    args.output.mkdir(parents=True)
    runs={};provenance={};startup=[];stages=[];poses={};gates=[]
    for number in (1,2,3):
        name=f"OFF-{number}"
        manifest=json.loads((args.evidence/f"off{number}_provenance.json").read_text())
        path=Path(manifest["run"]);provenance[name]=manifest
        records,mismatch,safety=native_capture(path)
        runs[name]=records
        events=[json.loads(x) for x in (path/"startup_events.jsonl").read_text().splitlines()]
        measured_candidate=next((r for r in records if r["fresh_A"] and r["bbox_A"] is not None),None)
        if measured_candidate:
            events.append(dict(event="first_enrollment_candidate",wall_ns=None,sim=measured_candidate["source_time"],
                               provenance="guard trace",bbox=measured_candidate["bbox_A"]))
        measured_enrollment=next((r for r in records if r["trusted"] and r["trusted_actor"]=="person_a"),None)
        if measured_enrollment:
            events.append(dict(event="enrollment_complete",wall_ns=None,sim=measured_enrollment["source_time"],
                               provenance="guard trace and actor label"))
        events.append(dict(event="hover_ready",wall_ns=None,sim=None,
                           provenance="launcher confirmed three altitude samples before lateral handoff; exact timestamp unknown"))
        startup.extend(dict(run=name,scenario_relative_sim=(x["sim"]-40 if isinstance(x.get("sim"),(int,float)) else None),**x) for x in events)
        planned=json.loads((path/"stage_contract.json").read_text())
        stages.extend(dict(run=name,scenario_relative_planned=x["planned"]-40,**x) for x in planned)
        poses[name]=[json.loads(x) for x in (path/"world_snapshots.jsonl").read_text().splitlines()]
        gates.append(dict(run=name,frames=len(records),enrollment=records[0]["source_time"],
                          first_actor=records[0]["actor"] if "actor" in records[0] else records[0]["trusted_actor"],
                          native_replay_mismatches=mismatch,safety_events=safety,
                          readiness_before_deadline=any(x["event"]=="camera_three_stable_frames"
                              and x["sim"]<39 for x in events),
                          enrollment_in_window=40<=records[0]["source_time"]<42,
                          source_step_counts=dict(Counter(
                              round(b["source_time"]-a["source_time"],3) for a,b in zip(records,records[1:]))),
                          stage_order=[x["stage"] for x in planned],
                          stage_time_gate=all(x["within_tolerance"] for x in planned),
                          all_stages=len(planned)==len(STAGES),exit_code=manifest["exit_code"],
                          cleanup_pass="exit_status=0" in manifest["cleanup"] and not manifest["alive"],
                          native_metrics=totals(records)))
    first={};actor_rows=[];camera=[];native=[];initial_failures=[];actor_failures=[]
    for left,right in combinations(runs,2):
        a,b=runs[left],runs[right];label=left+"_"+right
        pair={}
        for planned,_ in ((39.,"readiness"),*STAGES):
            pa=next((r for r in poses[left] if r["planned"]==planned),None)
            pb=next((r for r in poses[right] if r["planned"]==planned),None)
            for entity in ("person_a","person_b","person_c","custom_x500_gimbal_down","camera_link","gimbal_yaw_link"):
                ea=pa["entities"].get(entity) if pa else None
                eb=pb["entities"].get(entity) if pb else None
                measured=bool(ea and eb and (not entity.startswith("person_") or
                    (ea.get("world_pose_component") and eb.get("world_pose_component"))))
                d=distance(ea["position"],eb["position"]) if measured else None
                q=angle(ea["quaternion_wxyz"],eb["quaternion_wxyz"]) if measured else None
                actor=entity.startswith("person_")
                sample_time=bool(pa and pb and abs(pa["actual"]-planned)<=.0040001 and abs(pb["actual"]-planned)<=.0040001)
                record=dict(pair=label,planned=planned,scenario_relative_planned=planned-40,entity=entity,
                            left_actual=pa["actual"] if pa else None,right_actual=pb["actual"] if pb else None,
                            left_pose=ea,right_pose=eb,position_delta_m=d,angle_delta_rad=q,
                            sample_time_gate=sample_time,
                            pose_gate=measured and sample_time and d<=(.01 if actor else .02) and q<=.01)
                actor_rows.append(record)
                if actor and not record["pose_gate"]:
                    actor_failures.append(record)
                if planned in (39.,40.) and not actor and not record["pose_gate"]:
                    initial_failures.append(record)
                if measured and (d>(.01 if actor else .02) or q>.01):
                    key="first_actor_pose" if actor else "first_uav_pose" if entity=="custom_x500_gimbal_down" else "first_camera_pose"
                    pair.setdefault(key,record)
        aligned=[];times=[r["source_time"] for r in a]
        for row in b:
            j=nearest_index(times,row["source_time"])
            if j is not None:
                aligned.append((a[j],row))
        for key in ("bbox_A","detection_A","raw_id_A","guard_reason"):
            result=first_difference(
                [dict(time=r["source_time"]-40,event_index=r["event_index"],value=r[key]) for r in a],
                [dict(time=r["source_time"]-40,event_index=r["event_index"],value=r[key]) for r in b],
                "value")
            pair["first_"+key]=result
        first[label]=pair
        for stage in dict.fromkeys(r["stage"] for r in b):
            sub=[(x,y) for x,y in aligned if x["stage"]==stage and y["stage"]==stage]
            ac=sum(r["stage"]==stage for r in a);bc=sum(r["stage"]==stage for r in b)
            camera.append(dict(pair=label,stage=stage,metric="stamp_MAE_s",
                value=sum(abs(x["source_time"]-y["source_time"]) for x,y in sub)/len(sub) if sub else None,
                paired=len(sub),left_frames=ac,right_frames=bc))
            camera.append(dict(pair=label,stage=stage,metric="frame_count_delta",
                value=bc-ac,paired=len(sub),left_frames=ac,right_frames=bc))
            for field in ("center_x","center_y","width","height","appearance","auxiliary"):
                delta=[abs(x[field]-y[field]) for x,y in sub if x[field] is not None and y[field] is not None]
                camera.append(dict(pair=label,stage=stage,metric=field+"_MAE",value=sum(delta)/len(delta) if delta else None,
                                   paired=len(delta),left_frames=ac,right_frames=bc))
            for field in ("raw_id_A","detection_A","fresh_A","visibility_proxy"):
                camera.append(dict(pair=label,stage=stage,metric=field+"_agreement",
                                   value=sum(x[field]==y[field] for x,y in sub)/len(sub) if sub else None,
                                   paired=len(sub),left_frames=ac,right_frames=bc))
            native.append(dict(pair=label,stage=stage,paired=len(sub),
                               left_accepted=sum(r["trusted"] for r in a if r["stage"]==stage),
                               right_accepted=sum(r["trusted"] for r in b if r["stage"]==stage),
                               left_transitions=sum(r["before_status"]!=r["after_status"] for r in a if r["stage"]==stage),
                               right_transitions=sum(r["before_status"]!=r["after_status"] for r in b if r["stage"]==stage),
                               reason_agreement=sum(x["guard_reason"]==y["guard_reason"] for x,y in sub)/len(sub) if sub else None,
                               status_agreement=sum(x["after_status"]==y["after_status"] for x,y in sub)/len(sub) if sub else None))
    enrollment_spread=max(r[0]["source_time"] for r in runs.values())-min(r[0]["source_time"] for r in runs.values())
    same_provenance=all(x["provenance"]==next(iter(provenance.values()))["provenance"] for x in provenance.values())
    # Identify the earliest observed physical difference before any tracker input.
    layer="PX4/UAV" if any(x["entity"]=="custom_x500_gimbal_down" for x in initial_failures) else "CAMERA/GIMBAL" if initial_failures else "WORLD/ACTOR" if actor_failures else "UNKNOWN"
    hard=(same_provenance and enrollment_spread<=FRAME_TOLERANCE and not initial_failures and not actor_failures
          and all(r["stage_time_gate"] and r["all_stages"] and r["cleanup_pass"] and r["exit_code"]==0
                  and r["readiness_before_deadline"] and r["enrollment_in_window"] and r["first_actor"]=="person_a"
                  and not r["native_replay_mismatches"] for r in gates))
    summary=dict(contract="plans/evidence/target-continuity/t2d/contract.md",runs=gates,
                 same_provenance=same_provenance,enrollment_spread=enrollment_spread,
                 actor_failures=actor_failures,initial_pose_failures=initial_failures,
                 hard_gates_pass=hard,first_nondeterministic_layer=layer,
                 shadow="NOT RUN; OFF reproducibility gate not passed" if not hard else "GATE OPEN",
                 verdict="T2D PARTIAL — FIRST NONDETERMINISTIC LAYER IDENTIFIED" if not hard and layer!="UNKNOWN"
                         else "T2D BLOCKED" if not hard else "PENDING SHADOW")
    write_csv(args.output/"startup_timeline.csv",[{k:r.get(k) for k in sorted({k for r in startup for k in r})} for r in startup])
    write_csv(args.output/"stage_timeline.csv",stages)
    write_csv(args.output/"actor_pose_comparison.csv",actor_rows)
    write_csv(args.output/"camera_input_comparison.csv",camera)
    write_csv(args.output/"native_output_comparison.csv",native)
    for filename,value in (("first_divergence",first),("reproducibility_summary",summary),("run_provenance",provenance)):
        (args.output/f"{filename}.json").write_text(json.dumps(value,indent=2)+"\n")
    print(summary["verdict"],"layer",layer,"enrollment spread",enrollment_spread,flush=True)


if __name__=="__main__":
    main()
