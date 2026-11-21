"""Compare matched configurations with independent native replay and source-time joins."""
import argparse
from bisect import bisect_right
from collections import Counter
import csv
import hashlib
import itertools
import json
import math
from pathlib import Path
import re

import numpy as np

from replay_target_reacquisition import load_manager
from replay_target_continuity import same_diagnostics, add_duration_contributions
from diagnose_target_continuity_regressions import write_csv, input_evidence, location

F = "F_short_exit_reentry"
G = "G_long_exit_reentry"


def poses(path):
    result=[]
    sec=ns=0
    block=[]
    depth=0
    with path.open() as stream:
        for line in stream:
            if not block:
                if line.strip() == "header {":
                    sec = ns = 0
                if line.strip().startswith("sec:"):
                    sec=int(line.split(":")[1])
                elif line.strip().startswith("nsec:"):
                    ns=int(line.split(":")[1])
                if line.strip()=="pose {":
                    block=[line]; depth=1
            else:
                block.append(line)
                depth+=line.count("{")-line.count("}")
                if depth==0:
                    text="".join(block)
                    if 'name: "camera_link"' in text:
                        orientation=re.search(r"orientation \{([^}]+)\}",text)
                        if orientation:
                            q={k:float(v) for k,v in re.findall(r"([xyzw]): ([\deE+.-]+)",orientation[1])}
                            x,y,z,w=(q.get(k,0.) for k in "xyzw")
                            result.append((sec+ns/1e9,math.atan2(2*(w*z+x*y),1-2*(y*y+z*z))))
                    block=[]
    return result


def native_capture(run):
    manager=load_manager(run/"target_identity_snapshot.py","matched_"+run.name)
    trajectory=poses(run/"actor_pose_trace.log")
    times=[x[0] for x in trajectory]
    records=[]
    mismatches=[]
    safety=[]
    for i,line in enumerate((run/"guard_trace.jsonl").open(),1):
        row=json.loads(line)
        old_pending=(manager._pending_tracker_id,manager._pending_switch_count,len(manager._pending_reacquisition_features))
        obs=[{k:v for k,v in o.items() if k not in ("actor_label","actor_fraction")} for o in row["observations"]]
        if row["kind"]=="camera":
            manager.update(obs,row["source_time"],row.get("detection_bboxes"),
                           camera_warp=np.array(row["camera_warp"]),image_size=row.get("image_size"))
            if not same_diagnostics(manager.last_debug,row["guard"]):
                mismatches.append(i)
        else:
            manager.mark_stream_stale(row["source_time"],camera_warp=np.array(row["camera_warp"]))
        pending=(manager._pending_tracker_id,manager._pending_switch_count,len(manager._pending_reacquisition_features))
        measured=input_evidence(row)
        fresh=[o for o in row["observations"] if o.get("time_since_update")==0 and o.get("actor_label")=="person_a"]
        a=next((c for c in row["guard"]["candidates"] if len(fresh)==1 and c["track_id"]==str(fresh[0]["track_id"])),{})
        box=a.get("bbox")
        detections=[b for b,label in zip(row.get("detection_bboxes") or [],row.get("detection_actor_labels") or [])
                    if label.get("actor_label")=="person_a"]
        at=bisect_right(times,row["source_time"])-1
        actual_yaw=trajectory[at][1] if at>=0 and row["source_time"]-times[at]<.15 else None
        native=row["guard"]["after"]["bbox"] is not None
        provisional=row.get("camera_target_kind")=="provisional"
        eligible=[c for c in row["guard"]["candidates"] if c["clean_crop"] and not c["ambiguous_crop"]
                  and c["confidence"]>=.6 and c["auxiliary_similarity"]>=.9]
        ranked=sorted(eligible,key=lambda c:c["appearance"]+.25*c["auxiliary_similarity"],reverse=True)
        strong=bool(a and ranked and a["track_id"]==ranked[0]["track_id"] and a["appearance"]>=.76
                    and (len(ranked)<2 or ranked[0]["appearance"]+.25*ranked[0]["auxiliary_similarity"]
                         -ranked[1]["appearance"]-.25*ranked[1]["auxiliary_similarity"]>=.05))
        hold=(row["guard"]["reason"]=="reacquisition_gates" and pending[1]>0 and pending[1]==old_pending[1])
        reset=old_pending[1]>0 and pending[1]==0 and not native
        record=dict(event_index=i,stamp_ns=row["stamp_ns"],source_time=row["source_time"],kind=row["kind"],
                    stage=row["stage"],source_time_valid=True,target_visible="visible" if measured["visibility_proxy"] else "not_visible",
                    **measured,detector_bbox_A=detections,raw_id_A=a.get("track_id"),bbox_A=box,
                    center_x=(box[0]+box[2])/2 if box else None,center_y=(box[1]+box[3])/2 if box else None,
                    width=box[2]-box[0] if box else None,height=box[3]-box[1] if box else None,
                    before_status=row["guard"]["before"]["status"],after_status=row["guard"]["after"]["status"],
                    guard_reason=row["guard"]["reason"],appearance=a.get("appearance"),auxiliary=a.get("auxiliary_similarity"),
                    motion_valid=a.get("motion_valid"),motion_error=a.get("motion_error"),motion_limit=a.get("motion_limit"),
                    clean_crop=a.get("clean_crop"),ambiguous_crop=a.get("ambiguous_crop"),strong=strong,
                    pending_before=old_pending,pending_after=pending,pending_runtime=row.get("pending_runtime","unknown"),
                    pending_hold=hold,pending_reset=reset,
                    trusted=native,provisional=provisional,
                    trusted_actor=row.get("accepted_actor") if native else None,
                    provisional_actor=row.get("camera_target_actor") if provisional else None,
                    outcome="accepted_correct" if native and row.get("accepted_actor")=="person_a" else "abstain",
                    camera_yaw_logged_pose=actual_yaw,
                    camera_yaw_coordinate_frame="Gazebo camera_link pose/info; parent/world frame unspecified",
                    gimbal_command=row.get("gimbal_command"),source_freshness=row.get("freshness_runtime","unknown"),
                    provisional_enabled=row.get("matched_provisional"))
        records.append(record)
        for key in ("trusted","provisional"):
            if record[key] and record[key+"_actor"]!="person_a":
                safety.append(dict(event=i,time=row["source_time"],type=key,actor=record[key+"_actor"]))
    add_duration_contributions(records)
    return records,mismatches,safety


def timeline(records, stage):
    subset=[r for r in records if r["stage"]==stage]
    visible=[]
    for status,group in itertools.groupby(subset,lambda r:r["visibility_proxy"] is True):
        seq=list(group)
        if status and seq[-1]["source_time"]-seq[0]["source_time"]>=.5:
            visible.append(seq)
    # The final sustained visible block after the scenario exit is the return window.
    returned=visible[-1] if visible else []
    start=returned[0]["event_index"] if returned else None
    post=[r for r in subset if start is not None and r["event_index"]>=start]
    tests=dict(visible=lambda r:True,detection=lambda r:r["detection_A"]=="yes",fresh=lambda r:r["fresh_A"]>0,
               clean=lambda r:r["clean_crop"] is True and r["ambiguous_crop"] is False,
               strong=lambda r:r["strong"],pending=lambda r:r["pending_after"][1]>0,
               trusted=lambda r:r["trusted"])
    milestones={k:next((location(r) for r in post if predicate(r)),None) for k,predicate in tests.items()}
    accept=milestones["trusted"]
    delays={k:round(accept["source_time"]-milestones[k]["source_time"],6) if accept and milestones[k] else None
            for k in ("visible","detection","fresh","clean","strong")}
    return dict(milestones=milestones,delays_to_trusted_s=delays,
                end_of_stage=subset[-1]["source_time"] if subset else None,
                trusted_after_return=sum(r["trusted"] for r in post),provisional_after_return=sum(r["provisional"] for r in post))


def totals(records):
    return dict(frames=len(records),visible_A=sum(r["visibility_proxy"] is True for r in records),
                detection_A=sum(r["detection_A"]=="yes" for r in records),
                fresh_A=sum(r["fresh_A"]>0 for r in records),clean_A=sum(r["clean_crop"] is True for r in records),
                raw_ID_sequence=[k for k,_ in itertools.groupby(r["raw_id_A"] for r in records if r["raw_id_A"])],
                trusted=sum(r["trusted"] for r in records),provisional=sum(r["provisional"] for r in records),
                lost_duration=sum(r["lost_duration_contribution_s"] for r in records),
                visible_interruption=sum(r["visible_interruption_duration_contribution_s"] for r in records),
                trusted_safety=dict(Counter(r["trusted_actor"] for r in records if r["trusted"])),
                provisional_safety=dict(Counter(r["provisional_actor"] for r in records if r["provisional"])))


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument("--evidence",type=Path,required=True)
    parser.add_argument("--output",type=Path,required=True)
    args=parser.parse_args()
    args.output.mkdir(parents=True,exist_ok=False)
    manifests={k:json.loads((args.evidence/f"{k.lower()}_provenance.json").read_text()) for k in ("CONTROL","CANDIDATE")}
    assert manifests["CONTROL"]["provenance"]==manifests["CANDIDATE"]["provenance"]
    data={};summary={}
    for label,manifest in manifests.items():
        run=Path(manifest["run"])
        records,mismatches,safety=native_capture(run)
        data[label]=records
        summary[label]=dict(run=str(run),native_replay_mismatches=mismatches,safety_events=safety,
                            total=totals(records),stages={stage:totals([r for r in records if r["stage"]==stage])
                                for stage in dict.fromkeys(r["stage"] for r in records)},
                            short=timeline(records,F),long=timeline(records,G),provenance=manifest)
        write_csv(args.output/f"short_reentry_{label.lower()}.csv",[r for r in records if r["stage"]==F])
    control,candidate=data["CONTROL"],data["CANDIDATE"]
    times=[r["source_time"] for r in control]
    comparison=[]
    for r in candidate:
        j=bisect_right(times,r["source_time"])
        choices=[i for i in (j-1,j) if 0<=i<len(control)]
        nearest=min(choices,key=lambda i:abs(control[i]["source_time"]-r["source_time"]))
        b=control[nearest]
        comparison.append(dict(candidate_event=r["event_index"],control_event=b["event_index"],
            source_time=r["source_time"],control_source_time=b["source_time"],dt=r["source_time"]-b["source_time"],
            stage=r["stage"],**{f"{label}_{k}":x[k] for label,x in (("control",b),("candidate",r))
             for k in ("provisional","trusted","gimbal_command","camera_yaw_logged_pose","bbox_A","center_x","center_y",
                       "width","height","raw_id_A","appearance","auxiliary","guard_reason","fresh_A","detection_A")}))
    write_csv(args.output/"gimbal_camera_feedback.csv",comparison)
    input_rows=[]
    for stage in dict.fromkeys(r["stage"] for r in candidate):
        for field in ("visible_A","detection_A","fresh_A","clean_A","raw_ID_sequence"):
            input_rows.append(dict(stage=stage,metric=field,**{k:summary[k]["stages"][stage][field] for k in summary}))
        for channel in ("command_yaw","pose_yaw"):
            variations={}
            for label,series in data.items():
                segment=[r for r in series if r["stage"]==stage]
                values=([r["gimbal_command"][0] for r in segment if r["gimbal_command"]]
                        if channel=="command_yaw" else
                        [r["camera_yaw_logged_pose"] for r in segment if r["camera_yaw_logged_pose"] is not None])
                variations[label]=sum(abs(math.atan2(math.sin(b-a),math.cos(b-a))) for a,b in zip(values,values[1:])) if values else "unknown"
            input_rows.append(dict(stage=stage,metric=channel+"_cumulative_absolute_change_rad",**variations))
        pairs=[r for r in comparison if r["stage"]==stage and abs(r["dt"])<=.05]
        for key in ("center_x","center_y","width","height","appearance","auxiliary","camera_yaw_logged_pose"):
            diffs=[abs(r["candidate_"+key]-r["control_"+key]) for r in pairs
                   if r["candidate_"+key] is not None and r["control_"+key] is not None]
            input_rows.append(dict(stage=stage,metric=key+"_mean_abs_difference",CONTROL="",
                                  CANDIDATE=sum(diffs)/len(diffs) if diffs else "unknown"))
    write_csv(args.output/"input_comparison.csv",input_rows)
    first_provisional=next((r for r in candidate if r["provisional"]),None)
    divergence=dict(first_candidate_provisional=first_provisional,
                    alignment="nearest source time; causal ordering is observational, inputs are not identical",
                    first_sample_each={k:location(v[0]) for k,v in data.items()})
    for field in ("gimbal_command","camera_yaw_logged_pose","bbox_A","raw_id_A","guard_reason"):
        divergence["first_"+field+"_difference"]=next((r for r in comparison
            if abs(r["dt"])<=.05 and r["candidate_"+field]!=r["control_"+field]),None)
        divergence["first_"+field+"_difference_after_provisional"]=next((r for r in comparison
            if first_provisional and r["source_time"]>=first_provisional["source_time"]
            and abs(r["dt"])<=.05 and r["candidate_"+field]!=r["control_"+field]),None)
    divergence["first_candidate_provisional_with_command_change"]=next((
        dict(event_index=r["event_index"],source_time=r["source_time"],previous_command=previous["gimbal_command"],
             command=r["gimbal_command"])
        for previous,r in zip(candidate,candidate[1:])
        if r["provisional"] and r["gimbal_command"]!=previous["gimbal_command"]),None)
    divergence["matched_configuration_is_not_identical_input"]=True
    divergence["causal_identification_status"]=(
        "Unresolved. Compare initial sample times and the first provisional. "
        "The captures lack a common observed guard history before the first provisional.")
    (args.output/"first_divergence.json").write_text(json.dumps(divergence,indent=2,allow_nan=False)+"\n")
    verdict=("INCONCLUSIVE" if any(x["native_replay_mismatches"] for x in summary.values())
             else "CONTROL ALSO FAILS" if not summary["CONTROL"]["short"]["trusted_after_return"]
             else "CANDIDATE PASS" if summary["CANDIDATE"]["short"]["trusted_after_return"] and not summary["CANDIDATE"]["safety_events"]
             else "INCONCLUSIVE")
    summary["verdict"]=verdict
    (args.output/"matched_control_summary.json").write_text(json.dumps(summary,indent=2,allow_nan=False)+"\n")
    print(verdict,flush=True)


if __name__=="__main__":
    main()
