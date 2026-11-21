"""Audit native and camera outputs in a completed T2C debug capture."""
import argparse
from collections import Counter, defaultdict
import json
from pathlib import Path

import numpy as np

from replay_target_reacquisition import load_manager
from replay_target_continuity import same_diagnostics
from uav_perception.target_output import camera_target


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture",type=Path)
    args=parser.parse_args()
    manager=load_manager(args.capture/"target_identity_snapshot.py","runtime_baseline")
    stages=defaultdict(Counter)
    errors=[]
    last_command=None
    mismatch=[]
    camera_mismatch=[]
    for index,line in enumerate((args.capture/"guard_trace.jsonl").open(),1):
        row=json.loads(line)
        observations=[{k:v for k,v in o.items() if k not in ("actor_label","actor_fraction")} for o in row["observations"]]
        before=(manager.tracking_status,manager.active_tracker_id,manager._overlap_unresolved)
        if row["kind"]=="camera":
            manager.update(observations,row["source_time"],row.get("detection_bboxes"),
                           camera_warp=np.array(row["camera_warp"]),image_size=row.get("image_size"))
            if not same_diagnostics(manager.last_debug,row["guard"]):
                mismatch.append(index)
            expected=camera_target(manager,observations,before,row["stamp_ns"],True)
        else:
            manager.mark_stream_stale(row["source_time"],camera_warp=np.array(row["camera_warp"]))
            expected=None
        camera=row.get("camera_target")
        if (camera is None) != (expected is None):
            camera_mismatch.append(index)
        count=stages[row["stage"]]
        count["frames"]+=1
        count["native"]+=int(row["guard"]["after"]["bbox"] is not None)
        if row["guard"]["after"]["bbox"] is not None:
            actor=row.get("accepted_actor")
            count["native_wrong"]+=int(actor not in ("person_a","unknown",None))
            count["native_unknown"]+=int(actor in ("unknown",None))
        if camera:
            assert camera["source_stamp_ns"]==row["stamp_ns"]
            assert row["kind"]=="camera"
            assert expected is not None and tuple(camera["bbox"])==expected.bbox
            assert camera["raw_id"]==expected.raw_id and camera["provisional"]==expected.provisional
            count["camera"]+=1
            if camera["provisional"]:
                count["provisional"]+=1
                actor=row.get("camera_target_actor")
                count["provisional_wrong"]+=int(actor not in ("person_a","unknown",None))
                count["provisional_unknown"]+=int(actor in ("unknown",None))
                if actor!="person_a":
                    errors.append(dict(event=index,time=row["source_time"],actor=actor))
                if row.get("gimbal_tracking") and row["gimbal_command"]!=last_command:
                    count["provisional_gimbal_changed"]+=1
        last_command=row.get("gimbal_command")
    output=dict(stages={k:dict(v) for k,v in stages.items()},native_replay_mismatch_events=mismatch,
                provisional_safety_events=errors, camera_presence_mismatch_events=camera_mismatch)
    (args.capture/"provisional_verification.json").write_text(json.dumps(output,indent=2)+"\n")
    print(json.dumps(output,indent=2))


if __name__=="__main__":
    main()
