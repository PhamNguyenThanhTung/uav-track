"""Run three OFF replicates with a fixed simulation-time enrollment contract."""
import argparse
import datetime
import hashlib
import json
import os
from pathlib import Path
import re
import subprocess

from run_matched_provisional import ROOT,provenance

EVIDENCE=ROOT/"plans/evidence/target-continuity/t2d"
def snapshot():
    base=provenance()
    base["t2d"]={str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest()
                 for p in (ROOT/"evaluation").glob("t2d_*.py")}
    base["world_snapshot_plugin_sha256"]=hashlib.sha256(Path("/tmp/libt2d_snapshots.so").read_bytes()).hexdigest()
    base["t2d"]["evaluation/scenario_contract.py"]=hashlib.sha256((ROOT/"evaluation/scenario_contract.py").read_bytes()).hexdigest()
    return base


def main():
    os.environ["TRACKING_GZ_SEED"]="0"
    parser=argparse.ArgumentParser()
    parser.add_argument("--evidence",type=Path,default=EVIDENCE)
    args=parser.parse_args()
    evidence=args.evidence
    evidence.mkdir(parents=True,exist_ok=True)
    initial=snapshot()
    for number in (1,2,3):
        dest=evidence/f"off{number}_provenance.json"
        if dest.exists():
            raise SystemExit("Refusing to overwrite T2D run")
        env=os.environ.copy()
        env.update(MATCHED_PROVISIONAL="OFF",TRACKING_PERCEPTION_MODULE="t2d_perception",
                   TRACKING_OBSERVER_SCRIPT=str(ROOT/"evaluation/t2d_observer.py"),
                   TRACKING_T2D="true",TRACKING_T2D_PLUGIN="/tmp/libt2d_snapshots.so",TRACKING_GUARD_DEBUG="true",TRACKING_LATERAL="true",
                   TRACKING_WORLD="target_reacquisition_test",TRACKING_GIMBAL_TRACKING="true",
                   TRACKING_STOP_SIM_TIME="236.0",PYTHONHASHSEED="0",
                   PYTHONPATH=str(ROOT/"evaluation")+os.pathsep+env.get("PYTHONPATH",""))
        start=datetime.datetime.now(datetime.timezone.utc).isoformat()
        with (evidence/f"off{number}.log").open("x") as log:
            result=subprocess.run(["bash","simulation/run_tracking_3_people_test.sh"],cwd=ROOT,env=env,
                                  stdout=log,stderr=subprocess.STDOUT)
        text=(evidence/f"off{number}.log").read_text()
        run=Path(re.search(r"Artifact directory: (.+)",text)[1])
        assert initial==snapshot(),"code/config changed between runs"
        alive=[p.name for p in run.glob("*.pid") if Path("/proc",p.read_text().strip()).exists()]
        dest.write_text(json.dumps(dict(run=str(run),start=start,end=datetime.datetime.now(datetime.timezone.utc).isoformat(),
            exit_code=result.returncode,provenance=initial,alive=alive,settings={
                k:v for k,v in env.items() if k.startswith(("TRACKING_","MATCHED_","PYTHONHASHSEED"))},
            cleanup=(run/"cleanup_status.txt").read_text() if (run/"cleanup_status.txt").exists() else "unknown"),indent=2)+"\n")
        print("OFF",number,"exit",result.returncode,run,flush=True)
        if alive:
            raise SystemExit("Owned processes remain alive")


if __name__=="__main__":
    main()
