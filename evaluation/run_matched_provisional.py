"""Run two matched configurations without rebuilding or altering production predicates."""
import argparse
import datetime
import hashlib
import json
import os
from pathlib import Path
import re
import subprocess

ROOT = Path(__file__).resolve().parents[1]
EVIDENCE = ROOT/"plans/evidence/target-continuity/t2c-control"


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def provenance():
    world_name = os.environ.get("TRACKING_WORLD", "target_reacquisition_test")
    model_name = os.environ.get("TRACKING_MODEL", "custom_x500_gimbal_down")
    relevant = [*ROOT.glob("src/uav_perception/uav_perception/*.py"),
                *ROOT.glob("src/uav_perception/config/*"),
                ROOT / f"simulation/worlds/{world_name}.sdf",
                ROOT / f"simulation/models/{model_name}/model.sdf",
                ROOT/"evaluation/observe_botsort_sim.py", ROOT/"evaluation/matched_perception.py",
                ROOT/"evaluation/provisional_modes.py",
                ROOT/"simulation/run_tracking_3_people_test.sh"]
    models = [Path.home()/".cache/ultralytics/yolo26n.pt",
              Path.home()/".cache/uav_perception/yolo26n-reid.onnx"]
    return dict(head=subprocess.check_output(["git","rev-parse","HEAD"],cwd=ROOT,text=True).strip(),
                diff_sha256=hashlib.sha256(subprocess.check_output(["git","diff","--binary"],cwd=ROOT)).hexdigest(),
                files={str(p.relative_to(ROOT)):sha(p) for p in relevant if p.is_file()},
                models={str(p):sha(p) for p in models},
                build_files={str(p.relative_to(ROOT)):sha(p) for p in (ROOT/"install").glob("*/lib/*/*") if p.is_file()},
                seed=os.environ.get("TRACKING_GZ_SEED","unknown; no explicit simulator seed"),
                environment={k:v for k,v in os.environ.items() if k in
                             ("ROS_DOMAIN_ID","RMW_IMPLEMENTATION","DISPLAY","CUDA_VISIBLE_DEVICES","GZ_IP",
                              "TRACKING_WORLD","TRACKING_MODEL","TRACKING_LABEL_SOURCE","TRACKING_DRY_RUN")})


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--evidence",type=Path,default=EVIDENCE)
    parser.add_argument("--modes",nargs="+",choices=("OFF","SHADOW","ON"))
    args = parser.parse_args()
    evidence = args.evidence
    evidence.mkdir(parents=True,exist_ok=True)
    os.environ.setdefault("TRACKING_GZ_SEED","0")
    baseline = provenance()
    for label, switch in ([(m,m) for m in args.modes] if args.modes else [("CONTROL","OFF"),("CANDIDATE","ON")]):
        manifest = evidence/f"{label.lower()}_provenance.json"
        if manifest.exists():
            raise SystemExit(f"Refusing to overwrite {manifest}")
        env = os.environ.copy()
        env.update(MATCHED_PROVISIONAL=switch,TRACKING_PERCEPTION_MODULE="matched_perception",
                   TRACKING_GUARD_DEBUG="true",TRACKING_LATERAL="true",
                   TRACKING_WORLD=env.get("TRACKING_WORLD","target_reacquisition_test"),
                   TRACKING_GIMBAL_TRACKING="true",
                   TRACKING_STOP_SIM_TIME=env.get("TRACKING_STOP_SIM_TIME","236.0"),
                   TRACKING_CAMERA_PROVISIONAL=("on" if switch == "ON" else "off"),
                   PYTHONPATH=str(ROOT/"evaluation")+os.pathsep+env.get("PYTHONPATH",""))
        command=["bash","simulation/run_tracking_3_people_test.sh"]
        begin=datetime.datetime.now(datetime.timezone.utc).isoformat()
        with (evidence/f"{label.lower()}.log").open("x") as log:
            result=subprocess.run(command,cwd=ROOT,env=env,stdout=log,stderr=subprocess.STDOUT)
        text=(evidence/f"{label.lower()}.log").read_text()
        run=Path(re.search(r"Artifact directory: (.+)",text)[1])
        cleanup=(run/"cleanup_status.txt").read_text() if (run/"cleanup_status.txt").exists() else "unknown"
        alive=[int(p.read_text()) for p in run.glob("*.pid") if Path("/proc",p.read_text().strip()).exists()]
        after=provenance()
        assert baseline==after, "Source/build/config changed between matched runs"
        manifest.write_text(json.dumps(dict(label=label,provisional=switch,command=command,settings={
            k:v for k,v in env.items() if k.startswith(("TRACKING_","MATCHED_"))},
            start=begin,end=datetime.datetime.now(datetime.timezone.utc).isoformat(),exit_code=result.returncode,
            run=str(run),cleanup=cleanup,owned_processes_still_alive=alive,provenance=baseline),indent=2)+"\n")
        print(label,result.returncode,run,flush=True)
        if result.returncode or alive:
            raise SystemExit("Run cleanup or execution failed")


if __name__=="__main__":
    main()
