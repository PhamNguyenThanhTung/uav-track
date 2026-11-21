# T2A evidence index

Source capture: `/home/tung/workspace/job/robotic/uavtrack/evaluation/results/runs/tracking_3_people_20261118T014217Z` (`guard_trace.jsonl`, project commit `c11deb1`).

The evidence-local runner loads the capture's `target_identity_snapshot.py`, strips observer-only actor labels before guard replay, uses the preserved replay setting `coasting_timeout_sec=2.5`, and compares the full 5,127-event output and serialized candidate diagnostics before writing the detailed yaw report. The runner's output contains exactly 61 yaw abstention rows in four temporal clusters.

## Artifacts

- Detailed frame records: `/home/tung/workspace/job/robotic/uavtrack/evaluation/results/runs/tracking_3_people_20261118T014217Z/t2a/yaw_abstain_frames.csv`
- Temporal clusters: `/home/tung/workspace/job/robotic/uavtrack/evaluation/results/runs/tracking_3_people_20261118T014217Z/t2a/yaw_clusters.json`
- Diagnosis: `/home/tung/workspace/job/robotic/uavtrack/evaluation/results/runs/tracking_3_people_20261118T014217Z/t2a/yaw_diagnosis.md`
- Replay self-check: `/home/tung/workspace/job/robotic/uavtrack/plans/evidence/target-continuity/t2a/verification.json`
- Reproducer: `/home/tung/workspace/job/robotic/uavtrack/plans/evidence/target-continuity/t2a/diagnose_yaw.py`

## Reproduction

From repository root:

```bash
PYTHONPATH="$PWD/src/uav_perception:$PWD/evaluation${PYTHONPATH:+:$PYTHONPATH}" \
  ../software/venvs/yolo26/bin/python plans/evidence/target-continuity/t2a/diagnose_yaw.py
```

Successful run reports `PASS`, 5,127 replay matches, 61 yaw rows, and four clusters. The output directory is intentionally create-once; the script refuses to overwrite existing T2A output. No SITL, tracker rerun, simulation, or source-policy change is part of this evidence.
