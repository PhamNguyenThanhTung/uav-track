# T0 Baseline and Replay Verification Evidence

- Date: 2026-11-18
- Branch: `codex/verified-uavtrack-2026-11-17`
- HEAD: `c11deb18c843261c0e0606e8a1026e5aacd4a8b3`
- Python: `../software/venvs/yolo26/bin/python` (Python 3.12.3)
- ROS 2: Jazzy (`/opt/ros/jazzy`) with `software/ros2_ws` and project overlays
- Status: **T0 LOCAL PASS** / **HISTORICAL REPLAY BLOCKED**

---

## 1. Trace and Baseline Inventory

| Trace / Baseline | Source / Path | Status | Verification & Metrics |
|---|---|---|---|
| Historical Final (`tracking_3_people_20261014T100720Z`) | Not found on local machine | **BLOCKED** | Retain report reference: 237/1,508 accepted (15.7%), yaw 15/36, 0 wrong/unknown |
| Historical Original (`tracking_3_people_20261014T093757Z`) | Not found on local machine | **BLOCKED** | Retain report reference: 406/1,510 accepted (26.9%), yaw 28/35 |
| Historical Candidate (`tracking_3_people_20261014T144151Z`) | Not found on local machine | **BLOCKED** | Retain report reference: 186/1,467 accepted (12.7%), yaw 14/35 |
| **Local Baseline v1** (`tracking_3_people_20261118T014217Z`) | `evaluation/results/runs/tracking_3_people_20261118T014217Z` | **PASS** | 1,145/5,127 accepted (22.3%), yaw 56/117 (47.9%), 0 wrong, 0 unknown |

---

## 2. Local SITL Execution Details

### Command & Parameters
```bash
TRACKING_GUARD_DEBUG=true TRACKING_LATERAL=true TRACKING_WORLD=target_reacquisition_test \
  ./simulation/run_tracking_3_people_test.sh
```

- **Environment & Models**:
  - World: `simulation/worlds/target_reacquisition_test.sdf`
  - Tracker config: `src/uav_perception/config/botsort.yaml` (ORB GMC, ONNX ReID)
  - Guard snapshot: `target_identity_snapshot.py` copied from `src/uav_perception/uav_perception/target_identity.py`
  - Lateral flight: `evaluation/scripted_lateral_flight.py` (NED y +0.6 m maneuver at sim 120..150 s)
- **Lifecycle & Teardown**:
  - Stable hover at z = -2.97 m
  - Stop sim time reached: 236.0 s
  - Observer exit: `0`
  - Land command status: `0`
  - Touchdown and motor disarm: `landed=true, arming_state=1, NED z=0.054 m`
  - All background processes (Gazebo, PX4, micro-XRCE-agent, bridge, perception) cleanly terminated.

---

## 3. Snapshot and Runtime Parity Verification

Replay executed using `evaluation/replay_target_reacquisition.py`:
```bash
../software/venvs/yolo26/bin/python evaluation/replay_target_reacquisition.py \
  --capture evaluation/results/runs/tracking_3_people_20261118T014217Z \
  --output-dir evaluation/results/runs/tracking_3_people_20261118T014217Z/replay
```

### Results
```json
{
  "before": {"frames": 5127, "wrong": 0, "reacquisitions": 11, "mismatch": 0},
  "after": {"frames": 5127, "wrong": 0, "reacquisitions": 11, "mismatch": 0}
}
```

- **Output parity**: 0 mismatches out of 5,127 frames between runtime and guard snapshot (`target_identity_snapshot.py`).
- **Policy parity**: 0 mismatches between snapshot (`before`) and current working tree guard (`after`).
- **Reason parity**: 0 reason mismatches across all 5,127 frames between `guard.reason` and replay `reason`.
- **Safety**: 0 wrong-target accepted frames, 0 unknown-target accepted frames.
- **Parity Verdict**: **PASS**.

## 4. Independent review

- All 5,127 trace rows have strictly increasing source stamps. The capture starts `SEARCHING` at 37.400 s and ends at 236.000 s. It includes stages A–G plus warmup/outside. All rows are camera events and have bbox-aligned detector actor labels. No watchdog event occurred in this capture.
- The snapshot matches the guard source in the working tree byte for byte. The launcher imported the guard from `src/uav_perception`. Runtime used the installed BoT-SORT YAML, whose bytes match the source YAML, plus CUDA YOLO26n, ORB GMC and CUDA ONNX ReID. The working tree already contained Phase 3 and latency/simulation edits. Independent Git comparison preserved the pre-existing tracked diff and spec.
- The two replay frame CSVs agree row for row. Stages, timestamps, reasons, statuses, raw IDs, output presence and actor labels agree with the recorded trace. Bbox parity is checked by the replay helper using `np.allclose`.
- Run and observer exited 0. Telemetry confirms touchdown, disarm and NED z 0.054 m. Run-owned processes exited. The lateral dataset has 702 samples during 120–155 s and a 0.649 m NED-y range.
- The historical capture names were absent from local user directories and Git objects. The GitHub repository has no release downloads or Actions artifacts containing those traces. Historical replay remains **BLOCKED**. Compare this baseline only on the same local trace when evaluating a future guard change.
