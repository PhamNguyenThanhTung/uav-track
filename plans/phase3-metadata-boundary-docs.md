# Phase 3 — Perception package metadata and boundary

## Scope and baseline

Start on `codex/verified-uavtrack-2026-11-17` at `c11deb1`. Preserve the five pre-existing tracked edits in `evaluation/profile_perception_pipeline.py`, `evaluation/test_profile_perception_pipeline.py`, `launch_simulation.sh`, `simulation/run_live_demo.py`, and `simulation/run_sim_phase3.sh`, plus the existing untracked `plans/evidence/vif-camera-ai-latency/`, `plans/gazebo-camera-lag-followup.md`, and `plans/vif-camera-ai-latency.md`. Keep all edits within the package below. Phase 3 ends with metadata, the timestamp read boundary and current docs. TrackingPipeline, algorithm and identity behavior, flight, gimbal, freshness, file splits, historical/archive docs and Phase 4 stay outside this work.

## Work and caller audit

One Anti package owns the following changes. Record the dirty baseline, implement metadata and accessor independently, update the watchdog and tests once the accessor exists, then verify the docs against the resulting source. Build, tests and runtime verification precede independent review.

| Files or callers | Required change |
|---|---|
| `src/uav_perception/package.xml`, `PerceptionNode` package-share lookups | The manifest currently omits `ament_index_python`. Declare it once as `<exec_depend>ament_index_python</exec_depend>`; the node imports `get_package_share_directory` at runtime for BoT-SORT and Fast DDS configs. Keep both lookup paths and defaults. |
| `src/uav_perception/uav_perception/target_identity.py`, manager callers and replay | Add a read-only `last_update_time` property returning `Optional[float]` from the existing private field. It is the last source timestamp consumed by the manager's image update, in seconds, even if that image supplied no accepted target. It starts and resets to `None`. Preserve a valid `0.0`, duplicate/rewind behavior and the timestamp save/restore in `mark_stream_stale`. Existing manager internals and replay calls stay as they are. |
| `src/uav_perception/uav_perception/perception_node.py` | Read the property once in `_check_camera_watchdog`. Preserve the exact condition `last_update_time is None or source_time > last_update_time` for synthetic aging and its debug event. Preserve all other stale transitions, the empty detection and hold behavior. Keep the runtime ROS name, interfaces and compatibility shim. |
| `src/uav_perception/test/test_target_identity.py`, `src/uav_perception/test/test_target_guard_pipeline.py` | Cover initial `None`, a real source update at `0.0`, preservation across synthetic stale aging, a subsequent image timestamp and reset. Verify that assignment to the public property is rejected. Exercise the watchdog with a manager fake exposing only the public property and required public methods/state. Verify unset or older timestamps call `mark_stream_stale` and equal or newer timestamps skip it. Use the property in the existing expired-tracker regression assertion and preserve coverage for resumed frames, geometry and held gimbal commands. |
| `src/uav_perception/README.md`, `README.md`, `docs/project_overview.md`, `docs/system_contract.md` | Correct only stale architecture references. `perception_node.py` implements `PerceptionNode`, which owns ROS I/O, orchestration and freshness. `tracking.py` implements the ROS-independent `TrackingPipeline` for YOLO and BoT-SORT/ReID/GMC. `TargetIdentityManager` owns identity state and `GimbalController` computes yaw/pitch. Distinguish the `yolo_detector.py` shim and installed command/runtime ROS name from implementation paths. Preserve runnable CLI examples, topics/QoS and flight-control descriptions. |

## Verification and acceptance

Run the attachment's commands from the repository root in order:

```bash
source ../software/venvs/yolo26/bin/activate
source /opt/ros/jazzy/setup.bash
source ../software/ros2_ws/install/setup.bash
colcon build --packages-select uav_perception uav_control
source install/setup.bash
PYTHONPATH="$PYTHONPATH:src/uav_perception:src/uav_control:evaluation" python3 -m pytest -q src/uav_perception/test evaluation/test_*.py
colcon test --packages-select uav_control
colcon test-result --verbose
git diff --check
rg -n "\._last_update_time" src/uav_perception/uav_perception
rg -n "ament_index_python" src/uav_perception/package.xml src/uav_perception/uav_perception
./launch_live_demo.sh --hover-time 25 --view-topic /yolo/annotated_image
```

- Build, Python tests, control tests/result and diff check pass. Private timestamp matches are confined to `target_identity.py`. The metadata search shows the runtime dependency and its import. Check that tests and smoke use the intended rebuilt overlay.
- The 25-second GUI smoke uses the existing launch path and displays annotated frames. Record the run result and logs for the viewer topic, tracking, telemetry-confirmed touchdown/disarm and owned process shutdown. Report any build, CUDA, display or SITL blocker with the check and result.
- Inspect the diff against the dirty baseline. Check that a real timestamp of zero still distinguishes a processed frame from an unset timestamp, strict ordering and synthetic timestamp restoration hold, the current docs match the implementation, and the pre-existing edits are intact.
