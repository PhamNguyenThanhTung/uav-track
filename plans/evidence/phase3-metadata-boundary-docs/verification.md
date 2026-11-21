# Phase 3 — Perception Package Metadata and Boundary Verification Evidence

Date: 2026-11-17
Branch: `codex/verified-uavtrack-2026-11-17`

## 1. Summary of Phase 3 Implementation

Phase 3 bounded changes:
- **Package Manifest (`src/uav_perception/package.xml`)**: Added `<exec_depend>ament_index_python</exec_depend>` to declare the runtime dependency for `get_package_share_directory` used by BoT-SORT and Fast DDS configuration lookups.
- **Identity Manager Accessor (`src/uav_perception/uav_perception/target_identity.py`)**: Added read-only `last_update_time` property returning `Optional[float]` from `_last_update_time`. Preserves valid `0.0`, `None` vs float distinction, image timestamp consumption, `reset()`, and `mark_stream_stale` save/restore semantics.
- **Watchdog Migration (`src/uav_perception/uav_perception/perception_node.py`)**: Migrated `_check_camera_watchdog` to read `target_manager.last_update_time` once, preserving the exact comparison `last_update_time is None or source_time > last_update_time`, synthetic stale aging, debug event emission, and target clearance / gimbal hold transitions.
- **Focused Unit Tests**:
  - `src/uav_perception/test/test_target_identity.py`: Added `test_last_update_time_lifecycle_and_read_only` testing initial `None`, real source update at `0.0`, preservation across synthetic stale aging, subsequent image timestamp updates, `reset()`, and enforcement that assignment to `last_update_time` raises `AttributeError`.
  - `src/uav_perception/test/test_target_guard_pipeline.py`: Updated line 372 regression assertion to use the public `last_update_time` property. Added `_WatchdogManagerFake` exposing only public API and `test_stream_watchdog_with_public_manager_fake` verifying that unset and older timestamps invoke `mark_stream_stale` while equal and newer timestamps skip it.
- **Architecture Documentation Updates**:
  - `src/uav_perception/README.md`, `README.md`, `docs/project_overview.md`, `docs/system_contract.md`: Accurately distinguished component boundaries and perception naming:
    1. `src/uav_perception/setup.py` console_scripts maps installed `yolo_detector` executable directly to `uav_perception.perception_node:main`.
    2. `PerceptionNode.__init__` sets ROS runtime node name to `yolo_detector`.
    3. `src/uav_perception/uav_perception/yolo_detector.py` is the backwards-compatible Python module/import shim (providing legacy `YOLODetectorNode` alias and re-exporting `main` so `python3 -m uav_perception.yolo_detector` remains valid).
    4. `PerceptionNode` owns ROS I/O, pipeline orchestration, and image freshness validation.
    5. `TrackingPipeline` (`tracking.py`) implements the ROS-independent pipeline for YOLO detection and BoT-SORT tracking (ORB GMC, pretrained ReID, association).
    6. `TargetIdentityManager` (`target_identity.py`) maintains logical identity state and decouples raw tracker IDs from the active target.
    7. `GimbalController` (`gimbal_controller.py`) computes visual servoing yaw/pitch math (EMA smoothing, deadband, rate limits, joint limits).
  - Preserved runnable CLI examples, topic names, QoS profiles, and flight-control contracts.
- **Preserved Baseline Dirt**:
  - Tracked modifications in `evaluation/profile_perception_pipeline.py`, `evaluation/test_profile_perception_pipeline.py`, `launch_simulation.sh`, `simulation/run_live_demo.py`, and `simulation/run_sim_phase3.sh` remain completely untouched.
  - Untracked files `plans/evidence/vif-camera-ai-latency/`, `plans/gazebo-camera-lag-followup.md`, and `plans/vif-camera-ai-latency.md` remain untouched.
  - Historical documentation, flight control, gimbal control, and algorithms remain untouched. No files staged or committed.

---

## 2. Command Execution, Exits, and Outcomes

### A. Environment Sourcing & Colcon Build
```bash
source ../software/venvs/yolo26/bin/activate
source /opt/ros/jazzy/setup.bash
source ../software/ros2_ws/install/setup.bash
colcon build --packages-select uav_perception uav_control
```
- **Exit code**: `0`
- **Output**:
  ```
  Starting >>> uav_control
  Starting >>> uav_perception
  Finished <<< uav_control [0.19s]
  Finished <<< uav_perception [0.87s]
  Summary: 2 packages finished [1.53s]
  ```

### B. Overlay Sourcing & Full Pytest Suite
```bash
source install/setup.bash
PYTHONPATH="$PYTHONPATH:src/uav_perception:src/uav_control:evaluation" python3 -m pytest -q src/uav_perception/test evaluation/test_*.py
```
- **Exit code**: `0`
- **Output**:
  ```
  213 passed, 4 skipped, 38 subtests passed in 6.02s
  ```

### C. Control Tests & Test-Result
```bash
colcon test --packages-select uav_control
colcon test-result --verbose
```
- **Exit code**: `0`
- **Output**:
  ```
  Summary: 1 package finished [5.63s]
  Summary: 27 tests, 0 errors, 0 failures, 2 skipped
  ```

### D. Git Diff Check
```bash
git diff --check
```
- **Exit code**: `0` (clean, no trailing whitespace, no merge conflicts, no blank lines at EOF)

### E. Private Field Boundary Audit
```bash
rg -n "\._last_update_time" src/uav_perception/uav_perception
```
- **Exit code**: `0`
- **Matches** (confined strictly to `target_identity.py`):
  ```
  src/uav_perception/uav_perception/target_identity.py:128:        self._last_update_time: Optional[float] = None
  src/uav_perception/uav_perception/target_identity.py:175:        return self._last_update_time
  src/uav_perception/uav_perception/target_identity.py:221:        last_source_time = self._last_update_time
  src/uav_perception/uav_perception/target_identity.py:225:            self._last_update_time = last_source_time
  src/uav_perception/uav_perception/target_identity.py:250:        if self._last_update_time is not None and now <= self._last_update_time:
  src/uav_perception/uav_perception/target_identity.py:255:                if now < self._last_update_time:
  src/uav_perception/uav_perception/target_identity.py:260:        self._last_update_time = now
  src/uav_perception/uav_perception/target_identity.py:835:        self._last_update_time = None
  ```

### F. Package Manifest & Runtime Dependency Audit
```bash
rg -n "ament_index_python" src/uav_perception/package.xml src/uav_perception/uav_perception
```
- **Exit code**: `0`
- **Matches**:
  ```
  src/uav_perception/package.xml:15:  <exec_depend>ament_index_python</exec_depend>
  src/uav_perception/uav_perception/perception_node.py:29:from ament_index_python.packages import get_package_share_directory
  ```

### G. 25-Second GUI Live Demo Smoke
```bash
./launch_live_demo.sh --hover-time 25 --view-topic /yolo/annotated_image
```
- **Exit code**: `0`
- **Outcome**: `RESULT: PASS`
- **Run Directory**: `evaluation/results/runs/live_demo_20261117T120015Z_107222`
- **Result JSON**: `evaluation/results/runs/live_demo_20261117T120015Z_107222/result.json`
- **Summary**:
  - `viewer_topic`: `/yolo/annotated_image`
  - `checks`:
    - `stock_NAV_DLL_ACT`: true
    - `stock_COM_RCL_EXCEPT`: true
    - `armed_hover`: true (hover reached at 1.80 m, maintained ~1.98 m)
    - `positive_detection_during_tracking`: true
    - `landed_disarmed_near_ground`: true
  - `tracking`:
    - `duration_s`: 25.01
    - `camera_frames`: 1557
    - `detection_messages`: 531
    - `positive_detection_arrays_during_tracking`: 99
    - `detections_count`: 99
  - `landing_telemetry`:
    - `landed`: true
    - `arming_state`: 1 (disarmed)
    - `ned_z_m`: -0.003 m
  - `owned_process_exit_codes`:
    - `yolo_detector`: 0
    - `altitude_control`: 0
    - `px4`: 0
    - `bridge`: 0
    - `gazebo`: 0
    - `agent`: -2 (clean SIGINT)
    - `viewer`: 0

### H. Visual Viewer Confirmation
- **Screenshot**: [`annotated_view.png`](annotated_view.png) (saved at `plans/evidence/phase3-metadata-boundary-docs/annotated_view.png`)
- **Capture method**: Captured directly from the running `rqt_image_view` X11 window (`0xa009d3`) during active tracking on `DISPLAY=:1` using `xwd -id $WIN_ID` and converted to PNG via OpenCV.
- **Verification**: Image confirmed non-blank with active visual features (std deviation > 66, 2531 unique RGB color values), showing the viewer displaying `/yolo/annotated_image` during hover tracking.

---

## 3. Working Tree and Baseline Dirt Audit

`git status --porcelain`:
- Baseline modified files intact:
  - `M evaluation/profile_perception_pipeline.py`
  - `M evaluation/test_profile_perception_pipeline.py`
  - `M launch_simulation.sh`
  - `M simulation/run_live_demo.py`
  - `M simulation/run_sim_phase3.sh`
- Task-owned modified files:
  - `M README.md`
  - `M docs/project_overview.md`
  - `M docs/system_contract.md`
  - `M src/uav_perception/README.md`
  - `M src/uav_perception/package.xml`
  - `M src/uav_perception/test/test_target_guard_pipeline.py`
  - `M src/uav_perception/test/test_target_identity.py`
  - `M src/uav_perception/uav_perception/perception_node.py`
  - `M src/uav_perception/uav_perception/target_identity.py`
- Untracked files preserved:
  - `?? plans/evidence/vif-camera-ai-latency/`
  - `?? plans/gazebo-camera-lag-followup.md`
  - `?? plans/phase3-metadata-boundary-docs.md`
  - `?? plans/vif-camera-ai-latency.md`
- Task evidence recorded:
  - `?? plans/evidence/phase3-metadata-boundary-docs/annotated_view.png`
  - `?? plans/evidence/phase3-metadata-boundary-docs/verification.md`
