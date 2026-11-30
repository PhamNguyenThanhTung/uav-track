# UAV Simulation & Target Tracking Project

Autonomous UAV simulation platform integrating ROS 2 Jazzy, Gazebo Harmonic, PX4 Autopilot SITL, real-time YOLO26n perception, BoT-SORT with ORB global motion compensation and pretrained ReID, and closed-loop gimbal visual servoing.

---

## Overview

This project provides an end-to-end simulation environment for testing aerial perception and gimbal visual servoing on a custom X500 multicopter equipped with a 3-DOF stabilized gimbal and downward-facing camera.

---

## Current Capabilities

- **High-Fidelity Simulation**: Custom X500 model in Gazebo Harmonic with realistic physical joint constraints and sensors.
- **Flight Control Integration**: PX4 SITL v1.17 connected via Micro XRCE-DDS Agent.
- **Autonomous Takeoff & Altitude Hold**: C++ offboard node (`altitude_control`) commanding position hold and target altitude.
- **Real-Time Perception**: GPU-accelerated YOLO26n person detection and BoT-SORT multi-object tracking with ORB GMC and ONNX ReID.
- **Closed-Loop Gimbal Servoing**: Real-time proportional visual servoing keeping ground targets centered in the camera frame.
- **Evaluation Framework**: Frame-accurate camera benchmark tools calculating latency, tracking retention, and angular rates.

---

## Architecture

Perception and flight control are currently decoupled:

```text
Gazebo Camera ──► ros_gz_bridge ──► perception_node (runtime node: yolo_detector) ──► Gimbal Yaw & Pitch Cmds
                                     ├── TrackingPipeline (YOLO + BoT-SORT + ORB GMC + ReID)
                                     ├── TargetIdentityManager (Logical Target State)
                                     └── GimbalController (Visual Servoing Math)

PX4 SITL ◄────── DDS ──────► MicroXRCEAgent ◄────── altitude_control (Position Hold)
```

For complete architectural details, see [docs/project_overview.md](docs/project_overview.md) and [docs/system_contract.md](docs/system_contract.md).

---

## Repository Structure

```text
project/
├── README.md                           # Project entry point
├── AGENTS.md                           # Operating contract for AI coding agents
├── PROGRESS.md                         # Current verified progress & limitations
├── .gitignore                          # Build, cache, and artifact ignore rules
│
├── config/
│   └── sim/ros_gz_bridge.yaml          # Topic mappings for ROS 2 <-> Gazebo
│
├── docs/
│   ├── project_overview.md             # System overview & technology stack
│   ├── system_contract.md              # Active topics, QoS, and control contracts
│   └── simulation/                     # Historical milestone reports (Phases 1-3)
│
├── simulation/
│   ├── models/                         # Custom models (custom_x500_gimbal_down, targets)
│   ├── worlds/gimbal_test.sdf          # Simulation world definition
│   └── run_sim_phase3.sh               # Gazebo launch helper
│
├── src/
│   ├── uav_control/                    # ROS 2 C++ offboard altitude control package
│   └── uav_perception/                 # ROS 2 Python YOLO26n + BoT-SORT perception package
│
├── evaluation/                         # Metric calculations and benchmark suite
│   ├── metric_calculator.py            # Tracking error and retention math
│   ├── benchmark_evaluator.py          # Real-time frame-matching benchmark node
│   ├── test_metric_calculator.py       # Unit tests for metric calculator
│   └── test_evaluator_matching.py      # Unit tests for frame matcher
│
├── benchmark_evaluator.py              # Convenience symlink -> evaluation/benchmark_evaluator.py
├── metric_calculator.py                # Convenience symlink -> evaluation/metric_calculator.py
└── launch_simulation.sh                # Master simulation launcher script
```

---

## Environment & Preconditions

Before running the simulation or perception stack, ensure the following preconditions are met:

- **OS**: Ubuntu 24.04 LTS (native or WSL2)
- **ROS 2**: Jazzy Jalisco (`/opt/ros/jazzy`) with `ros_gz_bridge` available.
- **Gazebo**: Harmonic (Gazebo Sim 8.x)
- **PX4 Autopilot**: v1.17.0 built under `../software/PX4-Autopilot` (or path exported via `PX4_AUTOPILOT_DIR`).
- **Micro XRCE-DDS Agent**: `MicroXRCEAgent` binary available in `PATH` (e.g. `~/.local/bin/MicroXRCEAgent`) with UDP port 8888 accessible.
- **ROS 2 Dependencies**: `px4_msgs` built in `../software/ros2_ws`.
- **Python Virtualenv**: `../software/venvs/yolo26` (Python 3.12 with PyTorch 2.6, Ultralytics 8.4, and ONNX Runtime GPU).
- **CUDA & Pretrained ReID**: NVIDIA GPU driver, CUDA Execution Provider in ONNX Runtime, and model weights downloaded at `~/.cache/uav_perception/yolo26n-reid.onnx` and `~/.cache/ultralytics/yolo26n.pt`.

### Sourcing Sequence

To avoid virtualenv path resets and ensure proper discovery of ROS 2 message definitions:
```bash
# 1. Activate Python virtual environment first
source ../software/venvs/yolo26/bin/activate

# 2. Source system ROS 2 Jazzy
source /opt/ros/jazzy/setup.bash

# 3. Source dependency overlay (px4_msgs, ros_gz_bridge)
source ../software/ros2_ws/install/setup.bash

# 4. Source project workspace (after colcon build)
source install/setup.bash
```

---

## Running the System

### Step 1: Launch Simulation & Autopilot (Terminal 1)

`./launch_simulation.sh` starts Gazebo Harmonic, `ros_gz_bridge`, and PX4 SITL. If `--offboard <altitude>` is passed, it also starts the `altitude_control` node for automated takeoff. Node perception runs separately.

From repository root:
```bash
# Launch simulation with 3D Gazebo GUI:
./launch_simulation.sh

# Or launch Headless (recommended for benchmarks, saves GPU/CPU):
./launch_simulation.sh --headless

# Or launch Headless with automated Offboard Takeoff to 2.0 m:
./launch_simulation.sh --headless --offboard 2.0
```

> **Other entry points**
> ```bash
> ./launch_live_demo.sh                                          # live SITL demo with GUI
> TRACKING_WORLD=b7_follow_test TRACKING_MODEL=custom_x500_gimbal_down_label TRACKING_LABEL_SOURCE=segmentation \
>   TRACKING_STOP_SIM_TIME=262 TRACKING_FOLLOW=shadow simulation/run_tracking_3_people_test.sh   # follow: off | shadow | on
> python3 plans/evidence/b7/score_follow.py <run_dir>... --mode shadow  # score runs (see plans/evidence/b7/design.md)
> ```
> `TRACKING_FOLLOW=on` enables horizontal following (`uav_follow`); it passed its acceptance gates in the simulated scenario only (B7d, see `PROGRESS.md`); it is untested on hardware. Rebuild first with `colcon build --packages-select uav_follow` after changing `src/uav_follow`; the runner aborts on a stale install. Add `TRACKING_GZ_GUI=true` to open a Gazebo GUI client on the headless server (visual check only).

### Follow on/off (operator)

```bash
ros2 run uav_follow follow_ctl on | off | status
```
Wraps `/motion_arbiter/enable` and `/motion_arbiter/status`; exit code 0 = done, 1 = refused (e.g. geofence centre not set), 2 = arbiter not reachable. It adds no flight logic: the UAV moves only if the arbiter runs with `output_mode:=follow` and `altitude_control` has `enable_follow_input:=true`. RC stick takeover is **not** active in Offboard with PX4 defaults (`COM_RC_OVERRIDE=1`): set it to 2 or 3 on the vehicle. In SITL it took over in 0.06 s with `COM_RC_OVERRIDE=3` (`TRACKING_RC_OVERRIDE_DRILL=true`, evidence in `plans/evidence/rc-override/`; N = 1, MAVLink stick, not a real RC).

### Choosing the person to follow

```bash
ros2 run uav_perception select_target --id 5            # tracker id shown on /yolo/annotated_image
ros2 run uav_perception select_target --click 640 360   # pixel inside the person's box
```
Clears the current identity and enrolls the chosen person on the next fresh, clean observation; nobody else is enrolled while the choice is pending. Default behaviour (auto-lock on the first person) is unchanged; set `require_explicit_selection:=true` on `yolo_detector` to disable auto-lock. Checked once in SITL by click only (`plans/evidence/operator-select/`).

### Platform profiles (sim vs real)

Gimbal command topics (`gimbal_yaw_cmd_topic`, `gimbal_pitch_cmd_topic`, on `yolo_detector` and `motion_arbiter`), the arbiter's `camera_info_topic` and the perception `input_topic` are ROS parameters. Defaults are the Gazebo names, so simulation is unchanged. `config/sim/profile.yaml` lists them; `config/real/profile.template.yaml` is an **unvalidated template** with `REPLACE_ME` topics for real hardware. Pass either with `--ros-args --params-file <file>`. Real camera/gimbal drivers, intrinsics and FPS on the target computer are not provided or measured yet.

### GPU Rendering on WSL

On WSL with `/dev/dxg`, the Gazebo helpers automatically select Mesa's D3D12
driver and the NVIDIA adapter for world and camera rendering. This applies to
both GUI and `--headless` runs. Existing `GALLIUM_DRIVER` and
`MESA_D3D12_DEFAULT_ADAPTER_NAME` overrides are respected. To disable this
automatic selection for troubleshooting, use
`UAV_GAZEBO_GPU=0 ./launch_simulation.sh --headless`.

GPU rendering was verified on RTX 4060 at 1280×720: approximately 30 camera
frames per wall-clock second with the server alone, and 29 with the world GUI.
Physics still runs on the CPU. These measurements exclude PX4 flight and YOLO
inference load; see [GPU verification](docs/notes/gazebo_gpu_2026-10-06.md).

### Step 2: Launch Perception & Visual Servoing (Terminal 2)

Perception runs in a separate process and connects to Gazebo clock and camera topics:

From repository root:
```bash
source ../software/venvs/yolo26/bin/activate
source /opt/ros/jazzy/setup.bash
source ../software/ros2_ws/install/setup.bash
source install/setup.bash

python3 -m uav_perception.yolo_detector --ros-args -p use_sim_time:=true
```

For advanced parameters (CUDA Graph, lazy diagnostics, guard debug), refer to [src/uav_perception/README.md](src/uav_perception/README.md).

### Step 3: Monitoring Image Feeds & Visual Output

To observe the simulation and tracking outputs:

```bash
ros2 run rqt_image_view rqt_image_view
```

Select one of the following topics in the top drop-down:
- `/custom_x500/camera/image_raw`: Raw camera stream directly from Gazebo (1280×720 RGB at 30 FPS).
- `/yolo/annotated_image`: Perception stream with AI bounding boxes, tracking ID, and telemetry HUD.

> [!NOTE]
> `/custom_x500/camera/image_raw` and `/yolo/annotated_image` operate at different frame rates: the raw camera targets ~30 FPS, while the annotated stream follows the AI processing rate and varies with workload and viewer activity. Compare both topics in the same scene to tell whether delay begins at the source or in perception. Lazy rendering skips overlays when no viewer subscribes to `/yolo/annotated_image`.

---

## Verification

### Unit Tests
Run unit tests from repository root without launching the simulator:

```bash
source ../software/venvs/yolo26/bin/activate
source /opt/ros/jazzy/setup.bash
source ../software/ros2_ws/install/setup.bash
source install/setup.bash

# 1. Metric calculator unit tests:
python3 evaluation/test_metric_calculator.py

# 2. Sliding buffer frame matcher and export tests:
python3 -m unittest evaluation/test_evaluator_matching.py
python3 -m unittest evaluation/test_camera_audit_export.py

# 3. Full perception & control test suite (189 tests at the latest recorded run):
PYTHONPATH="src/uav_perception:src/uav_control:evaluation:$PYTHONPATH" \
  RUN_BOTSORT_REID_RUNTIME=1 python3 -m pytest -q
```

### Runtime Benchmark
To record tracking performance metrics against a running simulation (outputs save safely to `evaluation/results/runs/<timestamp>/` by default or custom `--output-dir`):
```bash
source ../software/venvs/yolo26/bin/activate
source /opt/ros/jazzy/setup.bash
source ../software/ros2_ws/install/setup.bash
source install/setup.bash

python3 evaluation/benchmark_evaluator.py --verify-sec 25
```

---

## Documentation Links

- [AGENTS.md](AGENTS.md): Operating contract and safety rules for AI coding assistants.
- [PROGRESS.md](PROGRESS.md): Verified milestones, known limitations, and next architectural steps.
- [docs/project_overview.md](docs/project_overview.md): High-level system design and component overview.
- [docs/system_contract.md](docs/system_contract.md): Detailed ROS 2 topic, QoS, and interface specifications.
- [src/uav_perception/README.md](src/uav_perception/README.md): Perception package modules, parameters, and dependency tiers.
- [src/uav_control/README.md](src/uav_control/README.md): Offboard altitude control node usage.

---

## Current Limitations

- **Gimbal-Only Tracking**: The UAV body hovers at its takeoff position and does not chase targets horizontally.
- **No MotionArbiter**: No arbitration component exists to distribute errors between the gimbal and drone body.
- **Tracking Continuity**: Identity management and gimbal control have component and simulation evidence, but yaw/crossing/occlusion/re-entry continuity still fails acceptance. Source-age checks reject results that expire during inference; see [current progress](PROGRESS.md) and [timing verification](docs/tracking/source_age_verification_2026-10-15.md) for current test/runtime results.
