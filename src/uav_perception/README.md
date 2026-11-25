# uav_perception

ROS 2 package for YOLO26 person detection, BoT-SORT tracking, target identity protection, and gimbal visual servoing.

## Runtime path

`/custom_x500/camera/image_raw` → `PerceptionNode` (ROS I/O & freshness) → `TrackingPipeline` (YOLO & BoT-SORT) → `TargetIdentityManager` (logical identity) → `GimbalController` (yaw/pitch servoing math) → gimbal yaw/pitch commands. Only fresh, identity-validated detector measurements are published as `/yolo/detections` or used to update the gimbal. Ambiguous observations produce no target bbox. Ordinary LOST retains the enrolled identity and evaluates evidence for recovery; `/yolo/reset_target` explicitly permits selecting a new target.

The tracker uses the installed Ultralytics BoT-SORT implementation. Its upstream parameters are in [`config/botsort.yaml`](config/botsort.yaml): ORB global motion compensation, enabled ReID, `yolo26n-reid.onnx`, and upstream thresholds. The same current-frame affine GMC transform moves the target guard's short motion history into the camera's current image coordinates. ReID weights are downloaded to `~/.cache/uav_perception/`, outside the repository. Startup fails if the configured ONNX model, ReID encoder, or CUDAExecutionProvider is unavailable; it does not silently fall back to IoU-only tracking.

The adapter rejects malformed, nonfinite, singular or orientation-reversing GMC matrices through the native tracker's identity-transform fallback, and reports that fallback to the guard and telemetry. ORB fitting is unchanged. This validity correction is independent of the rejected identity-policy experiments; see the [redesign review](../../docs/tracking/target_guard_redesign_report.md).

Image source age is checked on ingress and again after detector/tracker work, before identity learning and gimbal output. Late results publish an empty target and hold the gimbal setpoint; their GMC still advances existing motion history without teaching identity. Two executor threads let `/clock` advance during inference, while images, target reset and the watchdog share one serialized callback group. A paused simulation does not expire an image by wall time alone. See [source-age verification](../../docs/tracking/source_age_verification_2026-10-15.md); tracking continuity remains below acceptance.

## Performance options and measurements

`enable_cuda_graph` defaults to true on CUDA and replays the existing YOLO forward pass at the warmed camera tensor shape. Unsupported shapes or prediction modes permanently fall back to eager inference. `enable_performance_debug` defaults to false; when enabled it publishes `/yolo/performance` stage timings without changing `/yolo/telemetry`. Simulation launchers also accept `TRACKING_CUDA_GRAPH=false` for an eager comparison and `TRACKING_PERFORMANCE_DEBUG=true` for profiling.

`enable_lazy_diagnostics` defaults to true: annotation/HUD rendering and image publication are skipped when `/yolo/annotated_image` has no subscribers. A connected viewer receives the original image rendering. Set it to false for the previous always-render behavior. Guard JPEG remains controlled by the existing `enable_guard_debug` option. No perception or diagnostics worker is used. The [concurrency/ReID experiments](../../docs/performance/perception_concurrency_reid_experiments.md) record the controlled comparisons and rejected candidates.

Performance debugging also measures actual native `/clock` callback counts/CPU/thread activity and separates guard JPEG, annotation and ReID transfer/backend stages. Production clock frequency is unchanged.

The transport profile in `config/fastdds_images.xml` increases Fast DDS capacity for the 1280×720 RGB image payload. The launchers use it by default and respect `FASTDDS_DEFAULT_PROFILES_FILE` or `FASTRTPS_DEFAULT_PROFILES_FILE` overrides. See the measured [perception/video pipeline audit](../../docs/performance/perception_video_pipeline_audit.md) for source, receive, processing and display FPS, latency percentiles, controlled comparisons and limitations.

## Modules

- `perception_node.py`: implements `PerceptionNode` (setting ROS runtime node name to `yolo_detector`), which owns ROS I/O, pipeline orchestration, freshness checks, HUD rendering, and telemetry publication. `setup.py` maps the installed `yolo_detector` executable directly to `perception_node:main`.
- `yolo_detector.py`: backwards-compatible Python module and import shim (provides legacy `YOLODetectorNode` alias and re-exports `main` so `python3 -m uav_perception.yolo_detector` remains valid).
- `tracking.py`: implements the ROS-independent `TrackingPipeline`, encapsulating YOLO person detection and BoT-SORT multi-object tracking (ORB GMC, pretrained ReID, and association).
- `botsort_adapter.py`: validates runtime backends and maps only activated current-frame tracks to original detector bbox/confidence by detection index; records ReID/GMC timing and fallback counts.
- `clock_metrics.py`: opt-in measurement of the existing ROS time-source callback, preserving native clock handling.
- `frame_freshness.py`: rejects stale or non-monotonic camera frames and detects a stalled stream while respecting simulated-clock pauses.
- `target_identity.py`: implements `TargetIdentityManager`, owning logical identity state and preserving one logical person across tracker-ID changes; maintains a protected appearance anchor, bounded references, short motion history, and optional HSV torso cue; states are `SEARCHING`, `TRACKING`, `UNCERTAIN`, `PREDICTING`, and `LOST`. Reacquisition needs strong identity evidence and three fresh stable confirmations on clean crops (or, while `LOST`, an untruncated unambiguous crop with torso-cue similarity ≥ 0.95); weak frames of the pending track are held, never counted. The gallery keeps the anchor plus up to 31 references. A clock rewind invalidates the session until reset.
- `gimbal_controller.py`: implements `GimbalController`, computing visual servoing yaw/pitch math with EMA smoothing, deadband filtering, rate limits, and joint limits.
- `image_utils.py`: ROS image decoding/encoding and generic torso HSV descriptor.

## Dependencies

ROS dependencies are declared in `package.xml`. Python runtime packages for the project's Python 3.12 perception virtual environment are listed in [`requirements-perception.txt`](requirements-perception.txt): NumPy, Ultralytics 8.4.164, ONNX, ONNX Runtime GPU, protobuf, and `ml-dtypes` constraints. PyTorch and OpenCV are supplied by the existing environment.

From the project directory, install/update the perception environment with:

```bash
../software/venvs/yolo26/bin/python -m pip install -r src/uav_perception/requirements-perception.txt
```

The runtime requires an NVIDIA driver and CUDA-capable ONNX Runtime provider for pretrained ReID. The detector uses `yolo26n.pt` on the configured device (default `cuda:0`).

Importing the UAV package sets `YOLO_AUTOINSTALL=false` before Ultralytics loads, so normal node startup cannot install or replace Python dependencies. Test collection applies the same protection. Install dependencies explicitly; embedded hosts that import Ultralytics first must set this variable before that import. The [external environment audit](../../docs/performance/external_environment_audit.md) records package/model integrity, retained external settings and verification limits.

## Run

From repository root:
```bash
# Order of sourcing: activate virtualenv first so ROS 2 environment appends cleanly to PYTHONPATH
source ../software/venvs/yolo26/bin/activate
source /opt/ros/jazzy/setup.bash
source ../software/ros2_ws/install/setup.bash
source install/setup.bash

python3 -m uav_perception.yolo_detector --ros-args -p use_sim_time:=true
```

The ROS-Gazebo bridge must publish `/clock` from the active world and provide the configured camera topic before starting the node.

For candidate/gate diagnostics set `enable_guard_debug:=true`. The optional `/yolo/guard_debug` JSON topic includes source inputs, gate/state reasons, and an evaluation JPEG; it is disabled by default. The simulation observer records complete replay inputs and adds independent actor labels outside the guard:

```bash
TRACKING_GUARD_DEBUG=true TRACKING_LATERAL=true TRACKING_WORLD=target_reacquisition_test \
  ./simulation/run_tracking_3_people_test.sh
```

The lateral maneuver uses a simulation-only PX4 setpoint stream after hover, with a bounded 0.6 m NED-y excursion and telemetry recording. Production altitude control and perception flight authority are unchanged. The runner pauses simulation time during perception model startup after hover, then resumes the unchanged scenario; this prevents model loading from consuming the static/yaw intervals.

## Tests

From repository root:
```bash
source ../software/venvs/yolo26/bin/activate
source /opt/ros/jazzy/setup.bash
source ../software/ros2_ws/install/setup.bash
PYTHONPATH="$PYTHONPATH:src/uav_perception:src/uav_control:evaluation" \
  python3 -m pytest -q src/uav_perception/test evaluation/test_*.py
```

The pretrained GPU ReID smoke test is opt-in and can be run with `RUN_BOTSORT_REID_RUNTIME=1`. Set `YOLO_AUTOINSTALL=false` during verification to prevent Ultralytics from changing dependencies when CUDA is unavailable.

### Provisional camera continuation

Disabled by default (`camera_provisional_mode:=off`). `shadow` records candidates without driving the gimbal; `on` routes them to the gimbal. T2C runtime acceptance failed; `on` is for evaluation only.

After a native appearance-only continuation rejection, a fresh, clean, same-ID
measurement with valid motion and no competing identity or unresolved overlap
can supply a provisional camera/gimbal bbox. Native detections and identity
state continue to use the guard result. The provisional record expires with its
source frame. It does not refresh identity references, motion history, timers,
pending confirmation or recovery state.

With guard debug enabled, `camera_target`, `camera_target_kind` and
`provisional_eligible` identify trusted, provisional and absent camera outputs.
The record carries its source stamp and raw ID. This output is camera-only.
Watchdog and flight-control consumers continue to use native trusted state.
