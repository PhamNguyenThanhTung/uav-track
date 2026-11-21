# Reduce camera-to-AI and live-view lag

## Source and starting point

- Source confirmed by the user: ROS topic `/custom_x500/camera/image_raw`, through YOLO26/BoT-SORT to `/yolo/annotated_image` and the viewer. Profile this existing Gazebo/ROS path; do not add or infer an external VIF endpoint. Any later request to connect a different physical/remote source needs its own identified input and access details. Simulator results apply to Gazebo/ROS only.
- Baseline is the current worktree on `main` at `451c93d`, including existing edits. Capture its relevant source/configuration and `git status --short` before editing. Preserve the existing CUDA Graph fix and all unrelated changes, including untracked files and staged moves. Confirm measured imports resolve to the intended source tree.
- The recent GUI demo passed with 63 nonempty detection arrays during 20 s and confirmed landing. Its steady log shows ~25–30 completed FPS and ~5–6 ms YOLO call time in this scene. The result is startup/flight evidence. Use a new capture for frame-age or paint metrics. See [run result](../evaluation/results/runs/live_demo_20261116T125106Z_5681/result.json) and [YOLO log](../evaluation/results/runs/live_demo_20261116T125106Z_5681/yolo_detector.log).
- The October three-person audit found tracker p95 ~178 ms, nested ReID p95 ~166 ms and ~10 unique Qt paints/s in a controlled viewer run. A later audit retained lazy annotation and rolled back the worker and CUDA I/O binding experiments after ROS measurements. Treat these as hypotheses and prior results. Use fresh matched captures. See [pipeline audit](../docs/performance/perception_video_pipeline_audit.md) and [follow-up experiments](../docs/performance/perception_concurrency_reid_experiments.md).

## Sequence and ownership

`Confirm source → verify CUDA and runtime → capture baseline → identify one bottleneck → test one candidate → repeat A/B and validate behavior → independent review`

One Anti package owns measurement, one candidate, focused tests and evidence. Start with `evaluation/profile_perception_pipeline.py`, `evaluation/test_profile_perception_pipeline.py` and existing launcher/observer commands. Modify the profiler only if a required timestamp or measurement is missing. An opt-in diagnostic argument in `simulation/run_live_demo.py` is in scope if profiling the actual GUI path requires it. After attribution, touch only the relevant project-owned runtime file and its nearest tests, such as `src/uav_perception/uav_perception/{image_utils,gpu_inference,botsort_adapter,yolo_detector}.py` or the existing bridge/DDS config if transport is proven limiting. Record chosen files and the evidence for the choice. Keep flight control, Gazebo worlds, guard logic, models and external software outside the package.

## Baseline before optimization

1. Run the documented ROS/venv setup below. Capture `nvidia-smi`, PyTorch CUDA availability and ONNX Runtime providers before and after, and check the real process for CUDA Graph activity and CUDA ReID. Run sequentially with no competing simulator/GPU benchmark. Document invalid trials. Investigate and retry a transient GPU probe before declaring it unavailable.
2. Reproduce the visible symptom with `./launch_live_demo.sh --hover-time 30`. Record source and viewer, where the lag appears, and result/log paths. Use the existing profiler and enable `enable_performance_debug` at node startup if profiling this demo. Use the three-person test runner below for repeatable stress evidence. Capture GUI/viewer-on first if the issue is visible on screen. Keep subscriber load and all diagnostics identical in each comparison. A no-annotation-observer case can help attribute display load.
3. Record native camera and ROS raw receive rates, perception receipts and completed AI FPS, annotated arrivals and unique painted FPS with paint-gap p95. Capture p50/p95/max and sample counts for raw delivery and callback age, queue wait, YOLO, tracker and the nested ReID/GMC stages, decision/output source age, and annotation or display. Save source-stamp coverage, rejected/expired/skipped counts, real-time factor and resource samples. Compare identical scenario/source-time intervals after warm-up with equivalent actor/crop mix. The current profiler warms for 10 completed frames and supports a stop source time, but not an arbitrary start source time; capture the same full scenario through 236 s by default. Do not claim a narrower time window unless the capture method supports and verifies it. Preserve clock domains. For display age, join native observation, annotated arrival and Qt paint by exact source stamp using the local monotonic clock, and report observation-to-paint age and coverage. Report source-clock age separately. Qt paints describe the profiler's viewer. Use an actual presentation measurement before making a claim about rqt or the compositor. Missing timestamps or streams make that metric unavailable.
4. Select the largest repeatable contributor to the reported lag. Inspect per-frame overlap before attributing p95 and account for nested timings once. If raw delivery is healthy but displayed output lags, investigate annotation and paint. If AI age rises in crowded intervals, inspect per-frame ReID crop/preprocess/ORT timing and scheduling before choosing a fix. Show that the proposed change addresses the measured cost. Keep the existing queue/executor, video framework, codec and models. Revisit prior rejected experiments only with fresh evidence, and escalate any candidate that needs changes to pipeline architecture or behavior.

## Commands

From the repository root:

```bash
source ../software/venvs/yolo26/bin/activate
source /opt/ros/jazzy/setup.bash
source ../software/ros2_ws/install/setup.bash
source install/setup.bash
export PYTHONPATH="src/uav_perception:src/uav_control:evaluation:${PYTHONPATH:-}"
nvidia-smi
python3 -c 'import torch, onnxruntime as ort; print(torch.cuda.is_available(), ort.get_available_providers())'
```

For a three-person case, choose the same unused `ROS_DOMAIN_ID` and unique `GZ_PARTITION` in both terminals. Set both DDS profile variables to the repo's `src/uav_perception/config/fastdds_images.xml`. Ensure PX4 instance 0 and the XRCE agent port are free before launch. Start the profiler first with a new output path. See `--help` for resource sampling by perception PID. Stop only processes owned by the trial.

```bash
# Profiler terminal. Choose a new output path for each trial.
capture_dir="evaluation/results/runs/vif_profile_<unique-run-id>"
python3 evaluation/profile_perception_pipeline.py \
  --output-dir "$capture_dir" --duration 240 --warmup-frames 10 \
  --gz-clock-topic /world/tracking_3_people_reentry_test/clock \
  --stop-source-time 236 --display

# Simulator terminal
TRACKING_PERFORMANCE_DEBUG=true TRACKING_GUARD_DEBUG=false \
  ./simulation/run_tracking_3_people_test.sh
```

Use `--no-annotated-observer` instead of `--display` only in the separate headless comparison. Collect a guard-debug run for replay separately from timing if debug overhead changes the workload. Supply that run directory as `$guard_capture`.

```bash
python3 evaluation/replay_target_reacquisition.py \
  --capture "$guard_capture" --output-dir "$replay_dir"
mapfile -t evaluation_tests < <(rg --files evaluation -g 'test_*.py')
RUN_BOTSORT_REID_RUNTIME=1 python3 -m pytest -q src/uav_perception/test "${evaluation_tests[@]}"
git diff --check
```

Run `bash -n` on any changed launcher and `py_compile` on changed Python files. Re-run the normal visible demo to verify the final path, including stock failsafes and telemetry-confirmed touchdown/disarm.

## Acceptance and stop conditions

- Declare the primary metric and matching workload before coding. Use decision/output-age p95 for AI lag or exact-stamp observation-to-paint p95/paint-gap p95 for a display problem, backed by the corresponding ingress, stage or paint data. Run at least three matched baseline/candidate pairs with alternating order, identical configuration and sufficient samples in the same loaded interval. To retain the candidate, require the median primary p95 improvement to exceed both 10% and the baseline's observed run-to-run spread. Require improvement in at least two pairs, with no material regression beyond baseline variability in completed FPS, source freshness, paint rate or resource stability. Report the project's ≥12 AI FPS and <200 ms decision-age p95 targets as separate measured outcomes.
- Preserve detector, tracker, ReID/GMC, identity, freshness, reset/watchdog, gimbal and landing behavior. Keep the same weights, precision, image geometry, clock, topic schemas and frame headers. Preserve bounded input handling and stale-frame rejection. On fixed inputs require equivalent detections/decisions for the runtime path touched. In the scenario capture verify zero runtime replay mismatches, no new wrong/unknown accepted identities, and no material loss in target coverage or recovery. The existing identity-continuity gate is independent. The visible demo and runner must exit cleanly with landing and disarm evidence.
- Return baseline evidence with a concrete blocker if the requested source is unknown or inaccessible, CUDA/ReID cannot be verified after retry, the symptom is not reproduced or cannot be attributed, the clocks/paint data cannot support the chosen metric, or paired trials cannot beat noise without a behavior change. Discard only the candidate if checks fail or improvement is inconclusive. Preserve the original dirty baseline.
- Store raw artifacts in unique `evaluation/results/runs/` directories and a short command/status and before/after summary in `plans/evidence/vif-camera-ai-latency/`. Report `DELIVERED`, `BLOCKED`, or `FAILED`, files touched, evidence paths, and the exact metric and workload improved or measured.
