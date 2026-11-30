# Project Progress

## Active Architecture

The system operates an end-to-end simulation, flight control, perception, and tracking pipeline:

- **Simulation & Autopilot**: Gazebo Harmonic with custom X500 model (`custom_x500_gimbal_down`), downward 3-DOF gimbal, 1280×720 RGB camera, and PX4 SITL v1.17 connected via Micro XRCE-DDS Agent.
- **Flight Control**: C++ ROS 2 package `uav_control` (`AltitudeControlNode`), decoupled from perception. Regulates target altitude in NED coordinates ($z = -\text{target\_altitude}$) and locks horizontal position ($X, Y$). Dynamic parameter updates validate finite float bounds and preserve state atomically on rejection.
- **Perception & Tracking**: Python ROS 2 package `uav_perception` (`yolo_detector`). Integrates YOLO26n person detection on CUDA, Ultralytics BoT-SORT multi-object tracking with ORB global motion compensation (GMC), pretrained ONNX Re-ID (`yolo26n-reid.onnx` on `CUDAExecutionProvider`), `TargetIdentityManager`, and proportional closed-loop gimbal visual servoing (`GimbalController`).
- **Performance & Freshness**: Source-age freshness gating rejects stale frames expiring during inference while maintaining GMC motion history. CUDA Graph forward replay optimizes YOLO inference latency. Lazy rendering skips HUD annotation when no viewer is subscribed to `/yolo/annotated_image`.
- **Evaluation**: Frame-accurate evaluation framework (`benchmark_evaluator.py`, `audit_camera_fps_accounting.py`) saving to exclusive, non-overwriting run directories under `evaluation/results/runs/`.

---

## Dated Verified Milestones

> Detailed evidence for milestones before B7 (target continuity T0–B6c, failsafe review B0/A7, runner fixes) was removed from the working tree in cleanup commit `53210d2`. It is recoverable from git tag `archive/pre-cleanup-2026-11-30`.

### 2026-11-29 → 2026-11-30: B7 Follow Mode (`uav_follow`) — ACCEPTED in SITL (B7d, SHA `a2703ae`)
- Implemented `uav_follow` (`MotionArbiter`: DISABLED / WAIT_TARGET / FOLLOWING / HOLD, 4 m standoff, 8 m geofence) and an opt-in follow path in `altitude_control` (`enable_follow_input`). `TRACKING_FOLLOW=off|shadow|on` in `simulation/run_tracking_3_people_test.sh`; fault injection `TRACKING_FAULT_INJECT=F1..F4` (requires `on`). Design and locked gates: `plans/evidence/b7/design.md`; scenario: `plans/evidence/b7/scenario.md`.
- B7c (SHA `fb54167`) failed M2 (1.33 m to person A in `HOLD`). B7d (D1 retreat from A in `HOLD(loss_timeout)`, D2 M3 counts valid `HOLD` measurements, D3 R4 scenario check) was implemented at `a2703ae` and all gates were rerun at that SHA: shadow 3/3 PASS (one run replaced under C7: 8 IMU gaps), follow 3/3 PASS (min distance to any actor 2.61 / 2.74 / 2.90 m, gate 2.0 m; M1 0 wrong accepts), F1–F4 4/4 PASS. Results: `plans/evidence/b7/p6_b7d/results.md`. The B7 verdict is ACCEPT for the **simulated, scripted three-person scenario** only; the diff review was a self-review (no independent reviewer).
- Known limits: the margin to the 2.0 m gate is 0.61 m and the R4 model was optimistic in B7c; `HOLD` retreats only from the target, not from other people (L2); perception still drops the target for 0.3–1 s often and `HOLD` spells last seconds (L1); the target must differ in clothing color; actors in the scenario face +X (C1), so target turning is not tested; no real-hardware run exists.

### 2026-11-18 → 2026-11-25: Target Continuity T0–A6
- Baseline T0 (`tracking_3_people_20261118T014217Z`): 1,145 accepted target frames, 0 wrong/unknown. Provisional camera continuation (T2B.2/T2C) passed offline but **failed at runtime** (short return at 179.6 s: 0 accepts); it is disabled by default (`camera_provisional_mode:=off`).
- T2D.2 reproducibility (B1): **FAIL** against the 2 cm / 0.01 rad pose gate (max 9.0 cm / 0.053 rad), caused by per-run EKF baro/mag bias; PX4's own estimates agree to ≤ 4 mm / 3 mrad. Pairwise-run reproducibility was dropped. See the T2D.2 verdict.
- Short-return root cause (B3): while `LOST`, reacquisition required three clean crops; person A returned between B and C (box 20–48% overlapped) and one auxiliary-cue dip cleared pending evidence. Baseline recovered the short return in 6/13 captures. See B3.
- Offline gallery/rule evaluation (B3.1) on 13 captures against a predeclared gate selected `FIFO31+R1+R2`: 12/13 short returns recovered, 0 wrong/unknown on 19 captures. See B3.1.
- Implemented (A6, commit `3f93914`): anchor plus 31 FIFO references, occlusion-tolerant `LOST` reacquisition (untruncated, unambiguous crop with torso-cue similarity ≥ 0.95), and weak frames of the pending track held without counting. Replay of 19 captures matched the offline variant exactly; test suite **322 passed, 38 subtests**; `uav_control` 32 tests, 0 failures, 2 skipped.
- One SITL confirmation run (`tracking_3_people_20261125T015148Z`) against the matched OFF control: 46 short-return accepts (control 0), 1,295 vs 884 accepted, `LOST` 63.9 s vs 97.6 s, 0 wrong/unknown; replay matched runtime exactly. See the A6 verdict. This is N = 1 in one scenario, not sprint acceptance.

### 2026-11-16: SITL Demo, Camera Benchmark & Cleanup
- Verified the flight-parameter guard, camera-audit output protection, and perception cleanup; the full CUDA/ReID test suite reported **189 passed**.
- A live SITL GUI run received 1,346 raw camera frames and 63 nonempty detection arrays, then confirmed touchdown and disarm. The viewer process exited cleanly; its rendered window was not inspected automatically.
- Three short on/off pairs found no material change in simulator RTF or source-camera FPS from the secondary camera. Keep its configuration unchanged pending a user-visible comparison.
- After a cold power cycle the RTX 4060 was again available to CUDA, and the live demo completed. One intermittent `nvidia-smi` no-device result remains unexplained.
- See the [secondary-camera benchmark](docs/simulation/secondary_camera_benchmark_report.md) and runner/runtime verification.

### 2026-10-16: Perception Concurrency & Lazy Diagnostics Optimization
- Evaluated latest-frame perception workers, clock rates, and diagnostic concurrency. Selected default `enable_lazy_diagnostics=true`: skips HUD rendering and encoding when `/yolo/annotated_image` has no active subscribers.
- Headless perception throughput improved from **12.36 FPS** to **17.83 FPS**; viewer-connected rate maintains **10.94 FPS**. Full simulation runs reached **10.63 AI FPS** with clean landing.
- Full test suite achieved **187 passed, 32 subtests passed** with actual CUDA and ReID enabled (`RUN_BOTSORT_REID_RUNTIME=1`).
- See [perception concurrency and ReID experiments report](docs/performance/perception_concurrency_reid_experiments.md).

### 2026-10-16: External Environment & Dependency Integrity Audit
- Validated external package integrity: GPU ONNX Runtime 1.30.0 active, 28,712 installed package file hashes verified against distribution records.
- Added project-level auto-install guard (`YOLO_AUTOINSTALL=false`) to prevent Ultralytics from replacing GPU ONNX Runtime with CPU wheels.
- Full test suite verified at **183 tests PASS** with CUDA/ReID enabled.
- See [external environment audit](docs/performance/external_environment_audit.md).

### 2026-10-16: Perception Video Pipeline & Latency Optimization
- Tuned Fast DDS transport profile (`config/fastdds_images.xml`) for 1280×720 RGB payload; enabled CUDA Graph forward pass replay.
- Processing rate on 30 FPS camera increased from **8.49 FPS** to **11.34 FPS**; decision-age p95 reduced from **186 ms** to **112 ms**; CUDA Graph forward pass p50 reduced from **36.7 ms** to **15.0 ms**.
- Completed full 236-second simulation run (1,510 profiled frames) with clean landing and shutdown.
- See [perception and video pipeline audit](docs/performance/perception_video_pipeline_audit.md).

### 2026-10-15: Source-Age Freshness Checks & Clock Handling
- Implemented strict source-time freshness checks (0.75 s budget) at image ingress and after detector/tracker execution.
- Configured multithreaded ROS executor separating `/clock` from image callbacks, preventing simulated clock starvation during inference.
- Verified test suite at **175 tests PASS** with actual CUDA Re-ID and ROS clock rewind/pause tests.
- See [source-age verification report](docs/tracking/source_age_verification_2026-10-15.md).

### 2026-10-14: BoT-SORT Migration & Target Reacquisition
- Migrated tracking backend from legacy DeepSORT to Ultralytics BoT-SORT with ORB global motion compensation and ONNX Re-ID.
- Verified autonomous reacquisition of target person across multiple field-of-view exits and re-entries in `tracking_3_people_reentry_test` scenario.
- See [BoT-SORT migration report](docs/tracking/botsort_migration_report.md) and [target reacquisition report](docs/tracking/target_reacquisition_report.md). Historical DeepSORT reviews archived under `docs/archive/pre-botsort/`.

---

## Current Limitations

- **Tracking Continuity**: Re-entry reacquisition is confirmed in SITL for 3 returns over 2 A6-code runs (1 short, 2 long) in the colored-costume scene, with 0 wrong accepts (B5). **The B6 holdout (three people in identical grey clothing, simulator segmentation labels) FAILED in 3/3 runs**: 535–860 wrong accepts and 224–303 accepts while A was absent (B6 verdict). Offline B6b diagnosis found that no available signal separates A from B/C in that scene (best AUC 0.63; colored scene ≈ 0.99), and none of 16 pre-registered guard rules met the safety-with-continuity criterion. Wrong episodes start mainly when the guard itself switches to a distractor ID through the spatial-coasting or two-frame reassociation path, not through BoT-SORT ID transfer (6%). Identity safety is therefore demonstrated only when the target's clothing differs in color from distractors (B6b verdict). The B6c intermediate holdout passed no level under its locked rules: 20° hue was safe in 3/3 runs but missed the short-exit recovery gate (the exit mostly did not occur); 10° hue had one wrong accept (a box mixing two people during a crossing); and a brightness-only difference had 383 wrong accepts (B6c verdict). **Operating scope (user decision, 2026-11-27):** the target must wear a color clearly different from nearby people; the demonstrated case is shirts about 110–120° apart in hue, recorded in the [system contract](docs/system_contract.md). Same-clothing support is deferred.
- **Provisional Camera Output**: Disabled by default (`camera_provisional_mode:=off`); `on` is evaluation-only after the T2C runtime failure.
- **SITL Reproducibility**: SITL does not reproduce pose truth below 2 cm across runs because of per-run EKF bias (B1: max 9.0 cm / 0.053 rad; XY ≤ 2.2 cm). Compare runs statistically, not pairwise.
- **GPU Stability**: The RTX 4060 has dropped off the driver twice during runs (2026-11-16, 2026-11-20); record `nvidia-smi` before and after each SITL run.
- **SITL Failsafes**: Since commit `57ae756`, `simulation/run_tracking_3_people_test.sh` (all tracking evaluation captures) runs stock PX4 failsafes like `run_live_demo.py` and `verify_sitl.py`: private PX4 runtime without the local `4001_gz_x500.post`, `PX4_PARAM_*` stripped, a GCS heartbeat (`simulation/gcs_heartbeat.py`), and asserted `NAV_DLL_ACT=2`, `COM_RCL_EXCEPT=0`. Fault injection (killing `altitude_control` in hover) gave Offboard loss → RTL in 12 ms → landed and disarmed in RTL (N = 1). Tracking captures before `57ae756` ran with `NAV_DLL_ACT=0`, `COM_RCL_EXCEPT=4`; no failsafe fired in them before cleanup. `launch_simulation.sh` still boots the shared build directory, where the untracked `.post` and the persisted `parameters.bson` keep those relaxed values. The runner cleanup stops the controller 1 s before Land, so the stock Offboard-loss failsafe briefly fires at the end of each run (benign, at home). Review: B0, A7 verdict.
- **Follow Mode, SITL only**: Horizontal following (`TRACKING_FOLLOW=on`) passed its B7d acceptance gates in the simulated scenario (see B7 above); it is opt-in and untested on hardware or with real people. The default and all baseline captures hover at takeoff coordinates and command gimbal pitch and yaw only.

---

## Next Steps

1. **Perception target loss (L1)**: reduce the 0.3–1 s dropouts of person A (weak ReID at oblique view) in a separate step; B7d only made `HOLD` safer.
2. **Camera Viewing Check**: In the simulator, compare `/custom_x500/camera/image_raw` with `/yolo/annotated_image` in `rqt_image_view` under the same scene before changing the pipeline.
3. **Real-hardware prerequisites**: test perception on real overhead video, add operator target selection and an RC-override-aware Follow on/off control, and split `sim` and `real` configuration profiles. None of these exist yet.
4. **Roadmap**: [next-phase roadmap spec](plans/next-phase-roadmap-spec.md).
