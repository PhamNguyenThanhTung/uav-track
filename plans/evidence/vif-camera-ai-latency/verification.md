# Verification and Evidence: Camera-to-AI and Live-View Latency

Date: 2026-11-16
Commit: `451c93d6f2a0a23eb6fd4ccb3840d6291076909c`
Worktree: Current `main` with preserved pre-existing edits

## 1. Environment, CUDA, and Model Verification

- **Host & GPU**: Lenovo LOQ 15APH8 (82XT), NVIDIA GeForce RTX 4060 Laptop GPU (8188 MiB), Driver `580.178.04`, CUDA `13.0`.
- **PyTorch**: `2.6.0+cu124`, `torch.cuda.is_available() == True`, Device: `NVIDIA GeForce RTX 4060 Laptop GPU`.
- **ONNX Runtime**: `1.30.0` with providers `['TensorrtExecutionProvider', 'CUDAExecutionProvider', 'CPUExecutionProvider']`.
- **ReID Model**: `yolo26n-reid.onnx` session initialized successfully with active `CUDAExecutionProvider`.
- **YOLO Detector**: `yolo26n.pt` with CUDA Graph active on warmed shape.
- **Source**: Confirmed ROS topic `/custom_x500/camera/image_raw` (RGB8 1280×720 at 30 Hz).

Artifacts: `plans/evidence/vif-camera-ai-latency/baseline_environment.txt`

## 2. Live Demo Reproduction

Command:
```bash
./launch_live_demo.sh --performance-debug --hover-time 15
```
- **Exit Status**: 0 (`RESULT: PASS`).
- **Telemetry Check**: Armed hover reached at 1.80 m, tracking for 15.0 s, 1,153 camera frames received, 414 detection messages (27.6 FPS), 59 positive detection arrays.
- **Landing Confirmation**: Touchdown and motor disarm confirmed by telemetry (`landed=true`, `arming_state=1`, `NED z=-0.036 m`).
- **Process Cleanup**: All 7 owned process groups (`viewer`, `yolo_detector`, `altitude_control`, `px4`, `bridge`, `gazebo`, `agent`) terminated cleanly.
- **Artifacts**: `evaluation/results/runs/live_demo_20261116T141413Z_12032/`

## 3. Matched Baseline Benchmark (Three-Person SITL Scenario)

Three sequential trials executed with identical configuration to establish baseline:
- ROS Domain: 142
- Gazebo Partitions: `vif_profile_b1`, `vif_profile_b2`, `vif_profile_b3`
- DDS Profile: `src/uav_perception/config/fastdds_images.xml` (Fast DDS image transport)
- Pipeline profiler: `profile_perception_pipeline.py --duration 260 --warmup-frames 10 --gz-clock-topic /world/tracking_3_people_reentry_test/clock --stop-source-time 236 --display`
- Simulator: `TRACKING_PERFORMANCE_DEBUG=true TRACKING_GUARD_DEBUG=false ./simulation/run_tracking_3_people_test.sh`

### Baseline Measurements Table (Recomputed with Corrected Causal Display Metrics)

| Metric | Baseline 1 (`b1`) | Baseline 2 (`b2`) | Baseline 3 (`b3`) | Baseline Median | Baseline Spread | Target | Result |
|---|---:|---:|---:|---:|---:|---:|---|
| **Completed AI FPS** | 23.20 | 23.30 | 23.48 | **23.30** | 0.28 | ≥ 12.0 FPS | **PASS (+94.2%)** |
| **Decision Age p95 (ms)** | 104.0 | 104.0 | 104.0 | **104.0** | 0.00 | < 200.0 ms | **PASS (-48.0%)** |
| Decision Age p50 (ms) | 56.0 | 56.0 | 56.0 | 56.0 | 0.00 | — | — |
| Output Age p95 (ms) | 104.0 | 104.0 | 104.0 | 104.0 | 0.00 | — | — |
| Receive Age p95 (ms) | 44.0 | 40.0 | 44.0 | 44.0 | 4.00 | — | — |
| Queue Wait p95 (ms) | 34.46 | 33.87 | 34.28 | 34.28 | 0.59 | — | — |
| DDS Transport p95 (ms) | 2.54 | 2.59 | 2.76 | 2.59 | 0.22 | — | — |
| YOLO Latency p95 (ms) | 8.79 | 8.57 | 8.56 | 8.57 | 0.23 | — | — |
| Tracker Latency p95 (ms) | 66.63 | 67.20 | 67.08 | 67.08 | 0.57 | — | — |
| ReID Latency p95 (ms) | 63.84 | 64.37 | 64.19 | 64.19 | 0.53 | — | — |
| Annotation Publish p95 (ms) | 14.35 | 14.48 | 13.91 | 14.35 | 0.57 | — | — |
| **Observation-to-Paint p95 (ms)** | 122.00 | 122.14 | 120.57 | **122.00** | 1.57 | — | **VALID** |
| **Paint Gap p95 (ms)** | 91.91 | 92.71 | 92.18 | **92.18** | 0.80 | — | **VALID** |
| Paint Source-Clock Age p95 (ms) | 128.00 | 128.00 | 124.00 | 128.00 | 4.00 | — | **VALID** |
| Painted FPS | 23.20 | 23.30 | 23.48 | 23.30 | 0.28 | — | — |
| Paint Coverage | 77.31% | 77.68% | 78.25% | 77.68% | 0.94% | — | **VALID** |
| CUDA Graph Active | 100% | 100% | 100% | 100% | 0 | 100% | **PASS** |
| Simulator RTF | 0.9999 | 0.9999 | 0.9999 | 0.9999 | 0.0000 | ~1.0 | **PASS** |
| Telemetry Landing Check | `landed=true` | `landed=true` | `landed=true` | `landed=true` | — | Touchdown & disarm | **PASS** |
| Process Exit Status | 0 | 0 | 0 | 0 | 0 | 0 | **PASS** |

### Artifact Paths
- Baseline 1: `evaluation/results/runs/vif_profile_b1/` and `evaluation/results/runs/tracking_3_people_20261116T071704Z/`
- Baseline 2: `evaluation/results/runs/vif_profile_b2/` and `evaluation/results/runs/tracking_3_people_20261116T072729Z/`
- Baseline 3: `evaluation/results/runs/vif_profile_b3/` and `evaluation/results/runs/tracking_3_people_20261116T073217Z/`

## 4. Candidate Screening & Optimization Status

### Candidate 1 Screening Run (`c1`) vs Baseline
There were three baseline runs (`b1`, `b2`, `b3`) and one candidate screening run (`c1`), **not three matched A/B pairs**. The candidate was evaluated in a single screening trial. Because the candidate failed to show end-to-end improvement on decision-age or camera-to-paint metrics, it was discarded; this single screening run is not a full paired acceptance.

**Candidate 1: ROI-Only HUD Alpha Blending in `yolo_detector.py`**
- Hypothesis: Reducing full-frame copy and alpha blending to the HUD bounding slice (`vis_img[:56, :]`) would reduce annotation drawing latency, lower callback duration, and improve observation-to-paint and decision age.

### Candidate Screening Comparison Table

| Metric | Baseline Median | Candidate 1 (`c1`) | Delta | Required Improvement | Verdict |
|---|---:|---:|---:|---:|---|
| Annotation Publish p95 (ms) | 14.35 | 12.71 | -1.64 ms (-11.4%) | — | Stage improved |
| **Decision Age p95 (ms)** | **104.0** | **104.0** | **0.00 ms (0.0%)** | > 10% (> 10.4 ms) | **FAIL (No change)** |
| **Observation-to-Paint p95 (ms)** | **122.00** | **122.45** | **+0.45 ms (+0.37%)** | > 10% (> 12.2 ms) | **FAIL (Regression)** |
| **Paint Gap p95 (ms)** | **92.18** | **93.19** | **+1.01 ms (+1.10%)** | > 10% (> 9.2 ms) | **FAIL (Regression)** |
| Paint Source-Clock Age p95 (ms) | 128.00 | 128.00 | 0.00 ms (0.0%) | — | No change |
| Paint Coverage | 77.68% | 75.66% | -2.02% | — | Slight drop |
| Completed AI FPS | 23.30 | 22.70 | -0.60 FPS (-2.57%) | No material drop | Within noise |
| Completed Frames | 4,732 | 4,612 | -120 frames (-2.54%) | — | — |

Artifacts: `evaluation/results/runs/vif_profile_c1/` and `evaluation/results/runs/tracking_3_people_20261116T073940Z/`

### Root Cause Analysis & Blocker Status

1. **Measured Root Cause for Candidate 1 Outcome (Decision Path Decoupling)**:
   In `yolo_detector.py`, the target decision and gimbal setpoints are published at line 554 (`detections_pub.publish(det_msg)`), and `output_publish_mono_ns` is captured at line 556. Annotation rendering occurs afterwards in lines 573–650. Therefore, optimizing HUD rendering cannot reduce the decision age of the active frame. In live display, presentation is driven by the GUI rendering rate; drawing the HUD faster in the callback did not decrease observation-to-paint p95. Candidate 1 was discarded and `yolo_detector.py` was restored to its baseline state at `451c93d`.

2. **Unverified Hypotheses on ReID Dynamic-Shape Microbenchmarking**:
   - Observations in full simulation show ReID latency in crowded intervals (`source_stamp >= 66 s`, during crossing and occlusion) with p50 of 8.65 ms, p95 of 63.84 ms, and max of 110.91 ms.
   - Statements regarding standalone ONNX Runtime microbenchmarking (batch latency of 1.09 ms vs 30.64–58.54 ms under alternating batch shapes) and cuDNN numerical embedding drift (`0.000148`) currently lack raw recorded artifact paths or reproducible commands in `plans/evidence/vif-camera-ai-latency/`.
   - In accordance with review findings, these figures are classified as **unverified hypotheses** rather than measured blockers.

3. **Final Optimization Status: BLOCKED**:
   Optimization is marked **BLOCKED** because:
   - No candidate met the spec acceptance criteria (> 10% primary p95 improvement over baseline spread across paired trials).
   - Changing models, batching across timestamps, altering precision, modifying tracker schedules, or introducing external video frameworks are prohibited by the project specification and quality contract.
   - The current baseline already satisfies the stated project targets:
     - Completed AI FPS: **23.30 FPS** (Target: ≥ 12.0 FPS, **PASS +94.2%**)
     - Decision Age p95: **104.0 ms** (Target: < 200.0 ms, **PASS -48.0%**)

## 5. Verification Checks

- `python3 -m pytest -v evaluation/test_profile_perception_pipeline.py` — **PASS** (7/7 passed, exit code 0).
  - Covers: exact CDR nanosecond decoding, clock domain separation, display join & gaps, duplicate stamps where only later duplicate follows paint, stale source-clock data and negative ages, headless coverage reporting null, and ambiguous/non-exact PID discovery.
- `python3 -m py_compile evaluation/profile_perception_pipeline.py evaluation/test_profile_perception_pipeline.py` — **PASS** (exit code 0).
- `git diff --check` — **PASS** (exit code 0, 0 whitespace or formatting errors).
- Reprocessed raw stream artifacts (`b1`, `b2`, `b3`, `c1`) offline with corrected causal join — **PASS** (exit code 0, all metrics valid).
