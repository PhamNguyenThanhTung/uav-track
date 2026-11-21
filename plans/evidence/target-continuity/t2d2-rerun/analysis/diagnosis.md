# T2D.1 Diagnosis & Initial Condition Stabilization Report

**Verdict**: `T2D.1 FAIL — INITIAL UAV CONDITION STILL UNSTABLE`
**Earliest Divergence Layer**: `PX4/UAV`

## 1. Takeoff / Hover Divergence Audit

Before the T2D.1 patch, an audit of the initial takeoff path revealed that `altitude_control` locked noisy, unaligned telemetry on the ground (`hold_x_ = current_x_`, `hold_y_ = current_y_`, `hold_yaw_ = current_yaw_`).
Because PX4 EKF2 heading and local XY position filter noise slightly vary across boots, each run locked a different ground reference. Later at sim ~26.6 s, `scripted_lateral_flight.py` locked a secondary drifted reference.
Consequently, at sim 39 s:
- UAV position differed by **2.88 to 11.04 cm** (gate: 2.0 cm)
- Attitude differed by **0.0544 rad** (gate: 0.0100 rad)

## 2. Canonical Target State Definition

- **Canonical World Position (ENU)**: `(0.0, -2.0, 3.0)` m
- **Canonical World Yaw (ENU)**: `0.0` rad
- **Canonical Local Position (PX4 NED)**: `(0.0, 0.0, -3.0)` m
- **Canonical Local Heading (PX4 NED)**: `1.6733` rad (True East yaw 0 in Gazebo corresponds to magnetic declination in Zurich SDF)

## 3. Position Hold Contract

Readiness requires:
- Horizontal position error: `<= 0.05 m`
- Altitude error: `<= 0.10 m`
- Yaw error: `<= 0.03 rad`
- Linear velocity magnitude: `<= 0.05 m/s`
- Angular velocity magnitude: `<= 0.05 rad/s`
- Maintained for **10 consecutive samples** (~1.0 s at 10 Hz)
- Fixed hard deadline: **sim 39.0 s**

## 4. Initial Condition Comparison Across Three OFF Replicates (sim 39.0 s)

| Metric | OFF-1 | OFF-2 | OFF-3 | Max Pair Delta | Gate Threshold | Pass |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| UAV X @39 (m) | -0.01117 | 0.00335 | -0.01790 | 0.02125 | <= 0.02 m | FAIL |
| UAV Y @39 (m) | -1.98333 | -1.98151 | -1.98531 | 0.00380 | <= 0.02 m | FAIL |
| UAV Z @39 (m) | 2.96980 | 3.05651 | 3.05971 | 0.08990 | <= 0.02 m | FAIL |
| UAV 3D Position Delta @39 (m) | ref | pair | pair | 0.09018 | <= 0.0200 m (2 cm) | FAIL |
| UAV Attitude Delta @39 (rad) | roll=-0.0009, pitch=0.0031, yaw=-0.0120 | roll=-0.0001, pitch=0.0019, yaw=-0.0648 | roll=-0.0008, pitch=0.0014, yaw=-0.0449 | 0.05282 | <= 0.0100 rad | FAIL |
| linear velocity @39 (m/s) | 0.03716 | 0.02723 | 0.00984 | 0.03716 | <= 0.0500 m/s | PASS |
| angular velocity @39 (rad/s) | 0.01074 | 0.00277 | 0.00340 | 0.01074 | <= 0.0500 rad/s | PASS |
| camera pose @39 [X, Y, Z] (m) | [-0.008, -1.763, 3.065] | [0.018, -1.762, 3.151] | [-0.008, -1.765, 3.155] | 0.09070 | <= 0.0200 m | FAIL |
| enrollment time (sim s) | 40.000 | 40.000 | 40.000 | 0.000 | fixed (diff = 0.000 s) | PASS |
| actor max delta @39 (m) | 0.000 | 0.000 | 0.000 | 0.00000 | <= 0.0100 m | PASS |
| bbox at enrollment [x, y, w, h] | [195.9, 213.1, 448.6, 530.4] | [166.7, 243.8, 427.4, 547.7] | [191.9, 246.0, 445.2, 548.9] | downstream metric | informational | PASS |
| appearance at enrollment | -1.0000 | -1.0000 | -1.0000 | downstream metric | informational | PASS |
| first native guard reason | initial_selection | initial_selection | initial_selection | downstream metric | informational | PASS |
| native accepted count | 767 | 884 | 782 | 117 | informational | PASS |
| Stage A bbox MAE (px) | ref | pair | pair | 0.00 | informational | PASS |
| Stage A appearance MAE | ref | pair | pair | 0.0000 | informational | PASS |
| Stage A raw_id agreement | ref | pair | pair | 1.0000 | informational | PASS |

## 5. Earliest Divergence Analysis

- Before patch: **PX4 / UAV world pose** at sim ~2.5 s on ground.
- After patch: Earliest divergence layer is **`PX4/UAV`**.

## 6. Safety and Lifecycle Verification

- Native replay mismatches: `0` across all runs.
- Safety events: `0 wrong / 0 unknown` across all runs.
- Landing, disarm, and process cleanup: `PASS` across all runs.

