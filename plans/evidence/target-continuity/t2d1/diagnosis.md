# T2D.1 Diagnosis & Initial Condition Evaluation Report

**Verdict**: `T2D.1 BLOCKED — EXISTING INTERFACES CANNOT CANONICALIZE WORLD POSE`
**Status**: `BLOCKED — existing runtime interfaces cannot establish canonical world reference`
**Earliest Divergence Layer**: `PX4/UAV Initial Reference Capture`

---

## 1. Takeoff / Hover Divergence Audit

Audit sequence from spawn to readiness deadline:
```text
spawn
→ PX4 boot
→ arm
→ takeoff
→ hover
→ sim 39.000 s
```

Detailed phase characteristics:
1. **Spawn (sim 0.000 s)**:
   - Gazebo ENU world pose: `[0.0, -2.0, 0.24]` m, roll=0.0, pitch=0.0, yaw=0.0 rad.
   - Linear velocity: `[0.0, 0.0, 0.0]` m/s, angular velocity: `[0.0, 0.0, 0.0]` rad/s.
   - Setpoints: none.

2. **PX4 Boot (sim ~2.5 s - 3.5 s)**:
   - MicroXRCEAgent bridges topics between PX4 and ROS 2.
   - PX4 boots EKF2. Ground sensor noise (magnetometer, IMU, barometer) initializes local NED origin with run-to-run variations.
   - Initial ground telemetry (`/fmu/out/vehicle_local_position_v1`) observed across runs:
     - OFF-1: `x = -0.0060 m, y = +0.0289 m, z = -0.0431 m, yaw = 1.6740 rad`
     - OFF-2: `x = -0.0079 m, y = +0.0086 m, z = -0.0431 m, yaw = 1.6738 rad`
     - OFF-3: `x = -0.0039 m, y = +0.0195 m, z = -0.0431 m, yaw = 1.6739 rad`
   - Difference on ground: up to 2.03 cm in Y before any motor turns.

3. **Arm & Takeoff (sim ~12 s - 15 s)**:
   - Node `uav_control/altitude_control` receives first valid telemetry message.
   - **Critical self-capture event**:
     ```cpp
     if (!position_locked_) {
       hold_x_ = current_x_;
       hold_y_ = current_y_;
       hold_yaw_ = current_yaw_;
       position_locked_ = true;
     }
     ```
   - The production controller locks noisy ground coordinates into private variables `hold_x_`, `hold_y_`, `hold_yaw_`.
   - Node begins publishing continuous 10 Hz `px4_msgs::msg::TrajectorySetpoint` with `position = [hold_x_, hold_y_, -target_altitude_m_]`.
   - Issues Arming and Offboard mode via `/fmu/in/vehicle_command`.

4. **Hover (sim ~22 s - 27 s)**:
   - Vehicle climbs to target altitude (3.0 m).
   - Horizontal position and yaw maintain the locked ground telemetry reference.
   - At sim ~26.6 s, launcher detects stable altitude (-2.75 to -3.25 m).
   - If lateral test control is enabled, `scripted_lateral_flight.py` is started and captures current telemetry as its own reference.

5. **Readiness Deadline (sim 39.000 s)**:
   - At sim 39 s, UAV world positions differ by **4.42 cm** (gate: 2.00 cm).
   - UAV attitude differs by **0.0199 rad** (gate: 0.0100 rad).
   - Camera world pose differs by **4.54 cm**.
   - Downstream enrollment occurs at sim 40.000 s with already-diverged physical views.

---

## 2. Existing Interfaces Audit

An exhaustive audit of all existing ROS 2, PX4, and Gazebo interfaces callable from evaluation without modifying production code:

| Interface | Definition Location | Description | Usable without modifying production? | Behavior-neutral for test? | Viable for canonicalization? |
| :--- | :--- | :--- | :---: | :---: | :---: |
| `altitude_control` parameter service | `src/uav_control/src/altitude_control.cpp` | ROS 2 dynamic parameters: `target_altitude_m`, `publish_rate_hz` | YES | YES | **NO**: Only alters altitude and tick rate. No horizontal (`x`, `y`) or `yaw` parameters exist in production code. |
| `altitude_control` reference override | `src/uav_control/src/altitude_control.cpp` | Non-existent | NO | N/A | **NO**: `hold_x_`, `hold_y_`, `hold_yaw_` are private variables set once on first telemetry. There is no topic, service, action, or parameter callback to override them. |
| PX4 direct setpoint `/fmu/in/trajectory_setpoint` | Micro XRCE-DDS Agent | ROS 2 topic publishing `px4_msgs::msg::TrajectorySetpoint` | Conflict | **NO** | **NO**: `altitude_control` publishes to this exact topic at 10 Hz continuously. Evaluation publishing concurrently results in setpoint collision and flight oscillation. |
| Lateral test control | `evaluation/scripted_lateral_flight.py` | Evaluation script for lateral flight test | YES (Evaluation file) | Conditional | **NO**: Only started after stable hover (sim ~27 s). In testing, PX4 position controller cannot converge from initial drift to `< 2 cm / 0.01 rad` within the remaining 12 s before sim 39 s deadline. |
| Gazebo Harmonic world control | Gazebo Harmonic transport | `/world/${WORLD_NAME}/control` (`gz.msgs.WorldControl`) | YES | YES (pause/resume) | **NO**: Only supports pause, resume, step. No entity pose teleport/reset service is bridged to ROS 2 in `config/sim/ros_gz_bridge.yaml`. |
| Gazebo entity teleportation | Gazebo Harmonic | Dynamic model pose setting | NO bridged interface | **NO** | **NO**: Mid-flight teleport causes PX4 EKF2 innovation divergence, triggering estimator failsafe / disarm. Strictly forbidden by spec. |

---

## 3. Canonical Initial State & Gate Definition

Evaluation Target State:
```text
world position   = [0.0, -2.0, 3.0] m (ENU)
world yaw        ≈ 0.0 rad (ENU) / 1.6733 rad (PX4 NED Zurich declination)
linear velocity  ≈ [0.0, 0.0, 0.0] m/s
angular velocity ≈ [0.0, 0.0, 0.0] rad/s
```

Hard Evaluation Gates:
- `max_pair_position_delta <= 0.02 m (2 cm)`
- `max_pair_attitude_delta <= 0.01 rad`
- Readiness deadline: **sim 39.000 s**
- Enrollment epoch: **sim 40.000 s**

---

## 4. Evaluation-Only Canonicalization Analysis

Specification Section 4 explicitly dictates:
> "Chỉ được dùng harness để:
> - gửi existing setpoints;
> - chờ pose converge;
> - kiểm consecutive stable samples;
> - FAIL nếu chưa converge trước deadline.
>
> Không được:
> - sửa controller để controller hiểu thêm canonical target;
> - thêm parameter vào controller;
> - thay cách controller lock reference;
> - thay estimator;
> - teleport UAV nếu reset/teleport interface không tồn tại sẵn.
>
> **Nếu controller hiện tại tự capture reference và không có interface sẵn để override:
> ghi: `BLOCKED — existing runtime interfaces cannot establish canonical world reference` và dừng.**"

### Analysis Findings:
1. Production node `AltitudeControlNode` (`src/uav_control/src/altitude_control.cpp`) automatically captures its horizontal reference (`hold_x_ = current_x_`, `hold_y_ = current_y_`, `hold_yaw_ = current_yaw_`) from the first telemetry frame received on the ground.
2. In production code, `AltitudeControlNode` provides **zero interfaces** (no ROS parameter, no subscription, no service) to specify or override `hold_x_`, `hold_y_`, or `hold_yaw_`.
3. Adding new parameters or modifying reference-locking in `altitude_control.cpp` is strictly prohibited by Hard Scope ("Production code là READ-ONLY; KHÔNG sửa altitude controller, KHÔNG thêm parameter mới vào production nodes").
4. Evaluation harness cannot override the setpoint stream without competing with the 10 Hz production setpoint publisher.
5. Teleporting the UAV is prohibited and would destabilize PX4 EKF2.

Conclusion:
`BLOCKED — existing runtime interfaces cannot establish canonical world reference`

---

## 5. Production Code Scope Integrity

Verification of production code cleanliness:
- `src/uav_control/src/altitude_control.cpp`: Reverted to clean state; zero new parameters (`canonical_x_m`, `canonical_y_m`, `canonical_yaw_rad` removed).
- `src/uav_control/test/test_altitude_control.cpp`: Reverted to clean state; 27 tests pass cleanly.
- `src/uav_control/`: `git diff src/uav_control/` is empty.
- `src/uav_perception/`: Untouched during this task; no production changes introduced.

---

## 6. Verdict

**T2D.1 BLOCKED — EXISTING INTERFACES CANNOT CANONICALIZE WORLD POSE**

- Existing runtime interfaces cannot establish canonical world reference without altering production control code.
- Hard scope constraints maintained: production code remains read-only.
- No SHADOW/ON runs executed.
- T3 not started.
