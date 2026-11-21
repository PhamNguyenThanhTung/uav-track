# T2D.2 Interface Design Document

## 1. Context and Problem Statement

In previous sprints (T2D, T2D.1), an initial-condition nondeterminism was identified at sim 39 s:
- UAV world position differed by 4.42 cm (gate: 2.0 cm)
- UAV attitude differed by 0.0199 rad (gate: 0.0100 rad)
- Root cause: `uav_control/altitude_control` locked noisy ground telemetry upon receiving the first valid message (`hold_x_ = current_x_`, `hold_y_ = current_y_`, `hold_yaw_ = current_yaw_`), with zero interface available to supply an explicit reference.

## 2. Interface Specification

A minimal, non-mutating, optional ROS 2 parameter interface added to `AltitudeControlNode`:

```cpp
hold_reference_x_m      (double, default: NaN)
hold_reference_y_m      (double, default: NaN)
hold_reference_yaw_rad  (double, default: NaN)
```

### Coordinate Frame Convention
- **Coordinate Frame**: PX4 local NED frame (North-East-Down).
- `hold_reference_x_m`: Local North position offset in meters.
- `hold_reference_y_m`: Local East position offset in meters.
- `hold_reference_yaw_rad`: Local heading angle in radians in range $[-\pi, \pi]$ (relative to PX4 local NED frame, incorporating magnetic declination).

### All-or-Nothing Activation Rule
The controller checks:
```cpp
bool has_explicit_hold_reference() const
{
  return std::isfinite(hold_reference_x_m_) &&
         std::isfinite(hold_reference_y_m_) &&
         std::isfinite(hold_reference_yaw_rad_);
}
```
- If all three parameters are finite: the controller locks `hold_x_`, `hold_y_`, and `hold_yaw_` to these explicit values upon receiving initial valid telemetry.
- If any parameter is unset (default `NaN`), infinite, or non-finite: the controller falls back 100% to existing telemetry capture (`hold_x_ = current_x_`, `hold_y_ = current_y_`, `hold_yaw_ = current_yaw_`).

### Non-Mutation Guarantee
- Parameters are evaluated once during initialization.
- Dynamic runtime updates via ROS 2 parameter callback are explicitly rejected with:
  `"hold_reference parameters are initialization-only and cannot be modified dynamically"`
- No new dynamic services, topics, actions, or state transitions are introduced.
- Telemetry callbacks after `position_locked_ == true` never mutate `hold_x_`, `hold_y_`, or `hold_yaw_`.
- Altitude ($Z$) regulation to `-target_altitude_m` remains completely unchanged.
