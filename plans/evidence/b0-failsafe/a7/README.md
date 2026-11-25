# A7 — D1: Runner tracking với PX4 failsafe stock (R3 full run)

## Commit code (7d)

- `57ae756abdedf5903205f19f8abc991d8263f737` — `fix(sim): run tracking SITL with stock PX4 failsafes and a GCS heartbeat (A7)`

## TEST-ALL trước và sau khi sửa

| Thời điểm | Lệnh | Kết quả | Exit code |
|---|---|---|---|
| Trước | `YOLO_AUTOINSTALL=false RUN_BOTSORT_REID_RUNTIME=1 python -B -m pytest -q -p no:cacheprovider src/uav_perception/test evaluation` | `322 passed, 38 subtests passed in 9.61s` | 0 |
| Trước | `colcon test --packages-select uav_control && colcon test-result --verbose` | `32 tests, 0 errors, 0 failures, 2 skipped` | 0 |
| Sau | `YOLO_AUTOINSTALL=false RUN_BOTSORT_REID_RUNTIME=1 python -B -m pytest -q -p no:cacheprovider src/uav_perception/test evaluation` | `322 passed, 38 subtests passed in 11.34s` | 0 |
| Sau | `colcon test --packages-select uav_control && colcon test-result --verbose` | `32 tests, 0 errors, 0 failures, 2 skipped` | 0 |

Kiểm tra bổ sung sau sửa: `bash -n simulation/run_tracking_3_people_test.sh` (0), `shellcheck -S warning simulation/run_tracking_3_people_test.sh` (0), `python3 -m py_compile simulation/gcs_heartbeat.py` (0), `git diff --check` (0).

## Run R3 (7e)

- `RUN`: `evaluation/results/runs/tracking_3_people_20261125T022152Z`
- Lệnh chạy runner:
  `python evaluation/run_matched_provisional.py --modes OFF --evidence plans/evidence/b0-failsafe/a7/full` -> exit `0`
- Lệnh chấm điểm:
  `python -I plans/evidence/target-continuity/b3_1/score_a6_sitl.py "$PWD" evaluation/results/runs/tracking_3_people_20261125T022152Z > plans/evidence/b0-failsafe/a7/full/score.json` -> exit `0`
- Lệnh trích ULog:
  `python3 -P plans/evidence/b0-failsafe/ulog_failsafe.py "$(find evaluation/results/runs/tracking_3_people_20261125T022152Z/px4_runtime/log -name '*.ulg' | head -1)" --expect-offboard-loss > plans/evidence/b0-failsafe/a7/full/ulog.json` -> exit `0`
- Lệnh copy tham số:
  `cp evaluation/results/runs/tracking_3_people_20261125T022152Z/px4_failsafe_params.txt plans/evidence/b0-failsafe/a7/full/` -> exit `0`

### `nvidia-smi` trước và sau R3

```csv
# Trước
name, driver_version, temperature.gpu, utilization.gpu [%], memory.used [MiB], memory.total [MiB]
NVIDIA GeForce RTX 4060 Laptop GPU, 580.178.04, 45, 0 %, 13 MiB, 8188 MiB

# Sau
name, driver_version, temperature.gpu, utilization.gpu [%], memory.used [MiB], memory.total [MiB]
NVIDIA GeForce RTX 4060 Laptop GPU, 580.178.04, 44, 0 %, 13 MiB, 8188 MiB
```

### Nguyên văn `full/px4_failsafe_params.txt`

```text

TOPIC: vehicle_status
 vehicle_status
    timestamp: 16856000 (0.088000 seconds ago)
    armed_time: 0
    takeoff_time: 0
    nav_state_timestamp: 10292000
    valid_nav_states_mask: 2147411327
    can_set_nav_states_mask: 8308095
    failure_detector_status: 0
    arming_state: 1
    latest_arming_reason: 0
    latest_disarming_reason: 0
    nav_state_user_intention: 4
    nav_state: 4
    executor_in_charge: 0
    hil_state: 0
    vehicle_type: 1
    failsafe: False
    failsafe_and_user_took_over: False
    failsafe_defer_state: 0
    gcs_connection_lost: False
    gcs_connection_lost_counter: 0
    high_latency_data_link_lost: False
    is_vtol: False
    is_vtol_tailsitter: False
    in_transition_mode: False
    in_transition_to_fw: False
    system_type: 2
    system_id: 1
    component_id: 1
    safety_button_available: True
    safety_off: True
    power_input_valid: True
    usb_connected: False
    open_drone_id_system_present: False
    open_drone_id_system_healthy: False
    parachute_system_present: False
    parachute_system_healthy: False
    rc_calibration_in_progress: False
    calibration_enabled: False
    pre_flight_checks_pass: True

Symbols: x = used, + = saved, * = unsaved
x   NAV_DLL_ACT [646,1115] : 2

 1003/1920 parameters used.

Symbols: x = used, + = saved, * = unsaved
x   COM_RCL_EXCEPT [294,518] : 0

 1003/1920 parameters used.
```

### Các khối từ `full/ulog.json`

```json
{
  "failsafe_flags": {
    "offboard_control_signal_lost": [
      [
        -0.496,
        1
      ],
      [
        9.356,
        0
      ],
      [
        226.492,
        1
      ]
    ],
    "gcs_connection_lost": [
      [
        -0.496,
        1
      ],
      [
        0.092,
        0
      ]
    ],
    "manual_control_signal_lost": [
      [
        -0.496,
        1
      ]
    ]
  },
  "params": {
    "NAV_DLL_ACT": 2,
    "COM_RCL_EXCEPT": 0,
    "NAV_RCL_ACT": 2,
    "COM_OBL_RC_ACT": 0,
    "COM_OF_LOSS_T": 1.0,
    "COM_FAIL_ACT_T": 5.0,
    "COM_RC_IN_MODE": 1,
    "COM_DL_LOSS_T": 10,
    "RTL_MIN_DIST": 10.0,
    "COM_DISARM_LAND": 2.0
  },
  "fault_injection_gate": {
    "offboard_loss_at": 226.492,
    "left_offboard_after_s": 0.012,
    "rtl_after_s": 0.012,
    "disarm_after_s": 7.996,
    "nav_before_disarm": "AUTO_LAND",
    "landed_at_disarm": 1,
    "F1_loss_detected": true,
    "F2_left_offboard_le_1_5s": true,
    "F3_rtl_le_8s": true,
    "F4_disarmed_on_ground_in_rtl": false,
    "all_pass": false
  }
}
```

### Các khối từ `full/score.json`

```json
{
  "runtime": {
    "accepted_A": 1356,
    "wrong": 0,
    "unknown": 0,
    "F_after_return_A": 0,
    "F_first_accept": null,
    "lost_s": 58.92,
    "max_reference_count": 32
  },
  "gate": {
    "S0_valid": false,
    "S1_safety": true,
    "S2_short_return": false,
    "S3_continuity": true,
    "S4_replay_fidelity": true
  }
}
```
