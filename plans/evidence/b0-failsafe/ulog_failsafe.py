"""Summarise PX4 failsafe behaviour from one SITL ULog (read-only).

Usage: ulog_failsafe.py ULOG [--expect-offboard-loss]

Prints JSON with nav_state / arming / landed transitions, failsafe flag transitions and failsafe-related
logged messages. With --expect-offboard-loss it also evaluates the A7 fault-injection gate (F1-F4, spec A7):
the first offboard-signal loss while armed in OFFBOARD must leave OFFBOARD within 1.5 s, reach AUTO_RTL
within 8 s (COM_FAIL_ACT_T = 5 s Hold first), and disarm on the ground while still in AUTO_RTL, i.e. before
the runner cleanup issues its own Land command.
"""
import json
import sys

from pyulog import ULog

NAV = {0: "MANUAL", 2: "POSCTL", 4: "AUTO_LOITER", 5: "AUTO_RTL", 14: "OFFBOARD", 17: "AUTO_TAKEOFF",
       18: "AUTO_LAND"}
FLAGS = ("offboard_control_signal_lost", "gcs_connection_lost", "manual_control_signal_lost")

path = sys.argv[1]
expect_loss = "--expect-offboard-loss" in sys.argv[2:]
log = ULog(path, ["vehicle_status", "failsafe_flags", "vehicle_land_detected"])
data = {d.name: d.data for d in log.data_list if d.multi_id == 0}
t0 = log.start_timestamp


def sec(us):
    return round((int(us) - t0) / 1e6, 3)


def transitions(topic, field, names=None):
    out, prev = [], None
    for ts, value in zip(data[topic]["timestamp"], data[topic][field]):
        value = int(value)
        if value != prev:
            out.append([sec(ts), names.get(value, value) if names else value])
            prev = value
    return out


nav = transitions("vehicle_status", "nav_state", NAV)
arming = transitions("vehicle_status", "arming_state")  # 1 disarmed, 2 armed
landed = transitions("vehicle_land_detected", "landed")
flags = {f: transitions("failsafe_flags", f) for f in FLAGS}
messages = [[sec(m.timestamp), m.message] for m in log.logged_messages
            if any(k in m.message.lower() for k in ("failsafe", "offboard", "gcs", "manual control", "return"))]
report = dict(ulog=path, nav_state=nav, arming_state=arming, landed=landed, failsafe_flags=flags,
              messages=messages, params={k: log.initial_parameters.get(k) for k in
                                         ("NAV_DLL_ACT", "COM_RCL_EXCEPT", "NAV_RCL_ACT", "COM_OBL_RC_ACT",
                                          "COM_OF_LOSS_T", "COM_FAIL_ACT_T", "COM_RC_IN_MODE", "COM_DL_LOSS_T",
                                          "RTL_MIN_DIST", "COM_DISARM_LAND")})


def state_at(series, t):
    value = None
    for ts, v in series:
        if ts > t:
            break
        value = v
    return value


if expect_loss:
    armed_spans = [ts for ts, v in arming if v == 2]
    loss = next((ts for ts, v in flags["offboard_control_signal_lost"]
                 if v == 1 and armed_spans and ts > armed_spans[0] and state_at(nav, ts) == "OFFBOARD"), None)
    gate = dict(offboard_loss_at=loss)
    if loss is not None:
        left = next((ts for ts, v in nav if ts >= loss and v != "OFFBOARD"), None)
        rtl = next((ts for ts, v in nav if ts >= loss and v == "AUTO_RTL"), None)
        disarm = next((ts for ts, v in arming if ts >= loss and v == 1), None)
        gate.update(
            left_offboard_after_s=None if left is None else round(left - loss, 3),
            rtl_after_s=None if rtl is None else round(rtl - loss, 3),
            disarm_after_s=None if disarm is None else round(disarm - loss, 3),
            nav_before_disarm=None if disarm is None else state_at(nav, disarm - 0.001),
            landed_at_disarm=None if disarm is None else state_at(landed, disarm),
        )
        gate.update(
            F1_loss_detected=True,
            F2_left_offboard_le_1_5s=left is not None and left - loss <= 1.5,
            F3_rtl_le_8s=rtl is not None and rtl - loss <= 8.0,
            F4_disarmed_on_ground_in_rtl=gate["nav_before_disarm"] == "AUTO_RTL" and gate["landed_at_disarm"] == 1,
        )
    else:
        gate.update(F1_loss_detected=False)
    gate["all_pass"] = all(v for k, v in gate.items() if k.startswith("F"))
    report["fault_injection_gate"] = gate

print(json.dumps(report, indent=2))
