#!/usr/bin/env python3
"""SITL drill: does a pilot stick input take control away from Offboard?

Waits for PX4 to report Offboard, sends MAVLink MANUAL_CONTROL (full roll stick) as the
stand-in for an RC stick, records how long PX4 takes to leave Offboard, then sends NAV_LAND
so the runner can finish. Writes a JSON report. Requires COM_RC_OVERRIDE bit 1 (value 2 or 3).
Simulation only; it says nothing about a real RC receiver.
"""
import argparse
import json
import subprocess
import sys
import time

from pymavlink import mavutil

# px4_msgs VehicleStatus.nav_state values. The mode is read from ROS rather than MAVLink: PX4
# sends its GCS telemetry to the first heartbeat source (gcs_heartbeat.py), not to this script.
OFFBOARD = 14
MODE_NAMES = {0: 'MANUAL', 1: 'ALTCTL', 2: 'POSCTL', 3: 'AUTO_MISSION', 4: 'AUTO_LOITER',
              5: 'AUTO_RTL', 14: 'OFFBOARD', 18: 'AUTO_LAND'}


def arbiter_status():
    try:
        out = subprocess.run(['ros2', 'run', 'uav_follow', 'follow_ctl', 'status', '--timeout', '3'],
                             capture_output=True, text=True, timeout=15)
        return (out.stdout or out.stderr).strip()
    except Exception as exc:  # report, never fail the drill on telemetry
        return 'unavailable: %s' % exc


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', required=True)
    ap.add_argument('--delay', type=float, default=70.0, help='wall seconds before injecting')
    ap.add_argument('--stick', type=int, default=800, help='roll stick, 0..1000')
    ap.add_argument('--max-latency', type=float, default=3.0)
    args = ap.parse_args()

    # Commands go to PX4's GCS link on 18570.
    link = mavutil.mavlink_connection('udpout:127.0.0.1:18570', source_system=255,
                                      source_component=190)
    import rclpy
    from px4_msgs.msg import VehicleStatus
    from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
    rclpy.init()
    node = rclpy.create_node('rc_override_drill')
    report = {'delay_s': args.delay, 'stick': args.stick, 'result': 'not_run'}
    last_mode = {'v': None}
    last_hb = {'t': 0.0}
    seen = {'n': 0}

    def on_status(msg):
        seen['n'] += 1
        last_mode['v'] = int(msg.nav_state)

    qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                     durability=DurabilityPolicy.VOLATILE,
                     history=HistoryPolicy.KEEP_LAST, depth=5)
    node.create_subscription(VehicleStatus, '/fmu/out/vehicle_status_v1', on_status, qos)

    def pump(duration, send=None, stop=None):
        end = time.time() + duration
        while time.time() < end:
            now = time.time()
            if now - last_hb['t'] >= 0.8:
                link.mav.heartbeat_send(mavutil.mavlink.MAV_TYPE_GCS,
                                        mavutil.mavlink.MAV_AUTOPILOT_INVALID, 0, 0,
                                        mavutil.mavlink.MAV_STATE_ACTIVE)
                last_hb['t'] = now
            if send:
                send()
            rclpy.spin_once(node, timeout_sec=0.05)
            if stop and stop():
                return True
        return False

    pump(args.delay)
    deadline = time.time() + 30
    while last_mode['v'] != OFFBOARD and time.time() < deadline:
        pump(0.5)
    report['status_msgs_seen'] = seen['n']
    report['pre_mode'] = MODE_NAMES.get(last_mode['v'], last_mode['v'])
    report['pre_arbiter'] = arbiter_status()
    if last_mode['v'] != OFFBOARD:
        report['result'] = 'precondition_failed_not_in_offboard'
    else:
        # PX4 detects stick *movement*, so first establish the manual-control source with neutral
        # sticks, then ramp the roll stick up the way a pilot's hand would.
        pump(1.5, send=lambda: link.mav.manual_control_send(1, 0, 0, 500, 0, 0))
        t0 = time.time()
        report['inject_wall_epoch_s'] = t0

        def stick():
            frac = min(1.0, (time.time() - t0) / 0.5)
            link.mav.manual_control_send(1, 0, int(args.stick * frac), 500, 0, 0)

        left = pump(8.0, send=stick, stop=lambda: last_mode['v'] != OFFBOARD)
        report['takeover_latency_s'] = round(time.time() - t0, 3) if left else None
        report['post_mode'] = MODE_NAMES.get(last_mode['v'], last_mode['v'])
        # Release the stick, then check the mode holds and land so the run can end.
        pump(2.0, send=lambda: link.mav.manual_control_send(1, 0, 0, 500, 0, 0))
        report['mode_after_release'] = MODE_NAMES.get(last_mode['v'], last_mode['v'])
        report['post_arbiter'] = arbiter_status()
        report['result'] = ('PASS' if left and report['takeover_latency_s'] <= args.max_latency
                            else 'FAIL')
        link.mav.command_long_send(1, 1, mavutil.mavlink.MAV_CMD_NAV_LAND, 0, 0, 0, 0, 0, 0, 0, 0)
        pump(2.0)
    node.destroy_node()
    rclpy.shutdown()
    with open(args.out, 'w', encoding='utf-8') as f:
        json.dump(report, f, indent=2)
    print(json.dumps(report))
    return 0 if report['result'] == 'PASS' else 1


if __name__ == '__main__':
    sys.exit(main())
