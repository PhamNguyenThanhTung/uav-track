"""Read-only receipt timestamps and position hold contract monitor for startup barriers."""
import csv
import json
import math
import os
from pathlib import Path
import time

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image
from px4_msgs.msg import VehicleLocalPosition, VehicleAngularVelocity, VehicleStatus, TrajectorySetpoint

from scenario_contract import (
    CANONICAL_NED_POSITION, CANONICAL_NED_YAW,
    check_hold_sample, PositionHoldGate, READY_DEADLINE
)


def main():
    rclpy.init()
    node = Node("t2d_startup_monitor")
    seen = set()
    out_dir = Path(os.environ["T2D_OUT"])
    events_file = out_dir / "startup_events.jsonl"
    telemetry_file = out_dir / "pre_enrollment_telemetry.csv"

    def emit(name, sim, **values):
        if name in seen:
            return
        seen.add(name)
        with events_file.open("a") as f:
            f.write(json.dumps(dict(event=name, wall_ns=time.time_ns(), sim=sim, **values)) + "\n")

    # State variables
    current_sim_time = 0.0
    latest_ang_vel = [0.0, 0.0, 0.0]
    latest_setpoint = [float("nan"), float("nan"), float("nan"), float("nan")]
    latest_status = [0, 0]  # nav_state, arming_state
    hold_gate = PositionHoldGate(required_samples=10, deadline=READY_DEADLINE)
    hover_ready_written = False

    csv_handle = telemetry_file.open("w", newline="", buffering=1)
    writer = csv.writer(csv_handle)
    writer.writerow([
        "sim_time", "wall_ns", "ned_x", "ned_y", "ned_z", "heading",
        "vx", "vy", "vz", "wx", "wy", "wz",
        "set_x", "set_y", "set_z", "set_yaw", "nav_state", "arming_state"
    ])

    def clock_cb(msg):
        nonlocal current_sim_time
        current_sim_time = msg.clock.sec + msg.clock.nanosec / 1e9
        emit("first_ros_clock", current_sim_time)
        if current_sim_time >= READY_DEADLINE and not hover_ready_written:
            fail_path = out_dir / "contract_failure.json"
            if not fail_path.exists():
                fail_path.write_text(json.dumps(dict(
                    time=current_sim_time,
                    reason=f"readiness deadline {READY_DEADLINE:.1f} s reached without stable canonical hold"
                )))

    def image_cb(msg):
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
        emit("first_bridged_camera", stamp,
             width=msg.width, height=msg.height, frame_id=msg.header.frame_id)

    def ang_vel_cb(msg):
        nonlocal latest_ang_vel
        latest_ang_vel = [float(msg.xyz[0]), float(msg.xyz[1]), float(msg.xyz[2])]

    def setpoint_cb(msg):
        nonlocal latest_setpoint
        latest_setpoint = [float(msg.position[0]), float(msg.position[1]),
                           float(msg.position[2]), float(msg.yaw)]

    def status_cb(msg):
        nonlocal latest_status
        latest_status = [int(msg.nav_state), int(msg.arming_state)]

    def position_cb(msg):
        nonlocal hover_ready_written
        emit("first_px4_position", current_sim_time if current_sim_time > 0 else None,
             x=msg.x, y=msg.y, z=msg.z)

        # Log continuous telemetry if before sim 42
        if current_sim_time <= 42.0:
            writer.writerow([
                f"{current_sim_time:.4f}", time.time_ns(),
                f"{msg.x:.5f}", f"{msg.y:.5f}", f"{msg.z:.5f}", f"{msg.heading:.5f}",
                f"{msg.vx:.5f}", f"{msg.vy:.5f}", f"{msg.vz:.5f}",
                f"{latest_ang_vel[0]:.5f}", f"{latest_ang_vel[1]:.5f}", f"{latest_ang_vel[2]:.5f}",
                f"{latest_setpoint[0]:.5f}", f"{latest_setpoint[1]:.5f}",
                f"{latest_setpoint[2]:.5f}", f"{latest_setpoint[3]:.5f}",
                latest_status[0], latest_status[1]
            ])

        # Evaluate Position Hold Contract
        lin_vel = math.sqrt(msg.vx**2 + msg.vy**2 + msg.vz**2) if (msg.v_xy_valid and msg.v_z_valid) else float("inf")
        ang_vel = math.sqrt(latest_ang_vel[0]**2 + latest_ang_vel[1]**2 + latest_ang_vel[2]**2)

        is_valid_sample, errors = check_hold_sample(
            msg.x, msg.y, msg.z, msg.heading, lin_vel, ang_vel,
            canonical_ned=CANONICAL_NED_POSITION, canonical_yaw=CANONICAL_NED_YAW
        )

        try:
            is_ready = hold_gate.update(current_sim_time, is_valid_sample)
        except ValueError as exc:
            fail_path = out_dir / "contract_failure.json"
            if not fail_path.exists():
                fail_path.write_text(json.dumps(dict(time=current_sim_time, reason=str(exc))))
            return

        if is_ready and not hover_ready_written:
            hover_ready_written = True
            payload = dict(
                sim_time=current_sim_time,
                wall_ns=time.time_ns(),
                consecutive_samples=10,
                telemetry=dict(
                    ned_x=float(msg.x), ned_y=float(msg.y), ned_z=float(msg.z),
                    heading=float(msg.heading),
                    vx=float(msg.vx), vy=float(msg.vy), vz=float(msg.vz),
                    wx=latest_ang_vel[0], wy=latest_ang_vel[1], wz=latest_ang_vel[2]
                ),
                errors=errors,
                canonical_targets=dict(
                    ned_position=list(CANONICAL_NED_POSITION),
                    ned_yaw=CANONICAL_NED_YAW
                ),
                passed=True
            )
            (out_dir / "hover_ready.json").write_text(json.dumps(payload, indent=2) + "\n")
            emit("hover_ready", current_sim_time, **payload["telemetry"])

    qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
    sub_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)

    node.create_subscription(Clock, "/clock", clock_cb, qos)
    node.create_subscription(Image, "/custom_x500/camera/image_raw", image_cb, qos)
    node.create_subscription(VehicleLocalPosition, "/fmu/out/vehicle_local_position_v1", position_cb, sub_qos)
    node.create_subscription(VehicleAngularVelocity, "/fmu/out/vehicle_angular_velocity", ang_vel_cb, sub_qos)
    node.create_subscription(VehicleStatus, "/fmu/out/vehicle_status_v1", status_cb, sub_qos)
    node.create_subscription(TrajectorySetpoint, "/fmu/in/trajectory_setpoint", setpoint_cb, sub_qos)

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        csv_handle.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
