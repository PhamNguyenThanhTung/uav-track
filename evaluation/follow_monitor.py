#!/usr/bin/env python3
"""Log follow-mode applied XY + PX4 status and perform conditional fault injection for P6."""
from __future__ import annotations

import argparse
import csv
import json
import math
import os
from pathlib import Path
import signal
import time

ACTORS = ("person_a", "person_b", "person_c")
UAV_ENTITY = "custom_x500_gimbal_down"
FAULT_TARGETS = {
    "F1": "perception",
    "F2": "motion_arbiter",
    "F3": "bridge",
    "F4": "altitude_control",
}


def ned_to_enu(north_m: float, east_m: float, uav_spawn_enu_y: float = -2.0) -> tuple[float, float]:
    """Convert PX4 local NED horizontal (N, E) to Gazebo ENU (x, y)."""
    return float(east_m), float(north_m) + float(uav_spawn_enu_y)


def point_to_segment_distance_xy(
    px: float, py: float, ax: float, ay: float, bx: float, by: float
) -> float:
    """Return 2D Euclidean distance from point P to closed segment AB."""
    dx = bx - ax
    dy = by - ay
    len_sq = dx * dx + dy * dy
    if len_sq <= 1e-12:
        return math.hypot(px - ax, py - ay)
    t = ((px - ax) * dx + (py - ay) * dy) / len_sq
    t = max(0.0, min(1.0, t))
    proj_x = ax + t * dx
    proj_y = ay + t * dy
    return math.hypot(px - proj_x, py - proj_y)


def read_latest_snapshot(path: Path) -> dict | None:
    """Read the last complete JSON line from world_snapshots.jsonl without loading the file."""
    if not path.is_file():
        return None
    try:
        with path.open("rb") as handle:
            handle.seek(0, os.SEEK_END)
            size = handle.tell()
            if size == 0:
                return None
            chunk_size = min(size, 16384)
            handle.seek(size - chunk_size)
            lines = handle.read(chunk_size).splitlines()
        for raw in reversed(lines):
            text = raw.decode("utf-8", errors="replace").strip()
            if not text:
                continue
            try:
                parsed = json.loads(text)
            except json.JSONDecodeError:
                continue
            if isinstance(parsed, dict) and "actual" in parsed and "entities" in parsed:
                return parsed
    except OSError:
        return None
    return None


def _is_pid_alive(pid: int) -> bool:
    try:
        os.kill(pid, 0)
    except ProcessLookupError:
        return False
    except PermissionError:
        return True
    stat_path = Path(f"/proc/{pid}/stat")
    if stat_path.is_file():
        try:
            text = stat_path.read_text(encoding="utf-8", errors="replace")
            rparen = text.rfind(")")
            if rparen != -1 and len(text) > rparen + 2:
                state = text[rparen + 2]
                if state in ("Z", "X"):
                    return False
        except OSError:
            pass
    return True


def kill_process_group(pid: int, timeout_s: float = 0.5) -> bool:
    """Send SIGKILL to pid's process group (fallback to pid) and confirm termination."""
    if pid <= 0:
        return False
    try:
        os.killpg(pid, signal.SIGKILL)
    except (ProcessLookupError, PermissionError, OSError):
        try:
            os.kill(pid, signal.SIGKILL)
        except ProcessLookupError:
            return True
        except OSError:
            return False

    deadline = time.monotonic() + max(0.0, timeout_s)
    while time.monotonic() < deadline:
        if not _is_pid_alive(pid):
            return True
        time.sleep(0.01)
    return not _is_pid_alive(pid)


def evaluate_fault_condition(
    *,
    sim_time: float | None,
    arbiter_status: dict | None,
    status_rx_sim_time: float | None,
    local_pos: tuple[float, float, float, bool] | None,
    pos_rx_sim_time: float | None,
    snapshot: dict | None,
    hold_x: float = 0.0,
    hold_y: float = 0.0,
    uav_spawn_enu_y: float = -2.0,
    min_displacement_m: float = 2.05,
    min_sim_time: float = 0.0,
    rtl_clearance_m: float = 0.0,
    max_stale_s: float = 0.35,
    max_snapshot_stale_s: float = 0.5,
) -> tuple[bool, dict]:
    """Check whether FOLLOWING + displacement + optional RTL clearance conditions hold."""
    if sim_time is None or not math.isfinite(sim_time) or sim_time <= 0.0:
        return False, {"reason": "no_sim_time"}
    if sim_time < min_sim_time:
        return False, {"reason": "before_min_sim_time"}
    if (
        arbiter_status is None
        or status_rx_sim_time is None
        or abs(sim_time - status_rx_sim_time) > max_stale_s
    ):
        return False, {"reason": "status_stale"}
    if arbiter_status.get("state") != "FOLLOWING":
        return False, {"reason": f"state_{arbiter_status.get('state')}"}
    if (
        local_pos is None
        or pos_rx_sim_time is None
        or abs(sim_time - pos_rx_sim_time) > max_stale_s
    ):
        return False, {"reason": "local_pos_stale"}
    ux, uy, uz, xy_valid = local_pos
    if not xy_valid or not (math.isfinite(ux) and math.isfinite(uy) and math.isfinite(uz)):
        return False, {"reason": "local_pos_invalid"}
    disp_ned = math.hypot(ux - hold_x, uy - hold_y)
    if disp_ned < min_displacement_m:
        return False, {"reason": "displacement_below_min", "displacement_m": disp_ned}

    home_enu = ned_to_enu(hold_x, hold_y, uav_spawn_enu_y)
    snap_fresh = (
        snapshot is not None
        and isinstance(snapshot.get("actual"), (int, float))
        and abs(sim_time - float(snapshot["actual"])) <= max_snapshot_stale_s
    )
    actor_distances = {}
    min_clearance = None
    disp_enu = None

    if snap_fresh:
        entities = snapshot.get("entities", {})
        uav_ent = entities.get(UAV_ENTITY)
        if isinstance(uav_ent, dict) and len(uav_ent.get("position", [])) >= 2:
            uav_enu_x = float(uav_ent["position"][0])
            uav_enu_y = float(uav_ent["position"][1])
            disp_enu = math.hypot(uav_enu_x - home_enu[0], uav_enu_y - home_enu[1])
            if disp_enu < min_displacement_m:
                return False, {"reason": "ground_truth_displacement_below_min", "displacement_enu_m": disp_enu}
            for actor in ACTORS:
                ent = entities.get(actor)
                if isinstance(ent, dict) and len(ent.get("position", [])) >= 2:
                    ax = float(ent["position"][0])
                    ay = float(ent["position"][1])
                    actor_distances[actor] = point_to_segment_distance_xy(
                        ax, ay, uav_enu_x, uav_enu_y, home_enu[0], home_enu[1]
                    )
            if len(actor_distances) == len(ACTORS):
                min_clearance = min(actor_distances.values())

    if rtl_clearance_m > 0.0:
        if not snap_fresh or min_clearance is None:
            return False, {"reason": "snapshot_unavailable_for_rtl_check"}
        if min_clearance < rtl_clearance_m:
            return False, {
                "reason": "rtl_clearance_below_min",
                "min_rtl_actor_clearance_m": min_clearance,
                "actor_distances_to_rtl_segment_m": actor_distances,
            }

    return True, {
        "arbiter_state": arbiter_status.get("state"),
        "uav_ned": [ux, uy, uz],
        "displacement_m": disp_ned,
        "displacement_enu_m": disp_enu,
        "min_rtl_actor_clearance_m": min_clearance,
        "actor_distances_to_rtl_segment_m": actor_distances,
        "snapshot_actual_sim_time": float(snapshot["actual"]) if snap_fresh else None,
    }


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--output-dir", required=True)
    ap.add_argument("--fault-inject", choices=("none", "F1", "F2", "F3", "F4"), default="none")
    ap.add_argument("--target-pid-file")
    ap.add_argument("--snapshots-jsonl")
    ap.add_argument("--hold-x", type=float, default=0.0)
    ap.add_argument("--hold-y", type=float, default=0.0)
    ap.add_argument("--uav-spawn-enu-y", type=float, default=-2.0)
    ap.add_argument("--min-displacement", type=float, default=2.05)
    ap.add_argument("--min-sim-time", type=float, default=0.0)
    ap.add_argument("--rtl-clearance", type=float, default=None)
    args = ap.parse_args(argv)

    import rclpy
    from geometry_msgs.msg import PointStamped
    from px4_msgs.msg import VehicleLandDetected, VehicleLocalPosition, VehicleStatus
    from rclpy.executors import ExternalShutdownException
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
    from rosgraph_msgs.msg import Clock
    from std_msgs.msg import String

    out_dir = Path(args.output_dir).expanduser().resolve()
    out_dir.mkdir(parents=True, exist_ok=True)

    rtl_clearance = args.rtl_clearance
    if rtl_clearance is None:
        rtl_clearance = 3.0 if args.fault_inject == "F4" else 0.0

    snapshots_path = Path(args.snapshots_jsonl).expanduser().resolve() if args.snapshots_jsonl else None
    target_pid_file = Path(args.target_pid_file).expanduser().resolve() if args.target_pid_file else None

    rclpy.init()

    class FollowMonitorNode(Node):
        def __init__(self):
            super().__init__("p6_follow_monitor")
            self.sim_time: float | None = None
            self.arbiter_status: dict | None = None
            self.status_rx_sim_time: float | None = None
            self.local_pos: tuple[float, float, float, bool] | None = None
            self.pos_rx_sim_time: float | None = None
            self.latest_landed: bool | None = None
            self.fault_injected = False

            self._applied_file = (out_dir / "applied_xy.csv").open("w", newline="", buffering=1)
            self._applied_csv = csv.writer(self._applied_file)
            self._applied_csv.writerow(["sim_time", "wall_ns", "stamp_s", "frame_id", "x", "y", "z"])

            self._status_file = (out_dir / "vehicle_status.csv").open("w", newline="", buffering=1)
            self._status_csv = csv.writer(self._status_file)
            self._status_csv.writerow([
                "sim_time", "wall_ns", "timestamp_us", "nav_state_timestamp_us",
                "nav_state", "nav_state_user_intention", "arming_state", "landed",
                "failsafe", "gcs_connection_lost",
            ])

            clock_qos = QoSProfile(
                history=HistoryPolicy.KEEP_LAST, depth=1, reliability=ReliabilityPolicy.BEST_EFFORT
            )
            reliable_qos = QoSProfile(
                history=HistoryPolicy.KEEP_LAST, depth=10,
                reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE,
            )
            px4_qos = QoSProfile(
                history=HistoryPolicy.KEEP_LAST, depth=10,
                reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.TRANSIENT_LOCAL,
            )

            self.create_subscription(Clock, "/clock", self._on_clock, clock_qos)
            self.create_subscription(PointStamped, "/altitude_control/applied_xy", self._on_applied_xy, reliable_qos)
            self.create_subscription(VehicleStatus, "/fmu/out/vehicle_status_v1", self._on_vehicle_status, px4_qos)
            self.create_subscription(VehicleLandDetected, "/fmu/out/vehicle_land_detected", self._on_land_detected, px4_qos)

            if args.fault_inject != "none":
                self.create_subscription(String, "/motion_arbiter/status", self._on_arbiter_status, reliable_qos)
                self.create_subscription(VehicleLocalPosition, "/fmu/out/vehicle_local_position_v1", self._on_local_pos, px4_qos)
                self.create_timer(0.02, self._check_fault_inject)
                self.get_logger().info(
                    f"Armed conditional fault injector {args.fault_inject} "
                    f"(min_disp={args.min_displacement} m, min_sim={args.min_sim_time} s, "
                    f"rtl_clearance={rtl_clearance} m)."
                )

        def _fmt_sim(self) -> str:
            return f"{self.sim_time:.9f}" if self.sim_time is not None else ""

        def _on_clock(self, msg: Clock) -> None:
            self.sim_time = float(msg.clock.sec) + float(msg.clock.nanosec) * 1e-9

        def _on_applied_xy(self, msg: PointStamped) -> None:
            stamp_s = float(msg.header.stamp.sec) + float(msg.header.stamp.nanosec) * 1e-9
            self._applied_csv.writerow([
                self._fmt_sim(),
                time.time_ns(),
                f"{stamp_s:.9f}",
                msg.header.frame_id,
                f"{float(msg.point.x):.9f}",
                f"{float(msg.point.y):.9f}",
                f"{float(msg.point.z):.9f}",
            ])
            self._applied_file.flush()

        def _on_land_detected(self, msg: VehicleLandDetected) -> None:
            self.latest_landed = bool(msg.landed)

        def _on_vehicle_status(self, msg: VehicleStatus) -> None:
            landed_val = "" if self.latest_landed is None else int(self.latest_landed)
            self._status_csv.writerow([
                self._fmt_sim(),
                time.time_ns(),
                int(msg.timestamp),
                int(msg.nav_state_timestamp),
                int(msg.nav_state),
                int(msg.nav_state_user_intention),
                int(msg.arming_state),
                landed_val,
                int(bool(msg.failsafe)),
                int(bool(msg.gcs_connection_lost)),
            ])
            self._status_file.flush()

        def _on_arbiter_status(self, msg: String) -> None:
            try:
                parsed = json.loads(msg.data)
            except json.JSONDecodeError:
                return
            if isinstance(parsed, dict):
                self.arbiter_status = parsed
                self.status_rx_sim_time = self.sim_time

        def _on_local_pos(self, msg: VehicleLocalPosition) -> None:
            self.local_pos = (float(msg.x), float(msg.y), float(msg.z), bool(msg.xy_valid))
            self.pos_rx_sim_time = self.sim_time

        def _check_fault_inject(self) -> None:
            if self.fault_injected or args.fault_inject == "none":
                return
            snapshot = read_latest_snapshot(snapshots_path) if snapshots_path is not None else None
            ok, details = evaluate_fault_condition(
                sim_time=self.sim_time,
                arbiter_status=self.arbiter_status,
                status_rx_sim_time=self.status_rx_sim_time,
                local_pos=self.local_pos,
                pos_rx_sim_time=self.pos_rx_sim_time,
                snapshot=snapshot,
                hold_x=args.hold_x,
                hold_y=args.hold_y,
                uav_spawn_enu_y=args.uav_spawn_enu_y,
                min_displacement_m=args.min_displacement,
                min_sim_time=args.min_sim_time,
                rtl_clearance_m=rtl_clearance,
            )
            if not ok:
                return
            if target_pid_file is None or not target_pid_file.is_file():
                self.get_logger().error(f"Fault {args.fault_inject} ready but missing target PID file: {target_pid_file}")
                return
            try:
                pid = int(target_pid_file.read_text(encoding="utf-8").strip())
            except (OSError, ValueError) as exc:
                self.get_logger().error(f"Fault {args.fault_inject} failed reading PID {target_pid_file}: {exc}")
                return

            inject_sim_time = float(self.sim_time)
            inject_wall_ns = time.time_ns()
            killed = kill_process_group(pid)
            self.fault_injected = True
            payload = {
                "fault": args.fault_inject,
                "target": FAULT_TARGETS[args.fault_inject],
                "target_pid": pid,
                "inject_sim_time": inject_sim_time,
                "post_kill_sim_time": self.sim_time,
                "inject_wall_ns": inject_wall_ns,
                "inject_wall_s": inject_wall_ns * 1e-9,
                "killed": killed,
                **details,
            }
            dest = out_dir / "fault_injection.json"
            tmp = out_dir / "fault_injection.json.tmp"
            tmp.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
            tmp.replace(dest)
            self.get_logger().info(
                f"Injected fault {args.fault_inject} ({FAULT_TARGETS[args.fault_inject]} pid={pid}, "
                f"killed={killed}) at sim_time={inject_sim_time:.4f} s "
                f"(disp={details.get('displacement_m', float('nan')):.2f} m)."
            )

        def close(self) -> None:
            for handle in (self._applied_file, self._status_file):
                try:
                    handle.flush()
                    handle.close()
                except OSError:
                    pass

    node = FollowMonitorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
