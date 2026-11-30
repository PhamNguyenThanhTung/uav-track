"""Thin ROS 2 wrapper around MotionArbiter. No control logic lives here."""
from __future__ import annotations

import csv
import json
import math

import rclpy
from geometry_msgs.msg import PointStamped
from px4_msgs.msg import VehicleAttitude, VehicleLocalPosition, VehicleStatus
from rcl_interfaces.msg import SetParametersResult
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo
from std_msgs.msg import Float64, String
from std_srvs.srv import SetBool
from vision_msgs.msg import Detection2DArray

from uav_follow import geometry as geo
from uav_follow.arbiter_core import ArbiterConfig, MotionArbiter

FRAME_ID = 'px4_local_ned'
FLOAT_PARAMS = {
    'geofence_center_x_m': float('nan'), 'geofence_center_y_m': float('nan'),
    'geofence_m': 8.0, 'min_target_distance_m': 2.5, 'standoff_m': 4.0, 'deadband_m': 0.5,
    'v_max_mps': 0.45, 'max_tick_dt_s': 0.2, 'gimbal_lag_s': 0.15, 'gimbal_history_s': 2.0,
    'ground_z_ned_m': 0.24, 'fx': 640.0, 'fy': 640.0, 'cx': 640.0, 'cy': 360.0,
    'bottom_edge_margin_px': 4.0, 'max_estimate_range_m': 8.0,
    'yaw_valid_min_rad': -2.09, 'yaw_valid_max_rad': -1.03,
    'yaw_control_min_rad': -1.84, 'yaw_control_max_rad': -1.28,
    'engage_max_gap_s': 0.15, 'jump_reject_m': 1.0, 'loss_timeout_s': 0.3,
    'max_measurement_age_s': 0.3, 'max_future_stamp_s': 0.1, 'pose_timeout_s': 0.2,
    'pose_interp_max_gap_s': 0.1, 'target_altitude_m': 3.0, 'enable_altitude_tol_m': 0.3,
}
INT_PARAMS = {'engage_frames': 10, 'reengage_frames': 20, 'filter_window': 5, 'jump_reject_persist': 5,
              'image_width': 1280, 'image_height': 720}
CSV_COLUMNS = [
    'row_kind', 'sim_time', 'state', 'reason', 'meas_valid', 'meas_reject_reason',
    'last_meas_source_stamp', 'est_raw_x', 'est_raw_y', 'est_filtered_x', 'est_filtered_y',
    'range_m', 'yaw_used', 'pitch_used', 'uav_x', 'uav_y', 'uav_z', 'heading',
    'desired_x', 'desired_y', 'setpoint_x', 'setpoint_y', 'geofence_clamped',
    'min_distance_block', 'hold_retreat', 'engage_count', 'consecutive_rejects']


class MotionArbiterNode(Node):
    def __init__(self):
        super().__init__('motion_arbiter')
        self.declare_parameter('output_mode', '')
        self.declare_parameter('tick_hz', 20.0)
        self.declare_parameter('log_csv_path', '')
        self.declare_parameter('require_offboard', True)
        self.declare_parameter('vehicle_status_topic', '/fmu/out/vehicle_status_v1')
        # Platform topics; defaults are the Gazebo (sim) names, override for real hardware.
        self.declare_parameter('gimbal_yaw_cmd_topic', '/custom_x500/gimbal/yaw_cmd')
        self.declare_parameter('gimbal_pitch_cmd_topic', '/custom_x500/gimbal/pitch_cmd')
        self.declare_parameter('camera_info_topic', '/custom_x500/camera/camera_info')
        for name, default in FLOAT_PARAMS.items():
            self.declare_parameter(name, default)
        for name, default in INT_PARAMS.items():
            self.declare_parameter(name, default)

        self.output_mode = str(self.get_parameter('output_mode').value)
        if self.output_mode not in ('shadow', 'follow'):
            raise ValueError("output_mode must be 'shadow' or 'follow'")
        values = {n: self.get_parameter(n).value for n in list(FLOAT_PARAMS) + list(INT_PARAMS)}
        intr = geo.CameraIntrinsics(
            width=values['image_width'], height=values['image_height'], fx=values['fx'],
            fy=values['fy'], cx=values['cx'], cy=values['cy'])
        fields = set(ArbiterConfig.__dataclass_fields__)
        kwargs = {k: v for k, v in values.items() if k in fields}
        kwargs['require_offboard'] = bool(self.get_parameter('require_offboard').value)
        self.cfg = ArbiterConfig(intrinsics=intr, **kwargs)
        self.core = MotionArbiter(self.cfg)
        self.add_on_set_parameters_callback(self._reject_runtime_params)

        reliable = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                              durability=DurabilityPolicy.VOLATILE,
                              history=HistoryPolicy.KEEP_LAST, depth=10)
        gimbal_qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                                durability=DurabilityPolicy.VOLATILE,
                                history=HistoryPolicy.KEEP_LAST, depth=50)
        px4_qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             history=HistoryPolicy.KEEP_LAST, depth=10)
        info_qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                              durability=DurabilityPolicy.VOLATILE,
                              history=HistoryPolicy.KEEP_LAST, depth=1)
        sp_qos = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                            durability=DurabilityPolicy.VOLATILE,
                            history=HistoryPolicy.KEEP_LAST, depth=1)

        self.create_subscription(Detection2DArray, '/yolo/detections', self._on_det, reliable)
        self.create_subscription(Float64, self.get_parameter('gimbal_yaw_cmd_topic').value,
                                 self._on_yaw, gimbal_qos)
        self.create_subscription(Float64, self.get_parameter('gimbal_pitch_cmd_topic').value,
                                 self._on_pitch, gimbal_qos)
        for topic in ('/fmu/out/vehicle_local_position_v1', '/fmu/out/vehicle_local_position'):
            self.create_subscription(VehicleLocalPosition, topic, self._on_pose, px4_qos)
        self.create_subscription(VehicleStatus, self.get_parameter('vehicle_status_topic').value,
                                 self._on_vehicle_status, px4_qos)
        self.create_subscription(VehicleAttitude, '/fmu/out/vehicle_attitude', self._on_att,
                                 px4_qos)
        self.create_subscription(CameraInfo, self.get_parameter('camera_info_topic').value,
                                 self._on_info, info_qos)

        sp_topic = ('/motion_arbiter/follow_setpoint' if self.output_mode == 'follow'
                    else '/motion_arbiter/shadow_setpoint')
        self.sp_pub = self.create_publisher(PointStamped, sp_topic, sp_qos)
        self.status_pub = self.create_publisher(String, '/motion_arbiter/status', reliable)
        self.create_service(SetBool, '/motion_arbiter/enable', self._on_enable)

        self._csv_file = None
        self._csv = None
        path = str(self.get_parameter('log_csv_path').value)
        if path:
            self._csv_file = open(path, 'w', newline='')
            self._csv = csv.DictWriter(self._csv_file, fieldnames=CSV_COLUMNS)
            self._csv.writeheader()

        self._tick_count = 0
        self._last_state = self.core.state
        self._steady_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(1.0 / float(self.get_parameter('tick_hz').value), self._on_tick)
        watchdog_period = min(0.05, max(0.01, self.cfg.loss_timeout_s / 4.0))
        self.create_timer(watchdog_period, self._on_watchdog, clock=self._steady_clock)
        self.get_logger().info('motion_arbiter ready, output_mode=%s' % self.output_mode)

    # ---------------- helpers ----------------
    def _now(self) -> float:
        return self.get_clock().now().nanoseconds * 1e-9

    def _steady_now(self) -> float:
        return self._steady_clock.now().nanoseconds * 1e-9

    @staticmethod
    def _reject_runtime_params(params):
        names = ', '.join(p.name for p in params)
        return SetParametersResult(
            successful=False, reason='motion_arbiter parameters are init-only: ' + names)

    # ---------------- callbacks ----------------
    def _on_yaw(self, msg):
        self.core.on_gimbal_yaw(self._now(), float(msg.data))

    def _on_pitch(self, msg):
        self.core.on_gimbal_pitch(self._now(), float(msg.data))

    def _on_vehicle_status(self, msg):
        if self.core.on_vehicle_mode(int(msg.nav_state) == VehicleStatus.NAVIGATION_STATE_OFFBOARD):
            self.get_logger().warn('PX4 left Offboard (nav_state=%d): follow disabled'
                                   % int(msg.nav_state))

    def _on_pose(self, msg):
        valid = bool(msg.xy_valid and msg.z_valid and msg.heading_good_for_control)
        self.core.on_pose(self._now(), float(msg.x), float(msg.y), float(msg.z),
                          float(msg.heading), valid)

    def _on_att(self, msg):
        try:
            roll, pitch = geo.quat_wxyz_to_roll_pitch(list(msg.q))
        except ValueError:
            return
        self.core.on_attitude(self._now(), roll, pitch)

    def _on_info(self, msg):
        k = msg.k
        i = self.cfg.intrinsics
        self.core.camera_info_ok = (
            abs(k[0] - i.fx) <= 0.5 and abs(k[4] - i.fy) <= 0.5 and
            abs(k[2] - i.cx) <= 0.5 and abs(k[5] - i.cy) <= 0.5 and
            msg.width == i.width and msg.height == i.height)

    def _on_det(self, msg):
        now = self._now()
        t_src = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        boxes = []
        for d in msg.detections:
            cx, cy = d.bbox.center.position.x, d.bbox.center.position.y
            w, h = d.bbox.size_x, d.bbox.size_y
            boxes.append((cx - w / 2.0, cy - h / 2.0, cx + w / 2.0, cy + h / 2.0))
        meas = self.core.on_detection(now, t_src, boxes)
        self._log_row('meas', now, meas=meas)

    def _on_enable(self, request, response):
        now = self._now()
        ok, why = self.core.enable(bool(request.data), now)
        if ok and request.data:
            self.core.update_clock_watchdog(now, self._steady_now())
        response.success = ok
        response.message = why
        return response

    def _publish_result(self, now: float, res) -> None:
        if res.publish_xy is not None:
            msg = PointStamped()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = FRAME_ID
            msg.point.x, msg.point.y = float(res.publish_xy[0]), float(res.publish_xy[1])
            msg.point.z = float('nan')
            self.sp_pub.publish(msg)
        self._tick_count += 1
        changed = res.state != self._last_state
        self._last_state = res.state
        if changed or self._tick_count % 2 == 0:
            self.status_pub.publish(String(data=json.dumps(self.core.status(now), default=str)))
        self._log_row('tick', now, tick=res)

    def _on_tick(self):
        now = self._now()
        self.core.update_clock_watchdog(now, self._steady_now())
        res = self.core.tick(now)
        self._publish_result(now, res)

    def _on_watchdog(self):
        now = self._now()
        res = self.core.update_clock_watchdog(now, self._steady_now())
        if res is not None:
            self.get_logger().warn('Clock watchdog triggered HOLD (%s)' % res.reason)
            self._publish_result(now, res)

    def _log_row(self, kind, now, meas=None, tick=None):
        if self._csv is None:
            return
        st = self.core.status(now)

        def pair(v):
            return (v[0], v[1]) if v else ('', '')

        row = {'row_kind': kind, 'sim_time': now, 'state': st['state'], 'reason': st['reason'],
               'last_meas_source_stamp': st['last_meas_source_stamp'],
               'range_m': st['range_m'], 'yaw_used': st['yaw_used'],
               'pitch_used': st['pitch_used'], 'heading': st['heading'],
               'engage_count': st['engage_count'],
               'consecutive_rejects': st['consecutive_rejects']}
        if meas is not None:
            row['meas_valid'] = meas.valid
            row['meas_reject_reason'] = meas.reason
            row['est_raw_x'], row['est_raw_y'] = pair(meas.est_raw)
        row['est_filtered_x'], row['est_filtered_y'] = pair(st['est_filtered_ned'])
        u = st['uav_ned'] or ['', '', '']
        row['uav_x'], row['uav_y'], row['uav_z'] = u
        row['setpoint_x'], row['setpoint_y'] = st['setpoint_ned']
        if tick is not None:
            row['desired_x'], row['desired_y'] = pair(tick.desired_xy)
            row['geofence_clamped'] = tick.geofence_clamped
            row['min_distance_block'] = tick.min_distance_block
            row['hold_retreat'] = int(tick.hold_retreat)
        self._csv.writerow(row)

    def destroy_node(self):
        if self._csv_file is not None:
            self._csv_file.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = MotionArbiterNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException, ValueError) as exc:
        if isinstance(exc, ValueError):
            print('motion_arbiter: %s' % exc)
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
