"""Ground projection of a camera bbox for the gimbal-down X500 (production copy of B7 P0).

PX4 local NED, metres and radians. No ROS imports.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Optional, Sequence, Tuple

import numpy as np

MOUNT_IN_BASE_FLU = np.array([0.0, 0.22, -0.08])
YAW_IN_MOUNT = np.array([0.0, 0.0, -0.02])
ROLL_IN_YAW = np.array([0.0, 0.0, -0.02])
CAMERA_IN_ROLL = np.array([0.0, 0.0, -0.025])
SENSOR_IN_CAMERA = np.array([0.0, 0.0, -0.02])
SENSOR_RPY = (math.pi, math.pi / 2.0, 0.0)


@dataclass(frozen=True)
class CameraIntrinsics:
    width: int = 1280
    height: int = 720
    fx: float = 640.0
    fy: float = 640.0
    cx: float = 640.0
    cy: float = 360.0


def wrap_angle(angle: float) -> float:
    """Wrap to [-pi, pi)."""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def rpy_to_rot(roll: float, pitch: float, yaw: float) -> np.ndarray:
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]], dtype=float)
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]], dtype=float)
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]], dtype=float)
    return rz @ ry @ rx


R_CAMERA_TO_SENSOR = rpy_to_rot(*SENSOR_RPY)


def quat_wxyz_to_roll_pitch(q: Sequence[float]) -> Tuple[float, float]:
    """Roll and pitch of a FRD->NED quaternion [w, x, y, z]."""
    w, x, y, z = (float(v) for v in q)
    n = math.sqrt(w * w + x * x + y * y + z * z)
    if not math.isfinite(n) or n <= 0.0:
        raise ValueError('invalid quaternion')
    w, x, y, z = w / n, x / n, y / n, z / n
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2.0 * (w * y - z * x))))
    return roll, pitch


def rot_body_flu_to_ned(heading: float, pitch: float = 0.0, roll: float = 0.0) -> np.ndarray:
    return rpy_to_rot(roll, pitch, heading) @ np.diag([1.0, -1.0, -1.0])


def gimbal_sensor_pose_in_base_flu(
        yaw_cmd: float, pitch_cmd: float) -> Tuple[np.ndarray, np.ndarray]:
    """Sensor origin and rotation in base FLU for the given gimbal angles (roll 0)."""
    r_yaw = rpy_to_rot(0.0, 0.0, yaw_cmd)
    r_pitch = rpy_to_rot(0.0, pitch_cmd, 0.0)
    p_yaw = MOUNT_IN_BASE_FLU + YAW_IN_MOUNT
    p_roll = p_yaw + r_yaw @ ROLL_IN_YAW
    p_cam = p_roll + r_yaw @ CAMERA_IN_ROLL
    r_cam = r_yaw @ r_pitch
    return p_cam + r_cam @ SENSOR_IN_CAMERA, r_cam @ R_CAMERA_TO_SENSOR


def bbox_bottom_center(bbox: Sequence[float]) -> Tuple[float, float]:
    x1, _y1, x2, y2 = (float(v) for v in bbox)
    return 0.5 * (x1 + x2), y2


def project_bbox_ned(
        bbox: Sequence[float], uav_pos_ned: Sequence[float], heading: float,
        yaw_cmd: float, pitch_cmd: float, ground_z_ned: float,
        roll_body: float = 0.0, pitch_body: float = 0.0,
        intrinsics: CameraIntrinsics = CameraIntrinsics()) -> Optional[np.ndarray]:
    """NED position where the bbox bottom-centre ray hits z = ground_z_ned, or None."""
    u, v = bbox_bottom_center(bbox)
    ray_sensor = np.array([1.0, -(u - intrinsics.cx) / intrinsics.fx,
                           -(v - intrinsics.cy) / intrinsics.fy])
    p_flu, r_flu_sensor = gimbal_sensor_pose_in_base_flu(yaw_cmd, pitch_cmd)
    r_ned_flu = rot_body_flu_to_ned(heading, pitch_body, roll_body)
    origin = np.asarray(uav_pos_ned, dtype=float) + r_ned_flu @ p_flu
    ray = (r_ned_flu @ r_flu_sensor) @ ray_sensor
    if abs(ray[2]) < 1e-4:
        return None
    lam = (ground_z_ned - origin[2]) / ray[2]
    if lam <= 0.0 or not math.isfinite(lam):
        return None
    return origin + lam * ray


def bearing_to_gimbal_yaw(heading: float, bearing_ned: float) -> float:
    """Gimbal yaw whose optical axis points along NED bearing (design 4.3)."""
    return wrap_angle(heading - bearing_ned - math.pi)


def gimbal_yaw_to_bearing(heading: float, yaw: float) -> float:
    return wrap_angle(heading - yaw - math.pi)
