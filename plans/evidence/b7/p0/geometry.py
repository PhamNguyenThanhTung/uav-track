#!/usr/bin/env python3
"""Offline coordinate-frame and ground-projection verification for MotionArbiter P0.

All repository paths are resolved relative to this file; no machine-specific
absolute paths are embedded.
"""

from __future__ import annotations

import argparse
from dataclasses import dataclass
import csv
import json
import math
from pathlib import Path
import re
from typing import Dict, Iterable, List, Optional, Sequence, Tuple
import xml.etree.ElementTree as ET

import numpy as np


# Spawn of custom_x500_gimbal_down base_link in Gazebo ENU (system_contract.md §1).
# Model origin spawns at (0, -2, 0); base_link is at (0, 0, 0.24) in model frame.
DEFAULT_SPAWN_ENU = (0.0, -2.0, 0.24)
BASE_LINK_Z_IN_MODEL = 0.24

# Gimbal kinematic chain in base_link FLU frame (simulation/models/custom_x500_gimbal_down/model.sdf).
MOUNT_IN_BASE_FLU = np.array([0.0, 0.22, -0.08], dtype=float)
YAW_IN_MOUNT = np.array([0.0, 0.0, -0.02], dtype=float)
ROLL_IN_YAW = np.array([0.0, 0.0, -0.02], dtype=float)
CAMERA_IN_ROLL = np.array([0.0, 0.0, -0.025], dtype=float)
SENSOR_IN_CAMERA = np.array([0.0, 0.0, -0.02], dtype=float)
SENSOR_RPY = (math.pi, math.pi / 2.0, 0.0)

DEFAULT_PERSON_CENTER_Z_M = 0.90
DEFAULT_GIMBAL_LAG_S = 0.15


@dataclass(frozen=True)
class CameraIntrinsics:
    width: int = 1280
    height: int = 720
    fx: float = 640.0
    fy: float = 640.0
    cx: float = 640.0
    cy: float = 360.0


DEFAULT_INTRINSICS = CameraIntrinsics()


def wrap_angle_rad(angle: float) -> float:
    """Wrap angle in radians to [-pi, pi)."""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def rpy_to_rot(roll: float, pitch: float, yaw: float) -> np.ndarray:
    """Rotation matrix from extrinsic XYZ / intrinsic ZYX Euler angles (Rz @ Ry @ Rx)."""
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]], dtype=float)
    ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]], dtype=float)
    rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]], dtype=float)
    return rz @ ry @ rx


def quat_wxyz_to_rot(q_wxyz: Sequence[float]) -> np.ndarray:
    """Convert quaternion [w, x, y, z] to a 3x3 rotation matrix."""
    w, x, y, z = (float(v) for v in q_wxyz)
    norm = math.sqrt(w * w + x * x + y * y + z * z)
    if norm <= 0.0:
        raise ValueError("Zero-norm quaternion")
    w, x, y, z = w / norm, x / norm, y / norm, z / norm
    return np.array([
        [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z), 2.0 * (x * z + w * y)],
        [2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x)],
        [2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y)],
    ], dtype=float)


R_CAMERA_TO_SENSOR = rpy_to_rot(*SENSOR_RPY)


def enu_to_ned_pos(
    pos_enu: Sequence[float],
    origin_enu: Sequence[float] = DEFAULT_SPAWN_ENU,
) -> np.ndarray:
    """Convert world ENU position [E, N, U] to PX4 local NED [N, E, D] around origin_enu."""
    e, n, u = (float(pos_enu[i]) - float(origin_enu[i]) for i in range(3))
    return np.array([n, e, -u], dtype=float)


def ned_to_enu_pos(
    pos_ned: Sequence[float],
    origin_enu: Sequence[float] = DEFAULT_SPAWN_ENU,
) -> np.ndarray:
    """Convert PX4 local NED [N, E, D] around origin_enu to world ENU [E, N, U]."""
    n, e, d = (float(pos_ned[i]) for i in range(3))
    return np.array(
        [float(origin_enu[0]) + e, float(origin_enu[1]) + n, float(origin_enu[2]) - d],
        dtype=float,
    )


def enu_yaw_to_ned_heading(yaw_enu: float) -> float:
    """Convert ENU yaw (CCW from +X East) to PX4 NED heading (CW from +X North)."""
    return wrap_angle_rad(math.pi / 2.0 - float(yaw_enu))


def ned_heading_to_enu_yaw(heading_ned: float) -> float:
    """Convert PX4 NED heading (CW from +X North) to ENU yaw (CCW from +X East)."""
    return wrap_angle_rad(math.pi / 2.0 - float(heading_ned))


def flu_to_frd(vec_flu: Sequence[float]) -> np.ndarray:
    """Convert body vector from FLU (Forward, Left, Up) to FRD (Forward, Right, Down)."""
    return np.array([float(vec_flu[0]), -float(vec_flu[1]), -float(vec_flu[2])], dtype=float)


def rot_body_flu_to_ned(heading_ned: float, pitch_ned: float = 0.0, roll_ned: float = 0.0) -> np.ndarray:
    """Rotation matrix mapping a vector in body FLU frame into PX4 local NED frame."""
    r_ned_frd = rpy_to_rot(roll_ned, pitch_ned, heading_ned)
    r_frd_flu = np.diag([1.0, -1.0, -1.0])
    return r_ned_frd @ r_frd_flu


def gimbal_sensor_pose_in_base_flu(
    yaw_cmd: float,
    pitch_cmd: float,
    roll_cmd: float = 0.0,
) -> Tuple[np.ndarray, np.ndarray]:
    """Return (sensor_origin_in_base_flu, R_base_flu_from_sensor) for given gimbal angles."""
    r_yaw = rpy_to_rot(0.0, 0.0, float(yaw_cmd))
    r_roll = rpy_to_rot(float(roll_cmd), 0.0, 0.0)
    r_pitch = rpy_to_rot(0.0, float(pitch_cmd), 0.0)

    p_yaw = MOUNT_IN_BASE_FLU + YAW_IN_MOUNT
    p_roll = p_yaw + r_yaw @ ROLL_IN_YAW
    p_cam = p_roll + (r_yaw @ r_roll) @ CAMERA_IN_ROLL
    r_cam = r_yaw @ r_roll @ r_pitch
    p_sensor = p_cam + r_cam @ SENSOR_IN_CAMERA
    r_sensor = r_cam @ R_CAMERA_TO_SENSOR
    return p_sensor, r_sensor


def bbox_pixel_point(bbox: Sequence[float], mode: str = "bottom_center") -> Tuple[float, float]:
    """Return (u, v) pixel coordinates for projection from [x1, y1, x2, y2]."""
    x1, y1, x2, y2 = (float(v) for v in bbox)
    u = 0.5 * (x1 + x2)
    if mode == "bottom_center":
        return u, y2
    if mode == "center":
        return u, 0.5 * (y1 + y2)
    raise ValueError(f"Unsupported projection point mode: {mode!r}")


def pixel_to_sensor_ray(
    u: float,
    v: float,
    intrinsics: CameraIntrinsics = DEFAULT_INTRINSICS,
) -> np.ndarray:
    """Map pixel (u, v) to a ray in Gazebo camera sensor frame (+X forward, +Y left, +Z up)."""
    x_cv = (float(u) - intrinsics.cx) / intrinsics.fx
    y_cv = (float(v) - intrinsics.cy) / intrinsics.fy
    return np.array([1.0, -x_cv, -y_cv], dtype=float)


def intersect_ray_with_horizontal_plane(
    origin: Sequence[float],
    ray_world: Sequence[float],
    plane_z: float,
    min_dz: float = 1e-4,
) -> Optional[np.ndarray]:
    """Intersect origin + lambda * ray_world with z == plane_z for forward rays (lambda > 0)."""
    orig = np.asarray(origin, dtype=float)
    ray = np.asarray(ray_world, dtype=float)
    dz = float(ray[2])
    if abs(dz) < min_dz:
        return None
    lam = (float(plane_z) - float(orig[2])) / dz
    if lam <= 0.0 or not math.isfinite(lam):
        return None
    return orig + lam * ray


def project_bbox_ned(
    bbox: Sequence[float],
    uav_pos_ned: Sequence[float],
    heading_ned: float,
    yaw_cmd: float,
    pitch_cmd: float,
    *,
    point_mode: str = "bottom_center",
    target_height_enu_m: float = 0.0,
    spawn_z_enu_m: float = BASE_LINK_Z_IN_MODEL,
    roll_ned: float = 0.0,
    pitch_ned: float = 0.0,
    roll_cmd: float = 0.0,
    intrinsics: CameraIntrinsics = DEFAULT_INTRINSICS,
) -> Optional[np.ndarray]:
    """Project bbox pixel point from PX4 NED UAV pose + gimbal angles to horizontal plane in NED."""
    u, v = bbox_pixel_point(bbox, mode=point_mode)
    ray_sensor = pixel_to_sensor_ray(u, v, intrinsics=intrinsics)
    p_sensor_flu, r_flu_sensor = gimbal_sensor_pose_in_base_flu(yaw_cmd, pitch_cmd, roll_cmd)
    r_ned_flu = rot_body_flu_to_ned(heading_ned, pitch_ned=pitch_ned, roll_ned=roll_ned)
    p_sensor_ned = np.asarray(uav_pos_ned, dtype=float) + r_ned_flu @ p_sensor_flu
    ray_ned = (r_ned_flu @ r_flu_sensor) @ ray_sensor
    plane_z_ned = float(spawn_z_enu_m) - float(target_height_enu_m)
    return intersect_ray_with_horizontal_plane(p_sensor_ned, ray_ned, plane_z=plane_z_ned)


def project_bbox_enu(
    bbox: Sequence[float],
    uav_model_pos_enu: Sequence[float],
    uav_quat_wxyz: Sequence[float],
    yaw_cmd: float,
    pitch_cmd: float,
    *,
    point_mode: str = "bottom_center",
    target_height_enu_m: float = 0.0,
    roll_cmd: float = 0.0,
    intrinsics: CameraIntrinsics = DEFAULT_INTRINSICS,
) -> Optional[np.ndarray]:
    """Project bbox pixel point from Gazebo model ENU pose + gimbal angles to z=target_height_enu_m."""
    u, v = bbox_pixel_point(bbox, mode=point_mode)
    ray_sensor = pixel_to_sensor_ray(u, v, intrinsics=intrinsics)
    p_sensor_flu, r_flu_sensor = gimbal_sensor_pose_in_base_flu(yaw_cmd, pitch_cmd, roll_cmd)
    p_sensor_model = np.array([0.0, 0.0, BASE_LINK_Z_IN_MODEL], dtype=float) + p_sensor_flu
    r_enu_model = quat_wxyz_to_rot(uav_quat_wxyz)
    p_sensor_enu = np.asarray(uav_model_pos_enu, dtype=float) + r_enu_model @ p_sensor_model
    ray_enu = (r_enu_model @ r_flu_sensor) @ ray_sensor
    return intersect_ray_with_horizontal_plane(p_sensor_enu, ray_enu, plane_z=target_height_enu_m)


def project_bbox_from_camera_link_enu(
    bbox: Sequence[float],
    uav_model_pos_enu: Sequence[float],
    uav_quat_wxyz: Sequence[float],
    cam_pos_in_model: Sequence[float],
    cam_quat_wxyz_in_model: Sequence[float],
    *,
    point_mode: str = "bottom_center",
    target_height_enu_m: float = 0.0,
    intrinsics: CameraIntrinsics = DEFAULT_INTRINSICS,
) -> Optional[np.ndarray]:
    """Project bbox pixel point using actual Gazebo camera_link pose from pose/info."""
    u, v = bbox_pixel_point(bbox, mode=point_mode)
    ray_sensor = pixel_to_sensor_ray(u, v, intrinsics=intrinsics)
    r_enu_model = quat_wxyz_to_rot(uav_quat_wxyz)
    r_model_cam = quat_wxyz_to_rot(cam_quat_wxyz_in_model)
    p_sensor_model = np.asarray(cam_pos_in_model, dtype=float) + r_model_cam @ SENSOR_IN_CAMERA
    p_sensor_enu = np.asarray(uav_model_pos_enu, dtype=float) + r_enu_model @ p_sensor_model
    ray_enu = (r_enu_model @ r_model_cam @ R_CAMERA_TO_SENSOR) @ ray_sensor
    return intersect_ray_with_horizontal_plane(p_sensor_enu, ray_enu, plane_z=target_height_enu_m)


# ---------------------------------------------------------------------------
# Offline capture parsing & spline ground-truth evaluation
# ---------------------------------------------------------------------------

def load_actor_waypoints(sdf_path: Path, actor_name: str = "person_a") -> Tuple[float, List[Tuple[float, np.ndarray]]]:
    """Load actor trajectory tension and (time, xyz_enu) waypoints from an SDF world."""
    tree = ET.parse(sdf_path)
    for actor in tree.findall(".//actor"):
        if actor.attrib.get("name") == actor_name:
            traj = actor.find(".//trajectory")
            tension = float(traj.attrib.get("tension", "0.0")) if traj is not None else 0.0
            wps = []
            for wp in actor.findall(".//waypoint"):
                t = float(wp.find("time").text)
                xyz = np.array([float(v) for v in wp.find("pose").text.split()[:3]], dtype=float)
                wps.append((t, xyz))
            return tension, wps
    raise KeyError(f"Actor {actor_name!r} not found in {sdf_path}")


class ActorTrajectory:
    """Cardinal/Catmull-Rom Hermite spline evaluator matching Gazebo actor SDF scripts."""

    def __init__(self, tension: float, waypoints: Sequence[Tuple[float, Sequence[float]]]):
        if len(waypoints) < 2:
            raise ValueError("Need at least two waypoints")
        self.times = np.array([float(t) for t, _ in waypoints], dtype=float)
        self.pts = np.array([list(p) for _, p in waypoints], dtype=float)
        scale = 0.5 * (1.0 - float(tension))
        n = len(waypoints)
        self.tangents = np.zeros_like(self.pts)
        for i in range(n):
            if i == 0:
                self.tangents[i] = scale * (self.pts[1] - self.pts[0])
            elif i == n - 1:
                self.tangents[i] = scale * (self.pts[-1] - self.pts[-2])
            else:
                self.tangents[i] = scale * (self.pts[i + 1] - self.pts[i - 1])

    def evaluate(self, sim_time: float) -> np.ndarray:
        t_end = float(self.times[-1])
        t = float(sim_time) % t_end if sim_time > t_end else max(float(sim_time), float(self.times[0]))
        idx = int(np.searchsorted(self.times, t, side="right")) - 1
        idx = max(0, min(idx, len(self.times) - 2))
        t0, t1 = float(self.times[idx]), float(self.times[idx + 1])
        u = (t - t0) / (t1 - t0) if t1 > t0 else 0.0
        u2 = u * u
        u3 = u2 * u
        return (
            (2.0 * u3 - 3.0 * u2 + 1.0) * self.pts[idx]
            + (u3 - 2.0 * u2 + u) * self.tangents[idx]
            + (-2.0 * u3 + 3.0 * u2) * self.pts[idx + 1]
            + (u3 - u2) * self.tangents[idx + 1]
        )


def load_actor_pose_trace(
    log_path: Path,
    entity_names: Iterable[str] = ("custom_x500_gimbal_down", "gimbal_yaw_link", "camera_link"),
) -> Tuple[np.ndarray, Dict[str, Tuple[np.ndarray, np.ndarray]]]:
    """Parse Gazebo pose/info log into aligned arrays of (pos_xyz, quat_wxyz) per entity."""
    wanted = set(entity_names)
    times: List[float] = []
    pos_lists: Dict[str, List[np.ndarray]] = {k: [] for k in wanted}
    quat_lists: Dict[str, List[np.ndarray]] = {k: [] for k in wanted}

    sec = nsec = 0
    cur_t: Optional[float] = None
    block: List[str] = []
    depth = 0
    ents: Dict[str, Tuple[np.ndarray, np.ndarray]] = {}

    with log_path.open() as stream:
        for line in stream:
            st = line.strip()
            if not block:
                if st == "header {":
                    if cur_t is not None and wanted.issubset(ents.keys()):
                        times.append(cur_t)
                        for k in wanted:
                            pos_lists[k].append(ents[k][0])
                            quat_lists[k].append(ents[k][1])
                    ents = {}
                    sec = nsec = 0
                elif st.startswith("sec:"):
                    sec = int(st.split(":")[1])
                elif st.startswith("nsec:"):
                    nsec = int(st.split(":")[1])
                    cur_t = sec + nsec / 1e9
                elif st == "pose {":
                    block = [line]
                    depth = 1
            else:
                block.append(line)
                depth += line.count("{") - line.count("}")
                if depth == 0:
                    txt = "".join(block)
                    m_name = re.search(r'name: "([^"]+)"', txt)
                    if m_name and m_name.group(1) in wanted:
                        pos_m = re.search(r"position \{([^}]*)\}", txt)
                        ori_m = re.search(r"orientation \{([^}]*)\}", txt)
                        p_dict = {k: float(v) for k, v in re.findall(r"([xyz]): ([\deE+.-]+)", pos_m[1])} if pos_m else {}
                        q_dict = {k: float(v) for k, v in re.findall(r"([xyzw]): ([\deE+.-]+)", ori_m[1])} if ori_m else {}
                        ents[m_name.group(1)] = (
                            np.array([p_dict.get("x", 0.0), p_dict.get("y", 0.0), p_dict.get("z", 0.0)], dtype=float),
                            np.array([q_dict.get("w", 1.0), q_dict.get("x", 0.0), q_dict.get("y", 0.0), q_dict.get("z", 0.0)], dtype=float),
                        )
                    block = []

    if cur_t is not None and wanted.issubset(ents.keys()):
        times.append(cur_t)
        for k in wanted:
            pos_lists[k].append(ents[k][0])
            quat_lists[k].append(ents[k][1])

    return np.array(times, dtype=float), {
        k: (np.array(pos_lists[k], dtype=float), np.array(quat_lists[k], dtype=float))
        for k in wanted
    }


def load_lateral_flight_csv(csv_path: Path) -> Tuple[np.ndarray, np.ndarray]:
    """Load sim_time and [ned_x, ned_y, ned_z] from lateral_flight.csv."""
    times: List[float] = []
    neds: List[List[float]] = []
    with csv_path.open() as stream:
        for row in csv.DictReader(stream):
            times.append(float(row["sim_time"]))
            neds.append([float(row["ned_x"]), float(row["ned_y"]), float(row["ned_z"])])
    return np.array(times, dtype=float), np.array(neds, dtype=float)


def load_cleanup_heading(yaml_path: Path) -> float:
    """Extract PX4 heading (rad) from cleanup_local_position.yaml."""
    m = re.search(r"heading:\s*([\deE+.-]+)", yaml_path.read_text())
    if not m:
        raise ValueError(f"Could not find heading in {yaml_path}")
    return float(m.group(1))


def load_guard_trace(jsonl_path: Path) -> Tuple[np.ndarray, np.ndarray, np.ndarray, List[dict]]:
    """Return (cmd_times, cmd_yaw, cmd_pitch, accepted_person_a_frames)."""
    cmd_t: List[float] = []
    cmd_y: List[float] = []
    cmd_p: List[float] = []
    accepted: List[dict] = []
    prev_cmd: Optional[List[float]] = None

    with jsonl_path.open() as stream:
        for line in stream:
            row = json.loads(line)
            if row.get("kind") != "camera":
                continue
            t = float(row["source_time"])
            cmd = row.get("gimbal_command")
            if cmd is not None:
                cmd_t.append(t)
                cmd_y.append(float(cmd[0]))
                cmd_p.append(float(cmd[1]))
            bbox = row.get("guard", {}).get("after", {}).get("bbox")
            if bbox is not None and row.get("accepted_actor") == "person_a":
                accepted.append({
                    "source_time": t,
                    "bbox": [float(v) for v in bbox],
                    "cmd_before": [float(v) for v in (prev_cmd if prev_cmd is not None else cmd)],
                    "cmd_after": [float(v) for v in cmd],
                })
            if cmd is not None:
                prev_cmd = cmd

    return (
        np.array(cmd_t, dtype=float),
        np.array(cmd_y, dtype=float),
        np.array(cmd_p, dtype=float),
        accepted,
    )


def summarize_errors(errors: Sequence[float]) -> Optional[dict]:
    """Compute n, median, p95, max for a sequence of scalar errors."""
    if not errors:
        return None
    arr = np.asarray(errors, dtype=float)
    return {
        "n": int(arr.size),
        "median_m": round(float(np.median(arr)), 4),
        "p95_m": round(float(np.percentile(arr, 95)), 4),
        "max_m": round(float(np.max(arr)), 4),
    }


def evaluate_capture(
    run_dir: Path,
    gimbal_lag_s: float = DEFAULT_GIMBAL_LAG_S,
    return_raw: bool = False,
) -> dict:
    """Evaluate frame alignment, gimbal lag, and ground-projection errors on one capture."""
    manifest = json.loads((run_dir / "run_manifest.json").read_text())
    world_path = (run_dir / "configured_world.sdf") if (run_dir / "configured_world.sdf").exists() else Path(manifest["world"])
    tension, wps = load_actor_waypoints(world_path, "person_a")
    traj = ActorTrajectory(tension, wps)

    gz_t, gz_ents = load_actor_pose_trace(run_dir / "actor_pose_trace.log")
    uav_pos_gz, uav_quat_gz = gz_ents["custom_x500_gimbal_down"]
    _, yaw_quat_gz = gz_ents["gimbal_yaw_link"]
    cam_pos_gz, cam_quat_gz = gz_ents["camera_link"]

    lf_t, lf_ned = load_lateral_flight_csv(run_dir / "lateral_flight.csv")
    heading_px4 = load_cleanup_heading(run_dir / "cleanup_local_position.yaml")
    cmd_t, cmd_y, cmd_p, accepted = load_guard_trace(run_dir / "guard_trace.jsonl")

    # 1. Verify ENU <-> NED frame correspondence on overlapping window
    ov = (lf_t >= gz_t[0]) & (lf_t <= gz_t[-1])
    enu_at_lf = np.column_stack([np.interp(lf_t[ov], gz_t, uav_pos_gz[:, i]) for i in range(3)])
    ned_sub = lf_ned[ov]
    gz_yaw_enu = np.array([
        math.atan2(2.0 * (q[0] * q[3] + q[1] * q[2]), 1.0 - 2.0 * (q[2] ** 2 + q[3] ** 2))
        for q in uav_quat_gz
    ])
    frame_check = {
        "px4_cleanup_heading_rad": round(heading_px4, 4),
        "gz_yaw_enu_mean_rad": round(float(np.mean(gz_yaw_enu[gz_t >= 40.0])), 4),
        "heading_minus_expected_rad": round(
            wrap_angle_rad(heading_px4 - enu_yaw_to_ned_heading(float(np.mean(gz_yaw_enu[gz_t >= 40.0])))), 4
        ),
        "enu_x_minus_ned_y_mean_m": round(float(np.mean(enu_at_lf[:, 0] - ned_sub[:, 1])), 4),
        "enu_y_minus_ned_x_mean_m": round(float(np.mean(enu_at_lf[:, 1] - ned_sub[:, 0])), 4),
        "enu_z_plus_ned_z_mean_m": round(float(np.mean(enu_at_lf[:, 2] + ned_sub[:, 2])), 4),
    }

    # 2. Estimate effective gimbal lag from actual gimbal_yaw_link / camera_link vs command
    act_yaw = np.empty(len(gz_t), dtype=float)
    act_pitch = np.empty(len(gz_t), dtype=float)
    for idx in range(len(gz_t)):
        r_y = quat_wxyz_to_rot(yaw_quat_gz[idx])
        r_c = quat_wxyz_to_rot(cam_quat_gz[idx])
        act_yaw[idx] = math.atan2(r_y[1, 0], r_y[0, 0])
        r_p = r_y.T @ r_c
        act_pitch[idx] = math.atan2(r_p[0, 2], r_p[0, 0])

    m_gz = (gz_t >= cmd_t[0] + 1.0) & (gz_t <= cmd_t[-1] - 1.0)
    best_lag_s = 0.0
    best_rms = float("inf")
    best_bias = (0.0, 0.0)
    for lag_ms in range(0, 301, 5):
        lag = lag_ms / 1000.0
        cy = np.interp(gz_t[m_gz] - lag, cmd_t, cmd_y)
        cp = np.interp(gz_t[m_gz] - lag, cmd_t, cmd_p)
        dy = act_yaw[m_gz] - cy
        dp = act_pitch[m_gz] - cp
        rms = float(math.sqrt(np.mean(dy * dy + dp * dp)))
        if rms < best_rms:
            best_rms = rms
            best_lag_s = lag
            best_bias = (float(np.mean(dy)), float(np.mean(dp)))

    # 3. Evaluate ground-projection accuracy across methods, point modes, distances, and flight phases
    methods = []
    for pose_src in ("gz_cam_actual", "gz_uav_cmd_before", "gz_uav_cmd_after", "gz_uav_cmd_interp_t0", "gz_uav_cmd_interp_lag",
                     "px4_ned_cmd_before", "px4_ned_cmd_after", "px4_ned_cmd_interp_t0", "px4_ned_cmd_interp_lag"):
        methods.append((pose_src, "bottom_center", 0.0))
        methods.append((pose_src, "center", DEFAULT_PERSON_CENTER_Z_M))

    records: Dict[Tuple[str, str], List[Tuple[float, float, float, float, float]]] = {
        (m, pm): [] for m, pm, _ in methods
    }

    for frame in accepted:
        t = frame["source_time"]
        if t < lf_t[0] or t > lf_t[-1] or t < gz_t[0] or t > gz_t[-1]:
            continue
        gt_a = traj.evaluate(t)
        gz_idx = int(np.searchsorted(gz_t, t))
        if gz_idx >= len(gz_t):
            gz_idx = len(gz_t) - 1
        elif gz_idx > 0 and abs(gz_t[gz_idx - 1] - t) < abs(gz_t[gz_idx] - t):
            gz_idx -= 1

        uav_p = uav_pos_gz[gz_idx]
        uav_q = uav_quat_gz[gz_idx]
        dist_h = float(math.hypot(gt_a[0] - uav_p[0], gt_a[1] - uav_p[1]))

        ned_p = np.array([np.interp(t, lf_t, lf_ned[:, i]) for i in range(3)], dtype=float)
        cmd_t0 = (float(np.interp(t, cmd_t, cmd_y)), float(np.interp(t, cmd_t, cmd_p)))
        cmd_lag = (
            float(np.interp(t - gimbal_lag_s, cmd_t, cmd_y)),
            float(np.interp(t - gimbal_lag_s, cmd_t, cmd_p)),
        )

        bbox = frame["bbox"]
        for mname, pmode, z_h in methods:
            if mname == "gz_cam_actual":
                hit_enu = project_bbox_from_camera_link_enu(
                    bbox, uav_p, uav_q, cam_pos_gz[gz_idx], cam_quat_gz[gz_idx],
                    point_mode=pmode, target_height_enu_m=z_h,
                )
            elif mname.startswith("gz_uav_"):
                yg, pg = (
                    frame["cmd_before"] if mname.endswith("before")
                    else frame["cmd_after"] if mname.endswith("after")
                    else cmd_t0 if mname.endswith("t0")
                    else cmd_lag
                )
                hit_enu = project_bbox_enu(
                    bbox, uav_p, uav_q, yg, pg,
                    point_mode=pmode, target_height_enu_m=z_h,
                )
            else:
                yg, pg = (
                    frame["cmd_before"] if mname.endswith("before")
                    else frame["cmd_after"] if mname.endswith("after")
                    else cmd_t0 if mname.endswith("t0")
                    else cmd_lag
                )
                hit_ned = project_bbox_ned(
                    bbox, ned_p, heading_px4, yg, pg,
                    point_mode=pmode, target_height_enu_m=z_h,
                )
                hit_enu = ned_to_enu_pos(hit_ned) if hit_ned is not None else None

            if hit_enu is not None:
                dx = float(hit_enu[0] - gt_a[0])
                dy = float(hit_enu[1] - gt_a[1])
                records[(mname, pmode)].append((t, dist_h, math.hypot(dx, dy), dx, dy))

    method_summaries = {f"{m}:{pm}": summarize_method_rows(rows) for (m, pm), rows in records.items()}

    out = {
        "run": run_dir.name,
        "world": Path(manifest["world"]).name,
        "frame_check": frame_check,
        "gimbal_lag_estimate": {
            "best_lag_ms": int(round(best_lag_s * 1000.0)),
            "rms_rad": round(best_rms, 4),
            "mean_yaw_bias_rad": round(best_bias[0], 4),
            "mean_pitch_bias_rad": round(best_bias[1], 4),
        },
        "methods": method_summaries,
    }
    if return_raw:
        out["_raw_records"] = {f"{m}:{pm}": rows for (m, pm), rows in records.items()}
    return out


def summarize_method_rows(rows: Sequence[Tuple[float, float, float, float, float]]) -> dict:
    """Summarize distance-bucketed and phase-bucketed error statistics."""
    arr_all = [r[2] for r in rows]
    arr_lt3 = [r[2] for r in rows if r[1] < 3.0]
    arr_3_5 = [r[2] for r in rows if 3.0 <= r[1] < 5.0]
    arr_5_8 = [r[2] for r in rows if 5.0 <= r[1] <= 8.0]
    arr_3_8 = [r[2] for r in rows if 3.0 <= r[1] <= 8.0]
    arr_hover = [r[2] for r in rows if not (120.0 <= r[0] < 150.0)]
    arr_lat = [r[2] for r in rows if 120.0 <= r[0] < 150.0]
    dx_all = [r[3] for r in rows]
    dy_all = [r[4] for r in rows]
    return {
        "all": summarize_errors(arr_all),
        "lt_3m": summarize_errors(arr_lt3),
        "3_to_5m": summarize_errors(arr_3_5),
        "5_to_8m": summarize_errors(arr_5_8),
        "3_to_8m": summarize_errors(arr_3_8),
        "hover": summarize_errors(arr_hover),
        "lateral_120_150s": summarize_errors(arr_lat),
        "mean_dx_enu_m": round(float(np.mean(dx_all)), 4) if dx_all else None,
        "mean_dy_enu_m": round(float(np.mean(dy_all)), 4) if dy_all else None,
    }


def default_colored_captures(repo_root: Path) -> List[Path]:
    """Return colored B5 and B6c captures with lateral_flight.csv."""
    runs_dir = repo_root / "evaluation" / "results" / "runs"
    names = [
        "tracking_3_people_20261125T015148Z",
        "tracking_3_people_20261125T022152Z",
        "tracking_3_people_20261125T033438Z",
        "tracking_3_people_20261127T021622Z",
        "tracking_3_people_20261127T022104Z",
        "tracking_3_people_20261127T022654Z",
        "tracking_3_people_20261127T023406Z",
        "tracking_3_people_20261127T023928Z",
        "tracking_3_people_20261127T024436Z",
    ]
    return [runs_dir / n for n in names if (runs_dir / n).exists()]


def main() -> int:
    repo_root = Path(__file__).resolve().parents[4]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--lag-s", type=float, default=DEFAULT_GIMBAL_LAG_S)
    parser.add_argument("--json-out", type=Path, default=None)
    parser.add_argument("runs", nargs="*", type=Path)
    args = parser.parse_args()

    run_dirs = args.runs if args.runs else default_colored_captures(repo_root)
    raw_results = [evaluate_capture(r, gimbal_lag_s=args.lag_s, return_raw=True) for r in run_dirs]

    pooled_rows: Dict[str, List[Tuple[float, float, float, float, float]]] = {}
    for res in raw_results:
        for k, rows in res["_raw_records"].items():
            pooled_rows.setdefault(k, []).extend(rows)

    pooled_summary = {k: summarize_method_rows(rows) for k, rows in pooled_rows.items()}
    clean_runs = [{k: v for k, v in res.items() if k != "_raw_records"} for res in raw_results]

    payload = {
        "lag_s_used": args.lag_s,
        "person_center_z_enu_m": DEFAULT_PERSON_CENTER_Z_M,
        "pooled": pooled_summary,
        "runs": clean_runs,
    }
    if args.json_out is not None:
        args.json_out.write_text(json.dumps(payload, indent=2) + "\n")

    print("=== POOLED ACROSS", len(clean_runs), "RUNS ===")
    for k, m in pooled_summary.items():
        print(f"  {k:40s} 3_8={m['3_to_8m']}  all={m['all']}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
