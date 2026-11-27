"""Unit tests for P0 coordinate-frame conversions and pinhole ground projection."""

import math
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))

import geometry as geom


def test_enu_ned_roundtrip_and_axes():
    spawn = geom.DEFAULT_SPAWN_ENU  # (0, -2, 0.24)
    np.testing.assert_allclose(geom.enu_to_ned_pos(spawn), [0.0, 0.0, 0.0], atol=1e-12)
    # 1 m North (+Y ENU), 2 m East (+X ENU), 3 m above spawn (+Z ENU)
    pt_enu = [2.0, -1.0, 3.24]
    pt_ned = geom.enu_to_ned_pos(pt_enu)
    np.testing.assert_allclose(pt_ned, [1.0, 2.0, -3.0], atol=1e-12)
    np.testing.assert_allclose(geom.ned_to_enu_pos(pt_ned), pt_enu, atol=1e-12)


def test_yaw_heading_conversion():
    # ENU yaw=0 faces +X (East) -> NED heading=+pi/2
    assert math.isclose(geom.enu_yaw_to_ned_heading(0.0), math.pi / 2.0, abs_tol=1e-12)
    # ENU yaw=pi/2 faces +Y (North) -> NED heading=0
    assert math.isclose(geom.enu_yaw_to_ned_heading(math.pi / 2.0), 0.0, abs_tol=1e-12)
    # Round-trip across arbitrary angles
    for yaw in (-2.5, -0.05, 0.0, 0.7, 1.57, 3.0):
        h = geom.enu_yaw_to_ned_heading(yaw)
        assert math.isclose(geom.wrap_angle_rad(geom.ned_heading_to_enu_yaw(h) - yaw), 0.0, abs_tol=1e-12)


def test_rot_body_flu_to_ned():
    # Heading pi/2 = nose (+X FLU) points East (+Y NED); left (+Y FLU) points North (+X NED); up (+Z FLU) points Up (-Z NED)
    r = geom.rot_body_flu_to_ned(math.pi / 2.0)
    np.testing.assert_allclose(r @ [1.0, 0.0, 0.0], [0.0, 1.0, 0.0], atol=1e-12)
    np.testing.assert_allclose(r @ [0.0, 1.0, 0.0], [1.0, 0.0, 0.0], atol=1e-12)
    np.testing.assert_allclose(r @ [0.0, 0.0, 1.0], [0.0, 0.0, -1.0], atol=1e-12)


def test_gimbal_zero_pose_matches_system_contract():
    # Contract §1: with all gimbal joints at zero, sensor origin is (0, 0.22, -0.165) in base_link,
    # and optical axis (+X sensor) points straight down (-Z base_link).
    p_sensor, r_sensor = geom.gimbal_sensor_pose_in_base_flu(0.0, 0.0, 0.0)
    np.testing.assert_allclose(p_sensor, [0.0, 0.22, -0.165], atol=1e-12)
    np.testing.assert_allclose(r_sensor @ [1.0, 0.0, 0.0], [0.0, 0.0, -1.0], atol=1e-12)


def test_gimbal_default_pose_looks_north_and_upright():
    # With yaw=-pi/2 and pitch=+0.82, sensor optical axis points toward +Y base_link (North when yaw_enu=0) and down,
    # camera left (+Y sensor) points -X base_link (West), camera up (+Z sensor) points +Y/+Z (upright).
    _, r_sensor = geom.gimbal_sensor_pose_in_base_flu(-math.pi / 2.0, 0.82, 0.0)
    opt = r_sensor @ [1.0, 0.0, 0.0]
    cam_left = r_sensor @ [0.0, 1.0, 0.0]
    cam_up = r_sensor @ [0.0, 0.0, 1.0]
    assert opt[1] > 0.7 and opt[2] < -0.6 and abs(opt[0]) < 1e-12
    np.testing.assert_allclose(cam_left, [-1.0, 0.0, 0.0], atol=1e-12)
    assert cam_up[1] > 0.0 and cam_up[2] > 0.0


def test_pixel_ray_signs_and_horizon_rejection():
    # Looking North (yaw_enu=0, gimbal_yaw=-pi/2, pitch=0.82) from 3 m altitude:
    uav_ned = [0.0, 0.0, -3.0]
    heading = math.pi / 2.0
    center_box = [620.0, 340.0, 660.0, 360.0]
    right_box = [720.0, 340.0, 760.0, 360.0]
    lower_box = [620.0, 340.0, 660.0, 440.0]

    p_center = geom.project_bbox_ned(center_box, uav_ned, heading, -math.pi / 2.0, 0.82)
    p_right = geom.project_bbox_ned(right_box, uav_ned, heading, -math.pi / 2.0, 0.82)
    p_lower = geom.project_bbox_ned(lower_box, uav_ned, heading, -math.pi / 2.0, 0.82)
    assert p_center is not None and p_right is not None and p_lower is not None
    # Right in image -> more East (+Y NED)
    assert p_right[1] > p_center[1] + 0.3
    # Lower in image -> closer to UAV (smaller +X NED)
    assert p_lower[0] < p_center[0] - 0.3

    # Ray pointing above horizon (pitch=1.22, top of image v=0 -> ~45 deg above optical axis) returns None
    above_horizon = [600.0, 0.0, 680.0, 0.0]
    assert geom.project_bbox_ned(above_horizon, uav_ned, heading, -math.pi / 2.0, 1.22) is None


def test_ned_and_enu_projection_exact_equivalence():
    uav_ned = [0.12, 0.48, -3.05]
    heading = 1.6733
    yaw_enu = geom.ned_heading_to_enu_yaw(heading)
    uav_base_enu = geom.ned_to_enu_pos(uav_ned)
    uav_model_enu = [uav_base_enu[0], uav_base_enu[1], uav_base_enu[2] - geom.BASE_LINK_Z_IN_MODEL]
    q_wxyz = [math.cos(yaw_enu / 2.0), 0.0, 0.0, math.sin(yaw_enu / 2.0)]

    bbox = [480.0, 180.0, 610.0, 490.0]
    for mode, z_h in (("bottom_center", 0.0), ("center", 0.9)):
        p_ned = geom.project_bbox_ned(
            bbox, uav_ned, heading, -1.1, 0.95,
            point_mode=mode, target_height_enu_m=z_h,
        )
        p_enu = geom.project_bbox_enu(
            bbox, uav_model_enu, q_wxyz, -1.1, 0.95,
            point_mode=mode, target_height_enu_m=z_h,
        )
        assert p_ned is not None and p_enu is not None
        np.testing.assert_allclose(geom.ned_to_enu_pos(p_ned), p_enu, atol=1e-11)


def test_actor_trajectory_interpolation():
    traj = geom.ActorTrajectory(0.25, [
        (0.0, [0.0, 0.0, 1.0]),
        (10.0, [10.0, 0.0, 1.0]),
        (20.0, [10.0, 10.0, 1.0]),
    ])
    np.testing.assert_allclose(traj.evaluate(0.0), [0.0, 0.0, 1.0], atol=1e-12)
    np.testing.assert_allclose(traj.evaluate(10.0), [10.0, 0.0, 1.0], atol=1e-12)
    np.testing.assert_allclose(traj.evaluate(20.0), [10.0, 10.0, 1.0], atol=1e-12)
