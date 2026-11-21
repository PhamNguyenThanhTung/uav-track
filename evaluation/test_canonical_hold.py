"""Tests for canonical setpoint, position hold contract, and pre-enrollment gate."""
import math
import pytest
from scenario_contract import (
    CANONICAL_WORLD_POSITION, CANONICAL_WORLD_YAW, CANONICAL_NED_POSITION, CANONICAL_NED_YAW,
    HOLD_TOLERANCE_XY_M, HOLD_TOLERANCE_Z_M, HOLD_TOLERANCE_YAW_RAD,
    HOLD_THRESHOLD_LIN_VEL_MPS, HOLD_THRESHOLD_ANG_VEL_RPS, HOLD_CONSECUTIVE_SAMPLES,
    READY_DEADLINE, UAV_POSE_GATE_DISTANCE_M, UAV_POSE_GATE_ANGLE_RAD,
    check_hold_sample, PositionHoldGate,
    euclidean_distance_3d, quaternion_angular_distance, check_uav_pose_gate
)


def test_canonical_setpoint_selection():
    # Canonical parameters provided
    params = {'canonical_x_m': 0.0, 'canonical_y_m': 0.0, 'canonical_yaw_rad': 1.6733}
    can_x = params['canonical_x_m'] if math.isfinite(params['canonical_x_m']) else 10.0
    can_y = params['canonical_y_m'] if math.isfinite(params['canonical_y_m']) else -5.0
    can_yaw = params['canonical_yaw_rad'] if math.isfinite(params['canonical_yaw_rad']) else 0.0
    assert can_x == CANONICAL_NED_POSITION[0]
    assert can_y == CANONICAL_NED_POSITION[1]
    assert can_yaw == CANONICAL_NED_YAW

    # Fallback to telemetry when NaN
    params_nan = {'canonical_x_m': float('nan'), 'canonical_y_m': float('nan'), 'canonical_yaw_rad': float('nan')}
    telem = [1.25, -0.75, -2.95, 1.67]
    fallback_x = params_nan['canonical_x_m'] if math.isfinite(params_nan['canonical_x_m']) else telem[0]
    fallback_y = params_nan['canonical_y_m'] if math.isfinite(params_nan['canonical_y_m']) else telem[1]
    fallback_yaw = params_nan['canonical_yaw_rad'] if math.isfinite(params_nan['canonical_yaw_rad']) else telem[3]
    assert fallback_x == 1.25 and fallback_y == -0.75 and fallback_yaw == 1.67


def test_readiness_requires_xy_z_attitude_velocity():
    # Baseline: all within tolerance -> pass
    ok, err = check_hold_sample(0.01, -0.01, -3.02, 1.675, 0.02, 0.01)
    assert ok and err['xy_err_m'] < HOLD_TOLERANCE_XY_M

    # XY out of tolerance -> fail
    ok_xy, _ = check_hold_sample(0.08, 0.0, -3.0, 1.6733, 0.01, 0.01)
    assert not ok_xy

    # Z out of tolerance -> fail
    ok_z, _ = check_hold_sample(0.0, 0.0, -2.85, 1.6733, 0.01, 0.01)
    assert not ok_z

    # Yaw out of tolerance -> fail
    ok_yaw, _ = check_hold_sample(0.0, 0.0, -3.0, 1.72, 0.01, 0.01)
    assert not ok_yaw

    # Linear velocity above threshold -> fail
    ok_lin, _ = check_hold_sample(0.0, 0.0, -3.0, 1.6733, 0.08, 0.01)
    assert not ok_lin

    # Angular velocity above threshold -> fail
    ok_ang, _ = check_hold_sample(0.0, 0.0, -3.0, 1.6733, 0.01, 0.09)
    assert not ok_ang


def test_n_consecutive_sample_requirement():
    gate = PositionHoldGate(required_samples=5, deadline=39.0)
    for t in (20.0, 20.1, 20.2, 20.3):
        assert not gate.update(t, True)
    assert gate.consecutive == 4

    # Interruption by an invalid sample resets counter
    assert not gate.update(20.4, False)
    assert gate.consecutive == 0
    assert not gate.ready

    # Now provide 5 consecutive valid samples
    for t in (20.5, 20.6, 20.7, 20.8):
        assert not gate.update(t, True)
    assert gate.update(20.9, True)
    assert gate.ready
    assert gate.ready_sim_time == 20.9


def test_deadline_failure():
    gate = PositionHoldGate(required_samples=10, deadline=39.0)
    # Feed valid samples but not enough before deadline
    for t in (30.0, 31.0, 32.0):
        gate.update(t, True)
    assert not gate.ready

    # Reaching deadline 39.0 without required samples raises ValueError
    with pytest.raises(ValueError, match="Readiness deadline"):
        gate.update(39.0, True)


def test_no_enrollment_when_pose_gate_fails():
    pose_ref = {"position": [0.0, -2.0, 3.0], "quaternion_wxyz": [1.0, 0.0, 0.0, 0.0]}
    # In-gate pose
    pose_ok = {"position": [0.01, -2.01, 3.005], "quaternion_wxyz": [0.99999, 0.0, 0.0, 0.004]}
    ok, dist, ang = check_uav_pose_gate(pose_ref, pose_ok)
    assert ok and dist <= UAV_POSE_GATE_DISTANCE_M and ang <= UAV_POSE_GATE_ANGLE_RAD

    # Distance exceeds 2 cm
    pose_dist_bad = {"position": [0.03, -2.0, 3.0], "quaternion_wxyz": [1.0, 0.0, 0.0, 0.0]}
    ok_dist, dist_bad, _ = check_uav_pose_gate(pose_ref, pose_dist_bad)
    assert not ok_dist and dist_bad > 0.02

    # Angle exceeds 0.01 rad
    pose_ang_bad = {"position": [0.0, -2.0, 3.0], "quaternion_wxyz": [0.9998, 0.0, 0.0, 0.02]}
    ok_ang, _, ang_bad = check_uav_pose_gate(pose_ref, pose_ang_bad)
    assert not ok_ang and ang_bad > 0.01


def test_correct_provenance_of_canonical_target():
    # Provenance matches spawn [0, -2, 0.24] and target hover 3.0 m
    assert CANONICAL_WORLD_POSITION == (0.0, -2.0, 3.0)
    assert CANONICAL_WORLD_YAW == 0.0
    assert CANONICAL_NED_POSITION == (0.0, 0.0, -3.0)
    assert abs(CANONICAL_NED_YAW - 1.6733) < 1e-4


def test_tolerance_calculations():
    # 3D Euclidean distance
    assert math.isclose(euclidean_distance_3d([0, 0, 0], [3, 4, 0]), 5.0)
    assert math.isclose(euclidean_distance_3d([1, 2, 3], [1, 2, 3]), 0.0)

    # Quaternion angular distance
    q_ident = [1.0, 0.0, 0.0, 0.0]
    assert math.isclose(quaternion_angular_distance(q_ident, q_ident), 0.0)
    # Rotation by theta around z: w = cos(theta/2), z = sin(theta/2)
    theta = 0.05
    q_rot = [math.cos(theta / 2.0), 0.0, 0.0, math.sin(theta / 2.0)]
    assert math.isclose(quaternion_angular_distance(q_ident, q_rot), theta, rel_tol=1e-5)
