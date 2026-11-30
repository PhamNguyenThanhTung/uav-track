import importlib.util
import json
import math
import sys
from pathlib import Path

import numpy as np
import pytest

from uav_follow import geometry as geo

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[2]
FIXTURE = json.loads((HERE / 'fixtures' / 'p0_real_frames.json').read_text())['frames']


def _load_p0():
    path = REPO / 'plans' / 'evidence' / 'b7' / 'p0' / 'geometry.py'
    if not path.exists():
        return None
    spec = importlib.util.spec_from_file_location('p0_geometry', path)
    mod = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = mod
    spec.loader.exec_module(mod)
    return mod


def test_real_frames_match_expected_and_ground_truth():
    errors = []
    for f in FIXTURE:
        est = geo.project_bbox_ned(f['bbox'], f['uav'], f['heading'], f['yaw'], f['pitch'],
                                   ground_z_ned=0.24)
        assert np.allclose(est, f['expected'], atol=1e-9)
        errors.append(math.hypot(est[0] - f['truth_ned_xy'][0], est[1] - f['truth_ned_xy'][1]))
    assert len(errors) >= 10
    assert float(np.median(errors)) <= 0.5
    assert max(errors) <= 1.0


def test_matches_p0_module_when_available():
    p0 = _load_p0()
    if p0 is None:
        pytest.skip('P0 evidence module not present')
    for f in FIXTURE:
        a = geo.project_bbox_ned(f['bbox'], f['uav'], f['heading'], f['yaw'], f['pitch'], 0.24)
        b = p0.project_bbox_ned(f['bbox'], f['uav'], f['heading'], f['yaw'], f['pitch'])
        assert np.allclose(a, b, atol=1e-9)


@pytest.mark.parametrize('beta', [0.0, 0.3, -0.4, 2.5, -3.0])
def test_bearing_yaw_round_trip_and_look_azimuth(beta):
    heading = 1.6733
    yaw = geo.bearing_to_gimbal_yaw(heading, beta)
    assert math.isclose(geo.wrap_angle(geo.gimbal_yaw_to_bearing(heading, yaw) - beta), 0.0,
                        abs_tol=1e-9)
    _p, r_sensor = geo.gimbal_sensor_pose_in_base_flu(yaw, 0.9)
    axis = geo.rot_body_flu_to_ned(heading) @ r_sensor @ np.array([1.0, 0.0, 0.0])
    assert math.isclose(geo.wrap_angle(math.atan2(axis[1], axis[0]) - beta), 0.0, abs_tol=1e-9)


def test_body_tilt_shifts_projection_in_expected_direction():
    heading = 1.6733
    base = geo.project_bbox_ned([600, 300, 680, 360], [0, 0, -3.0], heading, -1.5708, 0.91, 0.24)
    fwd = np.array([math.cos(heading), math.sin(heading)])
    look_dir = base[:2] / np.linalg.norm(base[:2])

    pitch_pos = geo.project_bbox_ned([600, 300, 680, 360], [0, 0, -3.0], heading, -1.5708, 0.91,
                                     0.24, pitch_body=math.radians(5))
    pitch_neg = geo.project_bbox_ned([600, 300, 680, 360], [0, 0, -3.0], heading, -1.5708, 0.91,
                                     0.24, pitch_body=math.radians(-5))
    roll_pos = geo.project_bbox_ned([600, 300, 680, 360], [0, 0, -3.0], heading, -1.5708, 0.91,
                                    0.24, roll_body=math.radians(5))
    roll_neg = geo.project_bbox_ned([600, 300, 680, 360], [0, 0, -3.0], heading, -1.5708, 0.91,
                                    0.24, roll_body=math.radians(-5))

    # Nose up (+pitch) tilts downward ray forward along body +X; nose down (-pitch) shifts opposite.
    assert float((pitch_pos - base)[:2] @ fwd) > 0.2
    assert float((pitch_neg - base)[:2] @ fwd) < -0.2
    # Right wing down (+roll) lifts left-looking gimbal ray shallower (farther); -roll shifts closer.
    assert float((roll_pos - base)[:2] @ look_dir) > 0.5
    assert float((roll_neg - base)[:2] @ look_dir) < -0.5


def test_quaternion_roll_pitch():
    half = math.radians(10) / 2.0
    roll, pitch = geo.quat_wxyz_to_roll_pitch([math.cos(half), math.sin(half), 0.0, 0.0])
    assert math.isclose(roll, math.radians(10), abs_tol=1e-9) and abs(pitch) < 1e-9
    roll, pitch = geo.quat_wxyz_to_roll_pitch([math.cos(half), 0.0, math.sin(half), 0.0])
    assert math.isclose(pitch, math.radians(10), abs_tol=1e-9) and abs(roll) < 1e-9
    with pytest.raises(ValueError):
        geo.quat_wxyz_to_roll_pitch([0, 0, 0, 0])


def test_horizon_ray_has_no_intersection():
    # Pitch 70 deg plus the top image edge (45 deg half-FOV) looks above the horizon.
    assert geo.project_bbox_ned([600, 0, 680, 5], [0, 0, -3.0], 1.67, -1.57, 1.2217, 0.24) is None
