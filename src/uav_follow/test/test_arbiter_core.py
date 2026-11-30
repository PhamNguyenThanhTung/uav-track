import math

import pytest

from uav_follow import geometry as geo
from uav_follow.arbiter_core import (
    DISABLED, FOLLOWING, HOLD, HOLD_LATCHED, WAIT_TARGET, ArbiterConfig, MotionArbiter, _interp)

HEADING = 1.6733
YAW, PITCH = -1.5708, 0.9
BBOX = (600.0, 300.0, 680.0, 420.0)
UAV = (0.0, 0.0, -3.0)


def make_cfg(**kw):
    base = dict(geofence_center_x_m=0.0, geofence_center_y_m=0.0)
    base.update(kw)
    return ArbiterConfig(**base)


class Rig:
    """Feeds a MotionArbiter with consistent 50 Hz pose, 30 Hz gimbal and detections."""

    def __init__(self, **cfg):
        self.core = MotionArbiter(make_cfg(**cfg))
        self.core.camera_info_ok = True
        self.t = 10.0
        self.uav = list(UAV)
        self.yaw, self.pitch = YAW, PITCH
        for _ in range(60):
            self.feed_sensors()
            self.t += 0.02

    def feed_sensors(self, pose=True, gimbal=True):
        if pose:
            self.core.on_pose(self.t, *self.uav[:3], HEADING)
            self.core.on_attitude(self.t, 0.0, 0.0)
        if gimbal:
            self.core.on_gimbal_yaw(self.t, self.yaw)
            self.core.on_gimbal_pitch(self.t, self.pitch)

    def step(self, dt=0.0333, detect=True, bbox=BBOX, pose=True, gimbal=True, t_src=None):
        self.t += dt
        self.feed_sensors(pose, gimbal)
        meas = None
        if detect is not None:
            boxes = [bbox] if detect else []
            meas = self.core.on_detection(self.t, self.t - 0.03 if t_src is None else t_src, boxes)
        return meas, self.core.tick(self.t)

    def run(self, n, **kw):
        out = None
        for _ in range(n):
            out = self.step(**kw)
        return out

    def settle(self, n=10):
        """Let new gimbal values pass through the 0.15 s command-lag lookup."""
        self.run(n, detect=None)

    def enable(self):
        return self.core.enable(True, self.t)

    def follow(self):
        assert self.enable()[0]
        self.run(12)
        assert self.core.state == FOLLOWING
        return self


def expected_est():
    return geo.project_bbox_ned(BBOX, UAV, HEADING, YAW, PITCH, 0.24)


def test_fixture_bbox_is_in_valid_range():
    est = expected_est()
    assert 3.0 < math.hypot(est[0], est[1]) < 8.0


# ---------------- enable (rules 1-3, design 5.1) ----------------
def test_starts_disabled_and_does_not_publish():
    rig = Rig()
    _m, res = rig.step()
    assert res.state == DISABLED and res.publish_xy is None


def test_enable_success_goes_wait_target_and_holds_center():
    rig = Rig()
    ok, _ = rig.enable()
    assert ok and rig.core.state == WAIT_TARGET
    res = rig.core.tick(rig.t + 0.01)
    assert res.publish_xy == (0.0, 0.0)


@pytest.mark.parametrize('breaker,fragment', [
    ('center', 'geofence'), ('camera', 'camera_info'), ('stale', 'stale'),
    ('altitude', 'altitude'), ('time', 'time')])
def test_enable_rejected_with_reason(breaker, fragment):
    rig = Rig()
    if breaker == 'center':
        rig.core.cfg.geofence_center_x_m = float('nan')
    elif breaker == 'camera':
        rig.core.camera_info_ok = False
    elif breaker == 'stale':
        rig.t += 1.0
    elif breaker == 'altitude':
        rig.uav[2] = -1.0
        rig.feed_sensors()
    elif breaker == 'time':
        rig.core._last_pose_rx = 0.0
        rig.core._last_att_rx = 0.0
        rig.core._pose_hist.clear()
        rig.core._pose_hist.append((0.0, 0.0, 0.0, -3.0, HEADING))
    ok, why = rig.core.enable(True, 0.0 if breaker == 'time' else rig.t)
    assert not ok and fragment in why
    assert rig.core.state == DISABLED


def test_enable_false_always_disables():
    rig = Rig().follow()
    ok, _ = rig.core.enable(False, rig.t)
    assert ok and rig.core.state == DISABLED
    assert rig.core.tick(rig.t + 0.05).publish_xy is None


# ---------------- WAIT_TARGET / FOLLOWING (rules 10, 13) ----------------
def test_engage_needs_consecutive_frames():
    rig = Rig()
    rig.enable()
    rig.run(9)
    assert rig.core.state == WAIT_TARGET
    rig.step()
    assert rig.core.state == FOLLOWING and rig.core.reason == 'following'


def test_engage_gap_resets_counter():
    rig = Rig()
    rig.enable()
    rig.run(8)
    rig.step(dt=0.3)  # gap > engage_max_gap_s restarts the buffer
    rig.run(8)
    assert rig.core.state == WAIT_TARGET
    rig.run(3)
    assert rig.core.state == FOLLOWING


def test_following_setpoint_approaches_standoff():
    rig = Rig().follow()
    est = expected_est()
    for _ in range(600):
        _m, res = rig.step()
    d = math.hypot(res.publish_xy[0] - est[0], res.publish_xy[1] - est[1])
    assert abs(d - 4.0) < 0.6 or res.geofence_clamped


# ---------------- loss / HOLD (rules 8, 11, 12) ----------------
def test_loss_timeout_enters_hold_within_bound_and_freezes_setpoint():
    rig = Rig().follow()
    rig.run(30)
    frozen = rig.core.setpoint
    last_valid = rig.core.last_valid_receipt
    entered = None
    for _ in range(40):
        _m, res = rig.step(detect=False)
        if res.state == HOLD and entered is None:
            entered = rig.t
            assert res.reason == 'loss_timeout'
    assert entered is not None
    assert entered - last_valid <= 0.3 + 0.1
    assert rig.core.setpoint == pytest.approx(frozen, abs=0.05)
    sp = rig.core.setpoint
    rig.run(10, detect=False)
    assert rig.core.setpoint == sp


def test_empty_detections_are_logged_not_valid():
    rig = Rig().follow()
    meas, _ = rig.step(detect=False)
    assert not meas.valid and meas.reason == 'empty'


def test_hold_returns_to_following_after_reengage_frames():
    # B7c C4: HOLD -> FOLLOWING needs reengage_frames (20), not engage_frames (10).
    rig = Rig().follow()
    rig.run(20, detect=False)
    assert rig.core.state == HOLD
    rig.run(19)
    assert rig.core.state == HOLD
    rig.step()
    assert rig.core.state == FOLLOWING and rig.core.reason == 'following'


def test_reengage_gap_resets_counter():
    rig = Rig().follow()
    rig.run(20, detect=False)
    assert rig.core.state == HOLD
    rig.run(15)
    rig.step(dt=0.3)  # gap > engage_max_gap_s restarts the re-engage buffer
    rig.run(18)
    assert rig.core.state == HOLD
    rig.run(2)
    assert rig.core.state == FOLLOWING


def test_wait_target_still_engages_after_engage_frames_with_reengage_set():
    rig = Rig(reengage_frames=20)
    rig.enable()
    rig.run(10)
    assert rig.core.state == FOLLOWING


def test_bursty_accepts_do_not_flap_following_after_first_hold():
    # B7c 13.4: 0.5 s of accepts, 0.5 s of nothing, repeated 5 times. With ~30 Hz
    # detections a 0.5 s burst has ~15 valid frames < reengage_frames.
    rig = Rig().follow()
    rig.run(20, detect=False)
    assert rig.core.state == HOLD
    sp = rig.core.setpoint
    for _ in range(5):
        for _ in range(15):
            _m, res = rig.step()
            assert res.state == HOLD and res.publish_xy == sp
        for _ in range(15):
            _m, res = rig.step(detect=False)
            assert res.state == HOLD and res.publish_xy == sp


def test_hold_never_moves_setpoint():
    rig = Rig().follow()
    rig.run(20, detect=False)
    sp = rig.core.setpoint
    for _ in range(50):
        _m, res = rig.step(detect=False)
        assert res.publish_xy == sp


# ---------------- pose stale (rule 7) ----------------
def test_pose_stale_goes_hold():
    rig = Rig().follow()
    res = None
    for _ in range(15):
        _m, res = rig.step(pose=False)
    assert res.state == HOLD and rig.core.reason in ('pose_stale', 'loss_timeout')
    # pose_stale must fire first because freshness (0.2 s) is stricter than loss (0.3 s)
    rig2 = Rig().follow()
    for _ in range(8):
        rig2.step(pose=False)
        if rig2.core.state == HOLD:
            break
    assert rig2.core.reason == 'pose_stale'


# ---------------- jump reject (rule 9) ----------------
def test_isolated_jump_is_rejected_and_does_not_hold():
    rig = Rig().follow()
    rig.run(10)
    est_before = rig.core.est_filtered
    meas, _ = rig.step(bbox=(100.0, 300.0, 180.0, 420.0))  # far to the left
    assert meas.reason == 'jump_reject' and not meas.valid
    assert rig.core.est_filtered == est_before
    rig.run(3)
    assert rig.core.state == FOLLOWING and rig.core.consecutive_rejects == 0


def test_persistent_jumps_go_hold_with_reason():
    rig = Rig().follow()
    rig.run(10)
    seen = None
    for _ in range(8):
        _m, res = rig.step(bbox=(100.0, 300.0, 180.0, 420.0))
        if res.state == HOLD and seen is None:
            seen = rig.core.reason
    assert seen == 'jump_reject_persist'


def test_single_bad_frame_moves_setpoint_at_most_vmax_dt():
    rig = Rig().follow()
    rig.run(300)
    before = rig.core.setpoint
    rig.step(bbox=(100.0, 300.0, 180.0, 420.0), dt=0.05)
    after = rig.core.setpoint
    assert math.hypot(after[0] - before[0], after[1] - before[1]) <= 0.45 * 0.05 + 1e-9


# ---------------- clock / stamp (rules 4, 5, 6) ----------------
def test_clock_rewind_latches_until_disable_enable():
    rig = Rig().follow()
    res = rig.core.tick(rig.t - 5.0)
    assert res.state == HOLD_LATCHED and res.reason == 'clock_rewind'
    rig.run(20)
    assert rig.core.state == HOLD_LATCHED
    ok, why = rig.core.enable(True, rig.t)
    assert not ok and 'latched' in why
    assert rig.core.enable(False, rig.t)[0]
    assert rig.enable()[0] and rig.core.state == WAIT_TARGET


def test_stamp_regress_latches():
    rig = Rig().follow()
    rig.step()
    rig.step(t_src=rig.t - 5.0)
    assert rig.core.state == HOLD_LATCHED and rig.core.reason == 'stamp_regress'
    rig.run(20)
    assert rig.core.state == HOLD_LATCHED


def test_latched_holds_last_setpoint():
    rig = Rig().follow()
    rig.run(50)
    sp = rig.core.setpoint
    res = rig.core.tick(rig.t - 5.0)
    assert res.publish_xy == sp


# ---------------- measurement rejection reasons ----------------
def meas_reason(rig, **kw):
    meas, _ = rig.step(**kw)
    return meas.reason


def test_reject_multi_detection():
    rig = Rig()
    rig.step()
    m = rig.core.on_detection(rig.t, rig.t - 0.03, [BBOX, BBOX])
    assert m.reason == 'multi_detection'


@pytest.mark.parametrize('box', [
    (float('nan'), 1, 2, 3), (10, 10, 5, 20), (10, 10, 20, 5)])
def test_reject_non_finite_or_degenerate(box):
    rig = Rig()
    assert meas_reason(rig, bbox=box) == 'non_finite'


def test_reject_non_finite_stamp():
    rig = Rig()
    m = rig.core.on_detection(rig.t, float('nan'), [BBOX])
    assert m.reason == 'non_finite'


def test_reject_stale_and_future():
    rig = Rig()
    assert meas_reason(rig, t_src=rig.t + 0.0333 - 0.5) == 'stale_meas'
    assert meas_reason(rig, t_src=rig.t + 0.0333 + 0.5) == 'future_stamp'


def test_reject_bbox_truncated():
    rig = Rig()
    assert meas_reason(rig, bbox=(600, 300, 680, 718)) == 'bbox_truncated'


def test_reject_gimbal_unknown_when_no_history():
    core = MotionArbiter(make_cfg())
    core.on_pose(1.0, 0, 0, -3, HEADING)
    core.on_attitude(1.0, 0, 0)
    assert core.on_detection(1.05, 1.0, [BBOX]).reason == 'gimbal_unknown'


def test_reject_gimbal_command_older_than_history_start():
    rig = Rig()
    rig.core.on_gimbal_yaw(rig.t + 10, YAW)  # reset ordering: only a future sample exists
    rig.core._yaw_hist.clear()
    rig.core._yaw_hist.append((rig.t + 1.0, YAW))
    assert meas_reason(rig) == 'gimbal_unknown'


@pytest.mark.parametrize('yaw', [-2.3, -0.8])
def test_reject_yaw_out_of_verified_range(yaw):
    rig = Rig()
    rig.yaw = yaw
    rig.settle()
    assert meas_reason(rig) == 'yaw_out_of_verified_range'


def test_reject_pose_unavailable():
    rig = Rig()
    assert meas_reason(rig, pose=False) == 'pose_unavailable'


def test_reject_pose_gap_too_large():
    core = MotionArbiter(make_cfg())
    core.on_gimbal_yaw(0.0, YAW)
    core.on_gimbal_pitch(0.0, PITCH)
    core.on_pose(1.0, 0, 0, -3, HEADING)
    core.on_attitude(1.0, 0, 0)
    core.on_pose(1.5, 0, 0, -3, HEADING)
    core.on_attitude(1.5, 0, 0)
    assert core.on_detection(1.4, 1.3, [BBOX]).reason == 'pose_unavailable'


def test_invalid_pose_samples_are_ignored():
    core = MotionArbiter(make_cfg())
    core.on_pose(1.0, 0, 0, -3, HEADING, valid=False)
    core.on_pose(1.0, float('nan'), 0, -3, HEADING)
    assert not core._pose_hist


def test_reject_no_ground_intersection():
    rig = Rig()
    rig.pitch = 1.2217
    rig.settle()
    assert meas_reason(rig, bbox=(600, 0, 680, 5)) == 'no_ground_intersection'


def test_reject_out_of_range():
    rig = Rig(max_estimate_range_m=1.0)
    assert meas_reason(rig) == 'out_of_range'


def test_valid_measurement_matches_geometry():
    rig = Rig()
    meas, _ = rig.step()
    est = expected_est()
    assert meas.valid and meas.reason == 'none'
    assert meas.est_raw == pytest.approx((est[0], est[1]), abs=1e-6)


def test_invalid_measurement_does_not_refresh_loss_timer():
    rig = Rig().follow()
    rig.run(5)
    last = rig.core.last_valid_receipt
    rig.yaw = -2.3  # out of verified yaw range
    rig.run(25)
    assert rig.core.state == HOLD and rig.core.reason == 'loss_timeout'
    assert rig.core.last_valid_receipt is None or rig.core.last_valid_receipt <= last + 0.1


# ---------------- control law (design 4.3) ----------------
def test_geofence_clamp_and_invariant():
    rig = Rig(geofence_m=1.0, standoff_m=6.5).follow()
    for _ in range(600):
        _m, res = rig.step()
        assert math.hypot(*res.publish_xy) <= 1.0 + 1e-9
    assert res.geofence_clamped


def test_min_target_distance_blocks_setpoints():
    rig = Rig(standoff_m=1.0, min_target_distance_m=2.5).follow()
    est = expected_est()
    for _ in range(300):
        _m, res = rig.step()
        d = math.hypot(res.publish_xy[0] - est[0], res.publish_xy[1] - est[1])
        assert d >= 2.5 - 1e-6
    assert res.min_distance_block


def test_deadband_suppresses_small_moves():
    rig = Rig(deadband_m=1000.0).follow()
    rig.run(100)
    assert rig.core.setpoint == (0.0, 0.0)


def test_slew_dt_clamped_to_max_tick_dt():
    rig = Rig().follow()
    rig.run(5)
    before = rig.core.setpoint
    rig.step(dt=5.0, t_src=rig.t + 5.0 - 0.03)  # a long pause between ticks
    after = rig.core.setpoint
    assert math.hypot(after[0] - before[0], after[1] - before[1]) <= 0.45 * 0.2 + 1e-9


def test_slew_limits_speed_every_tick():
    rig = Rig().follow()
    prev = rig.core.setpoint
    for _ in range(200):
        _m, res = rig.step()
        d = math.hypot(res.publish_xy[0] - prev[0], res.publish_xy[1] - prev[1])
        assert d <= 0.45 * 0.0333 + 1e-9
        prev = res.publish_xy


def test_yaw_clamp_keeps_desired_bearing_inside_control_range():
    rig = Rig().follow()
    res = None
    for _ in range(50):
        _m, res = rig.step()
    est = rig.core.est_filtered
    beta = math.atan2(est[1] - res.desired_xy[1], est[0] - res.desired_xy[0])
    yaw_eq = geo.bearing_to_gimbal_yaw(HEADING, beta)
    assert -1.84 - 1e-9 <= yaw_eq <= -1.28 + 1e-9


def test_status_has_required_keys():
    rig = Rig().follow()
    st = rig.core.status(rig.t)
    for key in ('state', 'reason', 'est_filtered_ned', 'setpoint_ned', 'uav_ned', 'engage_count'):
        assert key in st


def test_target_closer_than_min_distance_only_allows_retreat():
    rig = Rig().follow()
    pose = rig.core._pose_hist[-1]
    # Target 1.5 m north of the UAV: the current setpoint is already inside the 2.5 m limit.
    rig.core.est_filtered = (pose[1] + 1.5, pose[2])
    rig.core.setpoint = (0.0, 0.0)
    before = math.hypot(rig.core.setpoint[0] - rig.core.est_filtered[0],
                        rig.core.setpoint[1] - rig.core.est_filtered[1])
    for _ in range(20):
        rig.core._control(0.0333)
        after = math.hypot(rig.core.setpoint[0] - rig.core.est_filtered[0],
                           rig.core.setpoint[1] - rig.core.est_filtered[1])
        assert after >= before - 1e-9
        before = after
    assert after > 1.5


# ---------------- P3 coverage additions ----------------
def test_gimbal_interpolation_varying_angles_and_hold_last():
    core = MotionArbiter(make_cfg(gimbal_lag_s=0.15))
    core.on_pose(10.0, 0.0, 0.0, -3.0, HEADING)
    core.on_pose(10.1, 0.0, 0.0, -3.0, HEADING)
    core.on_attitude(10.0, 0.0, 0.0)
    core.on_attitude(10.1, 0.0, 0.0)
    core.on_gimbal_yaw(10.0, -1.80)
    core.on_gimbal_yaw(10.1, -1.40)
    core.on_gimbal_pitch(10.0, 0.80)
    core.on_gimbal_pitch(10.1, 1.00)

    # now=10.18 -> tau = 10.03 (30% between 10.0 and 10.1)
    meas = core.on_detection(10.18, 10.05, [BBOX])
    assert meas.valid
    assert meas.yaw_used == pytest.approx(-1.68, abs=1e-9)
    assert meas.pitch_used == pytest.approx(0.86, abs=1e-9)
    expected = geo.project_bbox_ned(BBOX, UAV, HEADING, -1.68, 0.86, 0.24)
    assert meas.est_raw == pytest.approx((expected[0], expected[1]), abs=1e-6)

    # now=10.30 -> tau = 10.15 (> last sample 10.1): holds last gimbal command
    core.on_pose(10.20, 0.0, 0.0, -3.0, HEADING)
    core.on_attitude(10.20, 0.0, 0.0)
    core.on_pose(10.30, 0.0, 0.0, -3.0, HEADING)
    core.on_attitude(10.30, 0.0, 0.0)
    meas_hold = core.on_detection(10.30, 10.20, [BBOX])
    assert meas_hold.valid
    assert meas_hold.yaw_used == pytest.approx(-1.40, abs=1e-9)
    assert meas_hold.pitch_used == pytest.approx(1.00, abs=1e-9)

    # Gimbal joint interpolation must be linear in joint space (no wrap across +/-pi).
    assert _interp([(0.0, -3.0), (1.0, 3.0)], 0.5) == pytest.approx(0.0, abs=1e-9)


def test_pose_heading_interpolates_across_pi():
    core = MotionArbiter(make_cfg())
    core.on_gimbal_yaw(10.0, YAW)
    core.on_gimbal_pitch(10.0, PITCH)
    core.on_pose(10.00, 0.0, 0.0, -3.0, 3.0)
    core.on_pose(10.05, 0.0, 0.0, -3.0, -3.0)
    core.on_attitude(10.00, 0.0, 0.0)
    core.on_attitude(10.05, 0.0, 0.0)

    # Midpoint t_src=10.025 between +3.0 and -3.0 rad must wrap shortest way through +-pi.
    meas = core.on_detection(10.16, 10.025, [BBOX])
    assert meas.valid
    expected_pi = geo.project_bbox_ned(BBOX, UAV, math.pi, YAW, PITCH, 0.24)
    wrong_zero = geo.project_bbox_ned(BBOX, UAV, 0.0, YAW, PITCH, 0.24)
    assert meas.est_raw == pytest.approx((expected_pi[0], expected_pi[1]), abs=1e-6)
    assert math.hypot(meas.est_raw[0] - wrong_zero[0], meas.est_raw[1] - wrong_zero[1]) > 1.0


def test_reenable_after_latch_preserves_held_setpoint():
    rig = Rig().follow()
    # Smaller y2 places target ~7 m away so desired moves > 2 m from center.
    far_bbox = (600.0, 180.0, 680.0, 280.0)
    rig.run(120, bbox=far_bbox)
    sp_before = rig.core.setpoint
    assert math.hypot(*sp_before) > 0.5  # moved away from center

    res = rig.core.tick(rig.t - 5.0)
    assert res.state == HOLD_LATCHED
    assert rig.core.enable(False, rig.t)[0]
    ok, _ = rig.core.enable(True, rig.t)
    assert ok and rig.core.state == WAIT_TARGET
    assert rig.core.setpoint == pytest.approx(sp_before, abs=1e-9)
    assert rig.core.tick(rig.t + 0.02).publish_xy == pytest.approx(sp_before, abs=1e-9)


def test_enable_when_uav_displaced_initializes_to_clamped_uav_position():
    # First enable when UAV is near center (<= 0.5 m) still uses exact geofence center.
    rig_near = Rig()
    rig_near.uav = [0.3, -0.3, -3.0]
    rig_near.feed_sensors()
    assert rig_near.enable()[0]
    assert rig_near.core.setpoint == (0.0, 0.0)

    # First enable when UAV is displaced (> 0.5 m) initializes to UAV position, clamped in fence.
    rig_far = Rig(geofence_m=8.0)
    rig_far.uav = [3.0, -2.0, -3.0]
    rig_far.feed_sensors()
    assert rig_far.enable()[0]
    assert rig_far.core.setpoint == pytest.approx((3.0, -2.0), abs=1e-9)

    rig_out = Rig(geofence_m=8.0)
    rig_out.uav = [10.0, 0.0, -3.0]
    rig_out.feed_sensors()
    assert rig_out.enable()[0]
    assert rig_out.core.setpoint == pytest.approx((8.0, 0.0), abs=1e-9)

    # Re-enable after UAV moved while disabled from WAIT_TARGET also tracks displaced position.
    rig_moved = Rig()
    assert rig_moved.enable()[0]
    assert rig_moved.core.enable(False, rig_moved.t)[0]
    rig_moved.uav = [2.5, 1.0, -3.0]
    rig_moved.feed_sensors()
    assert rig_moved.enable()[0]
    assert rig_moved.core.setpoint == pytest.approx((2.5, 1.0), abs=1e-9)


def test_stale_engage_buffer_is_rejected_and_cleared():
    rig = Rig()
    assert rig.enable()[0]
    # Accumulate engage_frames detections without calling tick yet.
    for _ in range(rig.core.cfg.engage_frames):
        rig.t += 0.0333
        rig.feed_sensors()
        meas = rig.core.on_detection(rig.t, rig.t - 0.03, [BBOX])
        assert meas.valid
    assert len(rig.core._engage) == rig.core.cfg.engage_frames

    # Advance past engage_max_gap_s (0.15 s) with fresh pose but no new detection.
    rig.t += 0.20
    rig.feed_sensors()
    res = rig.core.tick(rig.t)
    assert res.state == WAIT_TARGET
    assert len(rig.core._engage) == 0

    # Same protection applies when recovering from HOLD.
    rig2 = Rig().follow()
    rig2.run(20, detect=False)
    assert rig2.core.state == HOLD
    for _ in range(rig2.core.cfg.engage_frames):
        rig2.t += 0.0333
        rig2.feed_sensors()
        assert rig2.core.on_detection(rig2.t, rig2.t - 0.03, [BBOX]).valid
    rig2.t += 0.20
    rig2.feed_sensors()
    res2 = rig2.core.tick(rig2.t)
    assert res2.state == HOLD
    assert len(rig2.core._engage) == 0


def test_clock_watchdog_enters_hold_and_preserves_setpoint():
    rig = Rig()
    # Ignored when DISABLED.
    assert rig.core.update_clock_watchdog(rig.t, 0.0) is None
    assert rig.core.update_clock_watchdog(rig.t, 10.0) is None
    assert rig.core.state == DISABLED

    rig.follow()
    rig.run(40)
    frozen = rig.core.setpoint

    # While sim_now advances, steady time advance does not trip watchdog.
    steady = 100.0
    assert rig.core.update_clock_watchdog(rig.t, steady) is None
    rig.step()
    steady += 0.25
    assert rig.core.update_clock_watchdog(rig.t, steady) is None
    assert rig.core.state == FOLLOWING

    # Freeze sim_now for > loss_timeout_s (0.3 s) -> HOLD ('clock_stale') with frozen setpoint.
    assert rig.core.update_clock_watchdog(rig.t, steady + 0.20) is None
    assert rig.core.state == FOLLOWING
    res = rig.core.update_clock_watchdog(rig.t, steady + 0.35)
    assert res is not None
    assert res.state == HOLD and res.reason == 'clock_stale'
    assert res.publish_xy == frozen
    assert rig.core.setpoint == frozen
    # Repeated watchdog ticks while still frozen do not re-emit transitions.
    assert rig.core.update_clock_watchdog(rig.t, steady + 0.60) is None

    # Resuming /clock + reengage_frames valid detections recovers back to FOLLOWING.
    rig.step()
    assert rig.core.update_clock_watchdog(rig.t, steady + 0.65) is None
    rig.run(21)
    assert rig.core.state == FOLLOWING

    # Watchdog must never override HOLD_LATCHED.
    rig.core.tick(rig.t - 5.0)
    assert rig.core.state == HOLD_LATCHED
    assert rig.core.update_clock_watchdog(rig.t - 5.0, steady + 5.0) is None
    assert rig.core.state == HOLD_LATCHED


def test_b7c_defaults():
    cfg = ArbiterConfig()
    assert cfg.v_max_mps == 0.45
    assert (cfg.yaw_control_min_rad, cfg.yaw_control_max_rad) == (-1.84, -1.28)
    assert (cfg.engage_frames, cfg.reengage_frames) == (10, 20)
    assert cfg.loss_timeout_s == 0.3


# ---------------- Offboard gating (operator takeover) ----------------
def test_enable_refused_without_vehicle_status_when_offboard_required():
    rig = Rig(require_offboard=True)
    ok, why = rig.core.enable(True, rig.t)
    assert not ok and 'Offboard' in why and rig.core.state == DISABLED


def test_enable_refused_when_not_offboard_then_allowed_when_offboard():
    rig = Rig(require_offboard=True)
    rig.core.on_vehicle_mode(False)
    assert not rig.enable()[0]
    rig.core.on_vehicle_mode(True)
    assert rig.enable()[0]


def test_leaving_offboard_disables_following():
    rig = Rig(require_offboard=True)
    rig.core.on_vehicle_mode(True)
    rig.follow()
    assert rig.core.on_vehicle_mode(False) is True
    assert rig.core.state == DISABLED and rig.core.reason == 'left_offboard'
    # Returning to Offboard must not re-enable by itself.
    assert rig.core.on_vehicle_mode(True) is False
    rig.run(2)
    assert rig.core.state == DISABLED


def test_offboard_gating_is_off_by_default_in_core():
    rig = Rig()
    assert rig.enable()[0]
    assert rig.core.on_vehicle_mode(False) is False and rig.core.state != DISABLED


# ---------------- B7d D1: retreat in HOLD(loss_timeout) ----------------
def _dist(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def _hold_near_target(offset=1.0, **cfg):
    """FOLLOWING, then force the setpoint close to the target and lose it into HOLD."""
    rig = Rig(**cfg).follow()
    est = expected_est()
    rig.core.setpoint = (est[0] - offset, est[1])
    rig.run(14, detect=False)
    assert rig.core.state == HOLD and rig.core.reason == 'loss_timeout'
    return rig, est


def test_hold_retreat_moves_away_when_target_close_and_never_closer():
    rig, est = _hold_near_target(1.0)
    d_prev = _dist(rig.core.setpoint, est)
    moved = 0
    for _ in range(12):
        _, res = rig.step(detect=True)
        assert res.state == HOLD
        d = _dist(rig.core.setpoint, est)
        assert d >= d_prev - 1e-9
        moved += int(res.hold_retreat)
        d_prev = d
    assert moved > 0 and d_prev > 1.0


def test_hold_retreat_respects_slew_limit():
    rig, est = _hold_near_target(1.0)
    prev = rig.core.setpoint
    for _ in range(12):
        _, res = rig.step(detect=True)
        step = _dist(rig.core.setpoint, prev)
        assert step <= rig.core.cfg.v_max_mps * rig.core.cfg.max_tick_dt_s + 1e-9
        prev = rig.core.setpoint


def test_hold_no_retreat_when_target_far():
    rig, est = _hold_near_target(offset=5.0)
    sp = rig.core.setpoint
    for _ in range(12):
        _, res = rig.step(detect=True)
        assert not res.hold_retreat
    assert rig.core.setpoint == sp


def test_hold_no_retreat_with_fewer_than_three_measurements():
    rig, est = _hold_near_target(1.0)
    sp = rig.core.setpoint
    for _ in range(2):
        _, res = rig.step(detect=True)
        assert not res.hold_retreat
    assert rig.core.setpoint == sp


def test_hold_no_retreat_without_fresh_measurements():
    rig, est = _hold_near_target(1.0)
    rig.run(4, detect=True)
    rig.run(12, detect=False)   # measurements go stale
    sp = rig.core.setpoint
    _, res = rig.step(detect=False)
    assert not res.hold_retreat and rig.core.setpoint == sp


def test_hold_no_retreat_when_pose_stale():
    rig, est = _hold_near_target(1.0)
    rig.run(4, detect=True)
    rig.run(20, detect=True, pose=False)   # pose goes stale
    sp = rig.core.setpoint
    rig.run(6, detect=True, pose=False)
    assert rig.core.setpoint == sp


def test_hold_no_retreat_for_other_reasons():
    rig, est = _hold_near_target(1.0)
    rig.core.reason = 'jump_reject_persist'
    sp = rig.core.setpoint
    for _ in range(6):
        _, res = rig.step(detect=True)
        assert not res.hold_retreat
    assert rig.core.setpoint == sp


def test_hold_retreat_stays_in_geofence():
    rig, est = _hold_near_target(1.0)
    rig.core.cfg.geofence_m = 0.5   # setpoint is now outside the fence: retreat must refuse
    sp = rig.core.setpoint
    for _ in range(12):
        _, res = rig.step(detect=True)
        assert not res.hold_retreat
    assert rig.core.setpoint == sp


def test_hold_retreat_not_in_hold_latched():
    rig, est = _hold_near_target(1.0)
    rig.core._set(HOLD_LATCHED, 'clock_rewind')
    sp = rig.core.setpoint
    rig.run(8, detect=True)
    assert rig.core.setpoint == sp
