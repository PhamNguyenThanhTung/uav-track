"""MotionArbiter core: measurement projection, filtering, control law, state machine.

Pure logic, no ROS imports. All times are simulation seconds supplied by the caller.
See plans/evidence/b7/design.md for the locked behavior.
"""
from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass
from typing import Deque, Dict, List, Optional, Sequence, Tuple

import numpy as np

from uav_follow import geometry as geo

DISABLED = 'DISABLED'
WAIT_TARGET = 'WAIT_TARGET'
FOLLOWING = 'FOLLOWING'
HOLD = 'HOLD'
HOLD_LATCHED = 'HOLD_LATCHED'


@dataclass
class ArbiterConfig:
    geofence_center_x_m: float = float('nan')
    geofence_center_y_m: float = float('nan')
    geofence_m: float = 8.0
    min_target_distance_m: float = 2.5
    standoff_m: float = 4.0
    deadband_m: float = 0.5
    v_max_mps: float = 0.45  # B7c C5
    max_tick_dt_s: float = 0.2
    gimbal_lag_s: float = 0.15
    gimbal_history_s: float = 2.0
    ground_z_ned_m: float = 0.24
    intrinsics: geo.CameraIntrinsics = geo.CameraIntrinsics()
    bottom_edge_margin_px: float = 4.0
    max_estimate_range_m: float = 8.0
    yaw_valid_min_rad: float = -2.09
    yaw_valid_max_rad: float = -1.03
    yaw_control_min_rad: float = -1.84  # B7c C3: 0.25 rad inside the verified range
    yaw_control_max_rad: float = -1.28
    engage_frames: int = 10
    reengage_frames: int = 20  # B7c C4: HOLD -> FOLLOWING needs ~1 s of valid frames
    engage_max_gap_s: float = 0.15
    filter_window: int = 5
    jump_reject_m: float = 1.0
    jump_reject_persist: int = 5
    loss_timeout_s: float = 0.3
    max_measurement_age_s: float = 0.3
    max_future_stamp_s: float = 0.1
    pose_timeout_s: float = 0.2
    pose_interp_max_gap_s: float = 0.1
    target_altitude_m: float = 3.0
    enable_altitude_tol_m: float = 0.3
    # When true (the node default), following is only enabled while PX4 reports Offboard, and is
    # disabled when it stops reporting Offboard (pilot takeover, failsafe, mode change).
    require_offboard: bool = False
    history_s: float = 2.0


@dataclass
class Measurement:
    valid: bool
    reason: str
    t_src: float = float('nan')
    est_raw: Optional[Tuple[float, float]] = None
    range_m: float = float('nan')
    yaw_used: float = float('nan')
    pitch_used: float = float('nan')
    accepted_into_filter: bool = False


@dataclass
class TickResult:
    state: str
    reason: str
    publish_xy: Optional[Tuple[float, float]]
    desired_xy: Optional[Tuple[float, float]] = None
    geofence_clamped: bool = False
    min_distance_block: bool = False
    hold_retreat: bool = False


def _interp(hist: Sequence[Tuple[float, float]], tau: float) -> Optional[float]:
    """Linear interpolation; hold the last sample after the end; None before the start."""
    if not hist or tau < hist[0][0]:
        return None
    if tau >= hist[-1][0]:
        return hist[-1][1]
    for (t0, v0), (t1, v1) in zip(hist, list(hist)[1:]):
        if t0 <= tau <= t1:
            if t1 == t0:
                return v1
            return v0 + (v1 - v0) * (tau - t0) / (t1 - t0)
    return None


def _interp_bracketed(hist: Sequence[Tuple], t: float, max_gap: float, angle_idx=()):
    """Interpolate a tuple history at t. Needs two samples bracketing t, at most max_gap apart."""
    items = list(hist)
    for a, b in zip(items, items[1:]):
        if a[0] <= t <= b[0]:
            if b[0] - a[0] > max_gap:
                return None
            f = 0.0 if b[0] == a[0] else (t - a[0]) / (b[0] - a[0])
            out = []
            for i in range(1, len(a)):
                if i in angle_idx:
                    out.append(geo.wrap_angle(a[i] + geo.wrap_angle(b[i] - a[i]) * f))
                else:
                    out.append(a[i] + (b[i] - a[i]) * f)
            return tuple(out)
    return None


class MotionArbiter:
    def __init__(self, config: ArbiterConfig):
        self.cfg = config
        self.state = DISABLED
        self.reason = 'disabled'
        self.camera_info_ok = False
        self._yaw_hist: Deque[Tuple[float, float]] = deque()
        self._pitch_hist: Deque[Tuple[float, float]] = deque()
        self._pose_hist: Deque[Tuple[float, float, float, float, float]] = deque()
        self._att_hist: Deque[Tuple[float, float, float]] = deque()
        self._last_pose_rx: Optional[float] = None
        self._last_att_rx: Optional[float] = None
        self.last_src_stamp: Optional[float] = None
        self.last_tick_now: Optional[float] = None
        self.setpoint: Tuple[float, float] = (config.geofence_center_x_m,
                                              config.geofence_center_y_m)
        self._has_enabled = False
        self.offboard: Optional[bool] = None  # None until a vehicle status arrives
        self._last_clock_sim: Optional[float] = None
        self._last_clock_steady: Optional[float] = None
        self._engage: List[Tuple[float, Tuple[float, float], float]] = []
        self._window: Deque[Tuple[float, float]] = deque()
        self.est_filtered: Optional[Tuple[float, float]] = None
        self.last_valid_receipt: Optional[float] = None
        self.consecutive_rejects = 0
        self.last_measurement: Optional[Measurement] = None

    # ---------------- inputs ----------------
    def _trim(self, hist: Deque, now: float) -> None:
        while hist and hist[0][0] < now - self.cfg.history_s:
            hist.popleft()

    def on_gimbal_yaw(self, rx: float, value: float) -> None:
        if math.isfinite(rx) and math.isfinite(value):
            self._yaw_hist.append((rx, value))
            self._trim(self._yaw_hist, rx)

    def on_gimbal_pitch(self, rx: float, value: float) -> None:
        if math.isfinite(rx) and math.isfinite(value):
            self._pitch_hist.append((rx, value))
            self._trim(self._pitch_hist, rx)

    def on_pose(self, rx: float, x: float, y: float, z: float, heading: float,
                valid: bool = True) -> None:
        """Invalid or non-finite samples never enter the history."""
        if not valid or not all(math.isfinite(v) for v in (rx, x, y, z, heading)):
            return
        self._pose_hist.append((rx, x, y, z, heading))
        self._last_pose_rx = rx
        self._trim(self._pose_hist, rx)

    def on_attitude(self, rx: float, roll: float, pitch: float) -> None:
        if not all(math.isfinite(v) for v in (rx, roll, pitch)):
            return
        self._att_hist.append((rx, roll, pitch))
        self._last_att_rx = rx
        self._trim(self._att_hist, rx)

    def _pose_fresh(self, now: float) -> bool:
        return (self._last_pose_rx is not None and self._last_att_rx is not None and
                now - self._last_pose_rx <= self.cfg.pose_timeout_s and
                now - self._last_att_rx <= self.cfg.pose_timeout_s)

    def _clamp_to_geofence(self, x: float, y: float) -> Tuple[Tuple[float, float], bool]:
        cx, cy = self.cfg.geofence_center_x_m, self.cfg.geofence_center_y_m
        r = math.hypot(x - cx, y - cy)
        if r > self.cfg.geofence_m and r > 0.0:
            s = self.cfg.geofence_m / r
            return (cx + (x - cx) * s, cy + (y - cy) * s), True
        return (x, y), False

    # ---------------- enable ----------------
    def on_vehicle_mode(self, offboard: bool) -> bool:
        """Record whether PX4 is in Offboard. Returns True if this call disabled following."""
        self.offboard = bool(offboard)
        if self.cfg.require_offboard and not offboard and self.state != DISABLED:
            self.enable(False, 0.0)
            self.reason = 'left_offboard'
            return True
        return False

    def enable(self, flag: bool, now: float) -> Tuple[bool, str]:
        if not flag:
            self._set(DISABLED, 'disabled')
            self._reset_filters()
            self._last_clock_sim = None
            self._last_clock_steady = None
            return True, 'disabled'
        if self.state == HOLD_LATCHED:
            return False, 'latched: disable first'
        if self.state != DISABLED:
            return True, 'already enabled'
        if self.cfg.require_offboard and self.offboard is not True:
            return False, 'vehicle not in Offboard (status %s)' % (
                'missing' if self.offboard is None else 'not offboard')
        cfg = self.cfg
        if not (math.isfinite(cfg.geofence_center_x_m) and math.isfinite(cfg.geofence_center_y_m)):
            return False, 'geofence center not finite'
        if not self.camera_info_ok:
            return False, 'camera_info missing or intrinsics mismatch'
        if not self._pose_fresh(now):
            return False, 'pose/attitude stale'
        if not self._pose_hist:
            return False, 'no pose'
        if not (math.isfinite(now) and now > 0.0):
            return False, 'ROS time not valid'
        alt = -self._pose_hist[-1][3]
        if abs(alt - cfg.target_altitude_m) > cfg.enable_altitude_tol_m:
            return False, 'altitude %.2f m outside %.2f +- %.2f' % (
                alt, cfg.target_altitude_m, cfg.enable_altitude_tol_m)
        cx, cy = cfg.geofence_center_x_m, cfg.geofence_center_y_m
        px, py = self._pose_hist[-1][1], self._pose_hist[-1][2]
        if not self._has_enabled:
            if math.hypot(px - cx, py - cy) <= 0.5:
                self.setpoint = (cx, cy)
            else:
                self.setpoint, _ = self._clamp_to_geofence(px, py)
            self._has_enabled = True
        elif not (math.isfinite(self.setpoint[0]) and math.isfinite(self.setpoint[1])):
            self.setpoint, _ = self._clamp_to_geofence(px, py)
        elif (math.hypot(self.setpoint[0] - cx, self.setpoint[1] - cy) <= 1e-9
              and math.hypot(px - cx, py - cy) > 0.5):
            # Previous enable never left center while UAV moved away: track current UAV position.
            self.setpoint, _ = self._clamp_to_geofence(px, py)
        else:
            self.setpoint, _ = self._clamp_to_geofence(self.setpoint[0], self.setpoint[1])
        self.last_src_stamp = None
        self.last_tick_now = now
        self._last_clock_sim = now
        self._last_clock_steady = None
        self._reset_filters()
        self._set(WAIT_TARGET, 'wait_target')
        return True, 'enabled'

    def _reset_filters(self) -> None:
        self._engage = []
        self._window.clear()
        self.est_filtered = None
        self.last_valid_receipt = None
        self.consecutive_rejects = 0

    def _set(self, state: str, reason: str) -> None:
        self.state = state
        self.reason = reason

    # ---------------- measurement ----------------
    def _project(self, now: float, t_src: float, bbox: Sequence[float]) -> Measurement:
        cfg = self.cfg
        if now - t_src > cfg.max_measurement_age_s:
            return Measurement(False, 'stale_meas', t_src)
        if t_src > now + cfg.max_future_stamp_s:
            return Measurement(False, 'future_stamp', t_src)
        if bbox[3] > cfg.intrinsics.height - cfg.bottom_edge_margin_px:
            return Measurement(False, 'bbox_truncated', t_src)
        tau = now - cfg.gimbal_lag_s
        yaw = _interp(self._yaw_hist, tau)
        pitch = _interp(self._pitch_hist, tau)
        if yaw is None or pitch is None:
            return Measurement(False, 'gimbal_unknown', t_src)
        if not (cfg.yaw_valid_min_rad <= yaw <= cfg.yaw_valid_max_rad):
            return Measurement(False, 'yaw_out_of_verified_range', t_src, yaw_used=yaw,
                               pitch_used=pitch)
        pose = _interp_bracketed(self._pose_hist, t_src, cfg.pose_interp_max_gap_s, angle_idx=(4,))
        att = _interp_bracketed(self._att_hist, t_src, cfg.pose_interp_max_gap_s)
        if pose is None or att is None:
            return Measurement(False, 'pose_unavailable', t_src, yaw_used=yaw, pitch_used=pitch)
        x, y, z, heading = pose
        hit = geo.project_bbox_ned(
            bbox, (x, y, z), heading, yaw, pitch, cfg.ground_z_ned_m,
            roll_body=att[0], pitch_body=att[1], intrinsics=cfg.intrinsics)
        if hit is None or not np.all(np.isfinite(hit)):
            return Measurement(False, 'no_ground_intersection', t_src, yaw_used=yaw,
                               pitch_used=pitch)
        rng = math.hypot(hit[0] - x, hit[1] - y)
        est = (float(hit[0]), float(hit[1]))
        if rng > cfg.max_estimate_range_m:
            return Measurement(False, 'out_of_range', t_src, est, rng, yaw, pitch)
        return Measurement(True, 'none', t_src, est, rng, yaw, pitch)

    def on_detection(self, now: float, t_src: float,
                     bboxes: Sequence[Sequence[float]]) -> Measurement:
        """One /yolo/detections message: bboxes are (x1, y1, x2, y2); 0 or 1 entries valid."""
        if self.state in (WAIT_TARGET, FOLLOWING, HOLD):
            if self.last_src_stamp is not None and t_src < self.last_src_stamp:
                self._set(HOLD_LATCHED, 'stamp_regress')
        if math.isfinite(t_src):
            self.last_src_stamp = t_src if self.last_src_stamp is None else max(
                self.last_src_stamp, t_src)
        meas = self._classify(now, t_src, bboxes)
        self.last_measurement = meas
        if not meas.valid or self.state not in (WAIT_TARGET, FOLLOWING, HOLD):
            return meas
        if self.state == FOLLOWING:
            self._follow_update(now, meas)
        else:
            self._engage_update(now, meas)
        return meas

    def _classify(self, now: float, t_src: float, bboxes) -> Measurement:
        if len(bboxes) == 0:
            return Measurement(False, 'empty', t_src)
        if len(bboxes) > 1:
            return Measurement(False, 'multi_detection', t_src)
        bbox = bboxes[0]
        if (not math.isfinite(t_src) or len(bbox) != 4 or
                not all(math.isfinite(float(v)) for v in bbox) or
                bbox[2] <= bbox[0] or bbox[3] <= bbox[1]):
            return Measurement(False, 'non_finite', t_src)
        return self._project(now, t_src, bbox)

    def _median(self, pts) -> Tuple[float, float]:
        arr = np.asarray(list(pts), dtype=float)
        return float(np.median(arr[:, 0])), float(np.median(arr[:, 1]))

    def _follow_update(self, now: float, meas: Measurement) -> None:
        if self.est_filtered is not None and math.hypot(
                meas.est_raw[0] - self.est_filtered[0],
                meas.est_raw[1] - self.est_filtered[1]) > self.cfg.jump_reject_m:
            meas.valid = False
            meas.reason = 'jump_reject'
            self.consecutive_rejects += 1
            return
        self._window.append(meas.est_raw)
        while len(self._window) > self.cfg.filter_window:
            self._window.popleft()
        self.est_filtered = self._median(self._window)
        self.last_valid_receipt = now
        self.consecutive_rejects = 0
        meas.accepted_into_filter = True

    def _engage_update(self, now: float, meas: Measurement) -> None:
        cfg = self.cfg
        if self._engage:
            gap = now - self._engage[-1][0]
            med = self._median([e[1] for e in self._engage])
            jump = math.hypot(meas.est_raw[0] - med[0], meas.est_raw[1] - med[1])
            if gap > cfg.engage_max_gap_s or jump > cfg.jump_reject_m:
                self._engage = []
        self._engage.append((now, meas.est_raw, meas.t_src))
        meas.accepted_into_filter = True

    # ---------------- tick ----------------
    def tick(self, now: float) -> TickResult:
        cfg = self.cfg
        if self.state == DISABLED:
            self.last_tick_now = now
            return TickResult(self.state, self.reason, None)
        prev = self.last_tick_now
        self.last_tick_now = now
        if self.state in (WAIT_TARGET, FOLLOWING, HOLD):
            if prev is not None and now < prev - 1e-9:
                self._set(HOLD_LATCHED, 'clock_rewind')
        if self.state == HOLD_LATCHED:
            return TickResult(self.state, self.reason, self.setpoint)

        if self.state == FOLLOWING:
            if not self._pose_fresh(now):
                self._enter_hold('pose_stale')
            elif self.last_valid_receipt is None or (
                    now - self.last_valid_receipt > cfg.loss_timeout_s):
                self._enter_hold('loss_timeout')
            elif self.consecutive_rejects >= cfg.jump_reject_persist:
                self._enter_hold('jump_reject_persist')
        elif self.state in (WAIT_TARGET, HOLD):
            if self._engage and now - self._engage[-1][0] > cfg.engage_max_gap_s:
                self._engage = []
            need = cfg.reengage_frames if self.state == HOLD else cfg.engage_frames
            if len(self._engage) >= need and self._pose_fresh(now):
                self._start_following(now)

        if self.state == FOLLOWING:
            dt = 0.0 if prev is None else max(0.0, min(now - prev, cfg.max_tick_dt_s))
            return self._control(dt)
        if self.state == HOLD:
            dt = 0.0 if prev is None else max(0.0, min(now - prev, cfg.max_tick_dt_s))
            return self._hold_retreat(now, dt)
        return TickResult(self.state, self.reason, self.setpoint)

    def update_clock_watchdog(self, sim_now: float, steady_now: float) -> Optional[TickResult]:
        """Monitor /clock progress against steady time; HOLD ('clock_stale') if frozen."""
        if self.state == DISABLED:
            self._last_clock_sim = None
            self._last_clock_steady = None
            return None
        if not (math.isfinite(sim_now) and math.isfinite(steady_now)):
            return None
        if self._last_clock_sim is None or self._last_clock_steady is None:
            self._last_clock_sim = sim_now
            self._last_clock_steady = steady_now
            return None
        if sim_now < self._last_clock_sim - 1e-9:
            self._last_clock_sim = sim_now
            self._last_clock_steady = steady_now
            if self.state in (WAIT_TARGET, FOLLOWING, HOLD):
                self._set(HOLD_LATCHED, 'clock_rewind')
                return TickResult(self.state, self.reason, self.setpoint)
            return None
        if sim_now > self._last_clock_sim + 1e-12:
            self._last_clock_sim = sim_now
            self._last_clock_steady = steady_now
            return None
        if self.state == FOLLOWING:
            if steady_now - self._last_clock_steady > self.cfg.loss_timeout_s:
                self._enter_hold('clock_stale')
                return TickResult(self.state, self.reason, self.setpoint)
        elif self.state in (WAIT_TARGET, HOLD):
            if self._engage and steady_now - self._last_clock_steady > self.cfg.engage_max_gap_s:
                self._engage = []
        return None

    def _enter_hold(self, reason: str) -> None:
        self._set(HOLD, reason)
        self._engage = []
        self._window.clear()
        self.est_filtered = None
        self.last_valid_receipt = None
        self.consecutive_rejects = 0

    def _start_following(self, now: float) -> None:
        tail = [e[1] for e in self._engage[-self.cfg.filter_window:]]
        self._window = deque(tail)
        self.est_filtered = self._median(tail)
        self.last_valid_receipt = self._engage[-1][0]
        self.consecutive_rejects = 0
        self._engage = []
        self._set(FOLLOWING, 'following')

    # ---------------- control law (design 4.3) ----------------
    def _d4_desired(self, tx: float, ty: float, px: float, py: float,
                    heading: float) -> Tuple[Tuple[float, float], bool]:
        """D4: standoff point on the (yaw-clamped) bearing to the target, inside the geofence."""
        cfg = self.cfg
        beta = math.atan2(ty - py, tx - px)
        yaw_eq = geo.bearing_to_gimbal_yaw(heading, beta)
        yaw_c = min(max(yaw_eq, cfg.yaw_control_min_rad), cfg.yaw_control_max_rad)
        beta_c = geo.gimbal_yaw_to_bearing(heading, yaw_c)
        desired = (tx - cfg.standoff_m * math.cos(beta_c), ty - cfg.standoff_m * math.sin(beta_c))
        return self._clamp_to_geofence(desired[0], desired[1])

    def _hold_retreat(self, now: float, dt: float) -> TickResult:
        """B7d D1: in HOLD(loss_timeout) back away from a target that is too close.

        Uses the valid measurements still arriving (engage buffer). Never moves the setpoint
        closer to the estimate, never leaves the geofence, never advances toward the target.
        """
        cfg = self.cfg
        hold = TickResult(self.state, self.reason, self.setpoint)
        if (self.reason != 'loss_timeout' or not self._pose_fresh(now) or not self._pose_hist
                or len(self._engage) < 3 or now - self._engage[-1][0] > cfg.loss_timeout_s):
            return hold
        pts = [e[1] for e in self._engage[-cfg.filter_window:]]
        tx, ty = self._median(pts)
        old = self.setpoint
        d_old = math.hypot(old[0] - tx, old[1] - ty)
        if d_old >= cfg.standoff_m - cfg.deadband_m:
            return hold
        pose = self._pose_hist[-1]
        desired, clamped = self._d4_desired(tx, ty, pose[1], pose[2], pose[4])
        dx, dy = desired[0] - old[0], desired[1] - old[1]
        dist = math.hypot(dx, dy)
        if dist < cfg.deadband_m:
            return hold
        step = cfg.v_max_mps * dt
        new = desired if dist <= step else (old[0] + dx / dist * step, old[1] + dy / dist * step)
        cx, cy = cfg.geofence_center_x_m, cfg.geofence_center_y_m
        in_fence = math.hypot(new[0] - cx, new[1] - cy) <= cfg.geofence_m + 1e-9
        if not in_fence or math.hypot(new[0] - tx, new[1] - ty) <= d_old:
            return hold
        self.setpoint = new
        return TickResult(self.state, self.reason, self.setpoint, desired, clamped,
                          False, True)

    def _control(self, dt: float) -> TickResult:
        cfg = self.cfg
        pose = self._pose_hist[-1]
        px, py, heading = pose[1], pose[2], pose[4]
        tx, ty = self.est_filtered
        desired, clamped = self._d4_desired(tx, ty, px, py, heading)
        cx, cy = cfg.geofence_center_x_m, cfg.geofence_center_y_m

        old = self.setpoint
        blocked = False
        if math.hypot(desired[0] - tx, desired[1] - ty) < cfg.min_target_distance_m:
            desired = old
            blocked = True
        if math.hypot(desired[0] - old[0], desired[1] - old[1]) < cfg.deadband_m:
            desired = old

        dx, dy = desired[0] - old[0], desired[1] - old[1]
        dist = math.hypot(dx, dy)
        step = cfg.v_max_mps * dt
        if dist <= step:
            new = desired
        else:
            new = (old[0] + dx / dist * step, old[1] + dy / dist * step)

        in_fence = math.hypot(new[0] - cx, new[1] - cy) <= cfg.geofence_m + 1e-9
        d_new = math.hypot(new[0] - tx, new[1] - ty)
        d_old = math.hypot(old[0] - tx, old[1] - ty)
        too_close = d_new < cfg.min_target_distance_m and d_new < d_old  # retreating is allowed
        if in_fence and not too_close:
            self.setpoint = new
        else:
            blocked = blocked or too_close
        return TickResult(self.state, self.reason, self.setpoint, desired, clamped, blocked)

    # ---------------- status ----------------
    def status(self, now: float) -> Dict:
        pose = self._pose_hist[-1] if self._pose_hist else None
        m = self.last_measurement
        return {
            'sim_time': now, 'state': self.state, 'reason': self.reason,
            'meas_valid': None if m is None else m.valid,
            'meas_reject_reason': None if m is None else m.reason,
            'last_meas_source_stamp': self.last_src_stamp,
            'last_valid_receipt': self.last_valid_receipt,
            'est_raw_ned': None if m is None else m.est_raw,
            'est_filtered_ned': self.est_filtered,
            'range_m': None if m is None else m.range_m,
            'yaw_used': None if m is None else m.yaw_used,
            'pitch_used': None if m is None else m.pitch_used,
            'uav_ned': None if pose is None else list(pose[1:4]),
            'heading': None if pose is None else pose[4],
            'setpoint_ned': list(self.setpoint),
            'engage_count': len(self._engage),
            'consecutive_rejects': self.consecutive_rejects,
        }
