#!/usr/bin/env python3
"""B7 follow-world trajectories: single source for the SDF and the clearance check.

All coordinates are Gazebo ENU metres. The UAV spawns at ENU (0, -2) and the
hold reference is NED (0, 0), i.e. ENU (0, -2), with NED heading 1.6733 rad.
Actor z is 1.0 (existing worlds' convention for these meshes).

    python3 plans/evidence/b7/scenario_check.py --write-world simulation/worlds/b7_follow_test.sdf
    python3 plans/evidence/b7/scenario_check.py            # print clearance report

Actors move along Gazebo's Catmull-Rom / Cardinal Hermite spline (tension=0.25).
The predicted UAV path uses the D4 _control law from arbiter_core.py / design.md
section 4.3 in simplified kinematic form (no perception noise, perfect estimate
within max_estimate_range_m=8.0 and yaw_valid=[-2.09, -1.03], yaw_eq clamped to
[-1.84, -1.28], slew 0.45 m/s, geofence 8.0 m, min target distance 2.5 m,
deadband 0.5 m). It is a planning aid, not evidence.
"""
import argparse
import math
import sys
from pathlib import Path

REF = (0.0, -2.0)  # hold reference in ENU
HEADING_NED = 1.6733  # hold_reference_yaw_rad in NED
STOP_TIME_S = 262.0
STANDOFF = 4.0
GEOFENCE = 8.0
MIN_DIST = 2.5
DEADBAND = 0.5
SLEW = 0.45  # B7c C5
MAX_TICK_DT = 0.2
MAX_ESTIMATE_RANGE = 8.0
YAW_VALID_MIN = -2.09
YAW_VALID_MAX = -1.03
YAW_CONTROL_MIN = -1.84  # B7c C3
YAW_CONTROL_MAX = -1.28
SPLINE_TENSION = 0.25
ENGAGE_START_S = 30.0
FAST_WINDOW = (185.0, 192.0)
# B7c R1/R2 (design.md section 13.3)
R1_WINDOWS = ((40.0, 185.0), (199.0, 262.0))
R1_MIN_YAW_MARGIN = 0.12
R1_SKIP_AFTER_ENGAGE_S = 3.0
R2_WINDOW = (40.0, 185.0)
Z = 1.0


def _densify_keyframes(keyframes, dt_walk=2.0, dt_walk_alt=2.5, dt_fast=0.5, dt_stand_edge=4.0):
    """Subdivide keyframe segments on clean 0.5 s steps to bound Catmull-Rom overshoot."""
    wps = []
    for i in range(len(keyframes) - 1):
        t0, x0, y0 = keyframes[i]
        t1, x1, y1 = keyframes[i + 1]
        dt = t1 - t0
        dist = math.hypot(x1 - x0, y1 - y0)
        if i == 0:
            wps.append((round(t0, 1), x0, y0))
        if dist < 1e-6:
            if dt > 2.0 * dt_stand_edge + 0.5:
                wps.append((round(t0 + dt_stand_edge, 1), x0, y0))
                wps.append((round(t1 - dt_stand_edge, 1), x0, y0))
            elif dt > dt_stand_edge + 0.5:
                wps.append((round(t0 + 0.5 * dt, 1), x0, y0))
            wps.append((round(t1, 1), x1, y1))
        else:
            if (dist / dt) > 1.0:
                step_t = dt_fast
            elif abs(dt % dt_walk) < 1e-6:
                step_t = dt_walk
            else:
                step_t = dt_walk_alt
            n = max(1, int(round(dt / step_t)))
            for k in range(1, n + 1):
                f = k / n
                wps.append((round(t0 + f * dt, 1), x0 + f * (x1 - x0), y0 + f * (y1 - y0)))
    return wps


# Keyframe plan for person_a:
# - starts at ENU (0, 1.8), 3.8 m from UAV (0, -2.0) (> 2.5 m min_target_distance_m)
# - densified so Catmull-Rom spline speed stays <= 0.38 m/s everywhere outside 185-192 s.
_PERSON_A_KEYFRAMES = [
    (0.0, 0.0, 1.8),
    (40.0, 0.0, 1.8),       # stand 40 s at 3.8 m north of UAV
    (75.0, 0.0, 10.0),      # walk north to (0, 10) (~0.23 m/s)
    (95.0, 0.0, 10.0),      # stand 20 s (crossing 1)
    (120.0, 3.0, 10.0),     # lateral walk east to (3, 10) (0.12 m/s, crossing 2; B7c C2)
    (132.0, 3.0, 10.0),     # stand 12 s
    (166.0, 0.0, 2.0),      # walk back to (0, 2) (~0.29 m/s, crossing 3)
    (185.0, 0.0, 2.0),      # stand 19 s
    (192.0, 14.0, 2.0),     # fast out-of-FOV segment (2.0 m/s)
    (199.0, 14.0, 2.0),     # stand out of view 7 s
    (247.0, 0.0, 2.0),      # slow return (~0.29 m/s)
    (262.0, 0.0, 2.0),      # stand 15 s
]

# (t, x, y) waypoints.
TRAJ = {
    "person_a": _densify_keyframes(_PERSON_A_KEYFRAMES),
    "person_b": [  # noqa
        (0, -6.0, 9.0), (70, -6.0, 9.0),
        (100, 6.0, 9.0),                       # crossing 1: passes A standing at (0, 10)
        (135, -3.0, 11.0),                     # crossing 2: passes A walking east
        (262, -3.0, 11.0),
    ],
    "person_c": [
        (0, 7.0, 3.0), (140, 7.0, 3.0),
        (176, -1.0, 9.0),                      # crosses A's return path behind A
        (262, -1.0, 9.0),
    ],
}


def _build_spline(wp, tension=SPLINE_TENSION):
    scale = 0.5 * (1.0 - tension)
    n = len(wp)
    tangents = []
    for i in range(n):
        if i == 0:
            tangents.append((scale * (wp[1][1] - wp[0][1]), scale * (wp[1][2] - wp[0][2])))
        elif i == n - 1:
            tangents.append((scale * (wp[-1][1] - wp[-2][1]), scale * (wp[-1][2] - wp[-2][2])))
        else:
            tangents.append((
                scale * (wp[i + 1][1] - wp[i - 1][1]),
                scale * (wp[i + 1][2] - wp[i - 1][2]),
            ))
    return wp, tangents


_SPLINES = {name: _build_spline(wp) for name, wp in TRAJ.items()}


def _eval_spline(name, t):
    wp, tangents = _SPLINES[name]
    t_end = wp[-1][0]
    if t <= wp[0][0]:
        return wp[0][1], wp[0][2], 0.0, 0.0
    if t > t_end:
        t = t % t_end
    idx = 0
    for i in range(len(wp) - 1):
        if t <= wp[i + 1][0] or i == len(wp) - 2:
            idx = i
            break
    t0, x0, y0 = wp[idx]
    t1, x1, y1 = wp[idx + 1]
    dt = t1 - t0
    u = (t - t0) / dt if dt > 0.0 else 0.0
    u2 = u * u
    u3 = u2 * u
    tx0, ty0 = tangents[idx]
    tx1, ty1 = tangents[idx + 1]
    h00 = 2.0 * u3 - 3.0 * u2 + 1.0
    h10 = u3 - 2.0 * u2 + u
    h01 = -2.0 * u3 + 3.0 * u2
    h11 = u3 - u2
    x = h00 * x0 + h10 * tx0 + h01 * x1 + h11 * tx1
    y = h00 * y0 + h10 * ty0 + h01 * y1 + h11 * ty1
    if dt <= 0.0:
        return x, y, 0.0, 0.0
    dh00 = 6.0 * u2 - 6.0 * u
    dh10 = 3.0 * u2 - 4.0 * u + 1.0
    dh01 = -6.0 * u2 + 6.0 * u
    dh11 = 3.0 * u2 - 2.0 * u
    vx = (dh00 * x0 + dh10 * tx0 + dh01 * x1 + dh11 * tx1) / dt
    vy = (dh00 * y0 + dh10 * ty0 + dh01 * y1 + dh11 * ty1) / dt
    return x, y, vx, vy


def pos(name, t):
    """Actor ENU (x, y) on Gazebo's Catmull-Rom spline (tension=0.25)."""
    x, y, _, _ = _eval_spline(name, t)
    return x, y


def speed(name, t):
    """Analytical horizontal speed (m/s) on the Catmull-Rom spline."""
    _, _, vx, vy = _eval_spline(name, t)
    return math.hypot(vx, vy)


def _wrap_angle(angle):
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def _segment_point_distance(ax, ay, bx, by, px, py):
    """Minimum distance from point (px, py) to closed segment [(ax, ay), (bx, by)]."""
    vx, vy = bx - ax, by - ay
    l2 = vx * vx + vy * vy
    if l2 <= 1e-12:
        return math.hypot(px - ax, py - ay)
    s = max(0.0, min(1.0, ((px - ax) * vx + (py - ay) * vy) / l2))
    return math.hypot(px - (ax + s * vx), py - (ay + s * vy))


def predict_uav_trace(dt=0.05, details=None):
    """Predicted UAV ENU trace following A's spline with the exact D4 _control law.

    Returns list of (t, ux_enu, uy_enu, following) in Gazebo ENU metres. If ``details`` is a
    list, (t, yaw_eq, geofence_clamped, following) is appended to it for every tick.
    """
    sp_n, sp_e = 0.0, 0.0  # NED around REF
    px_n, px_e = 0.0, 0.0
    trace = []
    n = int(round(STOP_TIME_S / dt))
    for i in range(n + 1):
        t = i * dt
        ax_enu, ay_enu = pos("person_a", t)
        tx, ty = ay_enu - REF[1], ax_enu - REF[0]  # target NED
        rng = math.hypot(tx - px_n, ty - px_e)
        beta = math.atan2(ty - px_e, tx - px_n)
        yaw_eq = _wrap_angle(HEADING_NED - beta - math.pi)
        following = (
            t >= ENGAGE_START_S
            and rng <= MAX_ESTIMATE_RANGE
            and YAW_VALID_MIN <= yaw_eq <= YAW_VALID_MAX
        )
        clamped = False
        if following:
            yaw_c = min(max(yaw_eq, YAW_CONTROL_MIN), YAW_CONTROL_MAX)
            beta_c = _wrap_angle(HEADING_NED - yaw_c - math.pi)
            dx = tx - STANDOFF * math.cos(beta_c)
            dy = ty - STANDOFF * math.sin(beta_c)

            r = math.hypot(dx, dy)
            if r > GEOFENCE:
                s = GEOFENCE / r
                dx, dy = dx * s, dy * s
                clamped = True

            if math.hypot(dx - tx, dy - ty) < MIN_DIST:
                dx, dy = sp_n, sp_e
            if math.hypot(dx - sp_n, dy - sp_e) < DEADBAND:
                dx, dy = sp_n, sp_e

            ex, ey = dx - sp_n, dy - sp_e
            dist = math.hypot(ex, ey)
            step = SLEW * min(dt, MAX_TICK_DT)
            if dist <= step:
                new = (dx, dy)
            else:
                new = (sp_n + ex / dist * step, sp_e + ey / dist * step)

            in_fence = math.hypot(new[0], new[1]) <= GEOFENCE + 1e-9
            d_new = math.hypot(new[0] - tx, new[1] - ty)
            d_old = math.hypot(sp_n - tx, sp_e - ty)
            too_close = d_new < MIN_DIST and d_new < d_old
            if in_fence and not too_close:
                sp_n, sp_e = new
        px_n, px_e = sp_n, sp_e
        ux_enu, uy_enu = REF[0] + px_e, REF[1] + px_n
        trace.append((t, ux_enu, uy_enu, following))
        if details is not None:
            details.append((t, yaw_eq, clamped, following))
    return trace


def yaw_margin_check(details, windows=R1_WINDOWS, min_margin=R1_MIN_YAW_MARGIN,
                     skip_after_engage_s=R1_SKIP_AFTER_ENGAGE_S):
    """R1: on predicted FOLLOWING ticks inside ``windows``, skipping ``skip_after_engage_s``
    after each predicted engage, yaw_eq must stay >= ``min_margin`` inside yaw_valid."""
    worst = {}
    last_engage = None
    prev = False
    for t, yaw_eq, _clamped, following in details:
        if following and not prev:
            last_engage = t
        prev = following
        if not following or last_engage is None or t - last_engage < skip_after_engage_s:
            continue
        for lo, hi in windows:
            if lo <= t < hi:
                m = min(yaw_eq - YAW_VALID_MIN, YAW_VALID_MAX - yaw_eq)
                if (lo, hi) not in worst or m < worst[(lo, hi)][0]:
                    worst[(lo, hi)] = (m, t)
    per_window = {f"{lo:g}-{hi:g}": (round(v[0], 3), round(v[1], 1))
                  for (lo, hi), v in sorted(worst.items())}
    ok = bool(worst) and all(v[0] >= min_margin for v in worst.values())
    return {"min_margin_rad": per_window, "threshold_rad": min_margin, "r1_yaw_margin_ok": ok}


def geofence_clamp_check(details, window=R2_WINDOW):
    """R2 (report only): predicted geofence clamps of the desired setpoint inside ``window``."""
    hits = [t for t, _y, clamped, _f in details if clamped and window[0] <= t < window[1]]
    return {"clamped_ticks": len(hits), "first_clamp_s": round(hits[0], 2) if hits else None,
            "r2_no_geofence_clamp_ok": not hits}


def predict_uav(dt=0.05):
    """Predicted UAV ENU path [(t, ux, uy), ...] following A with the D4 _control law."""
    return [(t, ux, uy) for t, ux, uy, _ in predict_uav_trace(dt=dt)]


def rtl_f4_clearance(trace, min_disp=2.0, min_clear=3.0):
    """Check minimum distance from UAV->home line segment to spline positions of A, B, C.

    Returns dict with safe F4 inject windows (FOLLOWING, disp >= min_disp, line clearance >= min_clear).
    """
    windows = []
    in_win = False
    w_start = None
    w_min = float("inf")
    overall_displaced_min = (float("inf"), None, None)
    safe_min = float("inf")
    dt = trace[1][0] - trace[0][0] if len(trace) > 1 else 0.05

    for t, ux, uy, following in trace:
        disp = math.hypot(ux - REF[0], uy - REF[1])
        d_min = float("inf")
        who = None
        for name in ("person_a", "person_b", "person_c"):
            px, py = pos(name, t)
            d = _segment_point_distance(ux, uy, REF[0], REF[1], px, py)
            if d < d_min:
                d_min = d
                who = name
        if disp >= min_disp and d_min < overall_displaced_min[0]:
            overall_displaced_min = (d_min, t, who)
        ok = following and disp >= min_disp and d_min >= min_clear
        if ok:
            safe_min = min(safe_min, d_min)
            if not in_win:
                in_win = True
                w_start = t
                w_min = d_min
            else:
                w_min = min(w_min, d_min)
        elif in_win:
            in_win = False
            windows.append({
                "start_s": round(w_start, 2),
                "end_s": round(t - dt, 2),
                "min_clearance_m": round(w_min, 2),
            })
    if in_win:
        windows.append({
            "start_s": round(w_start, 2),
            "end_s": round(trace[-1][0], 2),
            "min_clearance_m": round(w_min, 2),
        })
    return {
        "safe_windows": windows,
        "rtl_f4_displaced_min_m": round(overall_displaced_min[0], 2),
        "rtl_f4_displaced_min_at": (round(overall_displaced_min[1], 1), overall_displaced_min[2])
        if overall_displaced_min[1] is not None else None,
        "rtl_f4_safe_window_min_m": round(safe_min, 2) if windows else None,
        "rtl_f4_ok": len(windows) > 0,
    }


# ---- B7d R4 (design.md section 14.3 D3) -------------------------------------------------
R4_MASK = Path(__file__).resolve().parent / "p6_b7c" / "accept_mask_070447Z.csv"
R4_SHIFTS_S = (-5.0, -3.0, -2.0, -1.0, 0.0, 1.0, 2.0, 3.0, 5.0)
R4_MIN_CLEAR_M = 3.0
LOSS_TIMEOUT_S = 0.3
ENGAGE_MAX_GAP_S = 0.15
ENGAGE_FRAMES = 10
REENGAGE_FRAMES = 20
HOLD_RETREAT_MIN_POINTS = 3


def load_accept_mask(path=R4_MASK):
    out = []
    with open(path, encoding="utf-8") as f:
        next(f)
        for line in f:
            t, a = line.strip().split(",")
            out.append((float(t), int(float(a)) > 0))
    return out


def predict_uav_masked(mask, shift_s=0.0, hold_retreat=True, dt=0.05):
    """Kinematic UAV prediction with the B7c loss/re-engage state machine replayed on a real
    accept mask (mask time = model time + shift_s) and, if ``hold_retreat``, B7d D1.

    A frame is a valid measurement when accepted and A is inside max range and yaw_valid
    (perfect estimate). FOLLOWING -> HOLD when no valid measurement for loss_timeout_s;
    HOLD -> FOLLOWING after 20 consecutive valid frames with gaps <= engage_max_gap_s.
    Returns [(t, ux_enu, uy_enu, state)].
    """
    sp_n = sp_e = 0.0
    state = "WAIT"
    buf = []
    last_valid = None
    idx = 0
    trace = []
    n = int(round(STOP_TIME_S / dt))
    for i in range(n + 1):
        t = i * dt
        ax_enu, ay_enu = pos("person_a", t)
        tx, ty = ay_enu - REF[1], ax_enu - REF[0]
        rng = math.hypot(tx - sp_n, ty - sp_e)
        beta = math.atan2(ty - sp_e, tx - sp_n)
        yaw_eq = _wrap_angle(HEADING_NED - beta - math.pi)
        geom_ok = rng <= MAX_ESTIMATE_RANGE and YAW_VALID_MIN <= yaw_eq <= YAW_VALID_MAX
        # replay mask frames up to t + shift
        while idx < len(mask) and mask[idx][0] - shift_s <= t:
            mt, acc = mask[idx]
            idx += 1
            if t < ENGAGE_START_S or not (acc and geom_ok):
                continue
            ft = mt - shift_s
            if buf and ft - buf[-1] > ENGAGE_MAX_GAP_S:
                buf = []
            buf.append(ft)
            last_valid = ft
            need = ENGAGE_FRAMES if state == "WAIT" else REENGAGE_FRAMES
            if state != "FOLLOWING" and len(buf) >= need:
                state = "FOLLOWING"
        if state == "FOLLOWING" and (last_valid is None or t - last_valid > LOSS_TIMEOUT_S):
            state = "HOLD"
            buf = []
        if state == "FOLLOWING" and geom_ok:
            yaw_c = min(max(yaw_eq, YAW_CONTROL_MIN), YAW_CONTROL_MAX)
            beta_c = _wrap_angle(HEADING_NED - yaw_c - math.pi)
            dx, dy = tx - STANDOFF * math.cos(beta_c), ty - STANDOFF * math.sin(beta_c)
            r = math.hypot(dx, dy)
            if r > GEOFENCE:
                dx, dy = dx * GEOFENCE / r, dy * GEOFENCE / r
            if math.hypot(dx - tx, dy - ty) < MIN_DIST:
                dx, dy = sp_n, sp_e
            if math.hypot(dx - sp_n, dy - sp_e) < DEADBAND:
                dx, dy = sp_n, sp_e
            sp_n, sp_e = _slew_step(sp_n, sp_e, dx, dy, tx, ty, dt)
        elif (state == "HOLD" and hold_retreat and geom_ok and len(buf) >= HOLD_RETREAT_MIN_POINTS
              and t - buf[-1] <= LOSS_TIMEOUT_S
              and math.hypot(sp_n - tx, sp_e - ty) < STANDOFF - DEADBAND):
            yaw_c = min(max(yaw_eq, YAW_CONTROL_MIN), YAW_CONTROL_MAX)
            beta_c = _wrap_angle(HEADING_NED - yaw_c - math.pi)
            dx, dy = tx - STANDOFF * math.cos(beta_c), ty - STANDOFF * math.sin(beta_c)
            r = math.hypot(dx, dy)
            if r > GEOFENCE:
                dx, dy = dx * GEOFENCE / r, dy * GEOFENCE / r
            if math.hypot(dx - sp_n, dy - sp_e) >= DEADBAND:
                nn, ne = _slew_step(sp_n, sp_e, dx, dy, tx, ty, dt)
                d_old = math.hypot(sp_n - tx, sp_e - ty)
                if (math.hypot(nn, ne) <= GEOFENCE + 1e-9
                        and math.hypot(nn - tx, ne - ty) > d_old):
                    sp_n, sp_e = nn, ne
        trace.append((t, REF[0] + sp_e, REF[1] + sp_n, state))
    return trace


def _slew_step(sp_n, sp_e, dx, dy, tx, ty, dt):
    ex, ey = dx - sp_n, dy - sp_e
    dist = math.hypot(ex, ey)
    step = SLEW * min(dt, MAX_TICK_DT)
    new = (dx, dy) if dist <= step else (sp_n + ex / dist * step, sp_e + ey / dist * step)
    if math.hypot(new[0], new[1]) > GEOFENCE + 1e-9:
        return sp_n, sp_e
    d_new = math.hypot(new[0] - tx, new[1] - ty)
    d_old = math.hypot(sp_n - tx, sp_e - ty)
    if d_new < MIN_DIST and d_new < d_old:
        return sp_n, sp_e
    return new


def r4_check(mask=None, shifts=R4_SHIFTS_S, hold_retreat=True, min_clear=R4_MIN_CLEAR_M):
    """R4: with the real B7c accept mask shifted by ``shifts``, the predicted UAV stays
    >= min_clear from A, B and C at every tick after engage."""
    mask = load_accept_mask() if mask is None else mask
    per_shift = {}
    for sh in shifts:
        trace = predict_uav_masked(mask, sh, hold_retreat=hold_retreat)
        mins = {}
        for name in ("person_a", "person_b", "person_c"):
            best = (1e9, 0.0)
            for t, ux, uy, st in trace:
                if t < ENGAGE_START_S:
                    continue
                px, py = pos(name, t)
                d = math.hypot(px - ux, py - uy)
                if d < best[0]:
                    best = (d, t)
            mins[name] = (round(best[0], 2), round(best[1], 1))
        per_shift[sh] = mins
    worst = {nm: min(per_shift[sh][nm] for sh in shifts) for nm in ("person_a", "person_b", "person_c")}
    ok = all(v[0] >= min_clear for v in worst.values())
    return {"worst_m_t": worst, "per_shift": per_shift, "threshold_m": min_clear,
            "r4_ok": ok}


def report(min_clear=3.0, max_slow_speed=0.38):
    details = []
    trace = predict_uav_trace(details=details)
    r1 = yaw_margin_check(details)
    r2 = geofence_clamp_check(details)
    path = [(t, ux, uy) for t, ux, uy, _ in trace]
    worst = {}
    for name in ("person_b", "person_c"):
        best = (1e9, 0.0)
        for t, ux, uy in path:
            px, py = pos(name, t)
            d = math.hypot(px - ux, py - uy)
            if d < best[0]:
                best = (d, t)
        worst[name] = best
    a_dist = [(math.hypot(pos("person_a", t)[0] - ux, pos("person_a", t)[1] - uy), t)
              for t, ux, uy in path]
    a_min = min(a_dist)
    a_fol = [(math.hypot(pos("person_a", t)[0] - ux, pos("person_a", t)[1] - uy), t)
             for t, ux, uy, fol in trace if fol]
    a_fol_min = min(a_fol) if a_fol else a_min
    # Crossing check: closest approach of B / C to A on spline.
    cross = {}
    for name in ("person_b", "person_c"):
        cross[name] = min(
            (math.hypot(pos(name, t)[0] - pos("person_a", t)[0],
                        pos(name, t)[1] - pos("person_a", t)[1]), t)
            for t in [i * 0.1 for i in range(int(STOP_TIME_S / 0.1) + 1)]
        )

    # Analytical spline speed check on fine grid (100 Hz).
    slow_max_v, slow_max_t = 0.0, 0.0
    fast_max_v = 0.0
    n_fine = int(STOP_TIME_S * 100)
    for k in range(n_fine + 1):
        t = k * 0.01
        v = speed("person_a", t)
        if FAST_WINDOW[0] <= t <= FAST_WINDOW[1]:
            fast_max_v = max(fast_max_v, v)
        else:
            if v > slow_max_v:
                slow_max_v, slow_max_t = v, t

    a_ref_max = max(math.hypot(pos("person_a", t)[0] - REF[0], pos("person_a", t)[1] - REF[1])
                    for t in [k * 0.1 for k in range(int(STOP_TIME_S / 0.1) + 1)])
    uav_ref_max = max(math.hypot(ux - REF[0], uy - REF[1]) for _, ux, uy in path)
    rtl = rtl_f4_clearance(trace, min_disp=2.0, min_clear=min_clear)
    b_c_ok = all(v[0] >= min_clear for v in worst.values())
    r4 = r4_check(min_clear=min_clear) if R4_MASK.exists() else None
    d9_ok = slow_max_v <= max_slow_speed
    out = {
        "uav_clearance_to_B_C_min_m": {k: round(v[0], 2) for k, v in worst.items()},
        "uav_clearance_time_s": {k: round(v[1], 1) for k, v in worst.items()},
        "uav_min_distance_to_A_m": round(a_min[0], 2),
        "uav_min_distance_to_A_following_m": round(a_fol_min[0], 2),
        "closest_approach_to_A_m": {k: (round(v[0], 2), round(v[1], 1)) for k, v in cross.items()},
        "A_speed_outside_fast_segment_max_mps": round(slow_max_v, 4),
        "A_speed_outside_fast_segment_peak_time_s": round(slow_max_t, 2),
        "A_fast_segment_speed_mps": round(fast_max_v, 3),
        "A_max_distance_from_reference_m": round(a_ref_max, 2),
        "uav_max_distance_from_reference_m": round(uav_ref_max, 2),
        "uav_final_enu": [round(path[-1][1], 2), round(path[-1][2], 2)],
        "d9_spline_speed_ok": d9_ok,
        "rtl_f4": rtl,
        "r1_yaw_margin": r1,
        "r2_geofence": r2,
        "r4_hold_retreat": ({"worst_m_t": r4["worst_m_t"], "r4_ok": r4["r4_ok"]} if r4 else "mask missing"),
        # R2 is report-only (design.md 13.3): A standing at (0, 10) puts the standoff point
        # on the 8 m fence, and R1 already scores the yaw margin with that clamp applied.
        "clearance_ok": b_c_ok and d9_ok and rtl["rtl_f4_ok"] and r1["r1_yaw_margin_ok"]
                        and bool(r4 and r4["r4_ok"]),
    }
    return out, path


ACTOR_TEMPLATE = """    <actor name="{name}">
      <skin>
        <filename>model://tracking_3_people_test/meshes/{name}.dae</filename>
        <scale>1.0</scale>
      </skin>
      <animation name="walking">
        <filename>model://tracking_3_people_test/meshes/{name}.dae</filename>
        <scale>1.0</scale>
        <interpolate_x>false</interpolate_x>
      </animation>
      <script>
        <loop>true</loop>
        <delay_start>0.0</delay_start>
        <auto_start>true</auto_start>
        <trajectory id="0" type="walking" tension="0.25">
{waypoints}
        </trajectory>
      </script>
    </actor>
"""


def actor_xml(name):
    wp = TRAJ[name]
    lines = []
    # Fixed yaw=0.0 (matching target_reacquisition_test.sdf) prevents Gazebo from
    # snapping the actor mesh 90 deg while stationary between orthogonal segments.
    yaw = 0.0
    for t, x, y in wp:
        lines.append(
            f"          <waypoint>\n            <time>{t:.1f}</time>\n"
            f"            <pose>{x:.3f} {y:.3f} {Z:.3f} 0 0 {yaw:.4f}</pose>\n          </waypoint>")
    return ACTOR_TEMPLATE.format(name=name, waypoints="\n".join(lines))


def write_world(path, template):
    text = Path(template).read_text(encoding="utf-8")
    head = text[:text.index('    <actor name="person_a">')]
    tail = text[text.index("    <include>"):]
    head = head.replace('world name="target_reacquisition_test"', 'world name="b7_follow_test"')
    body = "".join(actor_xml(n) for n in ("person_a", "person_b", "person_c"))
    Path(path).write_text(head + body + tail, encoding="utf-8")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--write-world")
    ap.add_argument("--template", default="simulation/worlds/target_reacquisition_test.sdf")
    ap.add_argument("--csv")
    args = ap.parse_args()
    out, path = report()
    for k, v in out.items():
        print(f"{k}: {v}")
    if args.csv:
        stride = max(1, int(round(1.0 / (path[1][0] - path[0][0])))) if len(path) > 1 else 1
        with open(args.csv, "w", encoding="utf-8") as f:
            f.write("t,uav_x,uav_y,a_x,a_y,b_x,b_y,c_x,c_y\n")
            for t, ux, uy in path[::stride]:
                f.write(",".join(f"{v:.3f}" for v in (
                    t, ux, uy, *pos("person_a", t), *pos("person_b", t), *pos("person_c", t))) + "\n")
    if args.write_world:
        write_world(args.write_world, args.template)
        print(f"wrote {args.write_world}")
    return 0 if out["clearance_ok"] else 1


if __name__ == "__main__":
    sys.exit(main())
