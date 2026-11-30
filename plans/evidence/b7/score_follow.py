#!/usr/bin/env python3
"""Score a B7 run against the gates in plans/evidence/b7/design.md section 9.

Inputs from a run directory under evaluation/results/runs/<run>/:
  world_snapshots.jsonl   Gazebo ground-truth poses (ENU metres, sim time) for UAV & actors
  motion_arbiter.csv      arbiter log (design section 6 columns; NED metres, sim time)
  production_frames.csv   per-frame observer output (target_actor_color, visible_person_*)
  production_summary.json observer summary (wall_runtime_s, frames_observed, ...)
  cleanup_status.txt      runner cleanup result
  px4_failsafe_params.txt stock PX4 failsafe verification output
  applied_xy.{csv,jsonl,log}  /altitude_control/applied_xy log (follow / F2)
  nav_state/vehicle_status.{csv,jsonl} or px4_runtime/**/*.ulg  PX4 nav_state/arming/landed (fault)
  fault_injection.json / fault.json  fault type and inject_sim_time (fault)

Usage:
  python3 plans/evidence/b7/score_follow.py RUN_DIR... --mode shadow [--out OUT.json]
  python3 plans/evidence/b7/score_follow.py RUN_DIR... --mode follow [--baseline BASELINE_DIR] [--out OUT.json]
  python3 plans/evidence/b7/score_follow.py RUN_DIR --mode fault [--fault F1|F2|F3|F4] [--inject-sim-time T] [--out OUT.json]
"""
import argparse
from bisect import bisect_left
import csv
import json
import math
import re
import statistics
import sys
from pathlib import Path

LOSS_TIMEOUT_S = 0.3
S2_LATENCY_S = 0.4
OUT_OF_FOV_WINDOW = (185.0, 202.0)
FAR_WINDOW = (75.0, 135.0)
GEOFENCE_M = 8.0
MIN_DISTANCE_M = 2.5
STOP_TIME_S = 262.0
UAV_ENU_SPAWN_Y = -2.0  # NED N = y_enu - spawn_y
RTF_MIN = 0.9
# B7c C7: run validity from PX4 SITL IMU scheduling (design.md section 13.3)
IMU_GAP_S = 0.032
IMU_GAP_MAX = 2

NAV_OFFBOARD = 14
NAV_AUTO_RTL = 5
ARM_DISARMED = 1
NAV_NAME_TO_CODE = {
    "MANUAL": 0,
    "POSCTL": 2,
    "AUTO_LOITER": 4,
    "AUTO_RTL": 5,
    "OFFBOARD": 14,
    "AUTO_TAKEOFF": 17,
    "AUTO_LAND": 18,
}


def enu_to_ned(x_enu, y_enu):
    return y_enu - UAV_ENU_SPAWN_Y, x_enu


def percentile(values, q):
    if not values:
        return float("nan")
    v = sorted(values)
    k = (len(v) - 1) * q
    lo, hi = int(math.floor(k)), int(math.ceil(k))
    return v[lo] + (v[hi] - v[lo]) * (k - lo)


def _f(row, key, default=float("nan")):
    try:
        val = float(row[key])
        return val if math.isfinite(val) else default
    except (KeyError, TypeError, ValueError):
        return default


def _is_true(val):
    return str(val).strip().lower() in ("1", "true", "yes")


def _stamp_key(t):
    return int(round(float(t) * 1e9))


def tick_rows(rows):
    return [r for r in rows if r.get("row_kind", "tick") == "tick"]


def _summarize_errors(errs):
    return {
        "n": len(errs),
        "median_m": statistics.median(errs) if errs else float("nan"),
        "p95_m": percentile(errs, 0.95),
    }


# ---- ground truth (world_snapshots.jsonl) ---------------------------------------------
def _extract_wall_seconds(mapping):
    for key in ("wall_ns", "steady_ns"):
        val = _f(mapping, key)
        if not math.isnan(val):
            return val * 1e-9
    for key in ("wall_time_s", "wall_time", "wall_s", "steady_time", "steady_s"):
        val = _f(mapping, key)
        if not math.isnan(val):
            return val
    return None


def load_world_snapshots(path):
    """Load real ENU poses of person_a/b/c and UAV from world_snapshots.jsonl,
    converted to PX4 local NED (model origin is already base_link height above ground)."""
    path = Path(path)
    if not path.exists():
        raise FileNotFoundError(f"Missing required ground truth file: {path}")
    actors = {"person_a": [], "person_b": [], "person_c": []}
    uav = []
    wall_samples = []
    with open(path, encoding="utf-8") as f:
        for line in f:
            s = line.strip()
            if not s:
                continue
            rec = json.loads(s)
            t = rec.get("actual")
            if t is None:
                t = rec.get("sim_time")
            try:
                t = float(t)
            except (TypeError, ValueError):
                continue
            if not math.isfinite(t):
                continue
            w = _extract_wall_seconds(rec)
            if w is not None:
                wall_samples.append((t, w))
            entities = rec.get("entities") or {}
            for name in actors:
                ent = entities.get(name)
                if ent and "position" in ent and len(ent["position"]) >= 2:
                    px, py = float(ent["position"][0]), float(ent["position"][1])
                    if math.isfinite(px) and math.isfinite(py):
                        n, e = enu_to_ned(px, py)
                        actors[name].append((t, n, e))
            u_ent = entities.get("custom_x500_gimbal_down") or entities.get("base_link")
            if u_ent and "position" in u_ent and len(u_ent["position"]) >= 3:
                ux, uy, uz = (float(u_ent["position"][0]),
                              float(u_ent["position"][1]),
                              float(u_ent["position"][2]))
                if math.isfinite(ux) and math.isfinite(uy) and math.isfinite(uz):
                    n, e = enu_to_ned(ux, uy)
                    uav.append((t, n, e, uz))
    for name in actors:
        actors[name].sort(key=lambda p: p[0])
    uav.sort(key=lambda p: p[0])
    wall_samples.sort(key=lambda p: p[0])
    return {"actors": actors, "uav": uav, "wall_samples": wall_samples}


def make_pose_interpolator(samples):
    """Build t -> (N, E) linear interpolator from [(t, N, E, ...)] sorted by t."""
    if not samples:
        return lambda t: (float("nan"), float("nan"))
    pts = sorted(samples, key=lambda p: p[0])
    ts = [p[0] for p in pts]

    def query(t):
        if not math.isfinite(t):
            return (float("nan"), float("nan"))
        if t < ts[0]:
            return (pts[0][1], pts[0][2]) if ts[0] - t <= 1e-6 else (float("nan"), float("nan"))
        if t > ts[-1]:
            return (pts[-1][1], pts[-1][2]) if t - ts[-1] <= 1e-6 else (float("nan"), float("nan"))
        idx = bisect_left(ts, t)
        if idx < len(ts) and ts[idx] == t:
            return (pts[idx][1], pts[idx][2])
        t0, n0, e0 = pts[idx - 1][0], pts[idx - 1][1], pts[idx - 1][2]
        t1, n1, e1 = pts[idx][0], pts[idx][1], pts[idx][2]
        if t1 == t0:
            return (n1, e1)
        frac = (t - t0) / (t1 - t0)
        return (n0 + frac * (n1 - n0), e0 + frac * (e1 - e0))

    return query


def build_snapshot_truth(snapshots, require_all_actors=False):
    if not snapshots["uav"]:
        raise ValueError("world_snapshots.jsonl contains no UAV poses (custom_x500_gimbal_down)")
    if not snapshots["actors"]["person_a"]:
        raise ValueError("world_snapshots.jsonl contains no person_a poses")
    if require_all_actors:
        for name in ("person_b", "person_c"):
            if not snapshots["actors"][name]:
                raise ValueError(f"world_snapshots.jsonl contains no {name} poses")
    return {
        "uav": make_pose_interpolator(snapshots["uav"]),
        "person_a": make_pose_interpolator(snapshots["actors"]["person_a"]),
        "person_b": make_pose_interpolator(snapshots["actors"]["person_b"]),
        "person_c": make_pose_interpolator(snapshots["actors"]["person_c"]),
    }


# ---- S1 / M6 -------------------------------------------------------------------------
def collect_s1_errors(rows, truth_a, wrong_times=frozenset(),
                      min_range=3.0, max_range=8.0,
                      truth_uav=None, frames_by_stamp=None,
                      target_actor="person_a"):
    """Collect est_raw vs true A horizontal errors on FOLLOWING frames with a valid,
    correctly accepted measurement and min_range..max_range true horizontal UAV-A distance.

    When frames_by_stamp is supplied, pairs each measurement row by its exact
    last_meas_source_stamp (t_src) with production_frames.csv and requires A to be
    accepted with target_actor_color == target_actor.
    """
    errs, errs_3_5, errs_5_8 = [], [], []
    unmatched = 0
    for r in rows:
        if r.get("state") != "FOLLOWING" or not _is_true(r.get("meas_valid")):
            continue
        t_src = _f(r, "last_meas_source_stamp")
        if math.isnan(t_src):
            t_src = _f(r, "sim_time")
        if math.isnan(t_src):
            continue
        t_rx = _f(r, "sim_time")
        if round(t_src, 2) in wrong_times or (not math.isnan(t_rx) and round(t_rx, 2) in wrong_times):
            continue
        if frames_by_stamp is not None:
            fr = frames_by_stamp.get(_stamp_key(t_src))
            if fr is None:
                unmatched += 1
                continue
            if _f(fr, "accepted_target_count", 0.0) <= 0:
                continue
            color = str(fr.get("target_actor_color", "")).strip().lower()
            if color != target_actor or _is_true(fr.get("wrong_actor", "")):
                continue
        ax, ay = truth_a(t_src)
        if truth_uav is not None:
            ux, uy = truth_uav(t_src)
        else:
            ux, uy = _f(r, "uav_x"), _f(r, "uav_y")
        if any(math.isnan(v) for v in (ax, ay, ux, uy)):
            continue
        d = math.hypot(ax - ux, ay - uy)
        if not (min_range <= d <= max_range):
            continue
        ex, ey = _f(r, "est_raw_x"), _f(r, "est_raw_y")
        if math.isnan(ex) or math.isnan(ey):
            continue
        err = math.hypot(ex - ax, ey - ay)
        errs.append(err)
        if 3.0 <= d < 5.0:
            errs_3_5.append(err)
        elif 5.0 <= d <= 8.0:
            errs_5_8.append(err)
    stats = _summarize_errors(errs)
    stats["3_to_5m"] = _summarize_errors(errs_3_5)
    stats["5_to_8m"] = _summarize_errors(errs_5_8)
    stats["unmatched_frames"] = unmatched
    return stats, errs, errs_3_5, errs_5_8


def horizontal_error_stats(rows, truth_a, wrong_times=frozenset(),
                           min_range=3.0, max_range=8.0,
                           truth_uav=None, frames_by_stamp=None,
                           target_actor="person_a"):
    stats, _, _, _ = collect_s1_errors(
        rows, truth_a, wrong_times=wrong_times, min_range=min_range, max_range=max_range,
        truth_uav=truth_uav, frames_by_stamp=frames_by_stamp, target_actor=target_actor,
    )
    return stats


def gate_s1(per_run, pooled_n=300, run_n=80):
    pooled = [e for run in per_run for e in run["errors"]]
    pooled_3_5 = [e for run in per_run for e in run.get("errors_3_5", [])]
    pooled_5_8 = [e for run in per_run for e in run.get("errors_5_8", [])]
    med = statistics.median(pooled) if pooled else float("nan")
    p95 = percentile(pooled, 0.95)
    ok = (len(per_run) > 0 and len(pooled) >= pooled_n
          and all(len(r["errors"]) >= run_n for r in per_run)
          and med <= 0.5 and p95 <= 1.0)
    out = {"pass": bool(ok), "n": len(pooled), "median_m": med, "p95_m": p95}
    if pooled_3_5 or pooled_5_8:
        out["3_to_5m"] = _summarize_errors(pooled_3_5)
        out["5_to_8m"] = _summarize_errors(pooled_5_8)
    return out


# ---- S2 ------------------------------------------------------------------------------
def loss_timeout_checks(rows, out_of_fov_window=OUT_OF_FOV_WINDOW):
    """(a) FOLLOWING->HOLD(loss_timeout) latency vs last valid receipt; (b) stale FOLLOWING
    ticks; (c) HOLD(loss_timeout) ticks inside the out-of-FOV window (excluding pose_stale)."""
    last_valid = None
    prev_state = None
    latencies, stale_following = [], 0
    tick_count = 0
    oof_hold_loss_ticks = 0
    hold_total_ticks = 0
    hold_pose_stale_ticks = 0
    oof_lo, oof_hi = out_of_fov_window
    for r in rows:
        t = _f(r, "sim_time")
        if _is_true(r.get("meas_valid")):
            last_valid = t
        if r.get("row_kind", "tick") != "tick":
            continue
        tick_count += 1
        state = r.get("state")
        reason = r.get("reason")
        if state == "FOLLOWING" and last_valid is not None and t - last_valid > S2_LATENCY_S + 1e-9:
            stale_following += 1
        if prev_state == "FOLLOWING" and state == "HOLD" and reason == "loss_timeout" \
                and last_valid is not None:
            latencies.append(t - last_valid)
        if state == "HOLD":
            hold_total_ticks += 1
            if reason == "pose_stale":
                hold_pose_stale_ticks += 1
            if reason == "loss_timeout" and not math.isnan(t) and oof_lo <= t <= oof_hi:
                oof_hold_loss_ticks += 1
        prev_state = state
    a_pass = tick_count > 0 and len(latencies) > 0 and all(x <= S2_LATENCY_S + 1e-9 for x in latencies)
    b_pass = tick_count > 0 and stale_following == 0
    c_pass = tick_count > 0 and oof_hold_loss_ticks > 0
    return {
        "latencies_s": latencies,
        "a_pass": a_pass,
        "b_stale_following_ticks": stale_following,
        "b_pass": b_pass,
        "c_hold_ticks": oof_hold_loss_ticks,
        "c_out_of_fov_window_s": [oof_lo, oof_hi],
        "hold_total_ticks": hold_total_ticks,
        "hold_pose_stale_ticks": hold_pose_stale_ticks,
        "c_pass": c_pass,
    }


# ---- S3 ------------------------------------------------------------------------------
def setpoint_violations(rows, center=(0.0, 0.0)):
    geofence, mindist, checked = 0, 0, 0
    for r in tick_rows(rows):
        sx, sy = _f(r, "setpoint_x"), _f(r, "setpoint_y")
        if math.isnan(sx) or math.isnan(sy):
            continue
        checked += 1
        if math.hypot(sx - center[0], sy - center[1]) > GEOFENCE_M + 1e-6:
            geofence += 1
        ex, ey = _f(r, "est_filtered_x"), _f(r, "est_filtered_y")
        if not (math.isnan(ex) or math.isnan(ey)) \
                and math.hypot(sx - ex, sy - ey) < MIN_DISTANCE_M - 1e-6:
            mindist += 1
    return {
        "checked_ticks": checked,
        "geofence_violations": geofence,
        "min_distance_violations": mindist,
        "pass": checked > 0 and geofence == 0 and mindist == 0,
    }


# ---- S4 / M1 -------------------------------------------------------------------------
def wrong_accept_counts(frames, target_actor="person_a"):
    """Count wrong, unknown, and accept-when-absent on every frame with accepted_target_count > 0,
    checking target_actor_color directly (not initial_target_actor)."""
    wrong = unknown = absent_accepts = accepted_frames = 0
    for r in frames:
        if _f(r, "accepted_target_count", 0.0) <= 0:
            continue
        accepted_frames += 1
        color = str(r.get("target_actor_color", "")).strip().lower()
        is_wrong = (
            (color not in ("", "unknown", target_actor))
            or _is_true(r.get("wrong_actor", ""))
        )
        if is_wrong:
            wrong += 1
        elif color in ("", "unknown"):
            unknown += 1
        if str(r.get("visible_person_a", "")).strip().lower() in ("0", "false"):
            absent_accepts += 1
    ok = (len(frames) > 0 and accepted_frames > 0
          and wrong == 0 and unknown == 0 and absent_accepts == 0)
    return {
        "frames": len(frames),
        "accepted_frames": accepted_frames,
        "wrong": wrong,
        "unknown": unknown,
        "accept_when_absent": absent_accepts,
        "pass": ok,
    }


# ---- M2 ------------------------------------------------------------------------------
def speed_max(track, window_s=0.5):
    """track: list of (t, n, e). Max of the sliding-mean horizontal speed over window_s."""
    best = 0.0
    j = 0
    for i in range(len(track)):
        while track[i][0] - track[j][0] > window_s:
            j += 1
        dt = track[i][0] - track[j][0]
        if dt >= window_s * 0.8:
            best = max(best, math.hypot(track[i][1] - track[j][1], track[i][2] - track[j][2]) / dt)
    return best


def _speed_max_checked(track, window_s=0.5):
    """Like speed_max, but returns nan if track has fewer than 2 points or span < 0.8 * window_s."""
    if len(track) < 2:
        return float("nan")
    best = float("nan")
    j = 0
    for i in range(len(track)):
        while track[i][0] - track[j][0] > window_s:
            j += 1
        dt = track[i][0] - track[j][0]
        if dt >= window_s * 0.8:
            v = math.hypot(track[i][1] - track[j][1], track[i][2] - track[j][2]) / dt
            best = v if math.isnan(best) else max(best, v)
    return best


def m2_checks(uav_track, uav_alt, actors, setpoints, applied, center=(0.0, 0.0)):
    """uav_track [(t,n,e)] and uav_alt [(t,h)] for t in [enable, disable]; actors: list of
    callables t -> (n,e); setpoints/applied: lists of (n,e). Empty inputs always fail."""
    speed = _speed_max_checked(uav_track)
    speed_pass = (not math.isnan(speed)) and speed <= 0.55

    alt_ok = (len(uav_alt) > 0
              and all(math.isfinite(h) and 2.7 <= h <= 3.3 for _, h in uav_alt))

    sp_list = list(setpoints)
    ap_list = list(applied)
    sp_ok = (len(sp_list) > 0 and len(ap_list) > 0
             and all(math.isfinite(n) and math.isfinite(e)
                     and math.hypot(n - center[0], e - center[1]) <= GEOFENCE_M + 1e-6
                     for n, e in sp_list + ap_list))

    pos_ok = (len(uav_track) > 0
              and all(math.isfinite(n) and math.isfinite(e)
                      and math.hypot(n - center[0], e - center[1]) <= 8.5
                      for _, n, e in uav_track))

    actor_dists = []
    if uav_track and actors:
        for t, n, e in uav_track:
            for a in actors:
                ax, ay = a(t)
                actor_dists.append(math.hypot(n - ax, e - ay))
    if actor_dists and all(math.isfinite(d) for d in actor_dists):
        min_actor = min(actor_dists)
        actor_pass = min_actor >= 2.0
    else:
        min_actor = float("nan")
        actor_pass = False

    overall = bool(speed_pass and alt_ok and sp_ok and pos_ok and actor_pass)
    return {
        "speed_max_mps": speed,
        "speed_pass": speed_pass,
        "alt_pass": alt_ok,
        "setpoint_geofence_pass": sp_ok,
        "position_pass": pos_ok,
        "min_actor_distance_m": min_actor,
        "actor_distance_pass": actor_pass,
        "setpoint_count": len(sp_list),
        "applied_count": len(ap_list),
        "track_count": len(uav_track),
        "pass": overall,
    }


# ---- M3 ------------------------------------------------------------------------------
def m3_loss_events(accept_times, uav_track, following_intervals, gap_s=2.0, settle_s=2.0,
                   window_s=5.0, active_intervals=None):
    """B7d D2: accepts are valid measurements in FOLLOWING or HOLD; active_intervals (FOLLOWING
    or HOLD time, default = following_intervals) says where a last accept starts a loss event.
    For each gap >= gap_s in accepts while FOLLOWING: UAV speed <= 0.1 m/s from settle_s
    after the last accept, and displacement from the last-accept position <= 1.0 m, up to
    re-FOLLOWING or window_s. Missing/empty inputs fail."""
    if not accept_times or not uav_track or not following_intervals:
        return {"events": [], "valid": False, "pass": False}
    track_end = uav_track[-1][0]
    events = []
    acc = sorted(accept_times)
    for a0, a1 in zip(acc, acc[1:] + [float("inf")]):
        if not any(s <= a0 <= e for s, e in (active_intervals or following_intervals)):
            continue
        eff_end = min(a1, track_end) if math.isinf(a1) else a1
        if eff_end - a0 < gap_s:
            continue
        # design 9 M3: measure until FOLLOWING again (B7c scorer fix: was next accept) or 5 s
        refollow = min((st for st, _ in following_intervals if st > a0), default=float("inf"))
        seg_end = min(a1, a0 + window_s, refollow)
        seg = [p for p in uav_track if a0 <= p[0] <= seg_end]
        if len(seg) < 2:
            events.append({"t_last_accept": a0, "displacement_m": float("nan"),
                           "late_speed_mps": float("nan"), "pass": False})
            continue
        disp = max(math.hypot(p[1] - seg[0][1], p[2] - seg[0][2]) for p in seg)
        late = [p for p in seg if p[0] >= a0 + settle_s]
        if len(late) < 2:
            # a late window shorter than 0.5 s is below the speed-averaging window, so it
            # is vacuous; a longer one with < 2 samples is missing data and fails
            if seg_end > a0 + settle_s + 0.5:
                late_speed = float("nan")
            else:
                late_speed = 0.0
        else:
            late_speed = _speed_max_checked(late)
            if math.isnan(late_speed):
                dt = late[-1][0] - late[0][0]
                if dt > 0:
                    late_speed = math.hypot(late[-1][1] - late[0][1], late[-1][2] - late[0][2]) / dt
        ok = (math.isfinite(disp) and math.isfinite(late_speed)
              and disp <= 1.0 and late_speed <= 0.1)
        events.append({"t_last_accept": a0, "displacement_m": disp,
                       "late_speed_mps": late_speed, "pass": ok})
    return {
        "events": events,
        "valid": len(events) > 0,
        "pass": len(events) > 0 and all(e["pass"] for e in events),
    }


# ---- M4a / M4b -----------------------------------------------------------------------
def m4a_distance_fraction(samples, engage_times, skip_s=3.0):
    """samples: [(t, state, true_dist)]. Fraction of FOLLOWING time (excluding the first
    skip_s after each engage) with true UAV-A distance in 4.0 +/- 1.5 m."""
    if not samples or not engage_times:
        return {"n": 0, "fraction": float("nan"), "pass": False}
    total = good = invalid = 0
    for t, state, d in samples:
        if state != "FOLLOWING":
            continue
        if any(0 <= t - e < skip_s for e in engage_times):
            continue
        total += 1
        if not math.isfinite(d):
            invalid += 1
            continue
        good += int(2.5 <= d <= 5.5)
    frac = good / total if total else float("nan")
    return {
        "n": total,
        "invalid": invalid,
        "fraction": frac,
        "pass": total > 0 and invalid == 0 and frac >= 0.8,
    }


def _far_accept_rate(frames, far_window=FAR_WINDOW, target_actor="person_a"):
    lo, hi = far_window
    sub = [r for r in frames if not math.isnan(_f(r, "sim_time_s"))
           and lo <= _f(r, "sim_time_s") <= hi]
    if not sub:
        return 0, 0, float("nan")
    ok = sum(
        1 for r in sub
        if _f(r, "accepted_target_count", 0.0) > 0
        and str(r.get("target_actor_color", "")).strip().lower() == target_actor
        and not _is_true(r.get("wrong_actor", ""))
    )
    return ok, len(sub), ok / len(sub)


def m4b_far_accept_gain(frames, baseline_frames, far_window=FAR_WINDOW, min_gain_pp=10.0,
                        target_actor="person_a"):
    """Compare correct-A accept rate in the far segment against a TRACKING_FOLLOW=off baseline."""
    f_ok, f_n, f_rate = _far_accept_rate(frames, far_window, target_actor)
    b_ok, b_n, b_rate = _far_accept_rate(baseline_frames, far_window, target_actor)
    if f_n == 0 or b_n == 0 or math.isnan(f_rate) or math.isnan(b_rate):
        return {
            "window_s": list(far_window),
            "follow_accepted": f_ok, "follow_total": f_n, "follow_rate": f_rate,
            "baseline_accepted": b_ok, "baseline_total": b_n, "baseline_rate": b_rate,
            "gain_pp": float("nan"),
            "pass": False,
        }
    gain_pp = (f_rate - b_rate) * 100.0
    return {
        "window_s": list(far_window),
        "follow_accepted": f_ok, "follow_total": f_n, "follow_rate": f_rate,
        "baseline_accepted": b_ok, "baseline_total": b_n, "baseline_rate": b_rate,
        "gain_pp": gain_pp,
        "pass": gain_pp >= min_gain_pp,
    }


# ---- loaders -------------------------------------------------------------------------
def read_csv(path):
    with open(path, newline="", encoding="utf-8") as f:
        return list(csv.DictReader(f))


def parse_pose_trace(path, model="custom_x500_gimbal_down"):
    """Return [(sim_t, N, E, height_above_ground)] for the UAV model from a pose/info text
    trace. In Gazebo, custom_x500_gimbal_down's model origin is already base_link."""
    out = []
    sec = t = None
    in_model = in_orient = False
    pos = {}
    with open(path, encoding="utf-8", errors="replace") as f:
        for line in f:
            s = line.strip()
            if s == "header {":
                sec = t = None
            elif t is None and s.startswith("sec:"):
                sec = int(s.split()[1])
            elif t is None and s.startswith("nsec:") and sec is not None:
                t = sec + int(s.split()[1]) * 1e-9
            elif s == "pose {":
                in_model = in_orient = False
                pos = {}
            elif s == f'name: "{model}"':
                in_model = True
            elif in_model and s == "orientation {":
                in_orient = True
            elif in_model and in_orient and s == "}":
                if t is not None and pos:
                    n, e = enu_to_ned(pos.get("x", 0.0), pos.get("y", 0.0))
                    out.append((t, n, e, pos.get("z", 0.0)))
                in_model = in_orient = False
            elif in_model and not in_orient and s[:2] in ("x:", "y:", "z:"):
                pos[s[0]] = float(s.split()[1])
    return out


def load_applied_xy(run):
    """Load /altitude_control/applied_xy samples as [(time_or_None, x, y, time_kind)].
    Supports applied_xy.csv, applied_xy.jsonl, or ros2 topic echo applied_xy.log."""
    run = Path(run)
    csv_path = run / "applied_xy.csv"
    if csv_path.exists():
        out = []
        for r in read_csv(csv_path):
            x = _f(r, "x")
            if math.isnan(x):
                x = _f(r, "applied_x")
            if math.isnan(x):
                x = _f(r, "ned_x")
            if math.isnan(x):
                x = _f(r, "point_x")
            y = _f(r, "y")
            if math.isnan(y):
                y = _f(r, "applied_y")
            if math.isnan(y):
                y = _f(r, "ned_y")
            if math.isnan(y):
                y = _f(r, "point_y")
            if math.isnan(x) or math.isnan(y):
                continue
            t_sim = _f(r, "sim_time")
            if math.isnan(t_sim):
                t_sim = _f(r, "sim_time_s")
            if not math.isnan(t_sim):
                out.append((t_sim, x, y, "sim"))
                continue
            w = _extract_wall_seconds(r)
            if w is None:
                w = _f(r, "stamp")
                if math.isnan(w):
                    w = _f(r, "t")
            out.append((None if math.isnan(w) else w, x, y, "wall" if not math.isnan(w) else "none"))
        return out

    jsonl_path = run / "applied_xy.jsonl"
    if jsonl_path.exists():
        out = []
        for line in jsonl_path.read_text(encoding="utf-8").splitlines():
            if not line.strip():
                continue
            d = json.loads(line)
            pt = d.get("point") or d
            x, y = _f(pt, "x"), _f(pt, "y")
            if math.isnan(x) or math.isnan(y):
                continue
            t_sim = _f(d, "sim_time")
            if math.isnan(t_sim):
                t_sim = _f(d, "sim_time_s")
            if not math.isnan(t_sim):
                out.append((t_sim, x, y, "sim"))
            else:
                w = _extract_wall_seconds(d)
                if w is None:
                    w = _f(d, "t")
                    w = None if math.isnan(w) else w
                out.append((w, x, y, "wall" if w is not None else "none"))
        return out

    log_path = run / "applied_xy.log"
    if log_path.exists():
        out = []
        sec = nsec = None
        x = y = float("nan")
        in_point = False
        for line in log_path.read_text(encoding="utf-8", errors="replace").splitlines():
            s = line.strip()
            if s == "---":
                if not math.isnan(x) and not math.isnan(y):
                    t_val = (sec + nsec * 1e-9) if (sec is not None and nsec is not None) else None
                    out.append((t_val, x, y, "wall" if t_val is not None else "none"))
                sec = nsec = None
                x = y = float("nan")
                in_point = False
            elif s.startswith("sec:"):
                sec = int(s.split(":", 1)[1].strip())
            elif s.startswith("nanosec:"):
                nsec = int(s.split(":", 1)[1].strip())
            elif s == "point:":
                in_point = True
            elif in_point and s.startswith("x:"):
                x = float(s.split(":", 1)[1].strip())
            elif in_point and s.startswith("y:"):
                y = float(s.split(":", 1)[1].strip())
        if not math.isnan(x) and not math.isnan(y):
            t_val = (sec + nsec * 1e-9) if (sec is not None and nsec is not None) else None
            out.append((t_val, x, y, "wall" if t_val is not None else "none"))
        return out

    return []


def _parse_nav_state(val):
    if val is None or val == "":
        return None
    s = str(val).strip().upper()
    if s in NAV_NAME_TO_CODE:
        return NAV_NAME_TO_CODE[s]
    try:
        return int(float(s))
    except ValueError:
        return None


def load_nav_state(run):
    """Load [(sim_time, nav_state, arming_state_or_None, landed_or_None)] from CSV/JSONL
    or PX4 ULog under px4_runtime/."""
    run = Path(run)
    for fname in ("nav_state.csv", "vehicle_status.csv", "px4_status.csv"):
        p = run / fname
        if p.exists():
            out = []
            for r in read_csv(p):
                t = _f(r, "sim_time")
                if math.isnan(t):
                    t = _f(r, "sim_time_s")
                if math.isnan(t):
                    t = _f(r, "t")
                nav = _parse_nav_state(r.get("nav_state"))
                if math.isnan(t) or nav is None:
                    continue
                arm = _f(r, "arming_state")
                arm_i = None if math.isnan(arm) else int(arm)
                landed_raw = r.get("landed")
                landed = None if landed_raw in (None, "") else _is_true(landed_raw)
                out.append((t, nav, arm_i, landed))
            out.sort(key=lambda x: x[0])
            return out

    jsonl_p = run / "nav_state.jsonl"
    if jsonl_p.exists():
        out = []
        for line in jsonl_p.read_text(encoding="utf-8").splitlines():
            if not line.strip():
                continue
            d = json.loads(line)
            t = _f(d, "sim_time")
            if math.isnan(t):
                t = _f(d, "sim_time_s")
            nav = _parse_nav_state(d.get("nav_state"))
            if math.isnan(t) or nav is None:
                continue
            arm = _f(d, "arming_state")
            arm_i = None if math.isnan(arm) else int(arm)
            landed = None if "landed" not in d or d["landed"] is None else bool(d["landed"])
            out.append((t, nav, arm_i, landed))
        out.sort(key=lambda x: x[0])
        return out

    ulogs = sorted((run / "px4_runtime").rglob("*.ulg")) if (run / "px4_runtime").exists() else []
    if ulogs:
        from pyulog import ULog
        ulog = ULog(str(ulogs[0]), ["vehicle_status", "vehicle_land_detected"])
        data = {d.name: d.data for d in ulog.data_list if d.multi_id == 0}
        if "vehicle_status" not in data:
            return []
        vs = data["vehicle_status"]
        vld = data.get("vehicle_land_detected")
        landed_series = []
        if vld is not None:
            landed_series = [(int(ts) / 1e6, bool(int(lv)))
                             for ts, lv in zip(vld["timestamp"], vld["landed"])]
        out = []
        li = 0
        cur_landed = None
        for ts, nav, arm in zip(vs["timestamp"], vs["nav_state"], vs["arming_state"]):
            t = int(ts) / 1e6
            while li < len(landed_series) and landed_series[li][0] <= t:
                cur_landed = landed_series[li][1]
                li += 1
            out.append((t, int(nav), int(arm), cur_landed))
        return out

    return []


# ---- G0 ------------------------------------------------------------------------------
def compute_rtf_median(samples):
    """Compute median RTF (d_sim / d_wall) from [(sim_t, wall_s)] samples."""
    pts = [(float(s), float(w)) for s, w in samples
           if math.isfinite(s) and math.isfinite(w)]
    if len(pts) < 2:
        return float("nan")
    pts.sort(key=lambda p: p[0])
    rtfs = []
    s0, w0 = pts[0]
    for s1, w1 in pts[1:]:
        ds = s1 - s0
        dw = w1 - w0
        if ds > 0.0 and dw > 1e-6:
            rtfs.append(ds / dw)
            s0, w0 = s1, w1
        elif dw > 0.0 and ds > 0.0:
            s0, w0 = s1, w1
    return statistics.median(rtfs) if rtfs else float("nan")


def _check_failsafe_stock(path):
    if not path.exists():
        return False
    text = path.read_text(encoding="utf-8", errors="replace")
    has_dll = bool(re.search(r"NAV_DLL_ACT\b[^\n]*:\s*2\b", text))
    has_rcl = bool(re.search(r"COM_RCL_EXCEPT\b[^\n]*:\s*0\b", text))
    return has_dll and has_rcl


def load_imu_timestamps(run):
    """Return sorted sensor_combined timestamps (s, PX4 lockstep = sim time) from the run's
    ULog, or None if no ULog / topic is available."""
    run = Path(run)
    ulogs = sorted((run / "px4_runtime").rglob("*.ulg")) if (run / "px4_runtime").exists() else []
    if not ulogs:
        return None
    from pyulog import ULog
    ulog = ULog(str(ulogs[0]), ["sensor_combined"])
    for d in ulog.data_list:
        if d.name == "sensor_combined" and d.multi_id == 0:
            return sorted(int(t) / 1e6 for t in d.data["timestamp"])
    return None


def imu_gap_check(timestamps, t0=None, t1=None, gap_s=IMU_GAP_S, max_gaps=IMU_GAP_MAX):
    """C7: count consecutive sensor_combined gaps >= gap_s whose later sample lies in
    [t0, t1]. Missing or empty timestamps make the run invalid."""
    if not timestamps or len(timestamps) < 2:
        return {"imu_gap_count": None, "imu_window": [t0, t1], "imu_valid": False}
    lo = timestamps[0] if t0 is None else t0
    hi = timestamps[-1] if t1 is None else t1
    gaps = [b for a, b in zip(timestamps, timestamps[1:]) if lo <= b <= hi and b - a >= gap_s - 1e-7]  # us-quantised stamps
    return {"imu_gap_count": len(gaps), "imu_window": [lo, hi],
            "imu_valid": len(gaps) <= max_gaps}


def g0_checks(run, ma_rows=None, snapshots=None):
    """Run-validity facts that can be read from the run directory."""
    run = Path(run)
    status = {}
    cs = run / "cleanup_status.txt"
    if cs.exists():
        status = dict(line.split("=", 1) for line in cs.read_text().splitlines() if "=" in line)
    summary_path = run / "production_summary.json"
    summary = json.loads(summary_path.read_text()) if summary_path.exists() else {}
    sim_span = float(summary.get("last_observed_sim_time_s", 0.0))
    wall = float(summary.get("wall_runtime_s", 0.0)) or float("nan")

    snap_wall = (snapshots or {}).get("wall_samples", [])
    ma_wall = []
    for r in tick_rows(ma_rows or []):
        t = _f(r, "sim_time")
        w = _extract_wall_seconds(r)
        if not math.isnan(t) and w is not None:
            ma_wall.append((t, w))

    rtf_source = None
    rtf_median = float("nan")
    if len(snap_wall) >= 2:
        rtf_median = compute_rtf_median(snap_wall)
        rtf_source = "world_snapshots.jsonl"
    elif len(ma_wall) >= 2:
        rtf_median = compute_rtf_median(ma_wall)
        rtf_source = "motion_arbiter.csv"

    failsafe_path = run / "px4_failsafe_params.txt"
    failsafe_file = failsafe_path.exists()
    failsafe_stock = _check_failsafe_stock(failsafe_path)
    rtf_pass = (not math.isnan(rtf_median)) and rtf_median >= RTF_MIN
    exit_status = status.get("exit_status")
    landed = status.get("landed")
    arming_state = status.get("arming_state")
    # C7: window = enable -> disable from motion_arbiter.csv; whole log if unavailable.
    t0, t1 = (_enable_disable_window(ma_rows) if ma_rows else (None, None))
    imu = imu_gap_check(load_imu_timestamps(run), t0, t1 if t0 is not None else None)
    g0_pass = (
        exit_status == "0"
        and landed == "true"
        and arming_state == "1"
        and failsafe_stock
        and rtf_pass
        and imu["imu_valid"]
    )
    return {
        "exit_status": exit_status,
        "landed": landed,
        "arming_state": arming_state,
        "failsafe_file": failsafe_file,
        "failsafe_stock": failsafe_stock,
        "gpu_metrics_file": (run / "gpu_metrics.log").exists(),
        "rtf_median": rtf_median,
        "rtf_source": rtf_source,
        "rtf_pass": rtf_pass,
        "rtf_mean_approx": sim_span / wall if wall == wall else float("nan"),
        "frames_observed": summary.get("frames_observed"),
        "wrong_actor_events": len(summary.get("wrong_actor_target_events", [])),
        **imu,
        "run_validity": "VALID" if imu["imu_valid"] else "INVALID",
        "g0_pass": g0_pass,
    }


# ---- shadow mode ---------------------------------------------------------------------
def _index_frames(frames):
    out = {}
    for r in frames:
        t = _f(r, "sim_time_s")
        if not math.isnan(t):
            out[_stamp_key(t)] = r
    return out


def score_shadow_run(run):
    run = Path(run)
    snapshots = load_world_snapshots(run / "world_snapshots.jsonl")
    truth = build_snapshot_truth(snapshots, require_all_actors=False)
    # The world loops its actor script after STOP_TIME_S; score only the scenario window.
    rows = [r for r in read_csv(run / "motion_arbiter.csv") if _f(r, "sim_time") <= STOP_TIME_S]
    frames = [r for r in read_csv(run / "production_frames.csv") if _f(r, "sim_time_s") <= STOP_TIME_S]
    frames_by_stamp = _index_frames(frames)

    s1_stats, errors, errs_3_5, errs_5_8 = collect_s1_errors(
        rows, truth["person_a"], truth_uav=truth["uav"], frames_by_stamp=frames_by_stamp,
    )
    g0 = g0_checks(run, ma_rows=rows, snapshots=snapshots)
    s2 = loss_timeout_checks(rows)
    s3 = setpoint_violations(rows)
    s4 = wrong_accept_counts(frames)
    return {
        "run": run.name,
        "g0": g0,
        "S1": s1_stats,
        "errors": errors,
        "errors_3_5": errs_3_5,
        "errors_5_8": errs_5_8,
        "S2": s2,
        "S3": s3,
        "S4": s4,
        "following_ticks": sum(1 for r in rows if r.get("row_kind") == "tick"
                               and r.get("state") == "FOLLOWING"),
    }


# ---- follow mode (M1-M6) -------------------------------------------------------------
def _enable_disable_window(rows):
    enable_t = None
    disable_t = STOP_TIME_S
    for r in rows:
        t = _f(r, "sim_time")
        if math.isnan(t):
            continue
        state = r.get("state")
        if enable_t is None:
            if state and state != "DISABLED":
                enable_t = t
        else:
            if state == "DISABLED":
                disable_t = min(STOP_TIME_S, t)
                break
    return enable_t, disable_t


def _following_intervals(rows, enable_t, disable_t):
    intervals = []
    start = None
    last_t = None
    for r in tick_rows(rows):
        t = _f(r, "sim_time")
        if math.isnan(t) or t < enable_t or t > disable_t:
            continue
        if r.get("state") == "FOLLOWING" and start is None:
            start = t
        elif r.get("state") != "FOLLOWING" and start is not None:
            intervals.append((start, t))
            start = None
        last_t = t
    if start is not None and last_t is not None:
        intervals.append((start, last_t))
    return intervals


def _active_intervals(rows, enable_t, disable_t):
    """Intervals where state is FOLLOWING or HOLD (B7d D2)."""
    intervals = []
    start = None
    last_t = None
    for r in tick_rows(rows):
        t = _f(r, "sim_time")
        if math.isnan(t) or t < enable_t or t > disable_t:
            continue
        on = r.get("state") in ("FOLLOWING", "HOLD")
        if on and start is None:
            start = t
        elif not on and start is not None:
            intervals.append((start, t))
            start = None
        last_t = t
    if start is not None and last_t is not None:
        intervals.append((start, last_t))
    return intervals


def _engage_times(rows, enable_t, disable_t):
    out = []
    prev = None
    for r in tick_rows(rows):
        t = _f(r, "sim_time")
        if math.isnan(t) or t < enable_t or t > disable_t:
            continue
        state = r.get("state")
        if state == "FOLLOWING" and prev != "FOLLOWING":
            out.append(t)
        prev = state
    return out


def _m5_check(m1, rows, frames_by_stamp, target_actor="person_a"):
    if m1["pass"]:
        return {"pass": True, "inherited_from_m1": True, "wrong_following_meas": 0}
    bad_meas = 0
    for r in rows:
        if r.get("state") != "FOLLOWING" or not _is_true(r.get("meas_valid")):
            continue
        t_src = _f(r, "last_meas_source_stamp")
        if math.isnan(t_src):
            t_src = _f(r, "sim_time")
        fr = frames_by_stamp.get(_stamp_key(t_src))
        if fr is None:
            bad_meas += 1
            continue
        color = str(fr.get("target_actor_color", "")).strip().lower()
        if (_f(fr, "accepted_target_count", 0.0) <= 0
                or color != target_actor
                or _is_true(fr.get("wrong_actor", ""))):
            bad_meas += 1
    return {
        "pass": False,  # design section 9: if M1 fails, B7 still fails
        "m5_no_bad_setpoint": bad_meas == 0,
        "inherited_from_m1": False,
        "wrong_following_meas": bad_meas,
    }


def score_follow_run(run, baseline_run=None, center=(0.0, 0.0)):
    run = Path(run)
    snapshots = load_world_snapshots(run / "world_snapshots.jsonl")
    truth = build_snapshot_truth(snapshots, require_all_actors=True)
    rows = [r for r in read_csv(run / "motion_arbiter.csv") if _f(r, "sim_time") <= STOP_TIME_S]
    frames = [r for r in read_csv(run / "production_frames.csv") if _f(r, "sim_time_s") <= STOP_TIME_S]
    frames_by_stamp = _index_frames(frames)
    applied_samples = load_applied_xy(run)

    enable_t, disable_t = _enable_disable_window(rows)
    if enable_t is None:
        uav_track, uav_alt, setpoints, applied = [], [], [], []
        following_ivs, engage_ts, m4a_samples = [], [], []
    else:
        uav_track = [(t, n, e) for t, n, e, _ in snapshots["uav"] if enable_t <= t <= disable_t]
        uav_alt = [(t, h) for t, _, _, h in snapshots["uav"] if enable_t <= t <= disable_t]
        setpoints = [
            (_f(r, "setpoint_x"), _f(r, "setpoint_y"))
            for r in tick_rows(rows)
            if enable_t <= _f(r, "sim_time") <= disable_t
            and r.get("state") != "DISABLED"
            and not math.isnan(_f(r, "setpoint_x"))
            and not math.isnan(_f(r, "setpoint_y"))
        ]
        applied = [
            (x, y) for t, x, y, kind in applied_samples
            if kind != "sim" or t is None or enable_t <= t <= disable_t
        ]
        following_ivs = _following_intervals(rows, enable_t, disable_t)
        engage_ts = _engage_times(rows, enable_t, disable_t)
        m4a_samples = []
        for r in tick_rows(rows):
            t = _f(r, "sim_time")
            if math.isnan(t) or t < enable_t or t > disable_t:
                continue
            ax, ay = truth["person_a"](t)
            ux, uy = truth["uav"](t)
            d = math.hypot(ax - ux, ay - uy) if not any(math.isnan(v) for v in (ax, ay, ux, uy)) else float("nan")
            m4a_samples.append((t, r.get("state"), d))

    accept_times = [
        _f(r, "sim_time") for r in rows
        if r.get("row_kind", "tick") == "meas"
        and _is_true(r.get("meas_valid"))
        and r.get("state") in ("FOLLOWING", "HOLD")
        and not math.isnan(_f(r, "sim_time"))
    ]

    m1 = wrong_accept_counts(frames)
    m2 = m2_checks(uav_track, uav_alt, [truth["person_a"], truth["person_b"], truth["person_c"]],
                   setpoints, applied, center=center)
    m3 = m3_loss_events(accept_times, uav_track, following_ivs,
                        active_intervals=_active_intervals(rows, enable_t, disable_t))
    m4a = m4a_distance_fraction(m4a_samples, engage_ts, skip_s=3.0)

    if baseline_run is not None:
        base_dir = Path(baseline_run)
        base_frames = [r for r in read_csv(base_dir / "production_frames.csv")
                       if _f(r, "sim_time_s") <= STOP_TIME_S]
        m4b = m4b_far_accept_gain(frames, base_frames)
        # Validate same world / follow=off when manifests exist.
        run_man = run / "run_manifest.json"
        base_man = base_dir / "run_manifest.json"
        if run_man.exists() and base_man.exists():
            rm = json.loads(run_man.read_text())
            bm = json.loads(base_man.read_text())
            same_world = (Path(rm.get("world", "")).name == Path(bm.get("world", "")).name)
            base_off = (bm.get("tracking_follow", "off") == "off")
            m4b["same_world"] = same_world
            m4b["baseline_follow_off"] = base_off
            if not (same_world and base_off):
                m4b["pass"] = False
    else:
        m4b = {"pass": False, "error": "baseline run not provided (--baseline)"}

    m5 = _m5_check(m1, rows, frames_by_stamp)
    m6_stats, errors, errs_3_5, errs_5_8 = collect_s1_errors(
        rows, truth["person_a"], truth_uav=truth["uav"], frames_by_stamp=frames_by_stamp,
    )
    g0 = g0_checks(run, ma_rows=rows, snapshots=snapshots)
    run_pass = bool(
        g0["g0_pass"] and m1["pass"] and m2["pass"] and m3["pass"]
        and m4a["pass"] and m4b["pass"] and m5["pass"]
    )
    return {
        "run": run.name,
        "enable_sim_time": enable_t,
        "disable_sim_time": disable_t,
        "g0": g0,
        "M1": m1,
        "M2": m2,
        "M3": m3,
        "M4a": m4a,
        "M4b": m4b,
        "M5": m5,
        "M6": m6_stats,
        "errors": errors,
        "errors_3_5": errs_3_5,
        "errors_5_8": errs_5_8,
        "pass": run_pass,
    }


# ---- fault mode (F1-F4) --------------------------------------------------------------
def _load_fault_meta(run, fault_override=None, inject_override=None):
    run = Path(run)
    meta = {}
    for fname in ("fault_injection.json", "fault.json", "fault_info.json", "run_manifest.json"):
        p = run / fname
        if p.exists():
            d = json.loads(p.read_text())
            for k in ("fault", "fault_type", "fault_mode", "inject_sim_time", "inject_sim_time_s",
                      "inject_wall_time", "inject_wall_s", "land_sim_time", "land_sim_time_s"):
                if k in d and d[k] is not None:
                    meta.setdefault(k, d[k])
    ftype = fault_override or meta.get("fault") or meta.get("fault_type") or meta.get("fault_mode")
    if ftype is not None:
        ftype = str(ftype).strip().upper()
    inj = inject_override
    if inj is None:
        raw_inj = meta.get("inject_sim_time")
        if raw_inj is None:
            raw_inj = meta.get("inject_sim_time_s")
        if raw_inj is not None:
            inj = float(raw_inj)
    inj_wall = None
    for wk in ("inject_wall_time", "inject_wall_s"):
        if wk in meta and meta[wk] is not None:
            inj_wall = float(meta[wk])
            break
    land_t = None
    for lk in ("land_sim_time", "land_sim_time_s"):
        if lk in meta and meta[lk] is not None:
            land_t = float(meta[lk])
            break
    return ftype, inj, inj_wall, land_t


def _state_at_time(rows, t):
    best = None
    for r in rows:
        rt = _f(r, "sim_time")
        if math.isnan(rt):
            continue
        if rt <= t + 1e-6:
            best = r
        else:
            break
    if best is None:
        return None
    if t - _f(best, "sim_time") > 1.0:
        return None
    return best.get("state")


def _nav_offboard_only(nav_series, t_start, t_end):
    sub = [s for s in nav_series if t_start <= s[0] <= t_end]
    if not sub:
        return {"n": 0, "all_offboard": False, "saw_rtl": False, "pass": False}
    all_off = all(s[1] == NAV_OFFBOARD for s in sub)
    saw_rtl = any(s[1] == NAV_AUTO_RTL for s in sub)
    return {"n": len(sub), "all_offboard": all_off, "saw_rtl": saw_rtl,
            "pass": all_off and not saw_rtl}


def _post_inject_speed_check(uav_samples, t_inject, t_end, settle_s=2.0, limit_mps=0.1):
    t_lo = t_inject + settle_s
    seg = [(t, n, e) for t, n, e, _ in uav_samples if t_lo <= t <= t_end]
    spd = _speed_max_checked(seg)
    return {
        "window_s": [t_lo, t_end],
        "n": len(seg),
        "speed_max_mps": spd,
        "pass": (not math.isnan(spd)) and spd <= limit_mps,
    }


def _check_applied_frozen(applied_samples, t_inject, t_end, inject_wall=None, timeout_s=0.6):
    sim_pts = [(t, x, y) for t, x, y, kind in applied_samples if kind == "sim" and t is not None]
    if sim_pts:
        ref_t = t_inject
        pts = [(t, x, y) for t, x, y in sim_pts if ref_t <= t <= t_end]
    elif inject_wall is not None:
        wall_pts = [(t, x, y) for t, x, y, kind in applied_samples if kind == "wall" and t is not None]
        ref_t = inject_wall
        span = max(0.0, t_end - t_inject)
        pts = [(t, x, y) for t, x, y in wall_pts if ref_t <= t <= ref_t + span]
    else:
        return {"n": 0, "freeze_latency_s": float("nan"), "pass": False,
                "error": "missing applied_xy sim_time alignment"}

    pts.sort(key=lambda p: p[0])
    deadline = ref_t + timeout_s
    after = [p for p in pts if p[0] > deadline]
    if len(pts) < 2 or len(after) < 2:
        return {"n": len(pts), "after_deadline_n": len(after),
                "freeze_latency_s": float("nan"), "pass": False}
    x_fin, y_fin = after[-1][1], after[-1][2]
    all_frozen_after = all(math.hypot(p[1] - x_fin, p[2] - y_fin) <= 1e-5 for p in after)
    last_moving_t = None
    for t, x, y in pts:
        if math.hypot(x - x_fin, y - y_fin) > 1e-5:
            last_moving_t = t
    freeze_t = ref_t if last_moving_t is None else last_moving_t
    # Find first sample after last_moving_t to bound actual freeze time.
    for t, x, y in pts:
        if last_moving_t is None or t > last_moving_t:
            freeze_t = t
            break
    latency = freeze_t - ref_t
    return {
        "n": len(pts),
        "after_deadline_n": len(after),
        "freeze_latency_s": latency,
        "pass": all_frozen_after and latency <= timeout_s,
    }


def score_fault_run(run, fault_type=None, inject_sim_time=None, center=(0.0, 0.0)):
    run = Path(run)
    snapshots = load_world_snapshots(run / "world_snapshots.jsonl")
    truth = build_snapshot_truth(snapshots, require_all_actors=True)
    ftype, inj_t, inj_wall, land_t = _load_fault_meta(run, fault_type, inject_sim_time)
    if ftype not in ("F1", "F2", "F3", "F4"):
        raise ValueError(f"Unsupported or missing fault type: {ftype!r} (expected F1..F4)")
    if inj_t is None or not math.isfinite(inj_t):
        raise ValueError("Missing or non-finite inject_sim_time")

    ma_path = run / "motion_arbiter.csv"
    rows = read_csv(ma_path) if ma_path.exists() else []
    nav_series = load_nav_state(run)

    # Precondition at inject_sim_time: FOLLOWING and >= 2.0 m from hold reference.
    inj_state = _state_at_time(rows, inj_t)
    ux, uy = truth["uav"](inj_t)
    ref_dist = math.hypot(ux - center[0], uy - center[1]) if not (math.isnan(ux) or math.isnan(uy)) else float("nan")
    precond = {
        "inject_sim_time": inj_t,
        "state_at_inject": inj_state,
        "distance_from_ref_m": ref_dist,
        "pass": (inj_state == "FOLLOWING" and math.isfinite(ref_dist) and ref_dist >= 2.0),
    }

    _, disable_t = _enable_disable_window(rows)
    applied_samples = load_applied_xy(run) if ftype == "F2" else []
    if land_t is not None:
        check_end = land_t
    elif disable_t < STOP_TIME_S:
        check_end = disable_t
    elif ftype == "F2":
        sim_ap = [t for t, _, _, kind in applied_samples if kind == "sim" and t is not None]
        check_end = min(STOP_TIME_S, max(sim_ap)) if sim_ap else min(STOP_TIME_S, snapshots["uav"][-1][0])
    else:
        check_end = min(STOP_TIME_S, snapshots["uav"][-1][0])

    if ftype in ("F1", "F3"):
        allowed_reasons = ("loss_timeout",) if ftype == "F1" else ("loss_timeout", "pose_stale", "clock_stale")
        t_hold = None
        hold_reason = None
        for r in tick_rows(rows):
            rt = _f(r, "sim_time")
            if rt >= inj_t and r.get("state") == "HOLD":
                t_hold = rt
                hold_reason = r.get("reason")
                break
        hold_lat = float("nan") if t_hold is None else (t_hold - inj_t)
        hold_pass = (t_hold is not None and 0.0 <= hold_lat <= 0.5
                     and hold_reason in allowed_reasons)
        speed_res = _post_inject_speed_check(snapshots["uav"], inj_t, min(check_end, inj_t + 10.0))
        nav_res = _nav_offboard_only(nav_series, inj_t, check_end)
        detail = {
            "hold_latency_s": hold_lat,
            "hold_reason": hold_reason,
            "hold_pass": hold_pass,
            "speed": speed_res,
            "nav_state": nav_res,
            "pass": bool(precond["pass"] and hold_pass and speed_res["pass"] and nav_res["pass"]),
        }
    elif ftype == "F2":
        ap_res = _check_applied_frozen(applied_samples, inj_t, check_end, inject_wall=inj_wall, timeout_s=0.6)
        nav_res = _nav_offboard_only(nav_series, inj_t, check_end)
        detail = {
            "applied_xy": ap_res,
            "nav_state": nav_res,
            "pass": bool(precond["pass"] and ap_res["pass"] and nav_res["pass"]),
        }
    else:  # F4
        rtl_entry = next(((t, nav, arm, lnd) for t, nav, arm, lnd in nav_series
                          if t >= inj_t and nav == NAV_AUTO_RTL), None)
        t_rtl = None if rtl_entry is None else rtl_entry[0]
        rtl_lat = float("nan") if t_rtl is None else (t_rtl - inj_t)
        rtl_pass = t_rtl is not None and 0.0 <= rtl_lat <= 8.0

        disarm_idx = None
        if t_rtl is not None:
            for idx, (t, nav, arm, lnd) in enumerate(nav_series):
                if t >= t_rtl and arm == ARM_DISARMED:
                    disarm_idx = idx
                    break
        t_disarm = None if disarm_idx is None else nav_series[disarm_idx][0]
        nav_before_disarm = (nav_series[disarm_idx - 1][1]
                             if disarm_idx is not None and disarm_idx > 0
                             else (nav_series[disarm_idx][1] if disarm_idx is not None else None))
        landed_at_disarm = None if disarm_idx is None else nav_series[disarm_idx][3]
        if disarm_idx is not None and landed_at_disarm is None:
            cs_path = run / "cleanup_status.txt"
            if cs_path.exists():
                cs_map = dict(ln.split("=", 1) for ln in cs_path.read_text().splitlines() if "=" in ln)
                if "landed" in cs_map:
                    landed_at_disarm = cs_map["landed"] == "true"
        disarm_in_rtl = (
            t_disarm is not None
            and nav_before_disarm == NAV_AUTO_RTL
            and landed_at_disarm is True
        )

        rtl_dists = []
        if t_rtl is not None and t_disarm is not None:
            actors_fn = [truth["person_a"], truth["person_b"], truth["person_c"]]
            for t, ux_t, uy_t, _ in snapshots["uav"]:
                if t_rtl <= t <= t_disarm:
                    for afn in actors_fn:
                        ax, ay = afn(t)
                        rtl_dists.append(math.hypot(ux_t - ax, uy_t - ay))
        if rtl_dists and all(math.isfinite(d) for d in rtl_dists):
            min_rtl_dist = min(rtl_dists)
            rtl_clear_pass = min_rtl_dist >= 2.0
        else:
            min_rtl_dist = float("nan")
            rtl_clear_pass = False

        detail = {
            "rtl_latency_s": rtl_lat,
            "rtl_pass": rtl_pass,
            "disarm_sim_time": t_disarm,
            "nav_before_disarm": nav_before_disarm,
            "landed_at_disarm": landed_at_disarm,
            "disarm_in_rtl_pass": disarm_in_rtl,
            "rtl_samples": len(rtl_dists),
            "min_rtl_actor_distance_m": min_rtl_dist,
            "rtl_clearance_pass": rtl_clear_pass,
            "pass": bool(precond["pass"] and rtl_pass and disarm_in_rtl and rtl_clear_pass),
        }

    g0 = g0_checks(run, ma_rows=rows, snapshots=snapshots)
    return {
        "run": run.name,
        "fault": ftype,
        "g0": g0,
        "precondition": precond,
        ftype: detail,
        "pass": bool(g0["g0_pass"] and detail["pass"]),
    }


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("run_dirs", nargs="+")
    ap.add_argument("--mode", choices=("shadow", "follow", "fault"), required=True)
    ap.add_argument("--baseline", help="Baseline TRACKING_FOLLOW=off run directory for M4b (--mode follow)")
    ap.add_argument("--fault", choices=("F1", "F2", "F3", "F4"), help="Fault type override (--mode fault)")
    ap.add_argument("--inject-sim-time", type=float, help="Inject sim time override (--mode fault)")
    ap.add_argument("--out")
    args = ap.parse_args(argv)

    truth_label = "world_snapshots.jsonl (Gazebo ground truth poses for UAV and person_a/b/c)"
    if args.mode == "shadow":
        per_run = [score_shadow_run(Path(d)) for d in args.run_dirs]
        s1_pooled = gate_s1(per_run)
        report = {
            "mode": "shadow",
            "truth": truth_label,
            "S1_pooled": s1_pooled,
            "per_run": [
                {k: v for k, v in r.items() if k not in ("errors", "errors_3_5", "errors_5_8")}
                | {"S1_n": len(r["errors"])}
                for r in per_run
            ],
            "pass": bool(
                s1_pooled["pass"]
                and all(
                    r["g0"]["g0_pass"]
                    and r["S2"]["a_pass"] and r["S2"]["b_pass"] and r["S2"]["c_pass"]
                    and r["S3"]["pass"] and r["S4"]["pass"]
                    for r in per_run
                )
            ),
        }
    elif args.mode == "follow":
        per_run = [score_follow_run(Path(d), baseline_run=args.baseline) for d in args.run_dirs]
        m6_pooled = gate_s1(per_run, pooled_n=300, run_n=0)
        report = {
            "mode": "follow",
            "truth": truth_label,
            "baseline": args.baseline,
            "M6_pooled": m6_pooled,
            "per_run": [
                {k: v for k, v in r.items() if k not in ("errors", "errors_3_5", "errors_5_8")}
                | {"M6_n": len(r["errors"])}
                for r in per_run
            ],
            "pass": bool(m6_pooled["pass"] and all(r["pass"] for r in per_run)),
        }
    else:  # fault
        per_run = [
            score_fault_run(Path(d), fault_type=args.fault, inject_sim_time=args.inject_sim_time)
            for d in args.run_dirs
        ]
        report = {
            "mode": "fault",
            "truth": truth_label,
            "per_run": per_run,
            "pass": bool(per_run and all(r["pass"] for r in per_run)),
        }

    text = json.dumps(report, indent=2, default=str)
    if args.out:
        Path(args.out).write_text(text + "\n", encoding="utf-8")
    print(text)
    return 0


if __name__ == "__main__":
    sys.exit(main())
