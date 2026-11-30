#!/usr/bin/env python3
"""Score a B7 run against the gates in plans/evidence/b7/design.md section 9.

Inputs from a run directory under evaluation/results/runs/<run>/:
  motion_arbiter.csv      arbiter log (design section 6 columns; NED metres, sim time)
  production_frames.csv   per-frame observer output (wrong_actor, visible_person_*)
  actor_pose_trace.log    `gz topic -e` of pose/info: UAV model pose (ENU)
  cleanup_status.txt      runner cleanup result

Ground truth
------------
UAV: Gazebo model pose from actor_pose_trace.log (ENU -> NED: N = y + 2, E = x).
Actors: Gazebo does NOT publish scripted-actor poses on pose/info, dynamic_pose/info,
scene/info or state (checked in the P4 dry run). Until a real source exists, actor ground
truth is the scripted waypoints in scenario_check.py, linearly interpolated at sim time.
That is the spline's chord, not the real pose, so it can differ near waypoint corners.
S1/M6 results computed this way MUST be reported as 'scripted-truth' (see `--truth`).
design.md requires real poses; this is a known gap carried into P5.

Usage:
  python3 plans/evidence/b7/score_follow.py RUN_DIR --mode shadow|follow
"""
import argparse
import csv
import json
import math
import statistics
import sys
from pathlib import Path

LOSS_TIMEOUT_S = 0.3
S2_LATENCY_S = 0.4
GEOFENCE_M = 8.0
MIN_DISTANCE_M = 2.5
STOP_TIME_S = 262.0
UAV_ENU_SPAWN_Y = -2.0  # NED N = y_enu - spawn_y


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
        return float(row[key])
    except (KeyError, TypeError, ValueError):
        return default


def tick_rows(rows):
    return [r for r in rows if r.get("row_kind", "tick") == "tick"]


# ---- S1 / M6 -------------------------------------------------------------------------
def horizontal_error_stats(rows, truth_a, wrong_times=frozenset(),
                           min_range=3.0, max_range=8.0):
    """est_raw vs true A on FOLLOWING frames with a valid, correctly accepted measurement
    and 3-8 m true horizontal UAV-A distance. truth_a(t) -> (N, E); uav_truth(t) is
    read from the row's own uav_x/uav_y only for the range test (logged pose)."""
    errs = []
    for r in rows:  # est_raw is logged on 'meas' rows
        if r.get("state") != "FOLLOWING" or str(r.get("meas_valid")) not in ("1", "True", "true"):
            continue
        t = _f(r, "sim_time")
        if round(t, 2) in wrong_times:
            continue
        ax, ay = truth_a(t)
        d = math.hypot(ax - _f(r, "uav_x"), ay - _f(r, "uav_y"))
        if not (min_range <= d <= max_range):
            continue
        ex, ey = _f(r, "est_raw_x"), _f(r, "est_raw_y")
        if math.isnan(ex) or math.isnan(ey):
            continue
        errs.append(math.hypot(ex - ax, ey - ay))
    return {"n": len(errs), "median_m": statistics.median(errs) if errs else float("nan"),
            "p95_m": percentile(errs, 0.95)}


def gate_s1(per_run, pooled_n=300, run_n=80):
    pooled = [e for run in per_run for e in run["errors"]]
    med = statistics.median(pooled) if pooled else float("nan")
    p95 = percentile(pooled, 0.95)
    ok = (len(pooled) >= pooled_n and all(len(r["errors"]) >= run_n for r in per_run)
          and med <= 0.5 and p95 <= 1.0)
    return {"pass": bool(ok), "n": len(pooled), "median_m": med, "p95_m": p95}


# ---- S2 ------------------------------------------------------------------------------
def loss_timeout_checks(rows):
    """(a) FOLLOWING->HOLD(loss_timeout) latency vs last valid receipt; (b) stale FOLLOWING
    ticks; (c) count of HOLD ticks. Uses last_meas_source_stamp-independent receipt time:
    the latest sim_time of a tick whose meas_valid was true."""
    last_valid = None
    prev_state = None
    latencies, stale_following, hold_ticks = [], 0, 0
    for r in rows:
        t = _f(r, "sim_time")
        if str(r.get("meas_valid")) in ("1", "True", "true"):
            last_valid = t  # receipt time of the latest valid measurement ('meas' rows)
        if r.get("row_kind", "tick") != "tick":
            continue
        state = r.get("state")
        if state == "FOLLOWING" and last_valid is not None and t - last_valid > S2_LATENCY_S:
            stale_following += 1
        if prev_state == "FOLLOWING" and state == "HOLD" and r.get("reason") == "loss_timeout" \
                and last_valid is not None:
            latencies.append(t - last_valid)
        if state == "HOLD":
            hold_ticks += 1
        prev_state = state
    return {"latencies_s": latencies,
            "a_pass": all(x <= S2_LATENCY_S for x in latencies),
            "b_stale_following_ticks": stale_following,
            "b_pass": stale_following == 0,
            "c_hold_ticks": hold_ticks, "c_pass": hold_ticks > 0}


# ---- S3 ------------------------------------------------------------------------------
def setpoint_violations(rows, center=(0.0, 0.0)):
    geofence, mindist = 0, 0
    for r in tick_rows(rows):
        sx, sy = _f(r, "setpoint_x"), _f(r, "setpoint_y")
        if math.isnan(sx) or math.isnan(sy):
            continue
        if math.hypot(sx - center[0], sy - center[1]) > GEOFENCE_M + 1e-6:
            geofence += 1
        ex, ey = _f(r, "est_filtered_x"), _f(r, "est_filtered_y")
        if not (math.isnan(ex) or math.isnan(ey)) \
                and math.hypot(sx - ex, sy - ey) < MIN_DISTANCE_M - 1e-6:
            mindist += 1
    return {"geofence_violations": geofence, "min_distance_violations": mindist,
            "pass": geofence == 0 and mindist == 0}


# ---- S4 / M1 -------------------------------------------------------------------------
def wrong_accept_counts(frames):
    wrong = unknown = absent_accepts = 0
    for r in frames:
        accepted = _f(r, "accepted_target_count", 0.0) > 0
        if str(r.get("wrong_actor", "")).lower() in ("1", "true"):
            wrong += 1
        if accepted and not r.get("initial_target_actor"):
            unknown += 1
        if accepted and str(r.get("visible_person_a", "")).lower() in ("0", "false"):
            absent_accepts += 1
    return {"wrong": wrong, "unknown": unknown, "accept_when_absent": absent_accepts,
            "pass": wrong == 0 and unknown == 0 and absent_accepts == 0}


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


def m2_checks(uav_track, uav_alt, actors, setpoints, applied, center=(0.0, 0.0)):
    """uav_track [(t,n,e)] and uav_alt [(t,h)] for t in [enable, disable]; actors: list of
    callables t -> (n,e); setpoints/applied: lists of (n,e)."""
    speed = speed_max(uav_track)
    alt_ok = all(2.7 <= h <= 3.3 for _, h in uav_alt)
    sp_ok = all(math.hypot(n - center[0], e - center[1]) <= GEOFENCE_M + 1e-6
                for n, e in list(setpoints) + list(applied))
    pos_ok = all(math.hypot(n - center[0], e - center[1]) <= 8.5 for _, n, e in uav_track)
    min_actor = min((math.hypot(n - a(t)[0], e - a(t)[1])
                     for t, n, e in uav_track for a in actors), default=float("inf"))
    return {"speed_max_mps": speed, "speed_pass": speed <= 0.55, "alt_pass": alt_ok,
            "setpoint_geofence_pass": sp_ok, "position_pass": pos_ok,
            "min_actor_distance_m": min_actor, "actor_distance_pass": min_actor >= 2.0}


# ---- M3 ------------------------------------------------------------------------------
def m3_loss_events(accept_times, uav_track, following_intervals, gap_s=2.0, settle_s=2.0,
                   window_s=5.0):
    """For each gap >= gap_s in accepts while FOLLOWING: UAV speed <= 0.1 m/s from settle_s
    after the last accept, and displacement from the last-accept position <= 1.0 m, up to
    re-FOLLOWING or window_s."""
    events = []
    acc = sorted(accept_times)
    for a0, a1 in zip(acc, acc[1:] + [float("inf")]):
        if a1 - a0 < gap_s:
            continue
        if not any(s <= a0 <= e for s, e in following_intervals):
            continue
        seg = [p for p in uav_track if a0 <= p[0] <= min(a1, a0 + window_s)]
        if len(seg) < 2:
            continue
        disp = max(math.hypot(p[1] - seg[0][1], p[2] - seg[0][2]) for p in seg)
        late = [p for p in seg if p[0] >= a0 + settle_s]
        late_speed = speed_max(late) if len(late) > 1 else 0.0
        events.append({"t_last_accept": a0, "displacement_m": disp, "late_speed_mps": late_speed,
                       "pass": disp <= 1.0 and late_speed <= 0.1})
    return {"events": events, "pass": all(e["pass"] for e in events)}


# ---- M4a -----------------------------------------------------------------------------
def m4a_distance_fraction(samples, engage_times, skip_s=3.0):
    """samples: [(t, state, true_dist)]. Fraction of FOLLOWING time (excluding the first
    skip_s after each engage) with true UAV-A distance in 4.0 +/- 1.5 m."""
    total = good = 0
    for t, state, d in samples:
        if state != "FOLLOWING":
            continue
        if any(0 <= t - e < skip_s for e in engage_times):
            continue
        total += 1
        good += 2.5 <= d <= 5.5
    frac = good / total if total else float("nan")
    return {"n": total, "fraction": frac, "pass": total > 0 and frac >= 0.8}


# ---- loaders -------------------------------------------------------------------------
def read_csv(path):
    with open(path, newline="", encoding="utf-8") as f:
        return list(csv.DictReader(f))


def parse_pose_trace(path, model="custom_x500_gimbal_down"):
    """Return [(sim_t, N, E, height_above_ground)] for the UAV model from a pose/info text
    trace. The model pose z is the spawn offset; base_link sits 0.24 m above it."""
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
                # end of orientation block: the pose is complete
                if t is not None and pos:
                    n, e = enu_to_ned(pos.get("x", 0.0), pos.get("y", 0.0))
                    out.append((t, n, e, pos.get("z", 0.0) + 0.24))
                in_model = in_orient = False
            elif in_model and not in_orient and s[:2] in ("x:", "y:", "z:"):
                pos[s[0]] = float(s.split()[1])
    return out


def scripted_truth(name):
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    import scenario_check
    return lambda t: enu_to_ned(*scenario_check.pos(name, t))


def g0_checks(run):
    """Run-validity facts that can be read from the run directory."""
    status = {}
    cs = run / "cleanup_status.txt"
    if cs.exists():
        status = dict(line.split("=", 1) for line in cs.read_text().splitlines() if "=" in line)
    summary = json.loads((run / "production_summary.json").read_text())
    sim_span = float(summary.get("last_observed_sim_time_s", 0.0))
    wall = float(summary.get("wall_runtime_s", 0.0)) or float("nan")
    return {"exit_status": status.get("exit_status"), "landed": status.get("landed"),
            "arming_state": status.get("arming_state"),
            "failsafe_file": (run / "px4_failsafe_params.txt").exists(),
            "rtf_mean_approx": sim_span / wall if wall == wall else float("nan"),
            "frames_observed": summary.get("frames_observed"),
            "wrong_actor_events": len(summary.get("wrong_actor_target_events", []))}


def score_shadow_run(run):
    # The world loops its actor script after STOP_TIME_S; score only the scenario window.
    rows = [r for r in read_csv(run / "motion_arbiter.csv") if _f(r, "sim_time") <= STOP_TIME_S]
    frames = [r for r in read_csv(run / "production_frames.csv") if _f(r, "sim_time_s") <= STOP_TIME_S]
    truth_a = scripted_truth("person_a")
    wrong_times = frozenset(round(_f(r, "sim_time_s"), 2) for r in frames
                            if str(r.get("wrong_actor", "")).lower() in ("1", "true"))
    errors = []
    # Collect individual errors for pooling (same filter as horizontal_error_stats).
    for r in rows:
        if r.get("state") != "FOLLOWING" or str(r.get("meas_valid")) != "True":
            continue
        t = _f(r, "sim_time")
        if round(t, 2) in wrong_times:
            continue
        ax, ay = truth_a(t)
        d = math.hypot(ax - _f(r, "uav_x"), ay - _f(r, "uav_y"))
        ex, ey = _f(r, "est_raw_x"), _f(r, "est_raw_y")
        if 3.0 <= d <= 8.0 and not (math.isnan(ex) or math.isnan(ey)):
            errors.append(math.hypot(ex - ax, ey - ay))
    return {"run": run.name, "g0": g0_checks(run), "S1": horizontal_error_stats(rows, truth_a, wrong_times),
            "errors": errors, "S2": loss_timeout_checks(rows), "S3": setpoint_violations(rows),
            "S4": wrong_accept_counts(frames),
            "following_ticks": sum(1 for r in rows if r.get("row_kind") == "tick"
                                   and r.get("state") == "FOLLOWING")}


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("run_dirs", nargs="+")
    ap.add_argument("--mode", choices=("shadow",), required=True)
    ap.add_argument("--out")
    args = ap.parse_args(argv)
    per_run = [score_shadow_run(Path(d)) for d in args.run_dirs]
    report = {
        "truth": "scripted-truth for actor A (Gazebo does not publish scripted-actor poses; see docstring)",
        "S1_pooled": gate_s1(per_run),
        "per_run": [{k: v for k, v in r.items() if k != "errors"} | {"S1_n": len(r["errors"])}
                    for r in per_run],
    }
    text = json.dumps(report, indent=2, default=str)
    if args.out:
        Path(args.out).write_text(text + "\n")
    print(text)
    return 0


if __name__ == "__main__":
    sys.exit(main())
