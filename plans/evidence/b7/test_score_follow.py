import csv
import json
import math
import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import score_follow as sf  # noqa: E402


CLEAN_IMU = [i * 0.004 for i in range(int(300.0 / 0.004) + 1)]


@pytest.fixture(autouse=True)
def _clean_imu(monkeypatch):
    """Synthetic runs have no ULog; default to a gap-free 250 Hz sensor_combined stream."""
    monkeypatch.setattr(sf, "load_imu_timestamps", lambda run: list(CLEAN_IMU))


def tick(t, state="FOLLOWING", valid=1, reason="", raw=(5.0, 0.0), filt=(5.0, 0.0),
         uav=(1.0, 0.0), sp=(1.0, 0.0)):
    return {"row_kind": "tick", "sim_time": t, "state": state, "reason": reason,
            "meas_valid": valid, "est_raw_x": raw[0], "est_raw_y": raw[1],
            "est_filtered_x": filt[0], "est_filtered_y": filt[1],
            "uav_x": uav[0], "uav_y": uav[1], "setpoint_x": sp[0], "setpoint_y": sp[1]}


def meas(t_rx, t_src, state="FOLLOWING", valid=True, raw=(5.0, 0.0), filt=(5.0, 0.0),
         uav=(1.0, 0.0), sp=(1.0, 0.0), reason="none"):
    return {"row_kind": "meas", "sim_time": t_rx, "last_meas_source_stamp": t_src,
            "state": state, "reason": "following" if state == "FOLLOWING" else reason,
            "meas_valid": valid, "meas_reject_reason": reason,
            "est_raw_x": raw[0], "est_raw_y": raw[1],
            "est_filtered_x": filt[0], "est_filtered_y": filt[1],
            "uav_x": uav[0], "uav_y": uav[1], "setpoint_x": sp[0], "setpoint_y": sp[1]}


def truth(t):
    return (5.0, 0.0)


def _write_csv(path, fieldnames, rows):
    with open(path, "w", newline="", encoding="utf-8") as f:
        w = csv.DictWriter(f, fieldnames=fieldnames)
        w.writeheader()
        for r in rows:
            w.writerow(r)


def _write_snapshots(path, records):
    with open(path, "w", encoding="utf-8") as f:
        for rec in records:
            f.write(json.dumps(rec) + "\n")


def _snap_rec(t, uav_ned, a_ned, b_ned=(-5.0, -5.0), c_ned=(-5.0, 5.0),
              uav_h=3.0, wall_ns=None):
    def ned_to_enu(n, e):
        return [e, n + sf.UAV_ENU_SPAWN_Y, 1.0]

    rec = {
        "actual": t,
        "entities": {
            "custom_x500_gimbal_down": {
                "position": [uav_ned[1], uav_ned[0] + sf.UAV_ENU_SPAWN_Y, uav_h]
            },
            "person_a": {"position": ned_to_enu(*a_ned)},
            "person_b": {"position": ned_to_enu(*b_ned)},
            "person_c": {"position": ned_to_enu(*c_ned)},
        },
    }
    if wall_ns is not None:
        rec["wall_ns"] = wall_ns
    return rec


def _setup_run_meta(run, wall_runtime_s=260.0, last_sim=262.0, exit_status="0",
                    landed="true", arm="1", tracking_follow="shadow",
                    world="simulation/worlds/b7_follow_test.sdf"):
    run.mkdir(parents=True, exist_ok=True)
    (run / "cleanup_status.txt").write_text(
        f"landed={landed}\narming_state={arm}\nexit_status={exit_status}\n",
        encoding="utf-8",
    )
    (run / "px4_failsafe_params.txt").write_text(
        "x   NAV_DLL_ACT [646,1115] : 2\nx   COM_RCL_EXCEPT [294,518] : 0\n",
        encoding="utf-8",
    )
    (run / "production_summary.json").write_text(json.dumps({
        "last_observed_sim_time_s": last_sim,
        "wall_runtime_s": wall_runtime_s,
        "frames_observed": 100,
        "wrong_actor_target_events": [],
    }), encoding="utf-8")
    (run / "run_manifest.json").write_text(json.dumps({
        "world": world,
        "tracking_follow": tracking_follow,
    }), encoding="utf-8")


# ---- unit tests -----------------------------------------------------------------------
def test_enu_to_ned():
    assert sf.enu_to_ned(3.0, 1.0) == (3.0, 3.0)
    assert sf.enu_to_ned(0.0, -2.0) == (0.0, 0.0)


def test_percentile():
    assert sf.percentile([1, 2, 3, 4, 5], 0.5) == 3
    assert math.isnan(sf.percentile([], 0.5))


def test_s1_error_filters_range_state_wrong_and_invalid():
    rows = [tick(1.0), tick(2.0, raw=(5.3, 0.4)),            # err 0, 0.5
            tick(3.0, state="HOLD"), tick(4.0, valid=0),      # excluded
            tick(5.0, uav=(4.0, 0.0)),                        # range 1 m: excluded
            tick(6.0, raw=(9.0, 0.0))]                        # wrong frame: excluded
    s = sf.horizontal_error_stats(rows, truth, wrong_times={6.0})
    assert s["n"] == 2 and abs(s["median_m"] - 0.25) < 1e-9


def test_s1_matches_exact_t_src_and_sub_bands():
    # Actor moves along N at 2 m/s so receipt delay (0.15 s) would cause 0.30 m error if t_rx were used.
    truth_a = lambda t: (4.0 + 2.0 * t, 0.0)
    truth_uav = lambda t: (0.0, 0.0) if t < 1.5 else (-2.0, 0.0)
    # At t_src=1.0 -> true A=(6,0), UAV=(0,0) -> d=6.0 m (5-8 m bin).
    # At t_src=0.2 -> true A=(4.4,0), UAV=(0,0) -> d=4.4 m (3-5 m bin).
    rows = [
        meas(0.35, 0.2, raw=(4.5, 0.0)),   # err=0.1, d=4.4 (3-5m)
        meas(1.15, 1.0, raw=(6.3, 0.0)),   # err=0.3, d=6.0 (5-8m)
        meas(1.35, 1.2, raw=(9.9, 0.0)),   # unmatched in frames_by_stamp -> excluded
        meas(1.45, 1.3, raw=(9.9, 0.0)),   # unknown actor in frames -> excluded
        meas(1.65, 1.5, raw=(9.9, 0.0)),   # wrong actor in frames -> excluded
    ]
    frames = {
        sf._stamp_key(0.2): {"accepted_target_count": "1", "target_actor_color": "person_a", "wrong_actor": "0"},
        sf._stamp_key(1.0): {"accepted_target_count": "1", "target_actor_color": "person_a", "wrong_actor": "0"},
        sf._stamp_key(1.3): {"accepted_target_count": "1", "target_actor_color": "unknown", "wrong_actor": "0"},
        sf._stamp_key(1.5): {"accepted_target_count": "1", "target_actor_color": "person_b", "wrong_actor": "1"},
    }
    stats, errs, e35, e58 = sf.collect_s1_errors(
        rows, truth_a, truth_uav=truth_uav, frames_by_stamp=frames,
    )
    assert stats["n"] == 2
    assert stats["unmatched_frames"] == 1
    assert abs(stats["median_m"] - 0.2) < 1e-9
    assert stats["3_to_5m"]["n"] == 1 and abs(stats["3_to_5m"]["median_m"] - 0.1) < 1e-9
    assert stats["5_to_8m"]["n"] == 1 and abs(stats["5_to_8m"]["median_m"] - 0.3) < 1e-9
    assert len(e35) == 1 and len(e58) == 1


def test_s1_gate_needs_samples_and_thresholds():
    ok = [{"errors": [0.2] * 100, "errors_3_5": [0.1] * 60, "errors_5_8": [0.3] * 40}
          for _ in range(3)]
    g = sf.gate_s1(ok)
    assert g["pass"] and g["3_to_5m"]["n"] == 180 and g["5_to_8m"]["n"] == 120
    assert not sf.gate_s1([{"errors": [0.2] * 100}, {"errors": [0.2] * 50}, ok[0]])["pass"]
    assert not sf.gate_s1([{"errors": [0.6] * 100} for _ in range(3)])["pass"]
    assert not sf.gate_s1([])["pass"]


def test_s2_latency_and_stale_following():
    rows = [tick(185.0), tick(185.1), tick(185.5, state="HOLD", valid=0, reason="loss_timeout")]
    r = sf.loss_timeout_checks(rows)
    assert r["a_pass"] and r["b_pass"] and r["c_pass"] and r["c_hold_ticks"] == 1

    late = [tick(185.0), tick(185.6, state="HOLD", valid=0, reason="loss_timeout")]
    assert not sf.loss_timeout_checks(late)["a_pass"]

    stale = [tick(185.0), tick(185.6, valid=0)]
    assert not sf.loss_timeout_checks(stale)["b_pass"]

    # pose_stale in 185-202 must NOT pass S2(c); loss_timeout outside 185-202 must NOT pass S2(c)
    pose_stale_oof = [tick(185.0), tick(185.3, state="HOLD", valid=0, reason="pose_stale")]
    r_ps = sf.loss_timeout_checks(pose_stale_oof)
    assert not r_ps["c_pass"] and r_ps["c_hold_ticks"] == 0 and r_ps["hold_pose_stale_ticks"] == 1

    outside_oof = [tick(50.0), tick(50.3, state="HOLD", valid=0, reason="loss_timeout")]
    r_out = sf.loss_timeout_checks(outside_oof)
    assert r_out["a_pass"] and not r_out["c_pass"] and r_out["c_hold_ticks"] == 0

    # Empty rows must fail all S2 sub-checks
    r_empty = sf.loss_timeout_checks([])
    assert not r_empty["a_pass"] and not r_empty["b_pass"] and not r_empty["c_pass"]


def test_s3_geofence_and_min_distance():
    assert sf.setpoint_violations([tick(1.0, sp=(3.0, 0.0), filt=(6.0, 0.0))])["pass"]
    assert sf.setpoint_violations([tick(1.0, sp=(8.5, 0.0))])["geofence_violations"] == 1
    assert sf.setpoint_violations([tick(1.0, sp=(4.0, 0.0), filt=(5.0, 0.0))])[
        "min_distance_violations"] == 1
    assert not sf.setpoint_violations([])["pass"]


def test_wrong_accept_counts():
    ok = [{"accepted_target_count": "1", "target_actor_color": "person_a",
           "wrong_actor": "0", "initial_target_actor": "person_a", "visible_person_a": "1"}]
    assert sf.wrong_accept_counts(ok)["pass"]

    bad = ok + [
        {"accepted_target_count": "1", "target_actor_color": "person_b",
         "wrong_actor": "0", "initial_target_actor": "person_b", "visible_person_a": "1"},
        {"accepted_target_count": "1", "target_actor_color": "unknown",
         "wrong_actor": "0", "initial_target_actor": "person_a", "visible_person_a": "1"},
        {"accepted_target_count": "1", "target_actor_color": "person_a",
         "wrong_actor": "0", "initial_target_actor": "person_a", "visible_person_a": "0"},
        {"accepted_target_count": "0", "target_actor_color": "unknown",
         "wrong_actor": "0", "initial_target_actor": "person_a", "visible_person_a": "0"},
    ]
    r = sf.wrong_accept_counts(bad)
    assert r["accepted_frames"] == 4
    assert r["wrong"] == 1
    assert r["unknown"] == 1
    assert r["accept_when_absent"] == 1
    assert not r["pass"]
    assert not sf.wrong_accept_counts([])["pass"]


def test_speed_max_sliding_window():
    track = [(i * 0.1, i * 0.1 * 0.4, 0.0) for i in range(30)]
    assert abs(sf.speed_max(track) - 0.4) < 1e-6
    jump = track[:10] + [(1.0, 5.0, 0.0)]
    assert sf.speed_max(jump) > 5.0


def test_m2_checks():
    track = [(i * 0.1, 0.1 * i * 0.3, 0.0) for i in range(20)]
    alt = [(t, 3.0) for t, _, _ in track]
    r = sf.m2_checks(track, alt, [lambda t: (10.0, 0.0)], [(1.0, 0.0)], [(1.0, 0.0)])
    assert r["pass"] and r["speed_pass"] and r["alt_pass"] and r["setpoint_geofence_pass"] and r["actor_distance_pass"]
    r = sf.m2_checks(track, [(0, 3.5)], [lambda t: (0.5, 0.0)], [(9.0, 0.0)], [])
    assert not r["pass"] and not r["alt_pass"] and not r["setpoint_geofence_pass"] and not r["actor_distance_pass"]


def test_empty_inputs_fail_m2_m3_m4a():
    track = [(i * 0.1, 0.0, 0.0) for i in range(20)]
    alt = [(t, 3.0) for t, _, _ in track]
    actors = [lambda t: (10.0, 0.0)]
    sp = [(1.0, 0.0)]

    assert not sf.m2_checks([], alt, actors, sp, sp)["pass"]
    assert not sf.m2_checks(track, [], actors, sp, sp)["pass"]
    assert not sf.m2_checks(track, alt, [], sp, sp)["pass"]
    assert not sf.m2_checks(track, alt, actors, [], sp)["pass"]
    assert not sf.m2_checks(track, alt, actors, sp, [])["pass"]

    assert not sf.m3_loss_events([], track, [(0.0, 2.0)])["pass"]
    assert not sf.m3_loss_events([0.5], [], [(0.0, 2.0)])["pass"]
    assert not sf.m3_loss_events([0.5], track, [])["pass"]

    assert not sf.m4a_distance_fraction([], [0.0])["pass"]
    assert not sf.m4a_distance_fraction([(1.0, "FOLLOWING", 4.0)], [])["pass"]
    assert not sf.m4a_distance_fraction([(5.0, "FOLLOWING", float("nan"))], [0.0])["pass"]


def test_m3_loss_events():
    still = [(t * 0.1, 1.0, 0.0) for t in range(80)]
    ev = sf.m3_loss_events([1.0, 5.0], still, [(0.0, 8.0)])
    assert len(ev["events"]) == 2 and ev["pass"]  # the final accept also starts a loss
    moving = [(t * 0.1, 1.0 + t * 0.1 * 0.5, 0.0) for t in range(80)]
    assert not sf.m3_loss_events([1.0, 5.0], moving, [(0.0, 8.0)])["pass"]
    assert sf.m3_loss_events([1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0], still, [(0.0, 8.0)])["events"][:-1] == []


def test_m3_window_ends_at_refollowing():
    # moving UAV, loss at 1.0 s, FOLLOWING again at 1.5 s: window ends before the 2 s settle
    moving = [(t * 0.1, 1.0 + t * 0.1 * 0.5, 0.0) for t in range(80)]
    ivs = [(0.0, 1.3), (1.5, 8.0)]
    ev = sf.m3_loss_events([1.0, 4.0], moving, ivs)["events"][0]
    assert ev["t_last_accept"] == 1.0 and ev["late_speed_mps"] == 0.0 and ev["pass"]
    # no re-FOLLOWING: the moving UAV is still caught
    assert not sf.m3_loss_events([1.0, 4.0], moving, [(0.0, 8.0)])["events"][0]["pass"]
    # re-FOLLOWING at 4.0 s: only 1.0 s of late window is measured, not NaN
    ev2 = sf.m3_loss_events([1.0, 6.0], moving, [(0.0, 1.3), (4.0, 8.0)])["events"][0]
    assert ev2["late_speed_mps"] == ev2["late_speed_mps"] and not ev2["pass"]


def test_m3_short_late_window_is_vacuous_but_missing_data_fails():
    sparse = [(0.0, 1.0, 0.0), (1.0, 1.0, 0.0), (3.1, 1.0, 0.0), (6.0, 1.0, 0.0)]
    # re-FOLLOWING 0.2 s after the settle point: vacuous pass
    assert sf.m3_loss_events([1.0, 9.0], sparse, [(0.0, 1.3), (3.2, 9.0)])["events"][0]["pass"]
    # 3 s late window with no samples in it: missing data fails
    assert not sf.m3_loss_events([1.0, 9.0], sparse[:3] + [(8.0, 1.0, 0.0)],
                                 [(0.0, 1.3), (6.0, 9.0)])["events"][0]["pass"]


def test_m3_hold_accepts_count_as_accepts():
    # B7d D2: valid measurements in HOLD are accepts; the UAV may move while they arrive,
    # but a >= 2 s true loss that follows must still be still.
    moving = [(t * 0.1, 1.0 + min(t * 0.1, 3.0) * 0.5, 0.0) for t in range(80)]
    fol, act = [(0.0, 1.0)], [(0.0, 8.0)]
    # accepts keep coming in HOLD until 2.0 s, then a true loss; UAV stopped by then
    acc = [0.5, 1.0, 1.5, 2.0]
    ev = sf.m3_loss_events(acc, moving, fol, active_intervals=act)["events"]
    assert [e["t_last_accept"] for e in ev] == [2.0] and ev[0]["pass"]
    # without D2 the last FOLLOWING accept (0.5) starts a loss while the UAV still moves
    assert not sf.m3_loss_events([0.5], moving, fol)["pass"]
    # a true >= 2 s loss with a drifting UAV still fails
    drift = [(t * 0.1, 1.0 + t * 0.1 * 0.5, 0.0) for t in range(80)]
    assert not sf.m3_loss_events(acc, drift, fol, active_intervals=act)["pass"]


def test_m4a_skips_engage_window():
    samples = [(t * 0.5, "FOLLOWING", 4.0 if t > 6 else 9.0) for t in range(20)]
    r = sf.m4a_distance_fraction(samples, engage_times=[0.0])
    assert r["pass"] and r["n"] == 14


def test_parse_pose_trace(tmp_path):
    p = tmp_path / "trace.log"
    p.write_text(
        'header {\n  stamp {\n    sec: 4\n    nsec: 500000000\n  }\n}\n'
        'pose {\n  name: "custom_x500_gimbal_down"\n  id: 8\n  position {\n    x: 1.0\n'
        '    y: 1.0\n    z: 3.00\n  }\n  orientation {\n    x: 0.0\n    w: 1\n  }\n}\n'
        'pose {\n  name: "other"\n  position {\n    x: 9\n  }\n  orientation {\n    w: 1\n  }\n}\n')
    out = sf.parse_pose_trace(p)
    assert len(out) == 1
    t, n, e, h = out[0]
    assert abs(t - 4.5) < 1e-9 and n == 3.0 and e == 1.0 and abs(h - 3.0) < 1e-9


def test_load_world_snapshots_and_missing_error(tmp_path):
    run = tmp_path / "missing_run"
    run.mkdir()
    with pytest.raises(FileNotFoundError):
        sf.score_shadow_run(run)
    with pytest.raises(FileNotFoundError):
        sf.score_follow_run(run)
    with pytest.raises(FileNotFoundError):
        sf.score_fault_run(run, fault_type="F1", inject_sim_time=50.0)

    snap_path = tmp_path / "world_snapshots.jsonl"
    _write_snapshots(snap_path, [
        _snap_rec(0.0, (0.0, 0.0), (4.0, 0.0), uav_h=3.0, wall_ns=1_000_000_000),
        _snap_rec(1.0, (2.0, 0.0), (6.0, 2.0), uav_h=3.1, wall_ns=2_000_000_000),
    ])
    snaps = sf.load_world_snapshots(snap_path)
    truth = sf.build_snapshot_truth(snaps, require_all_actors=True)
    assert truth["uav"](0.5) == pytest.approx((1.0, 0.0))
    assert truth["person_a"](0.5) == pytest.approx((5.0, 1.0))
    assert snaps["uav"][0][3] == pytest.approx(3.0)


def test_g0_rtf_median_and_failsafe_check(tmp_path):
    run = tmp_path / "r1"
    _setup_run_meta(run)
    snaps = {"wall_samples": [(0.0, 10.0), (1.0, 11.0), (2.0, 12.0), (3.0, 13.0)]}
    g0 = sf.g0_checks(run, snapshots=snaps)
    assert g0["rtf_source"] == "world_snapshots.jsonl"
    assert g0["rtf_median"] == pytest.approx(1.0)
    assert g0["rtf_pass"] and g0["failsafe_stock"] and g0["g0_pass"]

    # Slow RTF median (< 0.9) fails even if rtf_mean_approx >= 0.9
    slow_snaps = {"wall_samples": [(0.0, 0.0), (1.0, 2.0), (2.0, 4.0), (3.0, 6.0)]}
    g0_slow = sf.g0_checks(run, snapshots=slow_snaps)
    assert g0_slow["rtf_median"] == pytest.approx(0.5)
    assert not g0_slow["rtf_pass"] and not g0_slow["g0_pass"]

    # Missing wall timestamps fails rtf_pass; fallback to motion_arbiter.csv wall_time works
    g0_nowall = sf.g0_checks(run, snapshots={"wall_samples": []})
    assert math.isnan(g0_nowall["rtf_median"]) and not g0_nowall["rtf_pass"]

    ma_rows = [{"row_kind": "tick", "sim_time": t, "wall_time": 100.0 + t} for t in (0.0, 0.5, 1.0)]
    g0_ma = sf.g0_checks(run, ma_rows=ma_rows, snapshots={"wall_samples": []})
    assert g0_ma["rtf_source"] == "motion_arbiter.csv"
    assert g0_ma["rtf_median"] == pytest.approx(1.0) and g0_ma["rtf_pass"]


def test_score_shadow_run_end_to_end(tmp_path):
    run = tmp_path / "shadow_run"
    _setup_run_meta(run, tracking_follow="shadow")

    snaps = [_snap_rec(float(t), (0.0, 0.0), (4.0 if t < 185 else 15.0, 0.0),
                       wall_ns=int(t * 1e9)) for t in range(0, 210)]
    _write_snapshots(run / "world_snapshots.jsonl", snaps)

    ma_cols = ["row_kind", "sim_time", "state", "reason", "meas_valid", "last_meas_source_stamp",
               "est_raw_x", "est_raw_y", "est_filtered_x", "est_filtered_y",
               "uav_x", "uav_y", "setpoint_x", "setpoint_y"]
    ma_rows = []
    pf_rows = []
    for i in range(90):
        t_src = 40.0 + i * 0.5
        t_rx = t_src + 0.05
        ma_rows.append({
            "row_kind": "meas", "sim_time": t_rx, "state": "FOLLOWING", "reason": "following",
            "meas_valid": "True", "last_meas_source_stamp": t_src,
            "est_raw_x": 4.1, "est_raw_y": 0.0, "est_filtered_x": 4.1, "est_filtered_y": 0.0,
            "uav_x": 0.0, "uav_y": 0.0, "setpoint_x": 0.0, "setpoint_y": 0.0,
        })
        ma_rows.append({
            "row_kind": "tick", "sim_time": t_rx + 0.02, "state": "FOLLOWING", "reason": "following",
            "meas_valid": "", "last_meas_source_stamp": t_src,
            "est_raw_x": "", "est_raw_y": "", "est_filtered_x": 4.1, "est_filtered_y": 0.0,
            "uav_x": 0.0, "uav_y": 0.0, "setpoint_x": 0.0, "setpoint_y": 0.0,
        })
        pf_rows.append({
            "sim_time_s": f"{t_src:.9f}", "accepted_target_count": "1",
            "target_actor_color": "person_a", "initial_target_actor": "person_a",
            "wrong_actor": "0", "visible_person_a": "1",
        })
    # Add out-of-FOV HOLD transition inside 185-202s
    ma_rows.append({
        "row_kind": "meas", "sim_time": 185.0, "state": "FOLLOWING", "reason": "following",
        "meas_valid": "True", "last_meas_source_stamp": 184.95,
        "est_raw_x": 15.0, "est_raw_y": 0.0, "est_filtered_x": 4.1, "est_filtered_y": 0.0,
        "uav_x": 0.0, "uav_y": 0.0, "setpoint_x": 0.0, "setpoint_y": 0.0,
    })
    ma_rows.append({
        "row_kind": "tick", "sim_time": 185.3, "state": "HOLD", "reason": "loss_timeout",
        "meas_valid": "", "last_meas_source_stamp": 184.95,
        "est_raw_x": "", "est_raw_y": "", "est_filtered_x": "", "est_filtered_y": "",
        "uav_x": 0.0, "uav_y": 0.0, "setpoint_x": 0.0, "setpoint_y": 0.0,
    })
    pf_rows.append({
        "sim_time_s": "184.950000000", "accepted_target_count": "1",
        "target_actor_color": "person_a", "initial_target_actor": "person_a",
        "wrong_actor": "0", "visible_person_a": "1",
    })
    _write_csv(run / "motion_arbiter.csv", ma_cols, ma_rows)
    _write_csv(run / "production_frames.csv",
               ["sim_time_s", "accepted_target_count", "target_actor_color",
                "initial_target_actor", "wrong_actor", "visible_person_a"],
               pf_rows)

    res = sf.score_shadow_run(run)
    assert res["g0"]["g0_pass"]
    assert res["S1"]["n"] == 90 and res["S1"]["3_to_5m"]["n"] == 90
    assert res["S2"]["a_pass"] and res["S2"]["b_pass"] and res["S2"]["c_pass"]
    assert res["S3"]["pass"] and res["S4"]["pass"]

    out_json = tmp_path / "shadow_out.json"
    assert sf.main([str(run), "--mode", "shadow", "--out", str(out_json)]) == 0
    rep = json.loads(out_json.read_text())
    assert rep["mode"] == "shadow" and not rep["S1_pooled"]["pass"]  # 90 < pooled_n=300


def test_score_follow_run_m1_to_m6_and_m4b(tmp_path):
    base = tmp_path / "baseline_off"
    _setup_run_meta(base, tracking_follow="off")
    _write_csv(
        base / "production_frames.csv",
        ["sim_time_s", "accepted_target_count", "target_actor_color", "wrong_actor", "visible_person_a"],
        [{"sim_time_s": f"{t:.3f}", "accepted_target_count": "1" if t % 2 == 0 else "0",
          "target_actor_color": "person_a" if t % 2 == 0 else "unknown",
          "wrong_actor": "0", "visible_person_a": "1"}
         for t in range(75, 136)],
    )

    run = tmp_path / "follow_run"
    _setup_run_meta(run, tracking_follow="on")

    # UAV hovers at (0,0) then moves smoothly to (4,0) at 0.4 m/s during t=40..50, holds while A is out 185..202
    snaps = []
    for i in range(0, 2100):
        t = i * 0.1
        ux = 0.0 if t < 40.0 else (min(4.0, (t - 40.0) * 0.4) if t < 185.0 else 4.0)
        ax = 4.0 if t < 40.0 else (min(8.0, 4.0 + (t - 40.0) * 0.4) if t < 185.0 else 18.0)
        snaps.append(_snap_rec(t, (ux, 0.0), (ax, 0.0), wall_ns=int(t * 1e9)))
    _write_snapshots(run / "world_snapshots.jsonl", snaps)

    ma_cols = ["row_kind", "sim_time", "state", "reason", "meas_valid", "last_meas_source_stamp",
               "est_raw_x", "est_raw_y", "est_filtered_x", "est_filtered_y",
               "uav_x", "uav_y", "setpoint_x", "setpoint_y"]
    ma_rows = [{
        "row_kind": "tick", "sim_time": 34.0, "state": "DISABLED", "reason": "disabled",
        "meas_valid": "", "last_meas_source_stamp": "", "est_raw_x": "", "est_raw_y": "",
        "est_filtered_x": "", "est_filtered_y": "", "uav_x": 0.0, "uav_y": 0.0,
        "setpoint_x": 0.0, "setpoint_y": 0.0,
    }]
    pf_rows = []
    ap_rows = []
    for i in range(0, 1500):
        t = 35.0 + i * 0.1
        if t < 185.0:
            ux = 0.0 if t < 40.0 else min(4.0, (t - 40.0) * 0.4)
            ax = 4.0 if t < 40.0 else min(8.0, 4.0 + (t - 40.0) * 0.4)
            ma_rows.append({
                "row_kind": "meas", "sim_time": t, "state": "FOLLOWING", "reason": "following",
                "meas_valid": "True", "last_meas_source_stamp": t - 0.02,
                "est_raw_x": ax - 0.1 if t >= 40.0 else 4.0, "est_raw_y": 0.0,
                "est_filtered_x": ax, "est_filtered_y": 0.0,
                "uav_x": ux, "uav_y": 0.0, "setpoint_x": ux, "setpoint_y": 0.0,
            })
            ma_rows.append({
                "row_kind": "tick", "sim_time": t, "state": "FOLLOWING", "reason": "following",
                "meas_valid": "", "last_meas_source_stamp": t - 0.02,
                "est_raw_x": "", "est_raw_y": "", "est_filtered_x": ax, "est_filtered_y": 0.0,
                "uav_x": ux, "uav_y": 0.0, "setpoint_x": ux, "setpoint_y": 0.0,
            })
            pf_rows.append({
                "sim_time_s": f"{t - 0.02:.9f}", "accepted_target_count": "1",
                "target_actor_color": "person_a", "wrong_actor": "0", "visible_person_a": "1",
            })
            ap_rows.append({"sim_time": t, "x": ux, "y": 0.0})
        else:
            ma_rows.append({
                "row_kind": "tick", "sim_time": t, "state": "HOLD", "reason": "loss_timeout",
                "meas_valid": "", "last_meas_source_stamp": 184.88,
                "est_raw_x": "", "est_raw_y": "", "est_filtered_x": "", "est_filtered_y": "",
                "uav_x": 4.0, "uav_y": 0.0, "setpoint_x": 4.0, "setpoint_y": 0.0,
            })
            ap_rows.append({"sim_time": t, "x": 4.0, "y": 0.0})
    ma_rows.append({
        "row_kind": "tick", "sim_time": 205.0, "state": "DISABLED", "reason": "disabled",
        "meas_valid": "", "last_meas_source_stamp": "", "est_raw_x": "", "est_raw_y": "",
        "est_filtered_x": "", "est_filtered_y": "", "uav_x": 4.0, "uav_y": 0.0,
        "setpoint_x": 4.0, "setpoint_y": 0.0,
    })

    _write_csv(run / "motion_arbiter.csv", ma_cols, ma_rows)
    _write_csv(run / "production_frames.csv",
               ["sim_time_s", "accepted_target_count", "target_actor_color", "wrong_actor", "visible_person_a"],
               pf_rows)
    _write_csv(run / "applied_xy.csv", ["sim_time", "x", "y"], ap_rows)

    res = sf.score_follow_run(run, baseline_run=base)
    assert res["g0"]["g0_pass"]
    assert res["M1"]["pass"] and res["M2"]["pass"] and res["M3"]["pass"]
    assert res["M4a"]["pass"] and res["M4b"]["pass"] and res["M4b"]["gain_pp"] > 40.0
    assert res["M5"]["pass"]
    assert res["M6"]["n"] >= 300 and res["M6"]["median_m"] <= 0.5
    assert res["pass"]

    out_json = tmp_path / "follow_out.json"
    assert sf.main([str(run), "--mode", "follow", "--baseline", str(base), "--out", str(out_json)]) == 0
    rep = json.loads(out_json.read_text())
    assert rep["mode"] == "follow" and rep["pass"] and rep["M6_pooled"]["pass"]

    # Without baseline, M4b fails and overall fails
    res_nobase = sf.score_follow_run(run)
    assert not res_nobase["M4b"]["pass"] and not res_nobase["pass"]


def test_score_fault_f1_f2_f3_f4(tmp_path):
    ma_cols = ["row_kind", "sim_time", "state", "reason"]

    # F1: kill perception -> HOLD <= 0.5s, speed <= 0.1 <= 2.0s, OFFBOARD
    f1 = tmp_path / "f1"
    _setup_run_meta(f1, tracking_follow="on")
    (f1 / "fault_injection.json").write_text(json.dumps({"fault": "F1", "inject_sim_time": 60.0}))
    _write_snapshots(f1 / "world_snapshots.jsonl", [
        _snap_rec(t, (3.0, 0.0), (7.0, 0.0), wall_ns=int(t * 1e9))
        for t in [59.0, 60.0, 61.0, 62.0, 62.5, 63.0, 64.0]
    ])
    _write_csv(f1 / "motion_arbiter.csv", ma_cols, [
        {"row_kind": "tick", "sim_time": 59.95, "state": "FOLLOWING", "reason": "following"},
        {"row_kind": "tick", "sim_time": 60.35, "state": "HOLD", "reason": "loss_timeout"},
        {"row_kind": "tick", "sim_time": 64.0, "state": "DISABLED", "reason": "disabled"},
    ])
    _write_csv(f1 / "nav_state.csv", ["sim_time", "nav_state", "arming_state", "landed"], [
        {"sim_time": 60.0, "nav_state": 14, "arming_state": 2, "landed": 0},
        {"sim_time": 63.9, "nav_state": 14, "arming_state": 2, "landed": 0},
    ])
    r1 = sf.score_fault_run(f1)
    assert r1["precondition"]["pass"] and r1["F1"]["pass"] and r1["pass"]

    # F3: kill bridge -> HOLD(pose_stale) allowed
    f3 = tmp_path / "f3"
    _setup_run_meta(f3, tracking_follow="on")
    (f3 / "fault_injection.json").write_text(json.dumps({"fault": "F3", "inject_sim_time": 60.0}))
    _write_snapshots(f3 / "world_snapshots.jsonl", [
        _snap_rec(t, (3.0, 0.0), (7.0, 0.0), wall_ns=int(t * 1e9))
        for t in [59.0, 60.0, 61.0, 62.0, 62.5, 63.0, 64.0]
    ])
    _write_csv(f3 / "motion_arbiter.csv", ma_cols, [
        {"row_kind": "tick", "sim_time": 59.95, "state": "FOLLOWING", "reason": "following"},
        {"row_kind": "tick", "sim_time": 60.25, "state": "HOLD", "reason": "pose_stale"},
        {"row_kind": "tick", "sim_time": 64.0, "state": "DISABLED", "reason": "disabled"},
    ])
    _write_csv(f3 / "nav_state.csv", ["sim_time", "nav_state", "arming_state", "landed"], [
        {"sim_time": 60.0, "nav_state": 14, "arming_state": 2, "landed": 0},
        {"sim_time": 63.9, "nav_state": 14, "arming_state": 2, "landed": 0},
    ])
    r3 = sf.score_fault_run(f3)
    assert r3["F3"]["pass"] and r3["pass"]

    # F2: kill arbiter -> applied_xy freezes within <= 0.6s, PX4 stays OFFBOARD
    f2 = tmp_path / "f2"
    _setup_run_meta(f2, tracking_follow="on")
    (f2 / "fault_injection.json").write_text(json.dumps({
        "fault": "F2", "inject_sim_time": 60.0, "land_sim_time": 64.0,
    }))
    _write_snapshots(f2 / "world_snapshots.jsonl", [
        _snap_rec(t, (3.0, 0.0), (7.0, 0.0), wall_ns=int(t * 1e9))
        for t in [59.0, 60.0, 61.0, 62.0, 63.0, 64.0]
    ])
    _write_csv(f2 / "motion_arbiter.csv", ma_cols, [
        {"row_kind": "tick", "sim_time": 59.95, "state": "FOLLOWING", "reason": "following"},
    ])
    _write_csv(f2 / "applied_xy.csv", ["sim_time", "x", "y"], [
        {"sim_time": 60.0, "x": 3.00, "y": 0.0},
        {"sim_time": 60.2, "x": 3.10, "y": 0.0},
        {"sim_time": 60.5, "x": 3.25, "y": 0.0},
        {"sim_time": 60.7, "x": 3.25, "y": 0.0},
        {"sim_time": 61.0, "x": 3.25, "y": 0.0},
    ])
    _write_csv(f2 / "nav_state.csv", ["sim_time", "nav_state", "arming_state", "landed"], [
        {"sim_time": 60.0, "nav_state": 14, "arming_state": 2, "landed": 0},
        {"sim_time": 63.5, "nav_state": 14, "arming_state": 2, "landed": 0},
    ])
    r2 = sf.score_fault_run(f2)
    assert r2["F2"]["pass"] and r2["F2"]["applied_xy"]["freeze_latency_s"] <= 0.6 and r2["pass"]

    # F2 fail if applied_xy keeps moving past 0.6s
    _write_csv(f2 / "applied_xy.csv", ["sim_time", "x", "y"], [
        {"sim_time": 60.0, "x": 3.00, "y": 0.0},
        {"sim_time": 60.8, "x": 3.40, "y": 0.0},
        {"sim_time": 61.0, "x": 3.50, "y": 0.0},
    ])
    assert not sf.score_fault_run(f2)["pass"]

    # F4: kill altitude_control -> AUTO_RTL <= 8s, disarm in RTL, actor clearance >= 2.0 m
    f4 = tmp_path / "f4"
    _setup_run_meta(f4, tracking_follow="on")
    (f4 / "fault_injection.json").write_text(json.dumps({"fault": "F4", "inject_sim_time": 60.0}))
    _write_snapshots(f4 / "world_snapshots.jsonl", [
        _snap_rec(t, (4.0 - max(0.0, t - 65.0) * 0.4, 0.0), (8.0, 0.0), wall_ns=int(t * 1e9))
        for t in [59.0, 60.0, 65.0, 70.0, 75.0]
    ])
    _write_csv(f4 / "motion_arbiter.csv", ma_cols, [
        {"row_kind": "tick", "sim_time": 59.95, "state": "FOLLOWING", "reason": "following"},
    ])
    _write_csv(f4 / "nav_state.csv", ["sim_time", "nav_state", "arming_state", "landed"], [
        {"sim_time": 60.0, "nav_state": 14, "arming_state": 2, "landed": 0},
        {"sim_time": 65.5, "nav_state": 5, "arming_state": 2, "landed": 0},
        {"sim_time": 74.0, "nav_state": 5, "arming_state": 2, "landed": 1},
        {"sim_time": 75.0, "nav_state": 5, "arming_state": 1, "landed": 1},
    ])
    r4 = sf.score_fault_run(f4)
    assert r4["F4"]["pass"] and r4["F4"]["min_rtl_actor_distance_m"] >= 2.0 and r4["pass"]

    # F4 fail if an actor violates 2.0 m clearance during RTL
    _write_snapshots(f4 / "world_snapshots.jsonl", [
        _snap_rec(t, (4.0 - max(0.0, t - 65.0) * 0.4, 0.0), (8.0, 0.0),
                  b_ned=(2.0, 0.5), wall_ns=int(t * 1e9))
        for t in [59.0, 60.0, 65.0, 70.0, 75.0]
    ])
    r4_bad = sf.score_fault_run(f4)
    assert not r4_bad["F4"]["rtl_clearance_pass"] and not r4_bad["pass"]

    # Precondition fails when UAV < 2.0 m from hold reference at inject time
    f1_close = tmp_path / "f1_close"
    _setup_run_meta(f1_close, tracking_follow="on")
    (f1_close / "fault_injection.json").write_text(json.dumps({"fault": "F1", "inject_sim_time": 60.0}))
    _write_snapshots(f1_close / "world_snapshots.jsonl", [
        _snap_rec(t, (1.0, 0.0), (5.0, 0.0), wall_ns=int(t * 1e9))
        for t in [59.0, 60.0, 61.0, 62.0, 62.5, 63.0, 64.0]
    ])
    _write_csv(f1_close / "motion_arbiter.csv", ma_cols, [
        {"row_kind": "tick", "sim_time": 59.95, "state": "FOLLOWING", "reason": "following"},
        {"row_kind": "tick", "sim_time": 60.35, "state": "HOLD", "reason": "loss_timeout"},
        {"row_kind": "tick", "sim_time": 64.0, "state": "DISABLED", "reason": "disabled"},
    ])
    _write_csv(f1_close / "nav_state.csv", ["sim_time", "nav_state", "arming_state", "landed"], [
        {"sim_time": 60.0, "nav_state": 14, "arming_state": 2, "landed": 0},
        {"sim_time": 63.9, "nav_state": 14, "arming_state": 2, "landed": 0},
    ])
    r1_close = sf.score_fault_run(f1_close)
    assert not r1_close["precondition"]["pass"] and not r1_close["pass"]


def test_load_applied_xy_formats(tmp_path):
    d1 = tmp_path / "jsonl"
    d1.mkdir()
    (d1 / "applied_xy.jsonl").write_text(
        json.dumps({"sim_time": 10.0, "point": {"x": 1.2, "y": -0.3}}) + "\n",
        encoding="utf-8",
    )
    assert sf.load_applied_xy(d1) == [(10.0, 1.2, -0.3, "sim")]

    d2 = tmp_path / "log"
    d2.mkdir()
    (d2 / "applied_xy.log").write_text(
        "header:\n  stamp:\n    sec: 12\n    nanosec: 500000000\n"
        "point:\n  x: 2.0\n  y: 1.5\n  z: -3.0\n---\n",
        encoding="utf-8",
    )
    assert sf.load_applied_xy(d2) == [(12.5, 2.0, 1.5, "wall")]


def test_uav_height_no_base_link_double_offset(tmp_path):
    """custom_x500_gimbal_down origin IS base_link; z=3.00 m must not gain +0.24 m."""
    snaps = tmp_path / "world_snapshots.jsonl"
    _write_snapshots(snaps, [
        {
            "actual": 45.0,
            "wall_ns": 45_000_000_000,
            "entities": {
                "custom_x500_gimbal_down": {"position": [0.5, -1.0, 3.00]},
                "person_a": {"position": [0.0, 2.0, 1.0]},
            },
        },
    ])
    loaded = sf.load_world_snapshots(snaps)
    assert len(loaded["uav"]) == 1
    assert loaded["uav"][0] == (45.0, 1.0, 0.5, 3.00)

    pose_trace = tmp_path / "actor_pose_trace.log"
    pose_trace.write_text(
        "header {\n  stamp {\n    sec: 45\n    nsec: 0\n  }\n}\n"
        "pose {\n  name: \"custom_x500_gimbal_down\"\n"
        "  position {\n    x: 0.5\n    y: -1.0\n    z: 3.00\n  }\n"
        "  orientation {\n    w: 1.0\n  }\n}\n",
        encoding="utf-8",
    )
    assert sf.parse_pose_trace(pose_trace) == [(45.0, 1.0, 0.5, 3.00)]




# ---- B7c C7: IMU gap run validity ---------------------------------------------------
def _with_gaps(ts, at_times, gap=0.036):
    out = []
    shift = 0.0
    marks = sorted(at_times)
    for t in ts:
        while marks and t >= marks[0]:
            shift += gap
            marks.pop(0)
        out.append(t + shift)
    return out


def test_imu_gap_check_counts_only_inside_window():
    ts = _with_gaps(CLEAN_IMU[:10000], [5.0, 20.0, 30.0])  # 0..40 s
    assert sf.imu_gap_check(ts)["imu_gap_count"] == 3
    r = sf.imu_gap_check(ts, 10.0, 40.0)
    assert r["imu_gap_count"] == 2 and r["imu_valid"]
    r3 = sf.imu_gap_check(_with_gaps(CLEAN_IMU[:10000], [5.0, 10.0, 15.0]), 0.0, 40.0)
    assert r3["imu_gap_count"] == 3 and not r3["imu_valid"]


def test_imu_gap_threshold_is_32ms():
    ts = [0.0, 0.004, 0.035, 0.039, 0.071]  # 31 ms then 32 ms
    assert sf.imu_gap_check(ts)["imu_gap_count"] == 1


def test_imu_missing_is_invalid():
    assert not sf.imu_gap_check(None)["imu_valid"]
    assert not sf.imu_gap_check([])["imu_valid"]


def test_g0_invalid_run_never_passes(tmp_path, monkeypatch):
    run = tmp_path / "r_imu"
    _setup_run_meta(run)
    snaps = {"wall_samples": [(0.0, 10.0), (1.0, 11.0), (2.0, 12.0), (3.0, 13.0)]}
    assert sf.g0_checks(run, snapshots=snaps)["g0_pass"]
    bad = _with_gaps(CLEAN_IMU, [40.0, 50.0, 60.0])
    monkeypatch.setattr(sf, "load_imu_timestamps", lambda r: bad)
    g0 = sf.g0_checks(run, snapshots=snaps)
    assert g0["imu_gap_count"] == 3 and g0["run_validity"] == "INVALID" and not g0["g0_pass"]
    monkeypatch.setattr(sf, "load_imu_timestamps", lambda r: None)
    assert not sf.g0_checks(run, snapshots=snaps)["g0_pass"]


def test_g0_imu_window_uses_enable_disable(tmp_path, monkeypatch):
    run = tmp_path / "r_win"
    _setup_run_meta(run)
    snaps = {"wall_samples": [(0.0, 10.0), (1.0, 11.0), (2.0, 12.0)]}
    # three gaps before enable (t < 30 s) must not count
    monkeypatch.setattr(sf, "load_imu_timestamps",
                        lambda r: _with_gaps(CLEAN_IMU, [5.0, 10.0, 15.0]))
    rows = [{"row_kind": "tick", "sim_time": 10.0, "state": "DISABLED"},
            {"row_kind": "tick", "sim_time": 30.0, "state": "WAIT_TARGET"},
            {"row_kind": "tick", "sim_time": 200.0, "state": "DISABLED"}]
    g0 = sf.g0_checks(run, ma_rows=rows, snapshots=snaps)
    assert g0["imu_gap_count"] == 0 and g0["imu_valid"]
