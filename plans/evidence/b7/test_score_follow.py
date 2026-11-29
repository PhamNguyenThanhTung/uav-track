import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import score_follow as sf  # noqa: E402


def tick(t, state="FOLLOWING", valid=1, reason="", raw=(5.0, 0.0), filt=(5.0, 0.0),
         uav=(1.0, 0.0), sp=(1.0, 0.0)):
    return {"row_kind": "tick", "sim_time": t, "state": state, "reason": reason,
            "meas_valid": valid, "est_raw_x": raw[0], "est_raw_y": raw[1],
            "est_filtered_x": filt[0], "est_filtered_y": filt[1],
            "uav_x": uav[0], "uav_y": uav[1], "setpoint_x": sp[0], "setpoint_y": sp[1]}


def truth(t):
    return (5.0, 0.0)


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


def test_s1_gate_needs_samples_and_thresholds():
    ok = [{"errors": [0.2] * 100} for _ in range(3)]
    assert sf.gate_s1(ok)["pass"]
    assert not sf.gate_s1([{"errors": [0.2] * 100}, {"errors": [0.2] * 50}, ok[0]])["pass"]
    assert not sf.gate_s1([{"errors": [0.6] * 100} for _ in range(3)])["pass"]


def test_s2_latency_and_stale_following():
    rows = [tick(1.0), tick(1.1), tick(1.5, state="HOLD", valid=0, reason="loss_timeout")]
    r = sf.loss_timeout_checks(rows)
    assert r["a_pass"] and r["b_pass"] and r["c_pass"]
    late = [tick(1.0), tick(1.6, state="HOLD", valid=0, reason="loss_timeout")]
    assert not sf.loss_timeout_checks(late)["a_pass"]
    stale = [tick(1.0), tick(1.6, valid=0)]
    assert not sf.loss_timeout_checks(stale)["b_pass"]
    assert not sf.loss_timeout_checks([tick(1.0)])["c_pass"]


def test_s3_geofence_and_min_distance():
    assert sf.setpoint_violations([tick(1.0, sp=(3.0, 0.0), filt=(6.0, 0.0))])["pass"]
    assert sf.setpoint_violations([tick(1.0, sp=(8.5, 0.0))])["geofence_violations"] == 1
    assert sf.setpoint_violations([tick(1.0, sp=(4.0, 0.0), filt=(5.0, 0.0))])[
        "min_distance_violations"] == 1


def test_wrong_accept_counts():
    ok = [{"accepted_target_count": "1", "wrong_actor": "0", "initial_target_actor": "person_a",
           "visible_person_a": "1"}]
    assert sf.wrong_accept_counts(ok)["pass"]
    bad = ok + [{"accepted_target_count": "1", "wrong_actor": "1",
                 "initial_target_actor": "person_a", "visible_person_a": "1"},
                {"accepted_target_count": "1", "wrong_actor": "0",
                 "initial_target_actor": "person_a", "visible_person_a": "0"}]
    r = sf.wrong_accept_counts(bad)
    assert r["wrong"] == 1 and r["accept_when_absent"] == 1 and not r["pass"]


def test_speed_max_sliding_window():
    track = [(i * 0.1, i * 0.1 * 0.4, 0.0) for i in range(30)]
    assert abs(sf.speed_max(track) - 0.4) < 1e-6
    jump = track[:10] + [(1.0, 5.0, 0.0)]
    assert sf.speed_max(jump) > 5.0


def test_m2_checks():
    track = [(i * 0.1, 0.1 * i * 0.3, 0.0) for i in range(20)]
    alt = [(t, 3.0) for t, _, _ in track]
    r = sf.m2_checks(track, alt, [lambda t: (10.0, 0.0)], [(1.0, 0.0)], [(1.0, 0.0)])
    assert r["speed_pass"] and r["alt_pass"] and r["setpoint_geofence_pass"] and r["actor_distance_pass"]
    r = sf.m2_checks(track, [(0, 3.5)], [lambda t: (0.5, 0.0)], [(9.0, 0.0)], [])
    assert not r["alt_pass"] and not r["setpoint_geofence_pass"] and not r["actor_distance_pass"]


def test_m3_loss_events():
    still = [(t * 0.1, 1.0, 0.0) for t in range(80)]
    ev = sf.m3_loss_events([1.0, 5.0], still, [(0.0, 8.0)])
    assert len(ev["events"]) == 2 and ev["pass"]  # the final accept also starts a loss
    moving = [(t * 0.1, 1.0 + t * 0.1 * 0.5, 0.0) for t in range(80)]
    assert not sf.m3_loss_events([1.0, 5.0], moving, [(0.0, 8.0)])["pass"]
    assert sf.m3_loss_events([1.0, 2.0, 3.0, 4.0, 5.0, 6.0, 7.0, 8.0], still, [(0.0, 8.0)])["events"][:-1] == []


def test_m4a_skips_engage_window():
    samples = [(t * 0.5, "FOLLOWING", 4.0 if t > 6 else 9.0) for t in range(20)]
    r = sf.m4a_distance_fraction(samples, engage_times=[0.0])
    assert r["pass"] and r["n"] == 14


def test_parse_pose_trace(tmp_path):
    p = tmp_path / "trace.log"
    p.write_text(
        'header {\n  stamp {\n    sec: 4\n    nsec: 500000000\n  }\n}\n'
        'pose {\n  name: "custom_x500_gimbal_down"\n  id: 8\n  position {\n    x: 1.0\n'
        '    y: 1.0\n    z: 2.76\n  }\n  orientation {\n    x: 0.0\n    w: 1\n  }\n}\n'
        'pose {\n  name: "other"\n  position {\n    x: 9\n  }\n  orientation {\n    w: 1\n  }\n}\n')
    out = sf.parse_pose_trace(p)
    assert len(out) == 1
    t, n, e, h = out[0]
    assert abs(t - 4.5) < 1e-9 and n == 3.0 and e == 1.0 and abs(h - 3.0) < 1e-9
