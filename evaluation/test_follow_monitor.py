import json
import math
import subprocess
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import follow_monitor as fm  # noqa: E402


def _snap(t, uav_xy=(0.0, 1.0), a_xy=(0.0, 5.0), b_xy=(-6.0, 9.0), c_xy=(7.0, 3.0)):
    return {
        "actual": t,
        "entities": {
            "custom_x500_gimbal_down": {"position": [uav_xy[0], uav_xy[1], 3.0]},
            "person_a": {"position": [a_xy[0], a_xy[1], 1.0]},
            "person_b": {"position": [b_xy[0], b_xy[1], 1.0]},
            "person_c": {"position": [c_xy[0], c_xy[1], 1.0]},
        },
    }


def test_ned_to_enu():
    assert fm.ned_to_enu(0.0, 0.0) == (0.0, -2.0)
    assert fm.ned_to_enu(3.0, 1.0) == (1.0, 1.0)


def test_point_to_segment_distance_xy():
    assert abs(fm.point_to_segment_distance_xy(3.0, 0.0, 0.0, -2.0, 0.0, 4.0) - 3.0) < 1e-9
    assert abs(fm.point_to_segment_distance_xy(0.0, 6.0, 0.0, -2.0, 0.0, 4.0) - 2.0) < 1e-9
    assert abs(fm.point_to_segment_distance_xy(3.0, 4.0, 0.0, 0.0, 0.0, 0.0) - 5.0) < 1e-9


def test_read_latest_snapshot_handles_partial_trailing_line(tmp_path):
    p = tmp_path / "world_snapshots.jsonl"
    first = _snap(10.0)
    second = _snap(10.05)
    p.write_text(json.dumps(first) + "\n" + json.dumps(second) + "\n{\"actual\": 10.1, \"ent", encoding="utf-8")
    latest = fm.read_latest_snapshot(p)
    assert latest is not None and latest["actual"] == 10.05


def test_evaluate_fault_condition_requires_following_and_displacement():
    base = dict(
        sim_time=65.0,
        arbiter_status={"state": "FOLLOWING"},
        status_rx_sim_time=65.0,
        local_pos=(3.0, 0.0, -3.0, True),
        pos_rx_sim_time=65.0,
        snapshot=_snap(65.0, uav_xy=(0.0, 1.0)),
    )
    ok, details = fm.evaluate_fault_condition(**base)
    assert ok and math.isclose(details["displacement_m"], 3.0)

    # Not FOLLOWING
    bad_state = {**base, "arbiter_status": {"state": "HOLD"}}
    assert not fm.evaluate_fault_condition(**bad_state)[0]

    # Stale status
    stale = {**base, "status_rx_sim_time": 64.0}
    assert not fm.evaluate_fault_condition(**stale)[0]

    # Insufficient displacement
    near = {**base, "local_pos": (1.5, 0.0, -3.0, True), "snapshot": _snap(65.0, uav_xy=(0.0, -0.5))}
    assert not fm.evaluate_fault_condition(**near)[0]

    # Before min_sim_time
    early = {**base, "min_sim_time": 70.0}
    assert not fm.evaluate_fault_condition(**early)[0]


def test_evaluate_fault_condition_f4_checks_rtl_clearance():
    # UAV at ENU (0, 2) -> home ENU (0, -2). Segment is x=0, y in [-2, 2].
    # Actor A at (0, 6) is 4 m clear; B at (-6, 9) and C at (7, 3) are >= 7 m clear.
    safe = _snap(70.0, uav_xy=(0.0, 2.0), a_xy=(0.0, 6.0), b_xy=(-6.0, 9.0), c_xy=(7.0, 3.0))
    ok, details = fm.evaluate_fault_condition(
        sim_time=70.0,
        arbiter_status={"state": "FOLLOWING"},
        status_rx_sim_time=70.0,
        local_pos=(4.0, 0.0, -3.0, True),
        pos_rx_sim_time=70.0,
        snapshot=safe,
        rtl_clearance_m=3.0,
    )
    assert ok and details["min_rtl_actor_clearance_m"] >= 3.0

    # Actor C crosses the RTL line at (1.5, 0.0) -> clearance 1.5 m < 3.0 m -> blocked!
    unsafe = _snap(70.0, uav_xy=(0.0, 2.0), a_xy=(0.0, 6.0), b_xy=(-6.0, 9.0), c_xy=(1.5, 0.0))
    ok_unsafe, details_unsafe = fm.evaluate_fault_condition(
        sim_time=70.0,
        arbiter_status={"state": "FOLLOWING"},
        status_rx_sim_time=70.0,
        local_pos=(4.0, 0.0, -3.0, True),
        pos_rx_sim_time=70.0,
        snapshot=unsafe,
        rtl_clearance_m=3.0,
    )
    assert not ok_unsafe and details_unsafe["reason"] == "rtl_clearance_below_min"

    # Missing snapshot blocks F4
    no_snap_ok, no_snap_details = fm.evaluate_fault_condition(
        sim_time=70.0,
        arbiter_status={"state": "FOLLOWING"},
        status_rx_sim_time=70.0,
        local_pos=(4.0, 0.0, -3.0, True),
        pos_rx_sim_time=70.0,
        snapshot=None,
        rtl_clearance_m=3.0,
    )
    assert not no_snap_ok and no_snap_details["reason"] == "snapshot_unavailable_for_rtl_check"


def test_kill_process_group():
    proc = subprocess.Popen(["sleep", "30"], start_new_session=True)
    try:
        assert fm.kill_process_group(proc.pid)
        rc = proc.wait(timeout=1.0)
        assert rc != 0
    finally:
        if proc.poll() is None:
            proc.kill()
