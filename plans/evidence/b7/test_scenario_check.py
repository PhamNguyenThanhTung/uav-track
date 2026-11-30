import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
import scenario_check as sc  # noqa: E402

DT = 0.05


def _details(yaw_fn, t0=30.0, t1=262.0, follow_fn=lambda t: True, clamp_fn=lambda t: False):
    n = int(round((t1 - t0) / DT))
    return [(t0 + i * DT, yaw_fn(t0 + i * DT), clamp_fn(t0 + i * DT), follow_fn(t0 + i * DT))
            for i in range(n + 1)]


def test_r1_passes_with_centered_yaw():
    r = sc.yaw_margin_check(_details(lambda t: -1.56))
    assert r["r1_yaw_margin_ok"]


def test_r1_fails_when_yaw_approaches_verified_edge():
    # 0.05 rad inside yaw_valid_min for 110-135 s, as in the B7b world
    r = sc.yaw_margin_check(_details(lambda t: -2.04 if 110 <= t < 135 else -1.56))
    assert not r["r1_yaw_margin_ok"]
    assert r["min_margin_rad"]["40-185"][0] < sc.R1_MIN_YAW_MARGIN


def test_r1_skips_three_seconds_after_engage():
    follow = lambda t: not (198.0 <= t < 210.0)  # noqa: E731
    yaw = lambda t: -2.085 if 210.0 <= t < 212.9 else -1.56  # noqa: E731
    assert sc.yaw_margin_check(_details(yaw, follow_fn=follow))["r1_yaw_margin_ok"]
    yaw_late = lambda t: -2.085 if 210.0 <= t < 213.5 else -1.56  # noqa: E731
    assert not sc.yaw_margin_check(_details(yaw_late, follow_fn=follow))["r1_yaw_margin_ok"]


def test_r1_ignores_non_following_ticks():
    follow = lambda t: not (110 <= t < 135)  # noqa: E731
    r = sc.yaw_margin_check(_details(lambda t: -2.30 if 110 <= t < 135 else -1.56,
                                     follow_fn=follow))
    assert r["r1_yaw_margin_ok"]


def test_r1_empty_is_not_ok():
    assert not sc.yaw_margin_check([])["r1_yaw_margin_ok"]


def test_r2_reports_clamps_inside_window_only():
    r = sc.geofence_clamp_check(_details(lambda t: -1.56, clamp_fn=lambda t: 75 <= t < 80))
    assert r["clamped_ticks"] == 100 and r["first_clamp_s"] == 75.0
    r_out = sc.geofence_clamp_check(_details(lambda t: -1.56, clamp_fn=lambda t: t >= 190))
    assert r_out["clamped_ticks"] == 0


def test_current_scenario_meets_r1_and_overall_check():
    out, _ = sc.report()
    assert out["r1_yaw_margin"]["r1_yaw_margin_ok"]
    assert out["clearance_ok"]


def test_r4_fails_without_hold_retreat_and_passes_with_it():
    mask = sc.load_accept_mask()
    assert not sc.r4_check(mask, shifts=(0.0, -5.0), hold_retreat=False)["r4_ok"]
    r = sc.r4_check(mask, hold_retreat=True)
    assert r["r4_ok"] and r["worst_m_t"]["person_a"][0] >= 3.0
