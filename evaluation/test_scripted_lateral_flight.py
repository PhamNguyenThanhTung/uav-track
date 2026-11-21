"""Bounds and stale-telemetry behavior for the simulation-only maneuver."""
from types import SimpleNamespace
import time

import numpy as np

from scripted_lateral_flight import lateral_offset, LateralTestControl


def test_scripted_offset_is_bounded_slow_and_returns_to_original_horizontal_reference():
    times = np.arange(0.,240.,.1)
    offsets = np.asarray([lateral_offset(t) for t in times])
    assert offsets.min() >= 0 and offsets.max() <= .6+1e-9
    assert np.abs(np.diff(offsets)/.1).max() <= .06+1e-9
    assert lateral_offset(115.) == lateral_offset(155.) == 0.
    assert lateral_offset(135.) == .6


def test_stale_flight_telemetry_does_not_publish_a_setpoint():
    # Any access to a publisher would fail: stale telemetry must return first.
    node = SimpleNamespace(reference=[0.,0.,-3.,0.], last_rx=time.monotonic()-2.)
    LateralTestControl.tick(node)


def test_canonical_reference_initialization():
    params = {
        'canonical_x_m': 0.0,
        'canonical_y_m': 0.0,
        'canonical_yaw_rad': 1.6733
    }
    node = SimpleNamespace(
        reference=None, position=None, last_rx=None,
        get_parameter=lambda p: SimpleNamespace(value=params[p])
    )
    msg = SimpleNamespace(xy_valid=True, z_valid=True, heading_good_for_control=True,
                          x=2.5, y=-1.8, z=-2.95, heading=0.5)
    LateralTestControl.position_cb(node, msg)
    assert node.reference == [0.0, 0.0, -2.95, 1.6733]


def test_fallback_reference_initialization_when_parameters_nan():
    params = {
        'canonical_x_m': float('nan'),
        'canonical_y_m': float('nan'),
        'canonical_yaw_rad': float('nan')
    }
    node = SimpleNamespace(
        reference=None, position=None, last_rx=None,
        get_parameter=lambda p: SimpleNamespace(value=params[p])
    )
    msg = SimpleNamespace(xy_valid=True, z_valid=True, heading_good_for_control=True,
                          x=1.25, y=-0.75, z=-2.98, heading=1.67)
    LateralTestControl.position_cb(node, msg)
    assert node.reference == [1.25, -0.75, -2.98, 1.67]
