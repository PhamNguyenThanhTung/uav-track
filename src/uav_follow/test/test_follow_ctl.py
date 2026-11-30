import json

import pytest

from uav_follow.follow_ctl import format_status, parse_args


def test_format_status_full():
    raw = json.dumps({'state': 'FOLLOWING', 'reason': 'ok', 'meas_valid': True, 'range_m': 4.0,
                      'engage_count': 3, 'consecutive_rejects': 0})
    out = format_status(raw)
    assert 'state=FOLLOWING' in out and 'range_m=4.00' in out and 'target_valid=True' in out


def test_format_status_missing_range():
    out = format_status(json.dumps({'state': 'HOLD', 'range_m': None}))
    assert 'state=HOLD' in out and 'range_m=n/a' in out


def test_format_status_garbage():
    assert 'unreadable' in format_status('not json')


def test_parse_args():
    assert parse_args(['on']).command == 'on'
    assert parse_args(['status', '--timeout', '2']).timeout == 2.0
    with pytest.raises(SystemExit):
        parse_args(['maybe'])
