import json

import pytest

from uav_perception.select_target import build_request, parse_args


def test_id_request():
    assert json.loads(build_request(parse_args(['--id', '5']))) == {'track_id': '5'}


def test_click_request():
    assert json.loads(build_request(parse_args(['--click', '640', '360']))) == {'x': 640.0, 'y': 360.0}


def test_requires_exactly_one_choice():
    with pytest.raises(SystemExit):
        parse_args([])
    with pytest.raises(SystemExit):
        parse_args(['--id', '1', '--click', '1', '2'])
