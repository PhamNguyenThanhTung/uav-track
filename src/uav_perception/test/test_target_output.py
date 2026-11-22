import pickle
import pytest

from uav_perception.target_identity import TargetIdentityManager
from uav_perception.target_output import TargetOutput, camera_target, normalize_provisional_mode, route_camera_output


def observation(feature=(1., 0.), **fields):
    return dict(track_id="1", bbox=[20., 20., 60., 100.], confidence=.95,
                feature=list(feature), appearance_aux=[1., 0.], time_since_update=0) | fields


def advance(manager, obs, now):
    before=(manager.tracking_status, manager.active_tracker_id, manager._overlap_unresolved)
    manager.update(obs, now, image_size=(200,200))
    frozen=pickle.dumps(manager.__dict__)
    output=camera_target(manager, obs, before, round(now*1e9), True)
    assert pickle.dumps(manager.__dict__) == frozen
    return output


def test_eligible_dip_native_accept_and_sequence_parity():
    manager=TargetIdentityManager(debug_enabled=False)
    control=TargetIdentityManager(debug_enabled=False)
    assert advance(manager,[observation()],1.).provisional is False
    control.update([observation()],1.,image_size=(200,200))
    for time in (1.1,1.2,1.3):
        obs=[observation((.7,.71414284))]
        result=advance(manager,obs,time)
        control.update(obs,time,image_size=(200,200))
        assert result.provisional and result.bbox == tuple(obs[0]["bbox"])
        assert manager.tracked_bbox is None
        assert pickle.dumps(manager.__dict__)==pickle.dumps(control.__dict__)
    assert camera_target(manager,obs,("UNCERTAIN","1",False),1300000000,False) is None
    manager.mark_stream_stale(4.)
    assert manager.tracking_status=="LOST" and manager.last_track_seen_time==1.
    assert camera_target(manager,[],("UNCERTAIN","1",False),4000000000,False) is None
    manager.reset()
    assert camera_target(manager,[],("UNCERTAIN","1",False),4100000000,True) is None


@pytest.mark.parametrize("fields",[
    {"track_id":"2"}, {"time_since_update":1},
    {"bbox":[20.,20.,60.,150.]}, {"bbox":[140.,20.,180.,100.]},
])
def test_ineligible_observations(fields):
    manager=TargetIdentityManager()
    advance(manager,[observation()],1.)
    assert advance(manager,[observation((.7,.71414284),**fields)],1.1) is None


def test_overlap_crowded_competitor_and_expiry():
    for kind in ("overlap","crowded","competitor"):
        manager=TargetIdentityManager()
        advance(manager,[observation()],1.)
        obs=[observation((.7,.71414284))]
        if kind=="overlap":
            manager._overlap_unresolved=True
        else:
            obs.append(observation((1.,0.),track_id="2",
                                   bbox=[22.,20.,62.,100.] if kind=="crowded" else [65.,20.,105.,100.]))
        assert advance(manager,obs,1.1) is None


@pytest.mark.parametrize("field,value", [
    ("motion_valid",False),("motion_error",10000.),
    ("clean_crop",False),("ambiguous_crop",True),("truncated_crop",True),
])
def test_each_crop_and_motion_gate_rejects(field,value):
    manager=TargetIdentityManager()
    advance(manager,[observation()],1.)
    obs=[observation((.7,.71414284))]
    before=(manager.tracking_status,manager.active_tracker_id,manager._overlap_unresolved)
    manager.update(obs,1.1,image_size=(200,200))
    setattr(manager._debug_candidates[0],field,value)
    frozen=pickle.dumps(manager.__dict__)
    assert camera_target(manager,obs,before,1100000000,True) is None
    assert pickle.dumps(manager.__dict__)==frozen


@pytest.mark.parametrize("mode", ["off", "shadow", "on"])
@pytest.mark.parametrize("kind", ["none", "trusted", "provisional"])
def test_route_camera_output_matrix(mode, kind):
    if kind == "none":
        inp = None
    elif kind == "trusted":
        inp = TargetOutput(bbox=(10., 10., 20., 20.), raw_id="1", source_stamp_ns=1000, provisional=False)
    else:
        inp = TargetOutput(bbox=(10., 10., 20., 20.), raw_id="1", source_stamp_ns=1000, provisional=True)

    out = route_camera_output(inp, mode)
    if kind == "provisional":
        if mode == "on":
            assert out == inp
        else:
            assert out is None
    else:
        assert out == inp


def test_route_camera_output_invalid_mode():
    with pytest.raises(ValueError, match="camera_provisional_mode must be one of"):
        route_camera_output(None, "invalid_mode")


@pytest.mark.parametrize("value,expected", [
    ("off", "off"), ("SHADOW", "shadow"), (" On ", "on"),
    # ROS 2 parses `-p camera_provisional_mode:=off|on` as YAML 1.1 booleans.
    (False, "off"), (True, "on"),
])
def test_normalize_provisional_mode_accepts_cli_yaml_booleans(value, expected):
    assert normalize_provisional_mode(value) == expected


@pytest.mark.parametrize("value", ["bogus", "", 0, 1, None, 1.0])
def test_normalize_provisional_mode_rejects_other_values(value):
    with pytest.raises(ValueError, match="camera_provisional_mode must be one of"):
        normalize_provisional_mode(value)
