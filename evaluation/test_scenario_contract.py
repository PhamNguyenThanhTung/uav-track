import pytest
from scenario_contract import Scenario,nearest_index,first_difference


def test_fixed_schedule_uses_only_sim_time_and_frame_tolerance():
    scenario=Scenario()
    for stamp in (30.,38.,39.,40.,40.036,41.,42.,50.004,62.032,66.,82.,102.,162.,188.,236.):
        scenario.update(stamp,ready=True,enrolled=stamp>=41)
    assert [r["stage"] for r in scenario.transitions]==["enrollment","A","B","C","D","E","F","G","end"]
    assert all(r["within_tolerance"] for r in scenario.transitions)
    assert not scenario.permits_image(39.999) and scenario.permits_image(40.)
    assert scenario.transitions[1]["planned"]==50.


def test_readiness_enrollment_and_clock_failure():
    with pytest.raises(ValueError,match="readiness"):
        Scenario().update(39.)
    scenario=Scenario()
    scenario.update(40.,ready=True)
    with pytest.raises(ValueError,match="enrollment"):
        scenario.update(42.)
    scenario=Scenario()
    scenario.update(38.,ready=True)
    with pytest.raises(ValueError,match="reversed"):
        scenario.update(37.)
    scenario.update(50.1,ready=True,enrolled=True)
    assert not scenario.transitions[-1]["within_tolerance"]


def test_time_alignment_and_first_divergence():
    assert nearest_index([40.,40.036,40.068],40.035)==1
    assert nearest_index([40.],40.2) is None
    assert first_difference([dict(time=40.,id=1)],[dict(time=40.02,id=2)],"id")["field"]=="id"


def test_camera_readiness_requires_increasing_stable_samples():
    from scenario_contract import camera_sequence_ready
    assert camera_sequence_ready([(1.,1280,720),(1.036,1280,720),(1.068,1280,720)])
    assert not camera_sequence_ready([(1.,1280,720)])
    assert not camera_sequence_ready([(1.,1280,720),(1.,1280,720),(1.068,1280,720)])
    assert not camera_sequence_ready([(1.,1280,720),(1.036,640,480),(1.068,640,480)])


def test_launcher_forwards_zero_seed_in_actual_argument_builder(tmp_path):
    import os
    from pathlib import Path
    import subprocess
    source=(Path(__file__).resolve().parents[1]/"simulation/run_tracking_3_people_test.sh").read_text()
    block=source[source.index("gazebo_args=("):source.index('start gazebo gz "${gazebo_args[@]}"')]
    env=os.environ | {"TRACKING_GZ_SEED":"0","WORLD_FILE":str(tmp_path/"world.sdf")}
    result=subprocess.check_output(["bash","-c",block+'\nprintf "%s\\n" "${gazebo_args[@]}"'],env=env,text=True)
    assert result.splitlines()==["sim","-r","-s",str(tmp_path/"world.sdf"),"--seed","0"]
