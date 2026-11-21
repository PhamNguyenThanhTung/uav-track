"""Exercise the actual node consumer with evaluation SHADOW routing."""
import sys
from pathlib import Path

sys.path.insert(0,str(Path(__file__).resolve().parents[1]/"src/uav_perception/test"))

from test_target_guard_pipeline import _node_harness, _observation, _image
from uav_perception import perception_node
from provisional_modes import route


def test_shadow_keeps_native_detection_timer_and_gimbal_semantics(monkeypatch):
    node=_node_harness([
        [_observation([1.,0.,0.])],
        [_observation([.7,.71414284,0.])],
    ])
    original=perception_node.camera_target
    records=[]

    def shadow(*args,**kwargs):
        record,camera=route("SHADOW",original(*args,**kwargs))
        if record is not None:
            records.append(record)
        return camera

    monkeypatch.setattr(perception_node,"camera_target",shadow)
    perception_node.PerceptionNode.process_frame(node,_image(100.))
    perception_node.PerceptionNode.process_frame(node,_image(100.1))
    assert len(records)==1 and records[0].provisional
    assert node.gimbal_controller.calls==1
    assert not node.detections_pub.messages[-1].detections
    assert node.target_manager.last_track_seen_time==100.
    assert node.target_manager.accepted_observation_count==1
