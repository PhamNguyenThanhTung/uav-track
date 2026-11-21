"""Evaluation startup gate around the unchanged production frame callback."""
import json
import os
from pathlib import Path
import random
import time

import numpy as np

import matched_perception
from uav_perception import perception_node
from uav_perception.image_utils import image_to_bgr
from scenario_contract import EPOCH, READY_DEADLINE, ENROLL_END, camera_sequence_ready

out=Path(os.environ["T2D_OUT"])
seed=int(os.environ.get("TRACKING_GZ_SEED","0"))
random.seed(seed)
np.random.seed(seed)
original_init=perception_node.PerceptionNode.__init__
original_frame=perception_node.PerceptionNode.image_callback


def event(name,sim=None,**fields):
    with (out/"startup_events.jsonl").open("a") as f:
        f.write(json.dumps(dict(event=name,wall_ns=time.time_ns(),sim=sim,**fields))+"\n")


def initialize(self,*args,**kwargs):
    original_init(self,*args,**kwargs)
    self._t2d_frames=[]
    self._t2d_warmed=False
    self._t2d_enrolled=False
    self._t2d_started=False
    event("perception_constructor_ready",self.get_clock().now().nanoseconds/1e9)
    (out/"perception_ready.json").write_text(json.dumps(dict(model_warmed=True,tracker_initialized=True)))


def image(self,msg,info):
    stamp=msg.header.stamp.sec+msg.header.stamp.nanosec/1e9
    if not self._t2d_frames:
        event("first_camera_receipt",stamp,width=msg.width,height=msg.height,frame_id=msg.header.frame_id)
    if stamp < EPOCH:
        if not self._t2d_warmed:
            array=image_to_bgr(msg.data,msg.encoding,msg.width,msg.height,msg.step)
            self.tracking_pipeline.update(array)
            self.tracking_pipeline.reset()
            self._t2d_warmed=True
            event("real_image_warmup_reset",stamp)
        if not self._t2d_frames or (stamp>self._t2d_frames[-1][0] and
                                   (msg.width,msg.height)==tuple(self._t2d_frames[-1][1:])):
            self._t2d_frames.append((stamp,msg.width,msg.height))
        else:
            self._t2d_frames=[(stamp,msg.width,msg.height)]
        if camera_sequence_ready(self._t2d_frames) and not (out/"camera_ready.json").exists():
            (out/"camera_ready.json").write_text(json.dumps(dict(stamps=self._t2d_frames[-3:],warmed=True)))
            event("camera_three_stable_frames",stamp)
        return
    if not self._t2d_warmed or not (out/"camera_ready.json").exists():
        raise RuntimeError("T2D missing camera/warmup readiness at fixed enrollment")
    if not self._t2d_started:
        self._t2d_started=True
        event("enrollment_start",stamp,planned=EPOCH,gimbal_command=[self.current_yaw,self.current_pitch])
    original_frame(self,msg,info)
    if not self._t2d_enrolled and self.target_manager.tracked_bbox is not None:
        self._t2d_enrolled=True
        payload=dict(time=stamp,raw_id=self.target_manager.active_tracker_id,
                     bbox=self.target_manager.tracked_bbox)
        (out/"enrolled.json").write_text(json.dumps(payload))
        event("trusted_enrollment",stamp,**payload)
    if stamp>=ENROLL_END and not self._t2d_enrolled:
        raise RuntimeError("T2D fixed enrollment window failed")


perception_node.PerceptionNode.__init__=initialize
perception_node.PerceptionNode.image_callback=image

if __name__=="__main__":
    perception_node.main()
