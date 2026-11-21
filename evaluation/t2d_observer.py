"""Drive the existing scenario actions from source simulation clock."""
import json
import os
from pathlib import Path
import time

from rosgraph_msgs.msg import Clock
from rclpy.qos import QoSProfile, ReliabilityPolicy
import observe_botsort_sim as observer
from scenario_contract import Scenario

out=Path(os.environ["T2D_OUT"])
original_init=observer.ProductionObserver.__init__
original_tick=observer.ProductionObserver.tick
original_image=observer.ProductionObserver.image_cb


def init(self,*args,**kwargs):
    original_init(self,*args,**kwargs)
    self.timer.cancel()
    self._t2d_scenario=Scenario()
    self._t2d_first_clock=True
    self.create_subscription(Clock,"/clock",lambda msg:clock(self,msg),
                             QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT))
    (out/"observer_ready.json").write_text(json.dumps(dict(subscriptions_ready=True,wall_ns=time.time_ns())))


def clock(self,msg):
    stamp=msg.clock.sec+msg.clock.nanosec/1e9
    if self._t2d_first_clock:
        self._t2d_first_clock=False
        with (out/"startup_events.jsonl").open("a") as f:
            f.write(json.dumps(dict(event="observer_first_clock",wall_ns=time.time_ns(),sim=stamp))+"\n")
    ready=(out/"camera_ready.json").exists()
    enrolled=(out/"enrolled.json").exists()
    previous_count=len(self._t2d_scenario.transitions)
    try:
        self._t2d_scenario.update(stamp,ready=ready,enrolled=enrolled)
    except ValueError as exc:
        (out/"contract_failure.json").write_text(json.dumps(dict(time=stamp,reason=str(exc))))
        raise
    if len(self._t2d_scenario.transitions)!=previous_count:
        (out/"stage_contract.json").write_text(json.dumps(self._t2d_scenario.transitions))
    previous=self.last_sim_time
    self.last_sim_time=stamp
    original_tick(self)
    self.last_sim_time=max(previous,stamp)


observer.ProductionObserver.__init__=init
if __name__=="__main__":
    observer.main()
