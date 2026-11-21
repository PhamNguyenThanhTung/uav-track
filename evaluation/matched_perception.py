"""Evaluation entry point for matched T2C camera output controls."""
import json
import os
import hashlib
import pickle

from provisional_modes import route
from types import SimpleNamespace

from uav_perception import perception_node

mode = os.environ["MATCHED_PROVISIONAL"]
last_evaluation = None
production_camera_target = perception_node.camera_target


def switched_camera_target(*args, **kwargs):
    global last_evaluation
    manager = args[0]
    before = hashlib.sha256(pickle.dumps(manager.__dict__)).hexdigest()
    result = production_camera_target(*args, **kwargs)
    after = hashlib.sha256(pickle.dumps(manager.__dict__)).hexdigest()
    record, camera = route(mode, result)
    last_evaluation = dict(
        source_stamp_ns=args[3], state_before=before, state_after=after,
        state_equal=before == after,
        candidate=None if record is None else dict(
            bbox=record.bbox, raw_id=record.raw_id, source_stamp_ns=record.source_stamp_ns,
            provisional=True))
    return camera


original_debug = perception_node.PerceptionNode._emit_guard_debug


def emit_debug(self, *args, **kwargs):
    publisher = self.guard_debug_pub

    def publish(message):
        row = json.loads(message.data)
        manager = self.target_manager
        row["matched_provisional"] = mode == "ON"
        row["evaluation_mode"] = mode
        current = (last_evaluation if last_evaluation and row["kind"] == "camera"
                   and last_evaluation["source_stamp_ns"] == row["stamp_ns"] else None)
        row["provisional_candidate"] = current["candidate"] if current else None
        row["provisional_state_audit"] = current
        row["provisional_used_for_gimbal"] = bool(
            row.get("gimbal_tracking") and row.get("camera_target")
            and row["camera_target"]["provisional"])
        row["pending_runtime"] = dict(
            raw_id=manager._pending_tracker_id, count=manager._pending_switch_count,
            recovery_count=len(manager._pending_reacquisition_features),
            recovery_started=manager._pending_reacquisition_started,
            recovery_last=manager._pending_reacquisition_time)
        row["freshness_runtime"] = dict(
            age_s=self.get_clock().now().nanoseconds/1e9-row["source_time"],
            frame_is_camera=row["kind"] == "camera")
        row["camera_yaw_measured"] = "unknown"
        message.data = json.dumps(row)
        publisher.publish(message)

    self.guard_debug_pub = SimpleNamespace(publish=publish)
    try:
        original_debug(self, *args, **kwargs)
    finally:
        self.guard_debug_pub = publisher


perception_node.camera_target = switched_camera_target
perception_node.PerceptionNode._emit_guard_debug = emit_debug

if __name__ == "__main__":
    perception_node.main()
