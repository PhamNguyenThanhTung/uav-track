"""Compare production camera output with O1 and audit every native state field."""

from uav_perception.target_output import camera_target
import replay_output_only_continuation as o1

offline_provisional = o1.provisional


def production_provisional(manager):
    before = manager.last_debug["before"]
    observations = [dict(track_id=track_id, time_since_update=0) for track_id in manager._t2b.fresh]
    output = camera_target(
        manager, observations,
        (before["status"], before["tracker_id"], before["overlap_unresolved"]),
        round(manager.last_debug["source_time"] * 1e9), True,
    )
    proposal = (output.raw_id, output.bbox) if output is not None and output.provisional else None
    assert proposal == offline_provisional(manager)
    return proposal


if __name__ == "__main__":
    o1.provisional = production_provisional
    o1.main()
