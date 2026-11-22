"""Read-only camera target selection after a native identity decision."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class TargetOutput:
    bbox: tuple
    raw_id: str
    source_stamp_ns: int
    provisional: bool


PROVISIONAL_MODES = ("off", "shadow", "on")


def normalize_provisional_mode(value):
    """Return a canonical mode string from a ROS parameter value.

    ROS 2 parses ``-p camera_provisional_mode:=off`` and ``:=on`` as YAML 1.1
    booleans, so ``False``/``True`` map to ``off``/``on``.
    """
    if type(value) is bool:
        return "on" if value else "off"
    mode = value.strip().lower() if isinstance(value, str) else value
    if mode not in PROVISIONAL_MODES:
        raise ValueError(f"camera_provisional_mode must be one of {PROVISIONAL_MODES}, got {value!r}")
    return mode


def route_camera_output(output, mode):
    """Return the output allowed to drive the gimbal for the given mode."""
    if mode not in PROVISIONAL_MODES:
        raise ValueError(f"camera_provisional_mode must be one of {PROVISIONAL_MODES}, got {mode!r}")
    if output is not None and output.provisional and mode != "on":
        return None
    return output


def camera_target(manager, observations, before, source_stamp_ns, source_fresh):
    # provisional target is allowed for camera/gimbal continuation only, not trusted identity learning or flight control.
    if not source_fresh:
        return None
    if manager.tracked_bbox is not None:
        return TargetOutput(tuple(manager.tracked_bbox), manager.active_tracker_id, source_stamp_ns, False)
    status, raw_id, overlap = before
    if (manager._decision_reason != "no_candidate_passes_gates"
            or status not in ("TRACKING", "UNCERTAIN") or overlap or manager._overlap_unresolved
            or manager.tracking_status not in ("TRACKING", "UNCERTAIN")
            or manager._session_invalidated):
        return None
    matching = [o for o in observations if manager._extract_track_id(o) == raw_id]
    if len(matching) != 1 or not manager.is_fresh_observation(matching[0]):
        return None
    candidates = manager._debug_candidates
    same_id = [c for c in candidates if c.track_id == raw_id]
    if len(same_id) != 1:
        return None
    target = same_id[0]

    def motion_valid(c):
        return (c.motion_valid and math.isfinite(c.motion_error) and math.isfinite(c.motion_limit)
                and c.motion_error <= c.motion_limit)

    if not (target.feature is not None and target.clean_crop and not target.ambiguous_crop
            and not target.truncated_crop and motion_valid(target)
            and math.isfinite(target.appearance) and target.appearance != -1.
            and target.appearance < manager.min_appearance_similarity
            and target.auxiliary_similarity >= manager.min_auxiliary_similarity):
        return None
    if any(c is not target and c.feature is not None
           and c.auxiliary_similarity >= manager.min_auxiliary_similarity
           and (c.appearance >= manager.min_appearance_similarity or motion_valid(c)) for c in candidates):
        return None
    return TargetOutput(tuple(target.bbox), raw_id, source_stamp_ns, True)
