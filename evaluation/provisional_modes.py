"""Evaluation-only routing of the unchanged camera-target predicate."""


def route(mode, result):
    if mode not in ("OFF", "SHADOW", "ON"):
        raise ValueError(f"Unknown evaluation mode {mode}")
    provisional = result is not None and result.provisional
    record = result if provisional and mode != "OFF" else None
    camera = None if provisional and mode != "ON" else result
    return record, camera
