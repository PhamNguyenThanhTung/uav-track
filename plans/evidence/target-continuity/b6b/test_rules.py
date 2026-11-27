"""Unit tests for B6b P4 candidate rule implementations."""

from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from replay import load_snapshot_module
from rules import make_rule_manager_class

SNAPSHOT = Path(__file__).resolve().parents[4] / "evaluation/results/runs/tracking_3_people_20261125T045424Z/target_identity_snapshot.py"


def _obs(tid, bbox, feat, aux=(1.0, 0.0)):
    f = np.asarray(feat, dtype=np.float32)
    f = f / np.linalg.norm(f)
    a = np.asarray(aux, dtype=np.float32)
    a = a / np.linalg.norm(a)
    return {
        "track_id": str(tid),
        "bbox": list(bbox),
        "confidence": 0.9,
        "feature": f.tolist(),
        "auxiliary_feature": a.tolist(),
        "time_since_update": 0,
    }


def test_r2_skips_reference_write_when_crowded_and_r6_blocks_coasting_spatial():
    mod = load_snapshot_module(SNAPSHOT)
    cls = make_rule_manager_class(mod, {"r2_no_write_crowded": True, "r6_no_coasting_spatial": True})
    mgr = cls(coasting_timeout_sec=2.5, debug_enabled=True)
    # Enroll on frame 0
    mgr.update([_obs("1", [100, 100, 180, 260], [1.0, 0.0])], 10.0, image_size=(1280, 720))
    assert mgr.appearance_reference_count == 1
    # Frame 1: two compatible separated candidates -> R2 suppresses reference append
    mgr.update(
        [
            _obs("1", [102, 100, 182, 260], [0.99, 0.14]),
            _obs("2", [500, 100, 580, 260], [0.98, 0.19]),
        ],
        10.1,
        image_size=(1280, 720),
    )
    assert mgr.appearance_reference_count == 1


def test_r4_triggers_swap_detection_on_anchor_drop():
    mod = load_snapshot_module(SNAPSHOT)
    cls = make_rule_manager_class(mod, {"r4_swap_drop": 0.05})
    mgr = cls(coasting_timeout_sec=2.5, debug_enabled=True)
    mgr.update([_obs("1", [200, 100, 280, 260], [1.0, 0.0])], 10.0, image_size=(1280, 720))
    for dt in (0.1, 0.2, 0.3, 0.4):
        st = mgr.update([_obs("1", [200, 100, 280, 260], [0.99, 0.14])], 10.0 + dt, image_size=(1280, 720))
        assert st.is_active
    # Now same ID drops anchor similarity from ~0.99 to ~0.85 (> 0.05 drop) while staying >= 0.76
    st = mgr.update([_obs("1", [200, 100, 280, 260], [0.85, 0.526])], 10.5, image_size=(1280, 720))
    assert st.bbox is None
    assert mgr.last_debug["reason"] == "r4_tracker_swap_detected"
