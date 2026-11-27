"""Unit tests for B6b shared replay helper."""

from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent))
from replay import extract_labels, strip_observation_labels


def test_strip_observation_labels_removes_all_actor_label_fields():
    obs = [
        {
            "track_id": "1",
            "bbox": [10, 20, 30, 40],
            "confidence": 0.9,
            "actor_label": "person_a",
            "actor_fraction": 0.98,
            "actor_label_seg": "person_a",
            "actor_fraction_seg": 1.0,
        }
    ]
    cleaned = strip_observation_labels(obs)
    assert cleaned == [{"track_id": "1", "bbox": [10, 20, 30, 40], "confidence": 0.9}]


def test_extract_labels_auto_prefers_seg_when_present():
    row_both = {
        "visible": {"person_a": False},
        "visible_seg": {"person_a": True},
        "accepted_actor": "unknown",
        "accepted_actor_seg": "person_a",
    }
    vis, acc, obs_key = extract_labels(row_both, label_mode="auto")
    assert vis == {"person_a": True}
    assert acc == "person_a"
    assert obs_key == "actor_label_seg"

    vis_h, acc_h, obs_key_h = extract_labels(row_both, label_mode="hsv")
    assert vis_h == {"person_a": False}
    assert acc_h == "unknown"
    assert obs_key_h == "actor_label"
