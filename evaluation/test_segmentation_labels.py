"""Unit tests for B6 opt-in segmentation actor label classification and observer trace fields."""

import base64
from collections import Counter, OrderedDict
import json
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np
import pytest

from observe_botsort_sim import (
    ACTOR_LABEL_MAP,
    ACTOR_TO_LABEL,
    ProductionObserver,
    classify_segmentation_box,
    decode_segmentation_labels,
    segmentation_visible,
)


def test_actor_label_map_bijection():
    assert ACTOR_LABEL_MAP == {1: "person_a", 2: "person_b", 3: "person_c"}
    assert ACTOR_TO_LABEL == {"person_a": 1, "person_b": 2, "person_c": 3}


def test_decode_segmentation_labels_formats_and_row_stride():
    rgb = np.zeros((10, 12, 3), dtype=np.uint8)
    rgb[2:7, 3:9] = [1, 0, 2]  # Gazebo Ogre2 instance labels_map: semantic label in channel 2
    padded = np.zeros((10, 44), dtype=np.uint8)
    padded[:, :36] = rgb.reshape((10, 36))
    decoded_rgb = decode_segmentation_labels(padded.tobytes(), "rgb8", width=12, height=10, step=44)
    assert decoded_rgb.shape == (10, 12)
    assert int((decoded_rgb == 2).sum()) == 30
    assert int((decoded_rgb == 0).sum()) == 90

    bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
    decoded_bgr = decode_segmentation_labels(bgr.tobytes(), "bgr8", width=12, height=10, step=36)
    assert np.array_equal(decoded_bgr, decoded_rgb)

    mono = decoded_rgb.copy()
    decoded_mono = decode_segmentation_labels(mono.tobytes(), "mono8", width=12, height=10, step=12)
    assert np.array_equal(decoded_mono, decoded_rgb)


def test_single_person_in_bbox_even_when_background_dominates_rectangle():
    label_img = np.zeros((200, 200), dtype=np.uint8)
    # 30x40 = 1,200 person_a pixels inside a 100x100 = 10,000-pixel bbox (88% background 0)
    label_img[40:80, 50:80] = 1
    actor, fraction = classify_segmentation_box(label_img, [20, 20, 120, 120])
    assert actor == "person_a"
    assert fraction == pytest.approx(1.0)


def test_two_overlapping_people_selects_majority_and_rejects_exact_tie():
    label_img = np.zeros((200, 200), dtype=np.uint8)
    # Inside bbox [20, 20, 120, 120]: 700 pixels of person_b (2) and 300 pixels of person_a (1)
    label_img[30:100, 30:40] = 2  # 70 * 10 = 700 px
    label_img[30:60, 40:50] = 1   # 30 * 10 = 300 px
    actor, fraction = classify_segmentation_box(label_img, [20, 20, 120, 120])
    assert actor == "person_b"
    assert fraction == pytest.approx(0.7)

    # Exact 50/50 tie -> no strict majority -> unknown
    tie_img = np.zeros((200, 200), dtype=np.uint8)
    tie_img[30:80, 30:40] = 1   # 500 px
    tie_img[30:80, 40:50] = 3   # 500 px
    tie_actor, tie_fraction = classify_segmentation_box(tie_img, [20, 20, 120, 120])
    assert tie_actor == "unknown"
    assert tie_fraction == pytest.approx(0.5)


def test_bbox_with_no_person_pixels_or_tiny_noise_returns_unknown():
    label_img = np.zeros((200, 200), dtype=np.uint8)
    # Unlabeled object (e.g. label 99 ground/obstacle) and background 0 only
    label_img[30:90, 30:90] = 99
    actor, fraction = classify_segmentation_box(label_img, [20, 20, 100, 100])
    assert actor == "unknown"
    assert fraction == 0.0

    # Stray 10 pixels (< default min_pixels=18)
    label_img[140:142, 140:145] = 2
    tiny_actor, _ = classify_segmentation_box(label_img, [130, 130, 160, 160])
    assert tiny_actor == "unknown"

    # Degenerate/out-of-bounds bbox
    assert classify_segmentation_box(label_img, [100, 100, 100, 120]) == ("unknown", 0.0)


def test_observer_debug_cb_segmentation_and_both_modes(tmp_path: Path):
    bgr = np.zeros((200, 200, 3), dtype=np.uint8)
    bgr[20:80, 20:80] = [0, 0, 255]      # HSV red -> person_a
    bgr[110:170, 110:170] = [0, 255, 0]  # HSV green -> person_b
    _, buf = cv2.imencode(".jpg", bgr)
    encoded = base64.b64encode(buf).decode("ascii")

    label_img = np.zeros((200, 200), dtype=np.uint8)
    label_img[20:80, 20:80] = 1
    label_img[110:170, 110:170] = 2
    seg_vis = segmentation_visible(label_img, visible_pixels=30)

    # 1. "--label-source both" populates both legacy HSV fields and *_seg fields
    trace_both = (tmp_path / "both.jsonl").open("w", encoding="utf-8")
    obs_both = SimpleNamespace(
        args=SimpleNamespace(visible_pixels=30, label_source="both"),
        out=tmp_path,
        seg_by_ns=OrderedDict({50_100_000_000: (label_img, seg_vis)}),
        pending_debug_rows=[],
        mismatch_sample_counts=Counter(),
        trace_file=trace_both,
    )
    boxes = [[20, 20, 80, 80], [110, 110, 170, 170]]
    msg = SimpleNamespace(data=json.dumps({
        "stamp_ns": 50_100_000_000,
        "source_time": 50.1,
        "kind": "camera",
        "image_jpeg": encoded,
        "observations": [{"track_id": "1", "bbox": boxes[0]}],
        "detection_bboxes": boxes,
        "guard": {"before": {}, "after": {"bbox": boxes[0]}, "reason": "tracking"},
    }))
    ProductionObserver.debug_cb(obs_both, msg)
    trace_both.close()
    row_both = json.loads((tmp_path / "both.jsonl").read_text(encoding="utf-8").strip())
    assert row_both["label_source"] == "both"
    assert row_both["accepted_actor"] == "person_a"
    assert row_both["accepted_actor_seg"] == "person_a"
    assert row_both["observations"][0]["actor_label"] == "person_a"
    assert row_both["observations"][0]["actor_label_seg"] == "person_a"
    assert row_both["visible"] == {"person_a": True, "person_b": True, "person_c": False}
    assert row_both["visible_seg"] == {"person_a": True, "person_b": True, "person_c": False}

    # 2. "--label-source segmentation" queues row if debug_cb arrives before seg_cb, then drains in order
    trace_seg = (tmp_path / "seg.jsonl").open("w", encoding="utf-8")
    obs_seg = SimpleNamespace(
        args=SimpleNamespace(visible_pixels=30, label_source="segmentation"),
        out=tmp_path,
        seg_by_ns=OrderedDict(),
        pending_debug_rows=[],
        mismatch_sample_counts=Counter(),
        trace_file=trace_seg,
    )
    obs_seg._drain_pending_debug_rows = lambda force=False: ProductionObserver._drain_pending_debug_rows(obs_seg, force=force)
    obs_seg._write_debug_row = lambda r: ProductionObserver._write_debug_row(obs_seg, r)
    obs_seg._apply_seg_debug_labels = lambda r, li, sv, suffix="": ProductionObserver._apply_seg_debug_labels(obs_seg, r, li, sv, suffix=suffix)

    ProductionObserver.debug_cb(obs_seg, msg)
    assert (tmp_path / "seg.jsonl").read_text(encoding="utf-8") == ""  # buffered until seg arrives
    obs_seg.seg_by_ns[50_100_000_000] = (label_img, seg_vis)
    obs_seg._drain_pending_debug_rows(force=False)
    trace_seg.close()
    row_seg = json.loads((tmp_path / "seg.jsonl").read_text(encoding="utf-8").strip())
    assert row_seg["label_source"] == "segmentation"
    assert row_seg["accepted_actor"] == "person_a"
    assert row_seg["observations"][0]["actor_label"] == "person_a"
    assert row_seg["visible"] == {"person_a": True, "person_b": True, "person_c": False}
