"""Tests for offline target continuity analyzer and observer labeling."""

import base64
import json
import math
import subprocess
import sys
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import MagicMock
import pytest
import numpy as np
import cv2

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "evaluation"))
sys.path.insert(0, str(ROOT / "src/uav_perception"))
PYTHON = sys.executable

from analyze_target_continuity import analyze_trace, sanitize_json, OUTCOMES


def make_guard_row(source_time: float,
                   kind: str = "camera",
                   stage: str = "A_static_camera_target_motion",
                   visible: dict = None,
                   accepted_actor: str = None,
                   guard_after_status: str = "TRACKING",
                   guard_after_bbox: list = None,
                   guard_after_tid: str = "1",
                   guard_reason: str = "accepted_continuation_or_reassociation",
                   guard_candidates: list = None,
                   guard_before_overlap_unresolved: bool = False,
                   detection_bboxes: list = None,
                   detection_actor_labels: list = None,
                   observations: list = None) -> dict:
    if visible is None:
        visible = {"person_a": True, "person_b": True, "person_c": True}
    if detection_bboxes is None:
        detection_bboxes = [[100, 100, 150, 200]]
    if observations is None:
        observations = []
    if guard_candidates is None:
        guard_candidates = []

    return {
        "stamp_ns": int(round(source_time * 1e9)) if math.isfinite(source_time) else None,
        "source_time": source_time,
        "kind": kind,
        "stage": stage,
        "visible": visible,
        "accepted_actor": accepted_actor,
        "detection_bboxes": detection_bboxes,
        "detection_actor_labels": detection_actor_labels,
        "observations": observations,
        "guard": {
            "before": {
                "status": "TRACKING",
                "tracker_id": "1",
                "overlap_unresolved": guard_before_overlap_unresolved,
            },
            "after": {
                "status": guard_after_status,
                "tracker_id": guard_after_tid,
                "bbox": guard_after_bbox,
                "last_seen_time": source_time if math.isfinite(source_time) else 0.0,
            },
            "reason": guard_reason,
            "candidates": guard_candidates,
        },
    }


def make_valid_feature() -> list:
    f = np.ones(128, dtype=np.float32)
    return (f / np.linalg.norm(f)).tolist()


def test_synthetic_pipeline_outcomes(tmp_path: Path):
    """Test standard pipeline outcome branches."""
    capture_dir = tmp_path / "capture"
    capture_dir.mkdir()
    trace_path = capture_dir / "guard_trace.jsonl"
    feat = make_valid_feature()

    rows = []

    # 1. no_target_detection: visible A, detector sees only B, tracker has no A
    rows.append(make_guard_row(
        50.1,
        detection_bboxes=[[10, 10, 30, 60]],
        detection_actor_labels=[{"actor_label": "person_b", "actor_fraction": 0.9}],
        observations=[{"track_id": 2, "bbox": [10, 10, 30, 60], "actor_label": "person_b", "time_since_update": 0}],
        guard_reason="no_candidate_passes_gates",
    ))

    # 2. no_target_track: visible A, detector sees A, tracker has only B
    rows.append(make_guard_row(
        50.2,
        detection_bboxes=[[10, 10, 30, 60]],
        detection_actor_labels=[{"actor_label": "person_a", "actor_fraction": 0.9}],
        observations=[{"track_id": 2, "bbox": [10, 10, 30, 60], "actor_label": "person_b", "time_since_update": 0}],
        guard_reason="no_candidate_passes_gates",
    ))

    # 3. detector_or_tracker_unknown: legacy trace without detection_actor_labels, tracker has no A
    rows.append(make_guard_row(
        50.3,
        detection_bboxes=[[10, 10, 30, 60]],
        detection_actor_labels=None,
        observations=[{"track_id": 2, "bbox": [10, 10, 30, 60], "actor_label": "person_b", "time_since_update": 0}],
        guard_reason="no_candidate_passes_gates",
    ))

    # 4. guard_reid_missing: visible A, fresh A track, observation has missing feature
    rows.append(make_guard_row(
        50.4,
        detection_bboxes=[[10, 10, 30, 60]],
        detection_actor_labels=[{"actor_label": "person_a", "actor_fraction": 0.9}],
        observations=[{"track_id": 1, "bbox": [10, 10, 30, 60], "actor_label": "person_a", "time_since_update": 0, "feature": None}],
        guard_reason="no_candidate_passes_gates",
        guard_candidates=[{
            "track_id": "1", "bbox": [10, 10, 30, 60], "appearance": -1.0,
            "auxiliary_similarity": 0.85, "clean_crop": True, "ambiguous_crop": False,
            "motion_valid": True, "motion_error": 5.0, "motion_limit": 20.0,
        }],
    ))

    # 5. guard_appearance: visible A, fresh A track with valid feature, candidate appearance < 0.76, other gates pass
    rows.append(make_guard_row(
        50.5,
        detection_bboxes=[[10, 10, 30, 60]],
        detection_actor_labels=[{"actor_label": "person_a", "actor_fraction": 0.9}],
        observations=[{"track_id": 1, "bbox": [10, 10, 30, 60], "actor_label": "person_a", "time_since_update": 0, "feature": feat}],
        guard_reason="no_candidate_passes_gates",
        guard_candidates=[{
            "track_id": "1", "bbox": [10, 10, 30, 60], "appearance": 0.70,
            "auxiliary_similarity": 0.85, "clean_crop": True, "ambiguous_crop": False,
            "motion_valid": True, "motion_error": 5.0, "motion_limit": 20.0,
        }],
    ))

    # 6. guard_multiple_or_unresolved: appearance < 0.76 and motion fails simultaneously
    rows.append(make_guard_row(
        50.6,
        detection_bboxes=[[10, 10, 30, 60]],
        detection_actor_labels=[{"actor_label": "person_a", "actor_fraction": 0.9}],
        observations=[{"track_id": 1, "bbox": [10, 10, 30, 60], "actor_label": "person_a", "time_since_update": 0, "feature": feat}],
        guard_reason="no_candidate_passes_gates",
        guard_candidates=[{
            "track_id": "1", "bbox": [10, 10, 30, 60], "appearance": 0.65,
            "auxiliary_similarity": 0.85, "clean_crop": True, "ambiguous_crop": False,
            "motion_valid": False, "motion_error": 35.0, "motion_limit": 20.0,
            "motion_reason": "vertical_path",
        }],
    ))

    # 7. guard_overlap: explicit literal crowded_or_ambiguous_target_crop
    rows.append(make_guard_row(
        50.7,
        detection_bboxes=[[10, 10, 30, 60]],
        detection_actor_labels=[{"actor_label": "person_a", "actor_fraction": 0.9}],
        observations=[{"track_id": 1, "bbox": [10, 10, 30, 60], "actor_label": "person_a", "time_since_update": 0, "feature": feat}],
        guard_reason="crowded_or_ambiguous_target_crop",
        guard_candidates=[{
            "track_id": "1", "bbox": [10, 10, 30, 60], "appearance": 0.85,
            "auxiliary_similarity": 0.85, "clean_crop": False, "ambiguous_crop": True,
            "motion_valid": True, "motion_error": 5.0, "motion_limit": 20.0,
        }],
    ))

    # 8. guard_pending: explicit literal pending_two_frame_confirmation
    rows.append(make_guard_row(
        50.8,
        detection_bboxes=[[10, 10, 30, 60]],
        detection_actor_labels=[{"actor_label": "person_a", "actor_fraction": 0.9}],
        observations=[{"track_id": 1, "bbox": [10, 10, 30, 60], "actor_label": "person_a", "time_since_update": 0, "feature": feat}],
        guard_reason="pending_two_frame_confirmation",
        guard_candidates=[{
            "track_id": "1", "bbox": [10, 10, 30, 60], "appearance": 0.85,
            "auxiliary_similarity": 0.85, "clean_crop": True, "ambiguous_crop": False,
            "motion_valid": True, "motion_error": 5.0, "motion_limit": 20.0,
        }],
    ))

    # 9a. accepted_correct
    rows.append(make_guard_row(
        50.9,
        accepted_actor="person_a",
        guard_after_bbox=[10, 10, 30, 60],
        guard_after_tid="1",
        guard_reason="accepted_continuation_or_reassociation",
    ))

    # 9b. accepted_wrong
    rows.append(make_guard_row(
        51.0,
        accepted_actor="person_b",
        guard_after_bbox=[10, 10, 30, 60],
        guard_after_tid="2",
        guard_reason="accepted_continuation_or_reassociation",
    ))

    # 9c. accepted_unknown
    rows.append(make_guard_row(
        51.1,
        accepted_actor="unknown",
        guard_after_bbox=[10, 10, 30, 60],
        guard_after_tid="3",
        guard_reason="accepted_continuation_or_reassociation",
    ))

    # 10. watchdog_or_expired
    rows.append(make_guard_row(
        51.2,
        kind="watchdog",
        guard_reason="stream_stale",
    ))

    with trace_path.open("w", encoding="utf-8") as f:
        for r in rows:
            f.write(json.dumps(r) + "\n")

    out_dir = tmp_path / "analysis_out"
    summary = analyze_trace(capture_dir, out_dir, target_actor="person_a")

    oc = summary["outcomes"]
    assert oc.get("no_target_detection") == 1
    assert oc.get("no_target_track") == 1
    assert oc.get("detector_or_tracker_unknown") == 1
    assert oc.get("guard_reid_missing") == 1
    assert oc.get("guard_appearance") == 1
    assert oc.get("guard_multiple_or_unresolved") == 1
    assert oc.get("guard_overlap") == 1
    assert oc.get("guard_pending") == 1
    assert oc.get("accepted_correct") == 1
    assert oc.get("accepted_wrong") == 1
    assert oc.get("accepted_unknown") == 1
    assert oc.get("watchdog_or_expired") == 1


def test_observer_debug_cb(tmp_path: Path):
    """Test actual ProductionObserver.debug_cb with JPEG bbox alignment and no-image/legacy cases."""
    try:
        from observe_botsort_sim import ProductionObserver
    except ImportError:
        pytest.skip("observe_botsort_sim requires ROS / vision_msgs")

    img = np.zeros((200, 200, 3), dtype=np.uint8)
    img[20:80, 20:80] = [0, 0, 255]      # Person A (red)
    img[120:180, 120:180] = [0, 255, 0]  # Person B (green)
    _, buf = cv2.imencode('.jpg', img)
    encoded = base64.b64encode(buf).decode('ascii')

    trace_file_path = tmp_path / "obs_trace.jsonl"
    trace_stream = trace_file_path.open("w", encoding="utf-8")

    observer = SimpleNamespace(
        args=SimpleNamespace(visible_pixels=30),
        trace_file=trace_stream,
    )

    boxes = [[20, 20, 80, 80], [120, 120, 180, 180]]

    # 1. Normal frame with JPEG: adds detection_actor_labels aligned with detection_bboxes
    msg1 = SimpleNamespace(data=json.dumps({
        "source_time": 50.1,
        "image_jpeg": encoded,
        "observations": [],
        "detection_bboxes": boxes,
        "guard": {"before": {}, "after": {"bbox": None}, "reason": "searching"},
    }))
    ProductionObserver.debug_cb(observer, msg1)

    # 2. Legacy frame without detection_bboxes: field is absent
    msg2 = SimpleNamespace(data=json.dumps({
        "source_time": 50.2,
        "image_jpeg": encoded,
        "observations": [],
        "guard": {"before": {}, "after": {"bbox": None}, "reason": "searching"},
    }))
    ProductionObserver.debug_cb(observer, msg2)

    # 3. Watchdog frame with no image: field is absent
    msg3 = SimpleNamespace(data=json.dumps({
        "source_time": 50.3,
        "image_jpeg": None,
        "observations": [],
        "detection_bboxes": boxes,
        "guard": {"before": {}, "after": {"bbox": None}, "reason": "stream_stale"},
    }))
    ProductionObserver.debug_cb(observer, msg3)

    trace_stream.close()

    lines = trace_file_path.read_text(encoding="utf-8").splitlines()
    assert len(lines) == 3

    r1 = json.loads(lines[0])
    assert "detection_actor_labels" in r1
    assert len(r1["detection_actor_labels"]) == 2
    assert r1["detection_actor_labels"][0]["actor_label"] == "person_a"
    assert r1["detection_actor_labels"][1]["actor_label"] == "person_b"

    r2 = json.loads(lines[1])
    assert "detection_actor_labels" not in r2

    r3 = json.loads(lines[2])
    assert "detection_actor_labels" not in r3


def test_recovery_ambiguity(tmp_path: Path):
    """Regression: recovery reasons must not infer single gate failure without proof."""
    capture_dir = tmp_path / "recov_capture"
    capture_dir.mkdir()
    feat = make_valid_feature()

    rows = [
        # reacquisition_ambiguous -> guard_competition
        make_guard_row(
            50.1,
            detection_bboxes=[[10, 10, 30, 60]],
            detection_actor_labels=[{"actor_label": "person_a", "actor_fraction": 0.9}],
            observations=[{"track_id": 1, "bbox": [10, 10, 30, 60], "actor_label": "person_a", "time_since_update": 0, "feature": feat}],
            guard_reason="reacquisition_ambiguous",
            guard_candidates=[{"track_id": "1", "bbox": [10, 10, 30, 60], "appearance": 0.85, "auxiliary_similarity": 0.85, "clean_crop": True, "ambiguous_crop": False, "motion_valid": True, "motion_error": 5.0, "motion_limit": 20.0}],
        ),
        # reacquisition_gates -> must NOT infer sole appearance/crop/motion; assign guard_multiple_or_unresolved
        make_guard_row(
            50.2,
            detection_bboxes=[[10, 10, 30, 60]],
            detection_actor_labels=[{"actor_label": "person_a", "actor_fraction": 0.9}],
            observations=[{"track_id": 1, "bbox": [10, 10, 30, 60], "actor_label": "person_a", "time_since_update": 0, "feature": feat}],
            guard_reason="reacquisition_gates",
            guard_candidates=[{"track_id": "1", "bbox": [10, 10, 30, 60], "appearance": 0.70, "auxiliary_similarity": 0.85, "clean_crop": True, "ambiguous_crop": False, "motion_valid": True, "motion_error": 5.0, "motion_limit": 20.0}],
        ),
    ]

    (capture_dir / "guard_trace.jsonl").write_text("\n".join(json.dumps(r) for r in rows) + "\n")
    out_dir = tmp_path / "recov_out"
    summary = analyze_trace(capture_dir, out_dir, target_actor="person_a")

    oc = summary["outcomes"]
    assert oc.get("guard_competition") == 1
    assert oc.get("guard_multiple_or_unresolved") == 1


def test_nonambiguous_unclean_continuation(tmp_path: Path):
    """Regression: clean_crop=False alone outside overlap latch does not fail the crop gate."""
    capture_dir = tmp_path / "unclean_capture"
    capture_dir.mkdir()
    feat = make_valid_feature()

    # Outside overlap latch: clean_crop=False, ambiguous_crop=False, other gates pass.
    # Continuation crop predicate requires not ambiguous_crop, so crop gate passes.
    # Because all gates pass under continuation, no single gate fails -> guard_multiple_or_unresolved.
    row1 = make_guard_row(
        50.1,
        guard_before_overlap_unresolved=False,
        detection_bboxes=[[10, 10, 30, 60]],
        detection_actor_labels=[{"actor_label": "person_a", "actor_fraction": 0.9}],
        observations=[{"track_id": 1, "bbox": [10, 10, 30, 60], "actor_label": "person_a", "time_since_update": 0, "feature": feat}],
        guard_reason="no_candidate_passes_gates",
        guard_candidates=[{"track_id": "1", "bbox": [10, 10, 30, 60], "appearance": 0.85, "auxiliary_similarity": 0.85, "clean_crop": False, "ambiguous_crop": False, "motion_valid": True, "motion_error": 5.0, "motion_limit": 20.0}],
    )

    # Outside overlap latch: ambiguous_crop=True DOES fail the crop gate.
    # Other gates pass -> outcome is guard_crop!
    row2 = make_guard_row(
        50.2,
        guard_before_overlap_unresolved=False,
        detection_bboxes=[[10, 10, 30, 60]],
        detection_actor_labels=[{"actor_label": "person_a", "actor_fraction": 0.9}],
        observations=[{"track_id": 1, "bbox": [10, 10, 30, 60], "actor_label": "person_a", "time_since_update": 0, "feature": feat}],
        guard_reason="no_candidate_passes_gates",
        guard_candidates=[{"track_id": "1", "bbox": [10, 10, 30, 60], "appearance": 0.85, "auxiliary_similarity": 0.85, "clean_crop": False, "ambiguous_crop": True, "motion_valid": True, "motion_error": 5.0, "motion_limit": 20.0}],
    )

    (capture_dir / "guard_trace.jsonl").write_text("\n".join(json.dumps(r) for r in (row1, row2)) + "\n")
    out_dir = tmp_path / "unclean_out"
    summary = analyze_trace(capture_dir, out_dir, target_actor="person_a")

    oc = summary["outcomes"]
    assert oc.get("guard_multiple_or_unresolved") == 1
    assert oc.get("guard_crop") == 1


def test_duplicate_and_mismatched_inputs(tmp_path: Path):
    """Regression: duplicate fresh A tracks flag ambiguity; detector=no but track=yes flags contradiction."""
    capture_dir = tmp_path / "dup_capture"
    capture_dir.mkdir()
    feat = make_valid_feature()

    # 1. Duplicate fresh tracks for person_a
    row_dup = make_guard_row(
        50.1,
        detection_bboxes=[[10, 10, 30, 60], [40, 40, 60, 90]],
        detection_actor_labels=[{"actor_label": "person_a", "actor_fraction": 0.9}, {"actor_label": "person_a", "actor_fraction": 0.9}],
        observations=[
            {"track_id": 1, "bbox": [10, 10, 30, 60], "actor_label": "person_a", "time_since_update": 0, "feature": feat},
            {"track_id": 2, "bbox": [40, 40, 60, 90], "actor_label": "person_a", "time_since_update": 0, "feature": feat},
        ],
        guard_reason="no_candidate_passes_gates",
    )

    # 2. Contradiction: detector says no A (only B), but tracker has fresh track A
    row_contra = make_guard_row(
        50.2,
        detection_bboxes=[[10, 10, 30, 60]],
        detection_actor_labels=[{"actor_label": "person_b", "actor_fraction": 0.9}],
        observations=[
            {"track_id": 1, "bbox": [10, 10, 30, 60], "actor_label": "person_a", "time_since_update": 0, "feature": feat},
        ],
        guard_reason="no_candidate_passes_gates",
    )

    (capture_dir / "guard_trace.jsonl").write_text("\n".join(json.dumps(r) for r in (row_dup, row_contra)) + "\n")
    out_dir = tmp_path / "dup_out"
    summary = analyze_trace(capture_dir, out_dir, target_actor="person_a")

    oc = summary["outcomes"]
    assert oc.get("guard_multiple_or_unresolved") == 1
    assert oc.get("detector_or_tracker_unknown") == 1


def test_visibility_conflict_impacting_coverage(tmp_path: Path):
    """Regression: visibility conflict excludes frame from known-visible denominator and accepted_correct_on_visible."""
    capture_dir = tmp_path / "vis_capture"
    capture_dir.mkdir()

    # Proxy is false, but accepted actor is person_a -> visibility_conflict flag & outcome accepted_correct
    row_conflict_acc = make_guard_row(
        50.1,
        visible={"person_a": False, "person_b": True, "person_c": True},
        accepted_actor="person_a",
        guard_after_bbox=[10, 10, 30, 60],
        guard_after_tid="1",
        guard_reason="accepted_continuation_or_reassociation",
    )

    # Proxy is true, accepted actor is person_a -> normal visible accepted_correct
    row_normal_acc = make_guard_row(
        50.2,
        visible={"person_a": True, "person_b": True, "person_c": True},
        accepted_actor="person_a",
        guard_after_bbox=[10, 10, 30, 60],
        guard_after_tid="1",
        guard_reason="accepted_continuation_or_reassociation",
    )

    (capture_dir / "guard_trace.jsonl").write_text("\n".join(json.dumps(r) for r in (row_conflict_acc, row_normal_acc)) + "\n")
    out_dir = tmp_path / "vis_out"
    summary = analyze_trace(capture_dir, out_dir, target_actor="person_a")

    # Total accepted correct = 2
    assert summary["accepted_correct"] == 2
    # Known-visible camera frames = 1 (the normal one)
    assert summary["visibility_states"]["visible"] == 1
    assert summary["visibility_states"]["conflict"] == 1
    # Numerator of visible coverage = accepted correct on known-visible camera frames only = 1!
    assert summary["accepted_correct_on_visible"] == 1
    assert summary["coverage_accepted_correct_on_visible"] == 1.0


def test_invalid_time_and_valid_long_interval(tmp_path: Path):
    """Regression: nonfinite time does not crash; long valid interruption intervals are preserved without arbitrary cutoff."""
    capture_dir = tmp_path / "time_capture"
    capture_dir.mkdir()

    rows = [
        # Nonfinite source time (inf) -> outcome time_or_session, no round() crash
        make_guard_row(float("inf"), guard_reason="invalid_time"),
        # Normal visible abstaining sample at 50.0
        make_guard_row(50.0, guard_reason="no_candidate_passes_gates"),
        # Next sample at 55.0 (dt = 5.0s > 1.0s) accepted correct -> closes interruption
        make_guard_row(
            55.0,
            accepted_actor="person_a",
            guard_after_bbox=[10, 10, 30, 60],
            guard_after_tid="1",
            guard_reason="accepted_continuation_or_reassociation",
        ),
    ]

    (capture_dir / "guard_trace.jsonl").write_text("\n".join(json.dumps(r) for r in rows) + "\n")
    out_dir = tmp_path / "time_out"
    summary = analyze_trace(capture_dir, out_dir, target_actor="person_a")

    oc = summary["outcomes"]
    assert oc.get("time_or_session") == 1
    assert summary["visible_interruption_count"] == 1
    # Full 5.0 seconds preserved, not cut off by 1.0s
    assert math.isclose(summary["visible_interruption_duration_s"], 5.0, rel_tol=1e-5)


def test_source_line_errors_before_output_dir(tmp_path: Path):
    """Regression: structural and syntax errors report exact source line and fail before opening output directory."""
    capture_dir = tmp_path / "bad_trace_dir"
    capture_dir.mkdir()
    out_dir = tmp_path / "never_created_dir"

    # 1. Malformed JSON at line 2
    (capture_dir / "guard_trace.jsonl").write_text(json.dumps(make_guard_row(50.0)) + "\nnot valid json\n")
    with pytest.raises(SystemExit) as exc:
        analyze_trace(capture_dir, out_dir)
    assert ":2:" in str(exc.value)
    assert not out_dir.exists()

    # 2. Missing structural field (guard.after) at line 1
    (capture_dir / "guard_trace.jsonl").write_text(json.dumps({"source_time": 50.0, "observations": [], "guard": {"before": {}, "reason": "foo"}}) + "\n")
    with pytest.raises(SystemExit) as exc:
        analyze_trace(capture_dir, out_dir)
    assert ":1:" in str(exc.value)
    assert not out_dir.exists()


def analyze_duration_rows(tmp_path: Path, rows: list, name: str) -> dict:
    capture_dir = tmp_path / f"{name}_capture"
    capture_dir.mkdir()
    trace_file = capture_dir / "guard_trace.jsonl"
    trace_file.write_text("".join(json.dumps(row) + "\n" for row in rows), encoding="utf-8")
    return analyze_trace(capture_dir, tmp_path / f"{name}_output", "person_a")


def test_lost_duration_uses_original_stream_when_stage_repeats(tmp_path: Path):
    rows = [
        make_guard_row(t, stage=stage, guard_after_status=status)
        for t, stage, status in (
            (0, "B", "LOST"),
            (1, "B", "LOST"),
            (2, "C", "LOST"),
            (3, "C", "LOST"),
            (10, "B", "LOST"),
            (11, "B", "TRACKING"),
        )
    ]

    summary = analyze_duration_rows(tmp_path, rows, "repeated_stage_lost")

    assert summary["lost_duration_s"] == pytest.approx(10.0)
    assert summary["stage_summaries"]["B"]["lost_duration_s"] == pytest.approx(8.0)
    assert summary["stage_summaries"]["C"]["lost_duration_s"] == pytest.approx(2.0)


def test_lost_duration_does_not_bridge_filtered_stage_gap(tmp_path: Path):
    rows = [
        make_guard_row(t, stage=stage, guard_after_status=status)
        for t, stage, status in (
            (0, "B", "LOST"),
            (1, "B", "LOST"),
            (2, "C", "TRACKING"),
            (3, "C", "TRACKING"),
            (100, "B", "LOST"),
            (101, "B", "TRACKING"),
        )
    ]

    summary = analyze_duration_rows(tmp_path, rows, "long_stage_gap")

    assert summary["lost_duration_s"] == pytest.approx(98.0)
    assert summary["stage_summaries"]["B"]["lost_duration_s"] == pytest.approx(98.0)
    assert summary["stage_summaries"]["C"]["lost_duration_s"] == pytest.approx(0.0)


def test_duration_contributions_are_conserved_across_stages(tmp_path: Path):
    rows = [
        make_guard_row(t, stage=stage, guard_after_status=status)
        for t, stage, status in (
            (0, "B", "LOST"),
            (1, "B", "LOST"),
            (2, "C", "LOST"),
            (3, "C", "LOST"),
            (10, "B", "LOST"),
            (11, "B", "TRACKING"),
        )
    ]

    summary = analyze_duration_rows(tmp_path, rows, "conservation")

    by_stage = summary["stage_summaries"]
    assert sum(stage["lost_duration_s"] for stage in by_stage.values()) == pytest.approx(
        summary["lost_duration_s"], abs=1e-12
    )
    assert sum(stage["total_events"] for stage in by_stage.values()) == summary["total_events"]
    assert sum(summary["outcomes"].values()) == summary["total_events"]


def test_tracking_intervals_do_not_add_to_lost_duration(tmp_path: Path):
    rows = [
        make_guard_row(t, stage="B", guard_after_status=status)
        for t, status in (
            (0, "TRACKING"),
            (1, "LOST"),
            (4, "TRACKING"),
            (9, "TRACKING"),
        )
    ]

    summary = analyze_duration_rows(tmp_path, rows, "tracking_intervals")

    assert summary["lost_duration_s"] == pytest.approx(1.0)
    assert summary["stage_summaries"]["B"]["lost_duration_s"] == pytest.approx(1.0)


def test_lost_duration_breaks_on_invalid_duplicate_and_out_of_order_time(tmp_path: Path):
    times = (10, 12, 11, 14, 15, 15, 100, 101, float("nan"), 103, 104)
    rows = [
        make_guard_row(t, stage="B", guard_after_status="LOST", guard_reason=reason)
        for t, reason in zip(
            times,
            ("no_candidate_passes_gates", "no_candidate_passes_gates",
             "nonmonotonic_time", "no_candidate_passes_gates",
             "no_candidate_passes_gates", "nonmonotonic_time",
             "no_candidate_passes_gates", "no_candidate_passes_gates",
             "invalid_time", "no_candidate_passes_gates",
             "no_candidate_passes_gates"),
        )
    ]

    summary = analyze_duration_rows(tmp_path, rows, "invalid_times")

    assert summary["lost_duration_s"] == pytest.approx(5.0)
    assert summary["stage_summaries"]["B"]["lost_duration_s"] == pytest.approx(5.0)
    assert summary["invalid_lost_intervals"] >= 3


def test_lost_duration_breaks_at_watchdog_and_session_reset(tmp_path: Path):
    rows = [
        make_guard_row(0, stage="B", guard_after_status="LOST"),
        make_guard_row(1, stage="B", guard_after_status="LOST"),
        make_guard_row(10, stage="B", kind="watchdog", guard_after_status="LOST"),
        make_guard_row(20, stage="B", guard_after_status="LOST"),
        make_guard_row(21, stage="B", guard_after_status="LOST"),
        make_guard_row(30, stage="B", guard_after_status="LOST"),
        make_guard_row(31, stage="B", guard_after_status="LOST"),
        make_guard_row(32, stage="B", guard_after_status="TRACKING"),
    ]
    rows[5]["guard"]["before"]["status"] = "SEARCHING"

    summary = analyze_duration_rows(tmp_path, rows, "watchdog_session_boundaries")

    assert summary["lost_duration_s"] == pytest.approx(3.0)
    assert summary["stage_summaries"]["B"]["lost_duration_s"] == pytest.approx(3.0)


def test_visible_interruption_duration_uses_original_stream_when_stage_repeats(tmp_path: Path):
    rows = [
        make_guard_row(
            t,
            stage=stage,
            guard_after_status=status,
            accepted_actor="person_a" if accepted else None,
            guard_after_bbox=[10, 10, 30, 60] if accepted else None,
            guard_reason="accepted_continuation_or_reassociation" if accepted else "no_candidate_passes_gates",
        )
        for t, stage, status, accepted in (
            (0, "B", "UNCERTAIN", False),
            (1, "B", "UNCERTAIN", False),
            (2, "C", "UNCERTAIN", False),
            (3, "C", "UNCERTAIN", False),
            (10, "B", "UNCERTAIN", False),
            (11, "B", "TRACKING", True),
        )
    ]

    summary = analyze_duration_rows(tmp_path, rows, "repeated_stage_interruption")

    assert summary["visible_interruption_duration_s"] == pytest.approx(11.0)
    assert summary["stage_summaries"]["B"]["visible_interruption_duration_s"] == pytest.approx(9.0)
    assert summary["stage_summaries"]["C"]["visible_interruption_duration_s"] == pytest.approx(2.0)
    stage_duration = sum(stage["visible_interruption_duration_s"] for stage in summary["stage_summaries"].values())
    assert stage_duration == pytest.approx(summary["visible_interruption_duration_s"], abs=1e-12)


def test_visible_interruption_breaks_at_visibility_evidence_gap(tmp_path: Path):
    rows = [
        make_guard_row(t, stage=stage, visible=visible, guard_after_status="UNCERTAIN",
                       guard_reason="no_candidate_passes_gates")
        for t, stage, visible in (
            (0, "B", {"person_a": True}),
            (1, "B", {"person_a": True}),
            (3, "C", {}),
            (10, "B", {"person_a": True}),
            (11, "B", {"person_a": True}),
        )
    ]

    summary = analyze_duration_rows(tmp_path, rows, "visibility_gap")

    assert summary["visible_interruption_count"] == 2
    assert summary["visible_interruption_duration_s"] == pytest.approx(2.0)
