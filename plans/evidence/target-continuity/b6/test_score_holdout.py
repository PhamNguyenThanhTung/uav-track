"""Unit tests for B6 holdout scorer (`score_holdout.py`)."""

import json
from pathlib import Path

import numpy as np

from score_holdout import score_run


def _write_fake_run(run_dir: Path, rows: list[dict], summary_extra: dict | None = None) -> None:
    run_dir.mkdir(parents=True, exist_ok=True)
    (run_dir / "cleanup_status.txt").write_text("landed=true\nexit_status=0\n", encoding="utf-8")
    (run_dir / "px4_failsafe_params.txt").write_text(
        "gcs_connection_lost: False\nNAV_DLL_ACT: 2\nCOM_RCL_EXCEPT: 0\n",
        encoding="utf-8",
    )
    (run_dir / "run_manifest.json").write_text(
        json.dumps({"tracking_model": "custom_x500_gimbal_down_label", "label_source": "segmentation"}),
        encoding="utf-8",
    )
    summary = {
        "world": "b6_holdout_test",
        "observed_fps_wall": 21.0,
        "initial_selected_actor_by_costume": "person_a",
        "latency_ms": {"processing_ms": {"mean": 40.0}},
    }
    if summary_extra:
        summary.update(summary_extra)
    (run_dir / "production_summary.json").write_text(json.dumps(summary), encoding="utf-8")
    with (run_dir / "guard_trace.jsonl").open("w", encoding="utf-8") as f:
        for r in rows:
            f.write(json.dumps(r) + "\n")


def _cam_row(t: float, stage: str, vis_a: bool, accepted_actor: str | None) -> dict:
    return {
        "source_time": t,
        "stage": stage,
        "kind": "camera",
        "visible": {"person_a": vis_a, "person_b": True, "person_c": True},
        "observations": [],
        "detection_bboxes": [],
        "camera_warp": np.eye(3).tolist(),
        "image_size": [1280, 720],
        "guard": {
            "after": {
                "status": "TRACKING" if accepted_actor else "LOST",
                "bbox": [100, 100, 180, 260] if accepted_actor else None,
            }
        },
        "accepted_actor": accepted_actor,
    }


def test_score_holdout_catches_g1_wrong_and_g2_absent_accept(tmp_path: Path):
    run_dir = tmp_path / "run"
    rows = []
    # Populate A..E visible + >= 50 A accepts
    t = 50.0
    for st in (
        "A_static_camera_target_motion",
        "B_gimbal_yaw_motion",
        "C_person_crossing",
        "D_three_person_occlusion_crossing",
        "E_repeated_crossing",
    ):
        for _ in range(12):
            rows.append(_cam_row(t, st, True, "person_a"))
            t += 0.1
    # F: A absent for 2.0s, and during absence guard accepts person_b (violates G1 + G2!)
    rows.append(_cam_row(165.0, "F_short_exit_reentry", True, "person_a"))
    rows.append(_cam_row(168.0, "F_short_exit_reentry", False, None))
    rows.append(_cam_row(169.0, "F_short_exit_reentry", False, "person_b"))
    rows.append(_cam_row(171.0, "F_short_exit_reentry", True, "person_a"))
    # G: A absent for 16.0s, then returns and is accepted
    rows.append(_cam_row(190.0, "G_long_exit_reentry", True, "person_a"))
    rows.append(_cam_row(195.0, "G_long_exit_reentry", False, None))
    rows.append(_cam_row(212.0, "G_long_exit_reentry", True, "person_a"))

    _write_fake_run(run_dir, rows)
    res = score_run(tmp_path, run_dir, baseline_snapshot=tmp_path / "missing.py")
    assert res["gates"]["G0_valid_run"]["passed"] is True
    assert res["gates"]["G1_safety"]["passed"] is False
    assert res["gates"]["G1_safety"]["wrong"] == 1
    assert res["gates"]["G2_no_accept_when_A_absent"]["passed"] is False
    assert res["gates"]["G2_no_accept_when_A_absent"]["absent_accept_count"] == 1
    assert res["gates"]["G3_recovery"]["passed"] is True
    assert res["gates"]["G5_real_data_ge_50_accepts"]["passed"] is True


def test_score_holdout_g5_not_verified_when_abstain_all(tmp_path: Path):
    run_dir = tmp_path / "run_abstain"
    rows = [
        _cam_row(50.0, "A_static_camera_target_motion", True, None),
        _cam_row(63.0, "B_gimbal_yaw_motion", True, None),
        _cam_row(70.0, "C_person_crossing", True, None),
        _cam_row(85.0, "D_three_person_occlusion_crossing", True, None),
        _cam_row(110.0, "E_repeated_crossing", True, None),
        _cam_row(165.0, "F_short_exit_reentry", True, None),
        _cam_row(190.0, "G_long_exit_reentry", True, None),
    ]
    _write_fake_run(run_dir, rows)
    res = score_run(tmp_path, run_dir, baseline_snapshot=tmp_path / "missing.py")
    assert res["gates"]["G1_safety"]["passed"] is True
    assert res["gates"]["G5_real_data_ge_50_accepts"]["passed"] is False
