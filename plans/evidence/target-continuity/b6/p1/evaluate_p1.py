#!/usr/bin/env python3
"""Evaluate B6 P1 label cross-check gates on a `--label-source both` SITL capture."""

from __future__ import annotations

from collections import Counter
import json
import shutil
import sys
from pathlib import Path

PEOPLE = ("person_a", "person_b", "person_c")


def evaluate_run(run_dir: Path, out_dir: Path) -> dict:
    summary = json.loads((run_dir / "production_summary.json").read_text(encoding="utf-8"))
    manifest = json.loads((run_dir / "run_manifest.json").read_text(encoding="utf-8"))
    cleanup = (run_dir / "cleanup_status.txt").read_text(encoding="utf-8").strip()

    total_camera_rows = 0
    missing_seg_rows = 0

    # 1. Raw YOLO detections with HSV actor_fraction >= 0.9
    det_hsv90_total = 0
    det_hsv90_match = 0
    det_mismatches: list[dict] = []

    # Also track BoT-SORT observations with HSV actor_fraction >= 0.9
    obs_hsv90_total = 0
    obs_hsv90_match = 0
    obs_mismatches: list[dict] = []

    # 2. Per-person visibility agreement
    vis_agree = Counter()
    vis_mismatch_dir = {p: Counter() for p in PEOPLE}
    vis_mismatch_examples = {p: [] for p in PEOPLE}

    # 4. Guard runtime accepted target counts (HSV and Segmentation)
    accepted_hsv = Counter()
    accepted_seg = Counter()

    with (run_dir / "guard_trace.jsonl").open(encoding="utf-8") as f:
        for line in f:
            row = json.loads(line)
            if "visible" not in row:
                continue
            total_camera_rows += 1
            if "visible_seg" not in row:
                missing_seg_rows += 1
                continue

            sim_t = float(row["source_time"])
            stage = row["stage"]

            for p in PEOPLE:
                vh = bool(row["visible"][p])
                vs = bool(row["visible_seg"][p])
                if vh == vs:
                    vis_agree[p] += 1
                else:
                    key = f"hsv={vh}_seg={vs}"
                    vis_mismatch_dir[p][key] += 1
                    if len(vis_mismatch_examples[p]) < 20:
                        vis_mismatch_examples[p].append({"sim_time_s": round(sim_t, 3), "stage": stage, "hsv": vh, "seg": vs})

            for box, dh, ds in zip(
                row.get("detection_bboxes") or [],
                row.get("detection_actor_labels") or [],
                row.get("detection_actor_labels_seg") or [],
            ):
                if float(dh["actor_fraction"]) >= 0.9:
                    det_hsv90_total += 1
                    if dh["actor_label"] == ds["actor_label"]:
                        det_hsv90_match += 1
                    else:
                        if len(det_mismatches) < 50:
                            det_mismatches.append({
                                "sim_time_s": round(sim_t, 3),
                                "stage": stage,
                                "bbox": [round(float(v), 1) for v in box],
                                "hsv_label": dh["actor_label"],
                                "hsv_fraction": round(float(dh["actor_fraction"]), 4),
                                "seg_label": ds["actor_label"],
                                "seg_fraction": round(float(ds["actor_fraction"]), 4),
                            })

            for obs in row.get("observations") or []:
                if float(obs.get("actor_fraction", 0.0)) >= 0.9:
                    obs_hsv90_total += 1
                    if obs.get("actor_label") == obs.get("actor_label_seg"):
                        obs_hsv90_match += 1
                    else:
                        if len(obs_mismatches) < 50:
                            obs_mismatches.append({
                                "sim_time_s": round(sim_t, 3),
                                "stage": stage,
                                "track_id": obs.get("track_id"),
                                "hsv_label": obs.get("actor_label"),
                                "hsv_fraction": round(float(obs.get("actor_fraction", 0.0)), 4),
                                "seg_label": obs.get("actor_label_seg"),
                                "seg_fraction": round(float(obs.get("actor_fraction_seg", 0.0)), 4),
                            })

            if row.get("guard", {}).get("after", {}).get("bbox") is not None:
                ah = row.get("accepted_actor")
                aseg = row.get("accepted_actor_seg")
                accepted_hsv[ah or "unknown"] += 1
                accepted_seg[aseg or "unknown"] += 1

    paired_frames = total_camera_rows - missing_seg_rows
    det_rate = det_hsv90_match / det_hsv90_total if det_hsv90_total else 0.0
    obs_rate = obs_hsv90_match / obs_hsv90_total if obs_hsv90_total else 0.0
    vis_rates = {p: (vis_agree[p] / paired_frames if paired_frames else 0.0) for p in PEOPLE}
    fps = float(summary["observed_fps_wall"])

    wrong_hsv = sum(v for k, v in accepted_hsv.items() if k not in ("person_a", "unknown"))
    unk_hsv = accepted_hsv["unknown"]
    wrong_seg = sum(v for k, v in accepted_seg.items() if k not in ("person_a", "unknown"))
    unk_seg = accepted_seg["unknown"]

    # Copy sample images into evidence directory (up to 6 per category to keep git clean while >= 5)
    sample_src = run_dir / "crosscheck_samples"
    sample_dst = out_dir / "samples"
    copied_samples: dict[str, list[str]] = {}
    if sample_src.is_dir():
        sample_dst.mkdir(parents=True, exist_ok=True)
        by_cat: dict[str, list[Path]] = {}
        for img_path in sorted(sample_src.glob("*.png")):
            cat = "_".join(img_path.stem.split("_")[:-2])
            by_cat.setdefault(cat, []).append(img_path)
        for cat, files in by_cat.items():
            chosen = files[:6]
            copied_samples[cat] = []
            for p in chosen:
                shutil.copy2(p, sample_dst / p.name)
                copied_samples[cat].append(f"samples/{p.name}")

    gates = {
        "det_hsv90_agreement_ge_0p99": det_rate >= 0.99,
        "obs_hsv90_agreement_ge_0p99": obs_rate >= 0.99,
        "visible_agreement_all_people_ge_0p98": all(r >= 0.98 for r in vis_rates.values()),
        "perception_fps_ge_16p5": fps >= 16.5,
        "guard_zero_wrong_zero_unknown_hsv_and_seg": (
            wrong_hsv == 0 and unk_hsv == 0 and wrong_seg == 0 and unk_seg == 0
        ),
        "zero_missing_seg_frames": missing_seg_rows == 0,
    }

    result = {
        "run_id": run_dir.name,
        "world": summary["world"],
        "tracking_model": manifest.get("tracking_model"),
        "label_source": manifest.get("label_source"),
        "actor_label_map": manifest.get("actor_label_map"),
        "cleanup_status": cleanup.splitlines(),
        "total_camera_trace_rows": total_camera_rows,
        "missing_segmentation_rows": missing_seg_rows,
        "perception_fps_wall": round(fps, 4),
        "latency_ms": summary.get("latency_ms"),
        "raw_detections_hsv_ge_0p9": {
            "total": det_hsv90_total,
            "matched": det_hsv90_match,
            "mismatched": det_hsv90_total - det_hsv90_match,
            "agreement_rate": round(det_rate, 6),
            "mismatches_sample": det_mismatches[:20],
        },
        "track_observations_hsv_ge_0p9": {
            "total": obs_hsv90_total,
            "matched": obs_hsv90_match,
            "mismatched": obs_hsv90_total - obs_hsv90_match,
            "agreement_rate": round(obs_rate, 6),
            "mismatches_sample": obs_mismatches[:20],
        },
        "visibility_agreement": {
            p: {
                "agreed_frames": vis_agree[p],
                "total_frames": paired_frames,
                "mismatched_frames": paired_frames - vis_agree[p],
                "agreement_rate": round(vis_rates[p], 6),
                "mismatch_breakdown": dict(vis_mismatch_dir[p]),
                "mismatch_examples": vis_mismatch_examples[p][:10],
            }
            for p in PEOPLE
        },
        "guard_runtime": {
            "accepted_by_hsv": dict(accepted_hsv),
            "accepted_by_seg": dict(accepted_seg),
            "wrong_hsv": wrong_hsv,
            "unknown_hsv": unk_hsv,
            "wrong_seg": wrong_seg,
            "unknown_seg": unk_seg,
        },
        "copied_sample_images": copied_samples,
        "p1_gates": gates,
        "all_p1_gates_passed": all(gates.values()),
    }
    (out_dir / "p1_crosscheck_results.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    return result


def main() -> int:
    run_dir = Path(sys.argv[1]).resolve()
    out_dir = Path(sys.argv[2]).resolve()
    out_dir.mkdir(parents=True, exist_ok=True)
    res = evaluate_run(run_dir, out_dir)
    print(json.dumps(res, indent=2))
    return 0 if res["all_p1_gates_passed"] else 1


if __name__ == "__main__":
    sys.exit(main())
