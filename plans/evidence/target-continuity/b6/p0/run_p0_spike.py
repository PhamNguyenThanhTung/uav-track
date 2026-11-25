#!/usr/bin/env python3
"""B6 P0 feasibility spike: verify Gazebo Harmonic 8.15 actor instance segmentation."""

from __future__ import annotations

import json
import os
import queue
import signal
import subprocess
import sys
import time
from pathlib import Path

import cv2
import gz.transport13 as gzt
import numpy as np
from gz.msgs10 import image_pb2

REPO_ROOT = Path(__file__).resolve().parents[5]
WORLD_REL = Path("simulation/worlds/b6_label_spike.sdf")
OUT_DIR = Path(__file__).resolve().parent

RGB_TOPIC = "/b6_spike/camera/image_raw"
SEG_LABELS_TOPIC = "/b6_spike/camera/segmentation/labels_map"
SEG_COLORED_TOPIC = "/b6_spike/camera/segmentation/colored_map"


def red_shirt_mask(bgr: np.ndarray) -> np.ndarray:
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    hue = hsv[:, :, 0]
    sat = hsv[:, :, 1]
    val = hsv[:, :, 2]
    return (((hue <= 2) | (hue >= 176)) & (sat >= 75) & (val >= 38))


def stamp_sec(st: tuple[int, int]) -> float:
    return st[0] + st[1] * 1e-9


def run_nvidia_smi() -> str:
    res = subprocess.run(
        ["nvidia-smi", "--query-gpu=timestamp,name,driver_version,memory.used,memory.total", "--format=csv"],
        capture_output=True,
        text=True,
        check=False,
    )
    return res.stdout.strip()


def main() -> int:
    OUT_DIR.mkdir(parents=True, exist_ok=True)
    gpu_before = run_nvidia_smi()
    (OUT_DIR / "nvidia_smi_before.txt").write_text(gpu_before + "\n", encoding="utf-8")

    env = os.environ.copy()
    model_dir = str(REPO_ROOT / "simulation/models")
    env["GZ_SIM_RESOURCE_PATH"] = f"{model_dir}:{env.get('GZ_SIM_RESOURCE_PATH', '')}".rstrip(":")
    env["SDF_PATH"] = f"{model_dir}:{env.get('SDF_PATH', '')}".rstrip(":")

    event_q: queue.SimpleQueue[tuple[str, tuple[int, int], int, int, bytes]] = queue.SimpleQueue()

    def on_rgb(msg: image_pb2.Image) -> None:
        st = (int(msg.header.stamp.sec), int(msg.header.stamp.nsec))
        event_q.put(("rgb", st, int(msg.height), int(msg.width), bytes(msg.data)))

    def on_seg(msg: image_pb2.Image) -> None:
        st = (int(msg.header.stamp.sec), int(msg.header.stamp.nsec))
        event_q.put(("seg", st, int(msg.height), int(msg.width), bytes(msg.data)))

    node = gzt.Node()
    assert node.subscribe(image_pb2.Image, RGB_TOPIC, on_rgb), f"Failed to subscribe {RGB_TOPIC}"
    assert node.subscribe(image_pb2.Image, SEG_LABELS_TOPIC, on_seg), f"Failed to subscribe {SEG_LABELS_TOPIC}"

    gz_log_path = OUT_DIR / "gazebo_headless.log"
    cmd_bash = f"source config/sim/gazebo_rendering.sh && exec gz sim -s -r -v 2 {WORLD_REL}"
    with gz_log_path.open("w", encoding="utf-8") as gz_log:
        proc = subprocess.Popen(
            ["bash", "-c", cmd_bash],
            cwd=REPO_ROOT,
            env=env,
            stdout=gz_log,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )

    rgb_stamps: list[tuple[int, int]] = []
    seg_stamps: list[tuple[int, int]] = []
    rgb_cache: dict[tuple[int, int], np.ndarray] = {}
    seg_cache: dict[tuple[int, int], np.ndarray] = {}
    target_times = (1.5, 5.0, 8.5)
    saved_pairs: dict[float, tuple[tuple[int, int], np.ndarray, np.ndarray]] = {}
    frame_metrics: list[dict] = []
    max_sim_sec = 0.0
    sample_triplets: list[list[int]] = []
    topic_log_lines: list[str] = []
    cli_checked = False

    def process_pair(st: tuple[int, int]) -> None:
        nonlocal max_sim_sec, sample_triplets
        rgb = rgb_cache.pop(st)
        seg = seg_cache.pop(st)
        t = stamp_sec(st)
        max_sim_sec = max(max_sim_sec, t)

        # Gazebo Ogre2 instance segmentation labels_map (RGB_INT8):
        # channel 2 = semantic label; channels 0..1 = instance index.
        sem = seg[:, :, 2]
        actor_mask = sem == 1
        actor_px = int(actor_mask.sum())
        bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
        shirt_mask = red_shirt_mask(bgr)
        shirt_px = int(shirt_mask.sum())
        shirt_inside_actor = int((shirt_mask & actor_mask).sum())
        shirt_recall = float(shirt_inside_actor / shirt_px) if shirt_px > 0 else None

        ys, xs = np.nonzero(actor_mask)
        bbox = [int(xs.min()), int(ys.min()), int(xs.max()), int(ys.max())] if actor_px > 0 else None
        centroid = [float(xs.mean()), float(ys.mean())] if actor_px > 0 else None

        if not sample_triplets and actor_px > 0:
            packed = (
                (seg[:, :, 0].astype(np.uint32) << 16)
                | (seg[:, :, 1].astype(np.uint32) << 8)
                | seg[:, :, 2].astype(np.uint32)
            )
            uniq_vals = np.unique(packed)
            sample_triplets = [
                [int((v >> 16) & 0xFF), int((v >> 8) & 0xFF), int(v & 0xFF)]
                for v in uniq_vals
            ]

        frame_metrics.append({
            "sec": st[0],
            "nsec": st[1],
            "sim_time_s": round(t, 6),
            "actor_label_pixels": actor_px,
            "red_shirt_pixels": shirt_px,
            "red_shirt_inside_actor_pixels": shirt_inside_actor,
            "red_shirt_inside_actor_ratio": round(shirt_recall, 6) if shirt_recall is not None else None,
            "actor_bbox_xyxy": bbox,
            "actor_centroid_xy": [round(c, 2) for c in centroid] if centroid else None,
        })

        for target_t in target_times:
            if target_t not in saved_pairs and actor_px > 0 and abs(t - target_t) <= 0.05:
                saved_pairs[target_t] = (st, bgr, seg)

        if len(rgb_cache) > 30:
            for k in sorted(rgb_cache)[:-15]:
                rgb_cache.pop(k, None)
        if len(seg_cache) > 30:
            for k in sorted(seg_cache)[:-15]:
                seg_cache.pop(k, None)

    try:
        deadline = time.monotonic() + 35.0
        while time.monotonic() < deadline:
            if proc.poll() is not None:
                raise RuntimeError(f"gz sim exited early with code {proc.returncode}")
            drained = 0
            while drained < 40:
                try:
                    kind, st, h, w, raw = event_q.get_nowait()
                except queue.Empty:
                    break
                drained += 1
                arr = np.frombuffer(raw, dtype=np.uint8).reshape((h, w, 3)).copy()
                if kind == "rgb":
                    rgb_stamps.append(st)
                    rgb_cache[st] = arr
                else:
                    seg_stamps.append(st)
                    seg_cache[st] = arr
                if st in rgb_cache and st in seg_cache:
                    process_pair(st)

            if max_sim_sec >= 10.2 and not cli_checked:
                cli_checked = True
                tl = subprocess.run(["gz", "topic", "-l"], capture_output=True, text=True, env=env, timeout=5)
                topic_log_lines.append("=== gz topic -l ===")
                topic_log_lines.append(tl.stdout.strip())
                for topic in (RGB_TOPIC, SEG_LABELS_TOPIC, SEG_COLORED_TOPIC):
                    te = subprocess.run(
                        ["gz", "topic", "-e", "-t", topic, "-n", "1"],
                        capture_output=True,
                        text=True,
                        env=env,
                        timeout=5,
                    )
                    header_lines = [
                        line for line in te.stdout.splitlines() if not line.lstrip().startswith("data:")
                    ]
                    topic_log_lines.append(f"=== gz topic -e -t {topic} -n 1 (header/metadata) ===")
                    topic_log_lines.extend(header_lines[:20])
                break
            if drained == 0:
                time.sleep(0.02)
    finally:
        node.unsubscribe(RGB_TOPIC)
        node.unsubscribe(SEG_LABELS_TOPIC)
        if proc.poll() is None:
            os.killpg(proc.pid, signal.SIGTERM)
            try:
                proc.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGKILL)
                proc.wait(timeout=4)

    (OUT_DIR / "gz_topic_check.log").write_text("\n".join(topic_log_lines) + "\n", encoding="utf-8")
    gpu_after = run_nvidia_smi()
    (OUT_DIR / "nvidia_smi_after.txt").write_text(gpu_after + "\n", encoding="utf-8")

    sample_files: list[dict] = []
    centered_crops: list[np.ndarray] = []
    for target_t in sorted(saved_pairs):
        st, bgr, seg = saved_pairs[target_t]
        tag = f"t{str(target_t).replace('.', 'p')}s"
        actor_mask = (seg[:, :, 2] == 1).astype(np.uint8)
        ys, xs = np.nonzero(actor_mask)
        x1, y1, x2, y2 = int(xs.min()), int(ys.min()), int(xs.max()), int(ys.max())
        cx, cy = int(round(xs.mean())), int(round(ys.mean()))

        if abs(target_t - 5.0) < 0.2:
            cv2.imwrite(str(OUT_DIR / "rgb_full_t5p0s.png"), bgr)
            cv2.imwrite(str(OUT_DIR / "labels_map_vis_full_t5p0s.png"), actor_mask * 255)

        half = 140
        cx1, cx2 = max(0, cx - half), min(bgr.shape[1], cx + half)
        cy1, cy2 = max(0, cy - half), min(bgr.shape[0], cy + half)
        crop_bgr = bgr[cy1:cy2, cx1:cx2]
        crop_mask = actor_mask[cy1:cy2, cx1:cx2] * 255
        overlay = crop_bgr.copy()
        overlay[actor_mask[cy1:cy2, cx1:cx2] > 0] = (
            0.45 * overlay[actor_mask[cy1:cy2, cx1:cx2] > 0] + np.array([0, 255, 0]) * 0.55
        ).astype(np.uint8)
        contours, _ = cv2.findContours(crop_mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        cv2.drawContours(overlay, contours, -1, (0, 255, 255), 1)
        panel = np.hstack([crop_bgr, cv2.cvtColor(crop_mask, cv2.COLOR_GRAY2BGR), overlay])
        out_panel = OUT_DIR / f"actor_rgb_mask_overlay_{tag}.png"
        cv2.imwrite(str(out_panel), panel)

        # Pad around centroid for deformation comparison across limb animation phases
        pad_mask = np.zeros((320, 320), dtype=np.uint8)
        for py, px in zip(ys - cy + 160, xs - cx + 160):
            if 0 <= py < 320 and 0 <= px < 320:
                pad_mask[py, px] = 1
        centered_crops.append(pad_mask)

        sample_files.append({
            "target_s": target_t,
            "stamp_sec": st[0],
            "stamp_nsec": st[1],
            "actor_bbox_xyxy": [x1, y1, x2, y2],
            "actor_pixels": int(actor_mask.sum()),
            "panel_file": out_panel.name,
        })

    centroid_aligned_ious: list[float] = []
    if len(centered_crops) >= 2:
        for i in range(len(centered_crops) - 1):
            a = centered_crops[i] > 0
            b = centered_crops[i + 1] > 0
            inter = int((a & b).sum())
            union = int((a | b).sum())
            centroid_aligned_ious.append(round(inter / union, 4) if union > 0 else 1.0)

    interior_rgb = [s for s in rgb_stamps if 0.5 <= stamp_sec(s) <= 10.0]
    interior_seg = [s for s in seg_stamps if 0.5 <= stamp_sec(s) <= 10.0]
    interior_exact_matches = len(set(interior_rgb) & set(interior_seg))

    visible_frames = [m for m in frame_metrics if m["actor_label_pixels"] > 0 and 0.5 <= m["sim_time_s"] <= 10.0]
    shirt_ratios = [m["red_shirt_inside_actor_ratio"] for m in visible_frames if m["red_shirt_inside_actor_ratio"] is not None]
    centroids_x = [m["actor_centroid_xy"][0] for m in visible_frames if m["actor_centroid_xy"] is not None]

    summary = {
        "gz_sim_version": subprocess.check_output(["gz", "sim", "--versions"], text=True).splitlines()[0].strip(),
        "world": str(WORLD_REL),
        "sim_duration_observed_s": round(max_sim_sec, 4),
        "rgb_frames_total": len(rgb_stamps),
        "seg_frames_total": len(seg_stamps),
        "paired_exact_timestamp_frames_total": len(set(rgb_stamps) & set(seg_stamps)),
        "window_0p5_to_10p0s": {
            "rgb_frames": len(interior_rgb),
            "seg_frames": len(interior_seg),
            "exact_stamp_matches": interior_exact_matches,
            "exact_stamp_match_rate": round(interior_exact_matches / max(1, len(interior_rgb)), 6),
            "actor_visible_frames": len(visible_frames),
        },
        "labels_map_encoding": {
            "pixel_format": "RGB_INT8",
            "semantic_label_channel": 2,
            "instance_index_channels": [0, 1],
            "observed_unique_triplets": sample_triplets,
        },
        "alignment_with_rgb": {
            "min_red_shirt_inside_actor_mask_ratio": round(min(shirt_ratios), 6) if shirt_ratios else None,
            "median_red_shirt_inside_actor_mask_ratio": round(float(np.median(shirt_ratios)), 6) if shirt_ratios else None,
        },
        "animation_and_motion": {
            "centroid_x_min_px": round(min(centroids_x), 2) if centroids_x else None,
            "centroid_x_max_px": round(max(centroids_x), 2) if centroids_x else None,
            "centroid_x_travel_px": round(max(centroids_x) - min(centroids_x), 2) if centroids_x else None,
            "centroid_aligned_silhouette_ious_consecutive_samples": centroid_aligned_ious,
        },
        "saved_samples": sample_files,
        "p0_criteria": {
            "instance_mask_contains_actor_label_and_matches_rgb": bool(shirt_ratios and min(shirt_ratios) >= 0.98),
            "mask_updates_with_animation_and_motion": bool(
                centroids_x and (max(centroids_x) - min(centroids_x) > 300.0)
                and len(saved_pairs) == 3
                and centroid_aligned_ious and min(centroid_aligned_ious) < 0.95
            ),
            "timestamps_match_exactly": bool(
                len(interior_rgb) >= 250 and interior_exact_matches == len(interior_rgb) == len(interior_seg)
            ),
        },
    }
    (OUT_DIR / "summary.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(summary, indent=2))
    os._exit(0 if all(summary["p0_criteria"].values()) else 1)


if __name__ == "__main__":
    main()
