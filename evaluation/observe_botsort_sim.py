#!/usr/bin/env python3
"""Observe production BoT-SORT ROS topics in the three-person Gazebo test."""

import argparse
import base64
import csv
import json
import time
from collections import Counter, OrderedDict, defaultdict
from pathlib import Path

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from rcl_interfaces.srv import SetParameters
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Image
from std_msgs.msg import Float64, Float64MultiArray, String
from vision_msgs.msg import Detection2DArray

from uav_perception.image_utils import image_to_bgr

PEOPLE = ("person_a", "person_b", "person_c")
ACTOR_LABEL_MAP = {1: "person_a", 2: "person_b", 3: "person_c"}
ACTOR_TO_LABEL = {actor: label_id for label_id, actor in ACTOR_LABEL_MAP.items()}
LABEL_SOURCES = ("hsv", "segmentation", "both")
STAGES = (
    (50.0, 62.0, "A_static_camera_target_motion"),
    (62.0, 66.0, "B_gimbal_yaw_motion"),
    (66.0, 82.0, "C_person_crossing"),
    (82.0, 102.0, "D_three_person_occlusion_crossing"),
    (102.0, 162.0, "E_repeated_crossing"),
    (162.0, 188.0, "F_short_exit_reentry"),
    (188.0, 236.0, "G_long_exit_reentry"),
)


def seconds(header):
    return float(header.stamp.sec) + float(header.stamp.nanosec) * 1e-9


def stamp_ns(header):
    return int(header.stamp.sec) * 1_000_000_000 + int(header.stamp.nanosec)


def stage_for(sim_time):
    for start, end, name in STAGES:
        if start <= sim_time < end:
            return name
    return "warmup_or_outside_test_window"


def costume_masks(image):
    hsv = cv2.cvtColor(image, cv2.COLOR_BGR2HSV)
    hue = hsv[:, :, 0]
    valid = (hsv[:, :, 2] >= 38)
    masks = (
        ((hue <= 2) | (hue >= 176)) & (hsv[:, :, 1] >= 75) & valid,
        (hue >= 44) & (hue <= 70) & (hsv[:, :, 1] >= 70) & valid,
        (hue >= 100) & (hue <= 130) & (hsv[:, :, 1] >= 70) & valid,
    )
    return dict(zip(PEOPLE, masks))


def classify_box(masks, box):
    x1, y1, x2, y2 = [int(round(value)) for value in box]
    height, width = next(iter(masks.values())).shape
    x1, x2 = max(0, x1), min(width, x2)
    y1, y2 = max(0, y1), min(height, y2)
    if x2 <= x1 or y2 <= y1:
        return "unknown", 0.0
    rx1, rx2 = x1 + int((x2 - x1) * .18), x2 - int((x2 - x1) * .18)
    ry1, ry2 = y1 + int((y2 - y1) * .25), y1 + int((y2 - y1) * .72)
    counts = {person: int(mask[ry1:ry2, rx1:rx2].sum()) for person, mask in masks.items()}
    total = sum(counts.values())
    person = max(counts, key=counts.get)
    fraction = counts[person] / total if total else 0.0
    if counts[person] < 18 or fraction < .48:
        return "unknown", fraction
    return person, fraction


def decode_segmentation_labels(data, encoding, width, height, step=None):
    width, height = int(width), int(height)
    raw = np.frombuffer(data, dtype=np.uint8)
    enc = (encoding or "").lower()
    if enc == "rgb8":
        stride = int(step) if step else width * 3
        rows = raw[: height * stride].reshape((height, stride))
        rgb = rows[:, : width * 3].reshape((height, width, 3))
        return rgb[:, :, 2].copy()
    if enc == "bgr8":
        stride = int(step) if step else width * 3
        rows = raw[: height * stride].reshape((height, stride))
        bgr = rows[:, : width * 3].reshape((height, width, 3))
        return bgr[:, :, 0].copy()
    if enc in ("mono8", "8uc1"):
        stride = int(step) if step else width
        rows = raw[: height * stride].reshape((height, stride))
        return rows[:, :width].copy()
    raise ValueError(f"Unsupported segmentation image encoding: {encoding!r}")


def segmentation_visible(label_image, visible_pixels, label_map=ACTOR_LABEL_MAP):
    threshold = int(visible_pixels)
    return {
        person: int((label_image == label_id).sum()) >= threshold
        for label_id, person in label_map.items()
    }


def classify_segmentation_box(label_image, box, label_map=ACTOR_LABEL_MAP, min_pixels=18):
    x1, y1, x2, y2 = [int(round(value)) for value in box]
    height, width = label_image.shape[:2]
    x1, x2 = max(0, x1), min(width, x2)
    y1, y2 = max(0, y1), min(height, y2)
    if x2 <= x1 or y2 <= y1:
        return "unknown", 0.0
    crop = label_image[y1:y2, x1:x2]
    counts = {person: int((crop == label_id).sum()) for label_id, person in label_map.items()}
    total = sum(counts.values())
    if total == 0:
        return "unknown", 0.0
    person = max(counts, key=counts.get)
    best = counts[person]
    fraction = best / total
    if best < min_pixels or best * 2 <= total:
        return "unknown", fraction
    return person, fraction


def _render_seg_vis(label_image):
    vis = np.zeros((*label_image.shape[:2], 3), dtype=np.uint8)
    vis[label_image == 1] = (0, 0, 235)    # person_a -> red in BGR
    vis[label_image == 2] = (0, 215, 0)    # person_b -> green in BGR
    vis[label_image == 3] = (235, 90, 0)   # person_c -> blue in BGR
    return vis


def _render_hsv_vis(masks):
    first = next(iter(masks.values()))
    vis = np.zeros((*first.shape[:2], 3), dtype=np.uint8)
    if "person_a" in masks:
        vis[masks["person_a"]] = (0, 0, 235)
    if "person_b" in masks:
        vis[masks["person_b"]] = (0, 215, 0)
    if "person_c" in masks:
        vis[masks["person_c"]] = (235, 90, 0)
    return vis


def detection_rows(message):
    rows = []
    for detection in message.detections:
        center = detection.bbox.center.position
        width, height = float(detection.bbox.size_x), float(detection.bbox.size_y)
        confidence = max((float(r.hypothesis.score) for r in detection.results), default=0.0)
        rows.append({
            "bbox": [center.x - width / 2, center.y - height / 2,
                     center.x + width / 2, center.y + height / 2],
            "confidence": confidence,
            "id": str(detection.id),
        })
    return rows


class ProductionObserver(Node):
    def __init__(self, args):
        super().__init__("botsort_sim_observer")
        self.args = args
        self.label_source = getattr(args, "label_source", "hsv")
        if self.label_source not in LABEL_SOURCES:
            raise ValueError(f"label_source must be one of {LABEL_SOURCES}, got {self.label_source!r}")
        self.out = Path(args.output_dir).expanduser().resolve()
        self.out.mkdir(parents=True, exist_ok=True)
        self.started_wall = time.monotonic()
        self.last_sim_time = 0.0
        self.pending = {}
        self.seg_by_ns = OrderedDict()
        self.pending_debug_rows = []
        self.mismatch_sample_counts = Counter()
        self.rows = []
        self.by_stage = defaultdict(Counter)
        self.visible_by_person = Counter()
        self.visible_by_person_seg = Counter()
        self.selected_by_person = Counter()
        self.initial_selected_person = None
        self.wrong_actor_events = []
        self.yaw_commands_sent = []
        self.yaw_stage_done = set()
        self.altitude_client = self.create_client(SetParameters, "/altitude_control/set_parameters")
        self.altitude_commands_sent = []
        self.altitude_command_index = 0
        self.altitude_script = ((140.0, 3.5), (152.0, 3.0))
        self.csv_file = (self.out / "production_frames.csv").open("w", newline="", buffering=1)
        self.trace_file = ((self.out / "guard_trace.jsonl").open("w", buffering=1)
                           if args.guard_debug else None)
        self.csv_writer = csv.writer(self.csv_file)
        self.csv_writer.writerow([
            "sim_time_s", "stage", "raw_detection_count", "accepted_target_count",
            "target_actor_color", "color_fraction", "initial_target_actor",
            "wrong_actor", "target_id", "target_confidence", "target_x1", "target_y1",
            "target_x2", "target_y2", "yolo_ms", "tracker_ms", "processing_ms",
            "visible_person_a", "visible_person_b", "visible_person_c",
        ])
        qos = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=1,
                         reliability=ReliabilityPolicy.BEST_EFFORT)
        reliable = QoSProfile(history=HistoryPolicy.KEEP_LAST, depth=30,
                              reliability=ReliabilityPolicy.RELIABLE)
        img_qos = reliable if self.label_source != "hsv" else qos
        self.create_subscription(Image, args.input_topic, self.image_cb, img_qos)
        if self.label_source != "hsv":
            seg_topic = getattr(args, "segmentation_topic", "/custom_x500/camera/segmentation/labels_map")
            self.create_subscription(Image, seg_topic, self.seg_cb, reliable)
        self.create_subscription(Detection2DArray, args.raw_topic, self.raw_cb, reliable)
        self.create_subscription(Detection2DArray, args.target_topic, self.target_cb, reliable)
        self.create_subscription(Float64MultiArray, args.telemetry_topic, self.telemetry_cb, reliable)
        if args.guard_debug:
            self.create_subscription(String, '/yolo/guard_debug', self.debug_cb, reliable)
        if getattr(args, "stop_on_clock", False):
            self.create_subscription(Clock, "/clock", self.clock_cb, qos)
        self.yaw_pub = self.create_publisher(Float64, args.yaw_topic, 10)
        self.timer = self.create_timer(.1, self.tick)
        self.get_logger().info("Observing production /yolo BoT-SORT outputs; no detector/tracker is run here.")

    def clock_cb(self, msg):
        sim_t = float(msg.clock.sec) + float(msg.clock.nanosec) * 1e-9
        self.last_sim_time = max(self.last_sim_time, sim_t)

    def _slot(self, ns):
        if len(self.pending) > 120:
            for old_ns in sorted(self.pending)[:-60]:
                self.pending.pop(old_ns, None)
        return self.pending.setdefault(ns, {})

    def image_cb(self, msg):
        ns = stamp_ns(msg.header)
        mode = getattr(self.args, "label_source", "hsv")
        sim_t = seconds(msg.header)
        slot = self._slot(ns)
        if mode == "segmentation":
            slot.update(image=True, sim_time=sim_t)
            self.last_sim_time = max(self.last_sim_time, sim_t)
            self._flush(ns)
            return
        try:
            image = image_to_bgr(msg.data, msg.encoding, msg.width, msg.height, msg.step)
        except Exception as exc:
            self.get_logger().error(f"Image decode failed: {exc}")
            return
        masks = costume_masks(image)
        visible = {person: int(mask.sum()) >= self.args.visible_pixels
                   for person, mask in masks.items()}
        for person, is_visible in visible.items():
            if is_visible:
                self.visible_by_person[person] += 1
        slot.update(image=image, masks=masks, visible=visible, sim_time=sim_t)
        self.last_sim_time = max(self.last_sim_time, sim_t)
        self._flush(ns)

    def seg_cb(self, msg):
        ns = stamp_ns(msg.header)
        try:
            label_img = decode_segmentation_labels(msg.data, msg.encoding, msg.width, msg.height, msg.step)
        except Exception as exc:
            self.get_logger().error(f"Segmentation decode failed: {exc}")
            return
        seg_vis = segmentation_visible(label_img, self.args.visible_pixels)
        mode = getattr(self.args, "label_source", "hsv")
        for person, is_visible in seg_vis.items():
            if is_visible:
                if mode == "segmentation":
                    self.visible_by_person[person] += 1
                else:
                    self.visible_by_person_seg[person] += 1
        self.seg_by_ns[ns] = (label_img, seg_vis)
        while len(self.seg_by_ns) > 300:
            self.seg_by_ns.popitem(last=False)
        slot = self._slot(ns)
        slot.update(seg=label_img, seg_visible=seg_vis, sim_time=seconds(msg.header))
        self.last_sim_time = max(self.last_sim_time, slot["sim_time"])
        self._drain_pending_debug_rows()
        self._flush(ns)

    def raw_cb(self, msg):
        ns = stamp_ns(msg.header)
        self._slot(ns)["raw"] = detection_rows(msg)
        self._flush(ns)

    def target_cb(self, msg):
        ns = stamp_ns(msg.header)
        self._slot(ns)["target"] = detection_rows(msg)
        self._flush(ns)

    def telemetry_cb(self, msg):
        if len(msg.data) < 5:
            return
        sec, nsec = int(msg.data[0]), int(msg.data[1])
        ns = sec * 1_000_000_000 + nsec
        self._slot(ns)["telemetry"] = [float(v) for v in msg.data[2:5]]
        self._flush(ns)

    def _maybe_save_crosscheck_sample(self, category, sim_time, image, hsv_masks, label_img, bbox=None, note=""):
        counts = getattr(self, "mismatch_sample_counts", None)
        out_dir = getattr(self, "out", None)
        if counts is None or out_dir is None or counts[category] >= 10:
            return
        counts[category] += 1
        sample_dir = out_dir / "crosscheck_samples"
        sample_dir.mkdir(parents=True, exist_ok=True)
        rgb_vis = image.copy()
        hsv_vis = _render_hsv_vis(hsv_masks)
        seg_vis = _render_seg_vis(label_img)
        if bbox is not None:
            x1, y1, x2, y2 = [int(round(v)) for v in bbox]
            for canvas in (rgb_vis, hsv_vis, seg_vis):
                cv2.rectangle(canvas, (x1, y1), (x2, y2), (0, 255, 255), 2)
        if note:
            cv2.putText(rgb_vis, note[:80], (16, 36), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2)
        scale = 0.5
        small = [cv2.resize(c, (0, 0), fx=scale, fy=scale, interpolation=cv2.INTER_NEAREST)
                 for c in (rgb_vis, hsv_vis, seg_vis)]
        panel = np.hstack(small)
        fname = f"{category}_{counts[category]:02d}_t{sim_time:07.3f}s.png"
        cv2.imwrite(str(sample_dir / fname), panel)

    def _drain_pending_debug_rows(self, force=False):
        pending = getattr(self, "pending_debug_rows", None)
        if not pending:
            return
        seg_map = getattr(self, "seg_by_ns", {})
        now_wall = time.monotonic()
        while pending:
            queued_at, row = pending[0]
            ns = row.get("stamp_ns")
            if ns in seg_map or force or (now_wall - queued_at >= 1.5):
                pending.pop(0)
                ProductionObserver._write_debug_row(self, row)
            else:
                break

    def _apply_hsv_debug_labels(self, row, image):
        masks = costume_masks(image)
        row['visible'] = {person: int(mask.sum()) >= self.args.visible_pixels
                          for person, mask in masks.items()}
        for observation in row['observations']:
            actor, fraction = classify_box(masks, observation['bbox'])
            observation['actor_label'] = actor
            observation['actor_fraction'] = fraction
        bbox = row.get('guard', {}).get('after', {}).get('bbox')
        row['accepted_actor'] = classify_box(masks, bbox)[0] if bbox is not None else None
        camera = row.get('camera_target')
        row['camera_target_actor'] = classify_box(masks, camera['bbox'])[0] if camera else None
        provisional = row.get('provisional_candidate')
        row['provisional_candidate_actor'] = (
            classify_box(masks, provisional['bbox'])[0] if provisional else None)
        if row.get('detection_bboxes') is not None:
            row['detection_actor_labels'] = [
                {'actor_label': actor, 'actor_fraction': fraction}
                for actor, fraction in (classify_box(masks, box) for box in row['detection_bboxes'])
            ]
        return masks

    def _apply_seg_debug_labels(self, row, label_img, seg_vis, suffix=""):
        row[f'visible{suffix}'] = dict(seg_vis)
        for observation in row['observations']:
            actor, fraction = classify_segmentation_box(label_img, observation['bbox'])
            observation[f'actor_label{suffix}'] = actor
            observation[f'actor_fraction{suffix}'] = fraction
        bbox = row.get('guard', {}).get('after', {}).get('bbox')
        row[f'accepted_actor{suffix}'] = (
            classify_segmentation_box(label_img, bbox)[0] if bbox is not None else None
        )
        camera = row.get('camera_target')
        row[f'camera_target_actor{suffix}'] = (
            classify_segmentation_box(label_img, camera['bbox'])[0] if camera else None
        )
        provisional = row.get('provisional_candidate')
        row[f'provisional_candidate_actor{suffix}'] = (
            classify_segmentation_box(label_img, provisional['bbox'])[0] if provisional else None
        )
        if row.get('detection_bboxes') is not None:
            row[f'detection_actor_labels{suffix}'] = [
                {'actor_label': actor, 'actor_fraction': fraction}
                for actor, fraction in (classify_segmentation_box(label_img, box) for box in row['detection_bboxes'])
            ]

    def _write_debug_row(self, row):
        mode = getattr(self.args, "label_source", "hsv")
        row['stage'] = stage_for(row['source_time'])
        if mode != "hsv":
            row['label_source'] = mode
        encoded = row.pop('image_jpeg', None)
        if mode == "hsv":
            if encoded is not None:
                image = cv2.imdecode(np.frombuffer(base64.b64decode(encoded), dtype=np.uint8), cv2.IMREAD_COLOR)
                if image is not None:
                    ProductionObserver._apply_hsv_debug_labels(self, row, image)
        elif mode == "segmentation":
            if encoded is not None or row.get("kind") == "camera":
                seg_entry = getattr(self, "seg_by_ns", {}).get(row.get("stamp_ns"))
                if seg_entry is not None:
                    label_img, seg_vis = seg_entry
                    ProductionObserver._apply_seg_debug_labels(self, row, label_img, seg_vis, suffix="")
        elif mode == "both":
            image = None
            hsv_masks = None
            if encoded is not None:
                image = cv2.imdecode(np.frombuffer(base64.b64decode(encoded), dtype=np.uint8), cv2.IMREAD_COLOR)
                if image is not None:
                    hsv_masks = ProductionObserver._apply_hsv_debug_labels(self, row, image)
            seg_entry = getattr(self, "seg_by_ns", {}).get(row.get("stamp_ns"))
            if seg_entry is not None and encoded is not None:
                label_img, seg_vis = seg_entry
                ProductionObserver._apply_seg_debug_labels(self, row, label_img, seg_vis, suffix="_seg")
                if image is not None and hsv_masks is not None:
                    sim_t = float(row['source_time'])
                    for person in PEOPLE:
                        if row['visible'][person] != row['visible_seg'][person]:
                            ProductionObserver._maybe_save_crosscheck_sample(
                                self, f"vis_mismatch_{person}", sim_t, image, hsv_masks, label_img,
                                note=f"{person} hsv={row['visible'][person]} seg={row['visible_seg'][person]}",
                            )
                    det_boxes = row.get('detection_bboxes') or []
                    det_hsv = row.get('detection_actor_labels') or []
                    det_seg = row.get('detection_actor_labels_seg') or []
                    for box, dh, ds in zip(det_boxes, det_hsv, det_seg):
                        if dh['actor_fraction'] >= 0.9 and dh['actor_label'] != ds['actor_label']:
                            ProductionObserver._maybe_save_crosscheck_sample(
                                self, "det_hsv90_mismatch", sim_t, image, hsv_masks, label_img,
                                bbox=box,
                                note=f"hsv={dh['actor_label']}({dh['actor_fraction']:.2f}) seg={ds['actor_label']}({ds['actor_fraction']:.2f})",
                            )
        self.trace_file.write(json.dumps(row)+'\n')

    def debug_cb(self, msg):
        row = json.loads(msg.data)
        mode = getattr(self.args, "label_source", "hsv")
        pending = getattr(self, "pending_debug_rows", None)
        if mode != "hsv" and pending is not None:
            ns = row.get("stamp_ns")
            is_cam_with_img = (row.get("image_jpeg") is not None)
            if pending or (is_cam_with_img and ns is not None and ns not in getattr(self, "seg_by_ns", {})):
                pending.append((time.monotonic(), row))
                ProductionObserver._drain_pending_debug_rows(self, force=False)
                return
        ProductionObserver._write_debug_row(self, row)

    def _flush(self, ns):
        slot = self.pending.get(ns)
        mode = getattr(self.args, "label_source", "hsv")
        required_keys = ("image", "raw", "target", "telemetry") if mode == "hsv" else ("image", "seg", "raw", "target", "telemetry")
        if not slot or not all(key in slot for key in required_keys):
            return
        sim_time = slot["sim_time"]
        stage = stage_for(sim_time)
        targets = slot["target"]
        raw = slot["raw"]
        active_visible = slot["seg_visible"] if mode == "segmentation" else slot["visible"]
        label, fraction, target = "unknown", 0.0, None
        if targets:
            target = max(targets, key=lambda item: item["confidence"])
            if mode == "segmentation":
                label, fraction = classify_segmentation_box(slot["seg"], target["bbox"])
            else:
                label, fraction = classify_box(slot["masks"], target["bbox"])
            if label in PEOPLE:
                self.selected_by_person[label] += 1
                if self.initial_selected_person is None:
                    self.initial_selected_person = label
        wrong_actor = bool(label in PEOPLE and self.initial_selected_person
                           and label != self.initial_selected_person)
        if wrong_actor and (not self.wrong_actor_events or
                            self.wrong_actor_events[-1]["actor"] != label or
                            sim_time - self.wrong_actor_events[-1]["last_time"] > .5):
            self.wrong_actor_events.append({"actor": label, "first_time": sim_time,
                                            "last_time": sim_time, "stage": stage})
        elif wrong_actor:
            self.wrong_actor_events[-1]["last_time"] = sim_time
        self.by_stage[stage]["camera_frames"] += 1
        self.by_stage[stage]["raw_person_detections"] += len(raw)
        self.by_stage[stage]["accepted_target_frames"] += int(bool(targets))
        self.by_stage[stage]["target_abstentions"] += int(not targets)
        self.by_stage[stage]["ambiguous_target_color_frames"] += int(bool(targets) and label == "unknown")
        self.by_stage[stage]["wrong_actor_target_frames"] += int(wrong_actor)
        for person, visible in active_visible.items():
            self.by_stage[stage][f"visible_{person}_frames"] += int(visible)
        yolo_ms, tracker_ms, processing_ms = slot["telemetry"]
        bbox = target["bbox"] if target else ["", "", "", ""]
        self.csv_writer.writerow([
            f"{sim_time:.9f}", stage, len(raw), len(targets), label,
            f"{fraction:.4f}", self.initial_selected_person or "", int(wrong_actor),
            target["id"] if target else "", f"{target['confidence']:.5f}" if target else "",
            *[f"{v:.2f}" if v != "" else "" for v in bbox],
            f"{yolo_ms:.3f}", f"{tracker_ms:.3f}", f"{processing_ms:.3f}",
            *[int(active_visible[person]) for person in PEOPLE],
        ])
        self.rows.append((sim_time, yolo_ms, tracker_ms, processing_ms))
        self.last_sim_time = max(self.last_sim_time, sim_time)
        del self.pending[ns]
        # Limit memory if one stream drops a corresponding message.
        if len(self.pending) > 120:
            for old_ns in sorted(self.pending)[:-60]:
                self.pending.pop(old_ns, None)

    def tick(self):
        now = self.last_sim_time
        if now <= 0:
            return
        # Keep the target stationary for the static camera segment, then rotate
        # only the gimbal camera view out and back during the dedicated yaw case.
        if not self.args.no_scripted_motion:
            if now >= 62.0 and "yaw_out" not in self.yaw_stage_done:
                self._publish_yaw(-1.30, "yaw_out", now)
            if now >= 64.0 and "yaw_return" not in self.yaw_stage_done:
                self._publish_yaw(-1.5708, "yaw_return", now)
            self._run_altitude_translation(now)
        if now >= self.args.stop_sim_time:
            self.finish()

    def _publish_yaw(self, value, label, sim_time):
        msg = Float64()
        msg.data = value
        self.yaw_pub.publish(msg)
        self.yaw_stage_done.add(label)
        self.yaw_commands_sent.append({"sim_time_s": sim_time, "yaw_rad": value})
        self.get_logger().info(f"Camera yaw test command {label}: {value:.4f} rad at sim {sim_time:.2f}s")

    def _run_altitude_translation(self, now):
        if self.args.lateral_motion:
            return
        if self.altitude_command_index >= len(self.altitude_script) or not self.altitude_client.service_is_ready():
            return
        command_time, altitude_m = self.altitude_script[self.altitude_command_index]
        if now < command_time:
            return
        self.altitude_command_index += 1
        request = SetParameters.Request()
        request.parameters = [Parameter("target_altitude_m", value=altitude_m).to_parameter_msg()]
        future = self.altitude_client.call_async(request)
        event = {"sim_time_s": now, "target_altitude_m": altitude_m, "accepted": None}
        self.altitude_commands_sent.append(event)

        def record_result(completed):
            try:
                results = completed.result().results
                event["accepted"] = bool(results and results[0].successful)
                if results and results[0].reason:
                    event["reason"] = results[0].reason
            except Exception as exc:
                event["accepted"] = False
                event["error"] = str(exc)
            self.get_logger().info(
                f"UAV vertical translation request: {altitude_m:.2f} m at sim {now:.2f}s; "
                f"accepted={event['accepted']}"
            )

        future.add_done_callback(record_result)

    def finish(self):
        if getattr(self, "finished", False):
            return
        self.finished = True
        self._drain_pending_debug_rows(force=True)
        self.csv_file.flush()
        wall_s = max(.001, time.monotonic() - self.started_wall)
        metrics = {}
        for index, name in enumerate(("yolo_ms", "tracker_ms", "processing_ms")):
            values = [row[index + 1] for row in self.rows]
            metrics[name] = {
                "mean": float(np.mean(values)) if values else None,
                "p95": float(np.percentile(values, 95)) if values else None,
                "max": float(np.max(values)) if values else None,
            }
        mode = getattr(self.args, "label_source", "hsv")
        summary = {
            "experiment": "Production YOLO26 + BoT-SORT + ORB GMC + ONNX ReID simulation",
            "world": self.args.world,
            "created_utc": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
            "sim_time_stop_s": self.args.stop_sim_time,
            "last_observed_sim_time_s": self.last_sim_time,
            "wall_runtime_s": wall_s,
            "observed_fps_wall": len(self.rows) / wall_s,
            "frames_observed": len(self.rows),
            "initial_selected_actor_by_costume": self.initial_selected_person,
            "selected_actor_observation_counts": dict(self.selected_by_person),
            "visible_actor_frame_counts": dict(self.visible_by_person),
            "wrong_actor_target_events": self.wrong_actor_events,
            "stage_metrics": {stage: dict(counts) for stage, counts in self.by_stage.items()},
            "latency_ms": metrics,
            "camera_yaw_commands": self.yaw_commands_sent,
            "uav_vertical_translation_commands": self.altitude_commands_sent,
            "target_policy": "Ordinary LOST retains the enrolled identity; recovery requires fresh stable appearance evidence. Explicit reset permits new-target selection.",
            "notes": [
                ("Accepted target actor is classified from Gazebo instance segmentation masks inside the production target bbox."
                 if mode == "segmentation" else
                 "Accepted target actor is classified from independently colored Gazebo actor shirts inside the production target bbox."),
                "This observer does not run YOLO or any tracker; it records production ROS topics.",
                "A clear wrong-actor color label is evidence of a target identity error; unknown colors are treated as ambiguous, not correct.",
                ("A simulation-only setpoint stream commands NED y +0.6 m and back at sim 120..150 s."
                 if self.args.lateral_motion else
                 "The translation test changes altitude 3.0→3.5→3.0 m; it does not test horizontal flight."),
            ],
        }
        if mode != "hsv":
            summary["label_source"] = mode
            summary["actor_label_map"] = {str(k): v for k, v in ACTOR_LABEL_MAP.items()}
        if mode == "both":
            summary["visible_actor_frame_counts_seg"] = dict(self.visible_by_person_seg)
        if self.args.lateral_motion:
            flight_path = self.out/'lateral_flight.csv'
            flight = list(csv.DictReader(flight_path.open()))
            initial = [float(flight[0][k]) for k in ('ned_x','ned_y','ned_z')]
            maneuver = [r for r in flight if 120 <= float(r['sim_time']) <= 155]
            summary['horizontal_translation'] = dict(
                axis='NED y', commanded_excursion_m=.6, initial_ned=initial,
                recorded_samples=len(maneuver),
                max_observed_displacement_m=max(abs(float(r['ned_y'])-initial[1]) for r in maneuver),
                min_observed_altitude_m=min(-float(r['ned_z']) for r in maneuver),
                max_observed_altitude_m=max(-float(r['ned_z']) for r in maneuver),
            )
        (self.out / "production_summary.json").write_text(json.dumps(summary, indent=2) + "\n")
        self.get_logger().info(f"Finished production capture: {self.out / 'production_summary.json'}")
        self.csv_file.close()
        if self.trace_file is not None:
            self.trace_file.close()
        self.context.try_shutdown()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--output-dir", required=True)
    parser.add_argument("--world", required=True)
    parser.add_argument("--stop-sim-time", type=float, default=236.0)
    parser.add_argument("--guard-debug", action="store_true")
    parser.add_argument("--lateral-motion", action="store_true")
    parser.add_argument("--no-scripted-motion", action="store_true",
                        help="Do not send the built-in gimbal yaw and altitude test commands (B7 follow runs).")
    parser.add_argument("--stop-on-clock", action="store_true",
                        help="Advance stop-sim-time check from /clock as well as camera frames (for F3 bridge fault).")
    parser.add_argument("--visible-pixels", type=int, default=30)
    parser.add_argument("--label-source", choices=LABEL_SOURCES, default="hsv")
    parser.add_argument("--segmentation-topic", default="/custom_x500/camera/segmentation/labels_map")
    parser.add_argument("--input-topic", default="/custom_x500/camera/image_raw")
    parser.add_argument("--raw-topic", default="/yolo/raw_detections")
    parser.add_argument("--target-topic", default="/yolo/detections")
    parser.add_argument("--telemetry-topic", default="/yolo/telemetry")
    parser.add_argument("--yaw-topic", default="/custom_x500/gimbal/yaw_cmd")
    args = parser.parse_args()
    rclpy.init()
    node = ProductionObserver(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.destroy_node()
            rclpy.shutdown()


if __name__ == "__main__":
    main()
