#!/usr/bin/env python3
"""Feed a video file to the production uav_perception node and record what it publishes.

Run the perception node separately (default topics, use_sim_time:=false, gimbal tracking off):
  python -m uav_perception.yolo_detector --ros-args -p input_topic:=/real_video/image_raw \
      -p enable_gimbal_tracking:=false
then:
  python3 simulation/real_video_perception.py VIDEO.mp4 OUT_DIR [--topic /real_video/image_raw]

Writes OUT_DIR/summary.json, per_frame.csv and annotated.mp4 (the node's annotated image).
Frames are published at the video frame rate with wall-clock stamps.
"""
import argparse
import csv
import json
import time
from pathlib import Path

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from vision_msgs.msg import Detection2DArray

QOS = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT, durability=DurabilityPolicy.VOLATILE,
                 history=HistoryPolicy.KEEP_LAST, depth=1)


class Feeder(Node):
    def __init__(self, topic, out_dir, size):
        super().__init__('real_video_feeder')
        self.pub = self.create_publisher(Image, topic, QOS)
        self.raw = {}      # seq -> number of raw person detections
        self.target = {}   # seq -> (track id, conf)
        self.ann = {}
        self.seq_by_stamp = {}
        self.out_dir = out_dir
        self.writer = None
        self.size = size
        self.create_subscription(Detection2DArray, '/yolo/raw_detections', self._raw, QOS)
        self.create_subscription(Detection2DArray, '/yolo/detections', self._tgt, QOS)
        self.create_subscription(Image, '/yolo/annotated_image', self._ann, QOS)

    def _key(self, msg):
        return msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec

    def _raw(self, msg):
        self.raw[self._key(msg)] = len(msg.detections)

    def _tgt(self, msg):
        if msg.detections:
            d = msg.detections[0]
            self.target[self._key(msg)] = (d.id, d.results[0].hypothesis.score if d.results else 0.0)

    def _ann(self, msg):
        k = self._key(msg)
        self.ann[k] = self.ann.get(k, 0) + 1
        img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.width, -1)
        if msg.encoding.startswith('rgb'):
            img = cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
        if self.writer is None:
            self.writer = cv2.VideoWriter(str(self.out_dir / 'annotated.mp4'),
                                          cv2.VideoWriter_fourcc(*'mp4v'), 10.0,
                                          (msg.width, msg.height))
        self.writer.write(img)

    def send(self, frame):
        h, w = frame.shape[:2]
        msg = Image()
        t = self.get_clock().now().to_msg()
        msg.header.stamp = t
        msg.header.frame_id = 'camera'
        msg.height, msg.width, msg.encoding = h, w, 'bgr8'
        msg.step = w * 3
        msg.data = frame.tobytes()
        self.pub.publish(msg)
        return t.sec * 10**9 + t.nanosec


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('video')
    ap.add_argument('out_dir')
    ap.add_argument('--topic', default='/real_video/image_raw')
    ap.add_argument('--max-width', type=int, default=1280, help='downscale wide frames (0 = off)')
    args = ap.parse_args()
    out = Path(args.out_dir)
    out.mkdir(parents=True, exist_ok=True)
    cap = cv2.VideoCapture(args.video)
    fps = cap.get(cv2.CAP_PROP_FPS) or 30.0
    rclpy.init()
    node = Feeder(args.topic, out, None)
    # wait for the perception node to subscribe
    t0 = time.time()
    while node.pub.get_subscription_count() == 0 and time.time() - t0 < 30:
        rclpy.spin_once(node, timeout_sec=0.2)
    if node.pub.get_subscription_count() == 0:
        raise SystemExit('perception node not subscribed to ' + args.topic)
    keys = []
    period = 1.0 / fps
    nxt = time.time()
    while True:
        ok, frame = cap.read()
        if not ok:
            break
        if args.max_width and frame.shape[1] > args.max_width:
            s = args.max_width / frame.shape[1]
            frame = cv2.resize(frame, None, fx=s, fy=s)
        keys.append(node.send(frame))
        nxt += period
        while time.time() < nxt:
            rclpy.spin_once(node, timeout_sec=max(0.0, min(0.01, nxt - time.time())))
    t_end = time.time() + 3.0
    while time.time() < t_end:
        rclpy.spin_once(node, timeout_sec=0.1)
    if node.writer:
        node.writer.release()
    rows = [(i, k in node.raw, node.raw.get(k, ''), node.target.get(k, ('', ''))[0],
             node.target.get(k, ('', ''))[1]) for i, k in enumerate(keys)]
    with open(out / 'per_frame.csv', 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['frame', 'processed', 'n_persons', 'target_id', 'target_conf'])
        w.writerows(rows)
    proc = [r for r in rows if r[1]]
    ids = [r[3] for r in rows if r[3] != '']
    summary = {
        'video': Path(args.video).name, 'fps': fps, 'frames_sent': len(keys),
        'frames_processed': len(proc),
        'frames_with_person': sum(1 for r in proc if r[2] and r[2] > 0),
        'median_persons_per_processed_frame': float(np.median([r[2] for r in proc])) if proc else None,
        'frames_with_target': len(ids), 'distinct_target_ids': sorted(set(ids)),
    }
    (out / 'summary.json').write_text(json.dumps(summary, indent=2))
    print(json.dumps(summary, indent=2))
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
