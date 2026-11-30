#!/usr/bin/env python3
"""Offline replay of a guard_trace.jsonl through TargetIdentityManager (L1 diagnosis).

    ../software/venvs/yolo26/bin/python plans/evidence/b7/replay_guard.py RUN/guard_trace.jsonl

Variants change only what is fed to the guard (camera_warp); the guard code is unchanged.
Reports, for frames with person_a visible (40-185 s), how often the guard accepts A, how often
it accepts someone else (wrong) and how often it accepts while A is absent.
"""
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / "src/uav_perception"))
from uav_perception.target_identity import TargetIdentityManager  # noqa: E402

LO, HI = 40.0, 185.0


def warp_variant(name, w):
    w = np.asarray(w, dtype=np.float32)
    if name == "recorded":
        return w
    if name == "none":
        return None
    if name.startswith("clamp"):  # clampN: limit |translation| to N px
        lim = float(name[5:])
        w = w.copy()
        w[:, 2] = np.clip(w[:, 2], -lim, lim)
        return w
    raise ValueError(name)


def replay(path, variant):
    mgr = TargetIdentityManager(coasting_timeout_sec=2.5, default_target_id="1", class_name="person")
    stats = dict(a_visible=0, a_accepted=0, wrong=0, accept_a_absent=0, switches=0)
    prev_tid = None
    for line in open(path):
        d = json.loads(line)
        t = d["source_time"]
        tracks = []
        for o in d["observations"]:
            o = dict(o)
            for k in ("feature", "appearance_aux", "mean"):
                if o.get(k) is not None:
                    o[k] = np.asarray(o[k], dtype=np.float32)
            tracks.append(o)
        warp = warp_variant(variant, d["camera_warp"]) if d.get("camera_warp") is not None else None
        st = mgr.update(tracks, t, d["detection_bboxes"], warp, tuple(d["image_size"]))
        if not (LO <= t <= HI):
            continue
        accepted = st.bbox is not None and st.status == "TRACKING"
        actor = None
        if accepted:
            for lab, b in zip(d["detection_actor_labels"], d["detection_bboxes"]):
                if lab and all(abs(x - y) < 1.0 for x, y in zip(b, st.bbox)):
                    actor = lab["actor_label"]
        vis_a = d["visible"]["person_a"]
        stats["a_visible"] += int(vis_a)
        if accepted:
            if actor == "person_a":
                stats["a_accepted"] += 1
            else:
                stats["wrong"] += 1
            if not vis_a:
                stats["accept_a_absent"] += 1
    stats["a_accept_rate"] = round(stats["a_accepted"] / max(1, stats["a_visible"]), 3)
    return stats


if __name__ == "__main__":
    path = sys.argv[1]
    variants = sys.argv[2:] or ["recorded", "none", "clamp5", "clamp10"]
    for v in variants:
        print(v, json.dumps(replay(path, v)))
