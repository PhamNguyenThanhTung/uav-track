"""B5 offline profile of crossing/occlusion (stages C-E) and exit/re-entry (F-G). Read-only.

Usage: profile.py CAPTURE
Replays the capture's own target_identity_snapshot.py frame by frame (as the B3.1 A6 replay does) and records:
  * per stage: camera frames, frames with a fresh A observation, how many of those are "separated"
    (A's labelled box overlaps other detections by <= 0.18 of its area and torso overlap <= 0.20, i.e. the
    guard's own clean/ambiguous definition, evaluated on the A box), accepted A / wrong / unknown,
    and the guard reasons on fresh-A frames that were not accepted, split separated / overlapped;
  * post-separation delay segments: a maximal run of frames with A separated and fresh but not accepted that
    follows an overlapped A frame; duration until the next accept (or segment end), latch flag, reasons;
  * reference writes: every append to _references with time, source (continuation / reacquisition),
    source actor label and actor_fraction, and max cosine to any B/C feature seen in the same stage;
  * re-entry timelines for F/G: return (A visible after >= 1 s invisible), first fresh A observation,
    first strong A candidate (clean, conf >= 0.60, appearance >= 0.76, aux >= 0.90), first accept.
"""
import json
import sys
import types
from collections import Counter, defaultdict
from pathlib import Path

import numpy as np

CAP = Path(sys.argv[1])


def load_manager():
    mod = types.ModuleType("b5_snapshot")
    sys.modules[mod.__name__] = mod
    snap = CAP / "target_identity_snapshot.py"
    exec(compile(snap.read_text(), str(snap), "exec"), mod.__dict__)
    return mod.TargetIdentityManager(coasting_timeout_sec=2.5, debug_enabled=True)


def inter(a, b):
    return max(0.0, min(a[2], b[2]) - max(a[0], b[0])) * max(0.0, min(a[3], b[3]) - max(a[1], b[1]))


def area(a):
    return max(0.0, a[2] - a[0]) * max(0.0, a[3] - a[1])


def torso(b):
    w, h = b[2] - b[0], b[3] - b[1]
    return [b[0] + .2 * w, b[1] + .2 * h, b[0] + .8 * w, b[1] + .6 * h]


def separated(box, dets):
    own = max(range(len(dets)), key=lambda j: inter(box, dets[j]) / max(area(box) + area(dets[j]) - inter(box, dets[j]), 1e-9)) if dets else None
    frac = tor = 0.0
    for j, d in enumerate(dets):
        if j == own:
            continue
        frac = max(frac, inter(box, d) / max(area(box), 1e-9))
        tor = max(tor, inter(torso(box), torso(d)) / max(area(torso(box)), 1e-9))
    return frac <= 0.18 and tor <= 0.20


m = load_manager()
ctx = {}
writes = []


class Refs(type(m._references)):
    def append(self, f):
        writes.append(dict(t=ctx["t"], stage=ctx["stage"], source=ctx.get("src", "continuation"),
                           actor=ctx.get("actor"), actor_fraction=ctx.get("frac"), feature=np.array(f)))
        super().append(f)


m._references = Refs(m._references, maxlen=m._references.maxlen)
orig_accept, orig_reacq = m._accept, m._evaluate_reacquisition


def accept(c, now, update_reference=True):
    ctx["actor"], ctx["frac"] = ctx["lab"].get(str(c.track_id), (None, None))
    return orig_accept(c, now, update_reference)


def reacq(cands, now, require_spatial=False):
    ctx["src"] = "reacquisition"
    try:
        return orig_reacq(cands, now, require_spatial)
    finally:
        ctx["src"] = "continuation"


m._accept, m._evaluate_reacquisition = accept, reacq

stage = defaultdict(Counter)
reasons = defaultdict(Counter)
segments, seg = [], None
prev_overlapped = False
nonA = defaultdict(list)  # stage -> B/C clean features
gap_start, returns, timeline = {}, {}, {}
for line in (CAP / "guard_trace.jsonl").open():
    row = json.loads(line)
    t, st = row["source_time"], row["stage"][:1]
    ctx.update(t=t, stage=st)
    obs_rows = row["observations"]
    ctx["lab"] = {str(o["track_id"]): (o.get("actor_label"), o.get("actor_fraction")) for o in obs_rows}
    obs = [{k: v for k, v in o.items() if k not in ("actor_label", "actor_fraction")} for o in obs_rows]
    dets = row.get("detection_bboxes") or [o["bbox"] for o in obs_rows]
    s = m.update(obs, t, row.get("detection_bboxes"), camera_warp=np.array(row["camera_warp"]),
                 image_size=row.get("image_size"))
    accepted = None if s.bbox is None else ctx["lab"].get(str(s.tracker_id), (None,))[0]
    A = [o for o in obs_rows if o.get("actor_label") == "person_a" and o.get("time_since_update", 0) == 0]
    for c in m._debug_candidates:
        lab = ctx["lab"].get(str(c.track_id), (None,))[0]
        if lab in ("person_b", "person_c") and c.clean_crop and c.feature is not None:
            nonA[st].append(c.feature)
    S = stage[st]
    S["frames"] += 1
    if accepted == "person_a":
        S["accepted_A"] += 1
    elif accepted in ("person_b", "person_c"):
        S["wrong"] += 1
    elif s.bbox is not None:
        S["unknown"] += 1
    sep = bool(A) and separated(A[0]["bbox"], dets)
    if A:
        S["fresh_A"] += 1
        S["fresh_A_separated"] += sep
        if accepted == "person_a":
            S["accepted_A_separated"] += sep
        else:
            reasons[(st, "separated" if sep else "overlapped")][m.last_debug.get("reason") if m.last_debug else m._decision_reason] += 1
    # post-separation delay segments
    if A and sep and accepted != "person_a" and (prev_overlapped or seg is not None):
        if seg is None:
            seg = dict(stage=st, start=t, frames=0, latch_frames=0, reasons=Counter())
        seg["frames"] += 1
        seg["latch_frames"] += bool(m._overlap_unresolved)
        seg["reasons"][m._decision_reason] += 1
        seg["end"] = t
    elif seg is not None:
        seg["closed_by"] = "accept_A" if accepted == "person_a" else ("overlap" if A else "no_fresh_A")
        seg["until_s"] = round(t - seg["start"], 3)
        segments.append(seg)
        seg = None
    if A:
        prev_overlapped = not sep
    # re-entry timelines
    if st in "FG":
        vis = row.get("visible", {}).get("person_a")
        if not vis:
            gap_start.setdefault(st, t)
        else:
            if st in gap_start and t - gap_start[st] >= 1.0:
                returns[st] = t
                timeline[st] = dict(return_t=t)
            gap_start.pop(st, None)
        tl = timeline.get(st)
        if tl is not None:
            if A and "fresh_A" not in tl:
                tl["fresh_A"] = t
            strong = [c for c in m._debug_candidates if ctx["lab"].get(str(c.track_id), (None,))[0] == "person_a"
                      and c.clean_crop and c.confidence >= .6 and c.appearance >= .76 and c.auxiliary_similarity >= .9]
            if strong and "strong_A" not in tl:
                tl["strong_A"] = t
            if accepted == "person_a" and "accept_A" not in tl:
                tl["accept_A"] = t
            if accepted in ("person_b", "person_c", "unknown") or (s.bbox is not None and accepted != "person_a"):
                tl["non_A_accepts"] = tl.get("non_A_accepts", 0) + 1
            if tl.get("accept_A") is None and not A:
                pass
    else:
        pass
if seg is not None:
    seg["closed_by"], seg["until_s"] = "trace_end", round(seg["end"] - seg["start"], 3)
    segments.append(seg)


def ref_summary(w):
    pool = nonA.get(w["stage"]) or []
    sim = max((float(w["feature"] @ f) for f in pool), default=None)
    return dict(t=w["t"], stage=w["stage"], source=w["source"], actor=w["actor"],
                actor_fraction=None if w["actor_fraction"] is None else round(w["actor_fraction"], 3),
                max_cos_to_BC_same_stage=None if sim is None else round(sim, 3))


refs = [ref_summary(w) for w in writes]
for tl in timeline.values():
    for k in ("fresh_A", "strong_A", "accept_A"):
        if k in tl:
            tl[k + "_after_return_s"] = round(tl[k] - tl["return_t"], 3)
    if "strong_A" in tl and "accept_A" in tl:
        tl["accept_after_strong_s"] = round(tl["accept_A"] - tl["strong_A"], 3)
print(json.dumps(dict(
    run=CAP.name,
    stages={k: dict(v) for k, v in sorted(stage.items())},
    abstain_reasons={f"{k[0]}/{k[1]}": dict(v.most_common()) for k, v in sorted(reasons.items())},
    post_separation_segments=[dict(s, reasons=dict(s["reasons"])) for s in segments if s["stage"] in "CDE"],
    reference_writes=dict(
        total=len(refs),
        by_stage_actor={f"{k[0]}/{k[1]}": v for k, v in Counter((r["stage"], r["actor"]) for r in refs).items()},
        non_A=[r for r in refs if r["actor"] != "person_a"],
        low_fraction=[r for r in refs if r["actor_fraction"] is not None and r["actor_fraction"] < 0.9],
        max_cos_to_BC=max((r["max_cos_to_BC_same_stage"] for r in refs if r["max_cos_to_BC_same_stage"] is not None), default=None),
        detail=refs),
    reentry=timeline), indent=1))
