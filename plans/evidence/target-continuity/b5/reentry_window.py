"""B5: what A looks like between its return and the first strong A candidate in stages F/G. Read-only.

Usage: reentry_window.py CAPTURE
Return = A visible again after >= 1 s invisible (observer labels). For every frame from return to the first
strong A candidate (clean, untruncated, conf >= 0.60, appearance >= 0.76, aux >= 0.90) it classifies A as:
no_A_detection (A visible, no fresh A observation), then the first failing candidate condition.
"""
import json
import sys
from collections import Counter
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
g = {}
exec(compile((HERE / "profile.py").read_text().split("m = load_manager()")[0], "profile.py", "exec"), g)
m = g["load_manager"]()
gap, win, out = {}, {}, {}
for line in (g["CAP"] / "guard_trace.jsonl").open():
    row = json.loads(line)
    t, st = row["source_time"], row["stage"][:1]
    lab = {str(o["track_id"]): o.get("actor_label") for o in row["observations"]}
    obs = [{k: v for k, v in o.items() if k not in ("actor_label", "actor_fraction")} for o in row["observations"]]
    m.update(obs, t, row.get("detection_bboxes"), camera_warp=np.array(row["camera_warp"]), image_size=row.get("image_size"))
    if st not in "FG":
        continue
    vis = row.get("visible", {}).get("person_a")
    if not vis:
        gap.setdefault(st, t)
    else:
        if st in gap and t - gap[st] >= 1.0:
            win[st] = dict(return_t=t, c=Counter())
        gap.pop(st, None)
    w = win.get(st)
    if w is None or "strong_t" in w:
        continue
    A = [c for c in m._debug_candidates if lab.get(str(c.track_id)) == "person_a"]
    if not A:
        w["c"]["no_A_detection" if vis else "A_not_visible"] += 1
        continue
    c = A[0]
    why = ("truncated" if c.truncated_crop else "not_clean" if not c.clean_crop else "ambiguous" if c.ambiguous_crop
           else "confidence<0.60" if c.confidence < .6 else "appearance<0.76" if c.appearance < .76
           else "aux<0.90" if c.auxiliary_similarity < .9 else None)
    if why is None:
        w["strong_t"] = t
    else:
        w["c"][why] += 1
for st, w in win.items():
    out[st] = dict(return_t=w["return_t"], strong_t=w.get("strong_t"), frames_before_strong=dict(w["c"].most_common()))
print(json.dumps(dict(run=g["CAP"].name, windows=out), indent=1))
