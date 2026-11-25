"""B5: appearance/auxiliary separation between A and B/C on clean, separated, untruncated candidate crops. Read-only.

Usage: appearance_margin.py CAPTURE [CAPTURE...]
Replays each capture's own snapshot and pools, over stages C-G, every candidate crop that is clean, not
ambiguous, not truncated and separated (same definition as profile.py). Reports quantiles of appearance and
auxiliary similarity per actor, the B/C maxima, and how many A crops below 0.76 appearance would clear
illustrative combined bars (aux >= 0.90/0.95 with appearance >= 0.60/0.65/0.70) versus how many B/C crops
would clear the same bars. Exploratory only: no bar here is a proposed rule.
"""
import json
import sys
from collections import defaultdict
from pathlib import Path

import numpy as np

caps = sys.argv[1:]
HERE = Path(__file__).resolve().parent
pool = defaultdict(list)
for cap in caps:
    sys.argv = [sys.argv[0], cap]
    g = {}
    exec(compile((HERE / "profile.py").read_text().split("m = load_manager()")[0], "profile.py", "exec"), g)
    m = g["load_manager"]()
    for line in (Path(cap) / "guard_trace.jsonl").open():
        row = json.loads(line)
        st = row["stage"][:1]
        lab = {str(o["track_id"]): o.get("actor_label") for o in row["observations"]}
        obs = [{k: v for k, v in o.items() if k not in ("actor_label", "actor_fraction")} for o in row["observations"]]
        dets = row.get("detection_bboxes") or [o["bbox"] for o in row["observations"]]
        m.update(obs, row["source_time"], row.get("detection_bboxes"), camera_warp=np.array(row["camera_warp"]),
                 image_size=row.get("image_size"))
        if st not in "CDEFG":
            continue
        for c in m._debug_candidates:
            a = lab.get(str(c.track_id))
            if (a in ("person_a", "person_b", "person_c") and c.feature is not None and c.clean_crop
                    and not c.ambiguous_crop and not c.truncated_crop and g["separated"](c.bbox, dets)):
                pool["A" if a == "person_a" else "BC"].append((c.appearance, c.auxiliary_similarity, c.confidence))
res = {}
for k, v in pool.items():
    arr = np.array(v)
    res[k] = dict(n=len(v), appearance_q=[round(float(x), 3) for x in np.quantile(arr[:, 0], [0, .05, .25, .5, .75, .95, 1])],
                  aux_q=[round(float(x), 3) for x in np.quantile(arr[:, 1], [0, .05, .25, .5, .75, .95, 1])])
bc = np.array(pool["BC"])
a = np.array(pool["A"])
res["BC_max"] = dict(appearance=round(float(bc[:, 0].max()), 3), aux=round(float(bc[:, 1].max()), 3),
                     aux_when_app_ge_0_6=round(float(bc[bc[:, 0] >= .6, 1].max()), 3) if (bc[:, 0] >= .6).any() else None)
low = a[a[:, 0] < .76]
res["A_below_0_76"] = int(len(low))
res["bars"] = {f"aux>={x}&app>={y}": dict(A_gain=int(((low[:, 1] >= x) & (low[:, 0] >= y)).sum()),
                                           BC_pass=int(((bc[:, 1] >= x) & (bc[:, 0] >= y)).sum()))
               for x in (.90, .95) for y in (.60, .65, .70)}
print(json.dumps(dict(captures=[Path(c).name for c in caps], **res), indent=1))
