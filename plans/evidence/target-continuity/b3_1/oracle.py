"""B3.1: in baseline LOST frames, compare appearance under the actual gallery vs an all-history gallery,
for person_a and for the best non-A candidate (safety margin)."""
import json, sys
from collections import deque
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(sys.argv[1]) / "evaluation"))
from replay_target_reacquisition import load_manager
cap = Path(sys.argv[2])
m = load_manager(cap / "target_identity_snapshot.py", "b31o_" + cap.name[-8:])
hist = []
orig = m._references
class Refs(deque):
    def append(self, x):
        super().append(x); hist.append(x.copy())
m._references = Refs(orig, maxlen=orig.maxlen)
A_act, A_all, N_act, N_all = [], [], [], []
for line in (cap / "guard_trace.jsonl").open():
    row = json.loads(line); now = row["source_time"]
    obs = [{k: v for k, v in o.items() if k not in ("actor_label", "actor_fraction")} for o in row["observations"]]
    lab = {str(o["track_id"]): o.get("actor_label") for o in row["observations"]}
    if row["kind"] == "camera":
        st = m.update(obs, now, row.get("detection_bboxes"), camera_warp=np.array(row["camera_warp"]), image_size=row.get("image_size"))
    else:
        m.mark_stream_stale(now, camera_warp=np.array(row["camera_warp"])); continue
    if row["guard"]["before"]["status"] != "LOST" or m._anchor_feature is None: continue
    H = np.array(hist + [m._anchor_feature]) if hist else m._anchor_feature[None]
    for c in m._debug_candidates:
        if c.feature is None or not c.clean_crop: continue
        act = c.appearance; allv = float((H @ c.feature).max())
        if lab.get(c.track_id) == "person_a": A_act.append(act); A_all.append(allv)
        elif lab.get(c.track_id) in ("person_b", "person_c"): N_act.append(act); N_all.append(allv)
q = lambda v: [round(float(np.percentile(v, p)), 3) for p in (50, 90, 99)] if v else None
f = lambda v, t: round(float(np.mean(np.array(v) >= t)), 3) if v else None
print(json.dumps(dict(run=cap.name[-16:], hist=len(hist), A_n=len(A_act), A_act_p50_90_99=q(A_act), A_all=q(A_all),
      A_pass_act=f(A_act, .76), A_pass_all=f(A_all, .76), N_n=len(N_act), N_act=q(N_act), N_all=q(N_all),
      N_pass_act=f(N_act, .76), N_pass_all=f(N_all, .76), N_max_all=round(max(N_all), 3) if N_all else None)))
