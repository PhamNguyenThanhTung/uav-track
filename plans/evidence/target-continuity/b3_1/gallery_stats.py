"""B3.1: gallery dynamics on a baseline replay: append rate, time span of gallery at LOST entry,
and, in LOST frames with person_a visible, the age of the reference that wins appearance."""
import json, sys, types
from collections import deque
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(sys.argv[1]) / "evaluation"))
from replay_target_reacquisition import load_manager
cap = Path(sys.argv[2])
m = load_manager(cap / "target_identity_snapshot.py", "b31_" + cap.name[-8:])

class TimedDeque(deque):
    pass
stamps = deque(maxlen=m._references.maxlen)
appends = []
orig = m._references
class Refs(deque):
    def append(self, x):
        super().append(x); stamps.append(m._now); appends.append(m._now)
    def clear(self):
        super().clear(); stamps.clear()
m._references = Refs(orig, maxlen=orig.maxlen)
spans_at_lost = []; win_age = []; anchor_wins = 0; n_lostA = 0; prev = None
for line in (cap / "guard_trace.jsonl").open():
    row = json.loads(line); now = row["source_time"]; m._now = now
    obs = [{k: v for k, v in o.items() if k not in ("actor_label", "actor_fraction")} for o in row["observations"]]
    lab = {str(o["track_id"]): o.get("actor_label") for o in row["observations"]}
    if row["kind"] == "camera":
        st = m.update(obs, now, row.get("detection_bboxes"), camera_warp=np.array(row["camera_warp"]), image_size=row.get("image_size"))
    else:
        st = m.mark_stream_stale(now, camera_warp=np.array(row["camera_warp"]))
    s = str(st.status).split(".")[-1]
    if s == "LOST" and prev != "LOST" and stamps:
        spans_at_lost.append((now, stamps[-1] - stamps[0], now - stamps[-1]))
    prev = s
    if s == "LOST" and row["kind"] == "camera":
        for c in m._debug_candidates:
            if lab.get(c.track_id) == "person_a" and c.feature is not None:
                n_lostA += 1
                sims = [float(np.dot(r, c.feature)) for r in m._references]
                a = float(np.dot(m._anchor_feature, c.feature)) if m._anchor_feature is not None else -1
                if not sims or a >= max(sims): anchor_wins += 1
                else: win_age.append(now - stamps[int(np.argmax(sims))])
                break
dur = appends[-1] - appends[0] if appends else 0
print(json.dumps(dict(run=cap.name[-16:], appends=len(appends), appends_per_s=round(len(appends) / max(dur, 1e-9), 2),
      lost_entries=len(spans_at_lost), median_gallery_span_s=round(float(np.median([x[1] for x in spans_at_lost])), 3) if spans_at_lost else None,
      lostA_frames=n_lostA, anchor_wins=anchor_wins, median_winning_ref_age_s=round(float(np.median(win_age)), 2) if win_age else None)))
