"""B5: for fresh, separated A frames that the guard did not accept, which candidate condition failed. Read-only.

Usage: gate_breakdown.py CAPTURE
Replays the capture's own snapshot. For each such frame it records the guard status before the update and
the first failing condition of A's candidate, in this order: truncated, not clean_crop, ambiguous_crop,
confidence < 0.60 (reacquisition only), appearance < 0.76, auxiliary < threshold (0.75 tracking, 0.90 LOST),
motion invalid (tracking only), else "passes_candidate_gates" (blocked by pending/latch/competition).
Separate counts for stages C-E (crossing/occlusion) and F-G (exit/re-entry, after the return only).
"""
import json
import sys
from collections import Counter, defaultdict
from pathlib import Path

import numpy as np

sys.argv = [sys.argv[0], sys.argv[1]]
HERE = Path(__file__).resolve().parent
src = (HERE / "profile.py").read_text().split("m = load_manager()")[0]
exec(compile(src, "profile.py", "exec"))  # helpers: load_manager, separated

m = load_manager()
out = defaultdict(Counter)
motion = Counter()
returned = {}
gap = {}
for line in (CAP / "guard_trace.jsonl").open():
    row = json.loads(line)
    t, st = row["source_time"], row["stage"][:1]
    lab = {str(o["track_id"]): o.get("actor_label") for o in row["observations"]}
    obs = [{k: v for k, v in o.items() if k not in ("actor_label", "actor_fraction")} for o in row["observations"]]
    dets = row.get("detection_bboxes") or [o["bbox"] for o in row["observations"]]
    before = str(m.tracking_status).split(".")[-1]
    s = m.update(obs, t, row.get("detection_bboxes"), camera_warp=np.array(row["camera_warp"]),
                 image_size=row.get("image_size"))
    if st in "FG":
        if not row.get("visible", {}).get("person_a"):
            gap.setdefault(st, t)
        else:
            if st in gap and t - gap[st] >= 1.0:
                returned[st] = t
            gap.pop(st, None)
    if st not in "CDEFG" or (st in "FG" and st not in returned):
        continue
    acc = None if s.bbox is None else lab.get(str(s.tracker_id))
    A = [c for c in m._debug_candidates if lab.get(str(c.track_id)) == "person_a"]
    if not A or acc == "person_a" or not separated(A[0].bbox, dets):
        continue
    c = A[0]
    lost = before == "LOST" or m._decision_reason.startswith(("reacquisition", "pending_reacquisition"))
    if c.truncated_crop:
        why = "truncated"
    elif not c.clean_crop:
        why = "not_clean"
    elif c.ambiguous_crop:
        why = "ambiguous"
    elif lost and c.confidence < m.reacquisition_min_confidence:
        why = "confidence<0.60"
    elif c.appearance < m.min_appearance_similarity:
        why = "appearance<0.76"
    elif c.auxiliary_similarity < (m.reacquisition_min_auxiliary_similarity if lost else m.min_auxiliary_similarity):
        why = "aux<0.90" if lost else "aux<0.75"
    elif not lost and not c.motion_valid:
        why = "motion"
        motion[c.motion_reason] += 1
    else:
        why = "passes_candidate_gates:" + m._decision_reason
    grp = "CDE" if st in "CDE" else "FG_after_return"
    out[(grp, "LOST" if lost else "TRACKING/UNCERTAIN")][why] += 1
print(json.dumps(dict(run=CAP.name, failing_condition={f"{k[0]}/{k[1]}": dict(v.most_common())
                                                      for k, v in sorted(out.items())},
                      motion_reasons=dict(motion.most_common())), indent=1))
