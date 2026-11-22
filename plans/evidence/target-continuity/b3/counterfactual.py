"""B3 offline counterfactual on a runtime capture: baseline vs reacquisition-path variants.

Variants patch the capture's own target_identity_snapshot.py in memory (exact unique-string substitution):
  R1  hold pending across conf/aux dips (held frames never count; age<=coast, dt/step, competition reset unchanged)
  R2  LOST eligibility accepts a non-clean but torso-clean, non-truncated crop when auxiliary >= 0.95
  R1+R2
Scoring uses the observer's actor labels in the trace (joined by raw ID). Gimbal feedback is NOT modelled:
after the first changed decision, later inputs are the recorded ones.
"""
import json, sys, types
from collections import Counter
from pathlib import Path
import numpy as np

HOLD_OLD = """        if candidate is None or candidate.feature is None or candidate.confidence < self.reacquisition_min_confidence:
            return False
        if self._auxiliary_anchor is not None:
            if candidate.auxiliary_similarity < self.reacquisition_min_auxiliary_similarity:
                return False
        elif candidate.appearance < minimum_appearance:
            return False
"""
HOLD_NEW = """        if candidate is None or candidate.feature is None:
            return False
"""
ELIG_OLD = "eligible = [c for c in candidates if c.clean_crop and not c.ambiguous_crop"
ELIG_NEW = ("eligible = [c for c in candidates if (c.clean_crop or (not c.truncated_crop and "
            "self._auxiliary_anchor is not None and c.auxiliary_similarity >= 0.95)) and not c.ambiguous_crop")

DIRTY = [
    ("""        if not stable:
            self._pending_reacquisition_features = []
            self._pending_reacquisition_started = now
""", """        if not stable:
            self._pending_reacquisition_features = []
            self._pending_reacquisition_started = now
            self._b3_dirty = False
"""),
    ("        self._pending_reacquisition_features.append(best.feature.copy())\n",
     "        self._pending_reacquisition_features.append(best.feature.copy())\n"
     "        self._b3_dirty = getattr(self, '_b3_dirty', False) or not best.clean_crop\n"),
    ("        if confirmed_feature is not None:\n            self._references.append(confirmed_feature)",
     "        if confirmed_feature is not None and not getattr(self, '_b3_dirty', False):\n            self._references.append(confirmed_feature)"),
]

def manager(snapshot, mode):
    src = snapshot.read_text()
    subs = {"R1": [(HOLD_OLD, HOLD_NEW)], "R2": [(ELIG_OLD, ELIG_NEW)], "R2b": [(ELIG_OLD, ELIG_NEW)] + DIRTY}
    for part in mode.split("+"):
        for old, new in subs.get(part, []):
            assert src.count(old) == 1, (mode, old[:40])
            src = src.replace(old, new)
    mod = types.ModuleType("b3_" + mode.replace("+", "_")); sys.modules[mod.__name__] = mod
    exec(compile(src, str(snapshot), "exec"), mod.__dict__)
    return mod.TargetIdentityManager(coasting_timeout_sec=2.5, debug_enabled=True)

def run(capture, mode, f_return):
    m = manager(capture / "target_identity_snapshot.py", mode)
    c = Counter(); first_after = None; stage = Counter(); lost_time = 0.0; prev_t = None; prev_lost = False
    for line in (capture / "guard_trace.jsonl").open():
        row = json.loads(line); now = row["source_time"]
        lab = {str(o["track_id"]): o.get("actor_label") for o in row["observations"]}
        obs = [{k: v for k, v in o.items() if k not in ("actor_label", "actor_fraction")} for o in row["observations"]]
        if row["kind"] == "camera":
            st = m.update(obs, now, row.get("detection_bboxes"), camera_warp=np.array(row["camera_warp"]), image_size=row.get("image_size"))
        else:
            st = m.mark_stream_stale(now, camera_warp=np.array(row["camera_warp"]))
        if prev_t is not None and prev_lost: lost_time += now - prev_t
        prev_t, prev_lost = now, str(st.status).endswith("LOST")
        if m.last_debug and m.last_debug.get("reason") == "reacquired_enrolled_identity":
            c["reacq_" + str(lab.get(str(st.tracker_id)))] += 1
        if st.bbox is None: continue
        actor = lab.get(str(st.tracker_id))
        key = "A" if actor == "person_a" else ("unknown" if actor in (None, "unknown") else "WRONG")
        c[key] += 1; stage[(row["stage"][:1], key)] += 1
        if row["stage"].startswith("F") and now >= f_return:
            c["F_after_return_" + key] += 1
            first_after = first_after or now
    return dict(mode=mode, accepted_A=c["A"], wrong=c["WRONG"], unknown=c["unknown"],
                F_after_return_A=c["F_after_return_A"], F_first_accept=first_after,
                reacq=dict((k, v) for k, v in c.items() if k.startswith("reacq")), lost_s=round(lost_time, 2),
                by_stage={s: stage[(s, "A")] for s in "ABCDEFG"},
                wrong_by_stage={s: stage[(s, "WRONG")] + stage[(s, "unknown")] for s in "ABCDEFG" if stage[(s, "WRONG")] + stage[(s, "unknown")]})

def returns(capture):
    """Start of visibility after the last >=1 s invisible gap inside stages F and G (from observer labels)."""
    out = {}; gap = {}; vis_last = {}
    for line in (capture / "guard_trace.jsonl").open():
        row = json.loads(line); st = row["stage"][:1]
        if st not in "FG": continue
        t = row["source_time"]; v = row.get("visible", {}).get("person_a")
        if not v:
            gap.setdefault(st, t)
        else:
            if st in gap and t - gap[st] >= 1.0: out[st] = t
            gap.pop(st, None)
    return out

capture = Path(sys.argv[1]); ret = returns(capture)
for mode in sys.argv[2].split(","):
    r = run(capture, mode, ret.get("F", 1e9))
    print(json.dumps(dict(run=capture.name[-16:], returns=ret, **r)), flush=True)
