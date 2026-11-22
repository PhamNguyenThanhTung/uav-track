"""B3: replay the runtime guard snapshot over a capture and explain every reacquisition-pending reset.

Read-only: loads the capture's own target_identity_snapshot.py; the hold function is wrapped with an
exact copy that records which clause returned False. Verifies diagnostic parity with the trace.
"""
import json, math, sys, types
from pathlib import Path
import numpy as np
sys.path.insert(0, str(Path(sys.argv[1]) / "evaluation")); sys.path.insert(0, str(Path(sys.argv[1]) / "src/uav_perception"))
from replay_target_reacquisition import load_manager
from verify_provisional_runtime import same_diagnostics  # noqa: E402

capture, t0, t1 = Path(sys.argv[2]), float(sys.argv[3]), float(sys.argv[4])
m = load_manager(capture / "target_identity_snapshot.py", "b3_" + capture.name[-8:])
log = {}

def hold(self, candidates, now, minimum_appearance):
    def no(why): log["hold"] = why; return False
    if self._pending_reacquisition_started is None: return no("no_pending")
    if now - self._pending_reacquisition_started > self.coasting_timeout_sec: return no("pending_older_than_coast")
    c = next((c for c in candidates if c.track_id == self._pending_tracker_id), None)
    if c is None: return no("pending_id_absent")
    if c.feature is None: return no("no_feature")
    if c.confidence < self.reacquisition_min_confidence: return no("conf<%.2f(%.2f)" % (self.reacquisition_min_confidence, c.confidence))
    if self._auxiliary_anchor is not None:
        if c.auxiliary_similarity < self.reacquisition_min_auxiliary_similarity: return no("aux<0.90(%.2f)" % c.auxiliary_similarity)
    elif c.appearance < minimum_appearance: return no("appearance")
    dt = now - self._pending_reacquisition_time; h = c.bbox[3] - c.bbox[1]
    step = math.dist(self._center(c.bbox), self._center(self._pending_reacquisition_box))
    if not 0 < dt <= .75: return no("dt(%.2f)" % dt)
    if step > max(24.0, .25*h + .75*h*dt): return no("step(%.0f>%.0f)" % (step, max(24.0, .25*h+.75*h*dt)))
    self._pending_reacquisition_box = list(c.bbox); self._pending_reacquisition_time = now
    log["hold"] = "held"; return True

m._hold_reacquisition_evidence = types.MethodType(hold, m)
mism = 0; prev = None
for line in (capture / "guard_trace.jsonl").open():
    row = json.loads(line); now = row["source_time"]
    obs = [{k: v for k, v in o.items() if k not in ("actor_label", "actor_fraction")} for o in row["observations"]]
    lab = {o["track_id"]: o.get("actor_label") for o in row["observations"]}
    before = (m._pending_tracker_id, m._pending_switch_count, m._pending_reacquisition_time,
              m._pending_reacquisition_box, m._pending_reacquisition_started)
    log.clear()
    if row["kind"] == "camera":
        m.update(obs, now, row.get("detection_bboxes"), camera_warp=np.array(row["camera_warp"]), image_size=row.get("image_size"))
        if not same_diagnostics(m.last_debug, row["guard"]): mism += 1
    else:
        m.mark_stream_stale(now, camera_warp=np.array(row["camera_warp"]))
    if not (t0 <= now <= t1): continue
    reason = m.last_debug["reason"] if row["kind"] == "camera" else "stale:" + str(m.last_debug and m.last_debug.get("reason"))
    after = (m._pending_tracker_id, m._pending_switch_count)
    note = ""
    if before[1] and reason == "pending_reacquisition_confirmation" and after[1] == 1:
        pid, _, pt, pbox, pstart = before
        c = next((c for c in m._debug_candidates if c.track_id == after[0]), None)
        if pid != after[0]: note = "RESTART: new id %s (was %s)" % (after[0], pid)
        else:
            dt = now - pt; h = c.bbox[3]-c.bbox[1]; step = math.dist(m._center(c.bbox), m._center(pbox))
            note = "RESTART unstable dt=%.2f step=%.0f/%.0f age=%.2f" % (dt, step, max(24.0, .25*h+.75*h*dt), now-pstart)
    elif before[1] and after[1] == 0:
        note = "CLEARED: " + log.get("hold", "ambiguous_or_other")
    elif log.get("hold") == "held":
        note = "held (count stays %d)" % after[1]
    if before[1] or after[1] or reason.startswith("reacq") and "pending" in reason or reason == "reacquired_enrolled_identity":
        pid = after[0] or before[0]
        print("%.3f %-36s pend=%s/%d->%s/%d A=%s %s" % (now, reason, before[0], before[1], after[0], after[1],
              lab.get(pid), note))
print("diagnostic mismatches vs trace:", mism)
