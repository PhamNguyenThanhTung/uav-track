"""B3.1 offline replay: gallery-policy variants (optionally combined with B3 R1/R2) on a runtime capture.

Read-only. Each capture is replayed through its own target_identity_snapshot.py. Gallery policies replace
the manager's ``_references`` container; R1/R2 reuse the exact in-memory substitutions of ../b3/counterfactual.py.

Variant names: "<policy>[+R1][+R2]", policy in FIFO7 (baseline), FIFO15, FIFO31, DIV7, DIV15.
Usage: replay_policies.py REPO_ROOT CAPTURE VARIANT[,VARIANT...]
"""
import json
import sys
import types
from collections import Counter, deque
from pathlib import Path

import numpy as np

ROOT = Path(sys.argv[1])
B3 = ROOT / "plans/evidence/target-continuity/b3/counterfactual.py"
_src = B3.read_text().split("def manager(snapshot, mode):")[0]
_b3 = {}
exec(compile(_src, str(B3), "exec"), _b3)  # HOLD_OLD/NEW, ELIG_OLD/NEW constants only


class DiverseGallery(deque):
    """Bounded gallery that evicts the most redundant member instead of the oldest.

    On append with a full gallery, among the existing members plus the new feature, the one whose
    maximum cosine to any other member is highest is dropped (ties: the older one). A new feature that
    is itself the most redundant is therefore not stored.
    """

    def __init__(self, iterable=(), size=7):
        super().__init__(iterable)
        self.size = size

    @property
    def maxlen(self):  # read by debug/snapshot code paths
        return self.size

    def append(self, feature):
        super().append(feature)
        if len(self) <= self.size:
            return
        members = np.stack(list(self))
        sims = members @ members.T
        np.fill_diagonal(sims, -np.inf)
        redundancy = sims.max(axis=1)
        victim = int(np.flatnonzero(redundancy == redundancy.max())[0])
        del self[victim]


def manager(snapshot, variant):
    parts = variant.split("+")
    policy, rules = parts[0], parts[1:]
    src = snapshot.read_text()
    subs = {"R1": [(_b3["HOLD_OLD"], _b3["HOLD_NEW"])], "R2": [(_b3["ELIG_OLD"], _b3["ELIG_NEW"])]}
    for rule in rules:
        for old, new in subs[rule]:
            assert src.count(old) == 1, (variant, old[:40])
            src = src.replace(old, new)
    mod = types.ModuleType("b31_" + variant.replace("+", "_"))
    sys.modules[mod.__name__] = mod
    exec(compile(src, str(snapshot), "exec"), mod.__dict__)
    m = mod.TargetIdentityManager(coasting_timeout_sec=2.5, debug_enabled=True)
    size = int(policy[4:] if policy.startswith("FIFO") else policy[3:])
    m._references = (deque(maxlen=size) if policy.startswith("FIFO") else DiverseGallery(size=size))
    return m


def returns(capture):
    """Start of visibility after the last >=1 s invisible gap inside stage F (observer labels)."""
    out, gap = {}, {}
    for line in (capture / "guard_trace.jsonl").open():
        row = json.loads(line)
        st = row["stage"][:1]
        if st not in "FG":
            continue
        t, v = row["source_time"], row.get("visible", {}).get("person_a")
        if not v:
            gap.setdefault(st, t)
        else:
            if st in gap and t - gap[st] >= 1.0:
                out[st] = t
            gap.pop(st, None)
    return out


def run(capture, variant, f_return):
    m = manager(capture / "target_identity_snapshot.py", variant)
    c, stage = Counter(), Counter()
    lost_s, prev_t, prev_lost = 0.0, None, False
    first_after, nonA_max, nonA_over = None, -1.0, 0
    for line in (capture / "guard_trace.jsonl").open():
        row = json.loads(line)
        now = row["source_time"]
        lab = {str(o["track_id"]): o.get("actor_label") for o in row["observations"]}
        obs = [{k: v for k, v in o.items() if k not in ("actor_label", "actor_fraction")}
               for o in row["observations"]]
        if row["kind"] == "camera":
            before = m.tracking_status
            st = m.update(obs, now, row.get("detection_bboxes"), camera_warp=np.array(row["camera_warp"]),
                          image_size=row.get("image_size"))
            if str(before).endswith("LOST"):
                for cand in m._debug_candidates:
                    if cand.clean_crop and cand.feature is not None and lab.get(cand.track_id) in ("person_b", "person_c"):
                        nonA_max = max(nonA_max, cand.appearance)
                        nonA_over += cand.appearance >= m.min_appearance_similarity
        else:
            st = m.mark_stream_stale(now, camera_warp=np.array(row["camera_warp"]))
        if prev_t is not None and prev_lost:
            lost_s += now - prev_t
        prev_t, prev_lost = now, str(st.status).endswith("LOST")
        if st.bbox is None:
            continue
        actor = lab.get(str(st.tracker_id))
        key = "A" if actor == "person_a" else ("unknown" if actor in (None, "unknown") else "WRONG")
        c[key] += 1
        stage[(row["stage"][:1], key)] += 1
        if row["stage"].startswith("F") and now >= f_return and key == "A":
            c["F_after_return_A"] += 1
            first_after = first_after or now
    return dict(variant=variant, accepted_A=c["A"], wrong=c["WRONG"], unknown=c["unknown"],
                F_after_return_A=c["F_after_return_A"], F_first_accept=first_after, lost_s=round(lost_s, 2),
                nonA_max_app_lost_clean=round(nonA_max, 4), nonA_over_min=nonA_over,
                by_stage={s: stage[(s, "A")] for s in "ABCDEFG"})


if __name__ == "__main__":
    capture = Path(sys.argv[2])
    ret = returns(capture)
    for variant in sys.argv[3].split(","):
        print(json.dumps(dict(run=capture.name[-16:], returns=ret, **run(capture, variant, ret.get("F", 1e9)))),
              flush=True)
