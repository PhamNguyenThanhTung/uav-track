"""Score the A6 SITL confirmation capture: runtime metrics from guard_trace.jsonl, an own-snapshot replay
cross-check, and the S0-S4 gate predeclared in next-phase-roadmap-spec.md (A6). Read-only.

Usage: score_a6_sitl.py REPO_ROOT CAPTURE
Runtime scoring uses the runtime guard output (guard.after.bbox) and the observer's accepted_actor label.
"""
import hashlib
import importlib.util
import json
import sys
import types
from collections import Counter
from pathlib import Path

ROOT = Path(sys.argv[1])
CAPTURE = Path(sys.argv[2])
HERE = Path(__file__).resolve().parent
GUARD = ROOT / "src/uav_perception/uav_perception/target_identity.py"
CONTROL = dict(run="20261118T175652Z", accepted_A=884, lost_s=97.64)  # T2C-control OFF, same runner
NOISE = 0.07  # run-to-run accepted spread between OFF runs

spec = importlib.util.spec_from_file_location("b31_replay_policies", HERE / "replay_policies.py")
rp = importlib.util.module_from_spec(spec)
sys.argv = [str(HERE / "replay_policies.py"), str(ROOT)]
spec.loader.exec_module(rp)


def own_snapshot_manager(snapshot, _variant):
    mod = types.ModuleType("a6_snapshot")
    sys.modules[mod.__name__] = mod
    exec(compile(snapshot.read_text(), str(snapshot), "exec"), mod.__dict__)
    return mod.TargetIdentityManager(coasting_timeout_sec=2.5, debug_enabled=True)


def runtime(capture, f_return):
    c, lost_s, prev_t, prev_lost, first, max_refs = Counter(), 0.0, None, False, None, 0
    for line in (capture / "guard_trace.jsonl").open():
        row = json.loads(line)
        now = row["source_time"]
        after = (row.get("guard") or {}).get("after") or {}
        max_refs = max(max_refs, after.get("reference_count") or 0)
        if prev_t is not None and prev_lost:
            lost_s += now - prev_t
        prev_t, prev_lost = now, str(after.get("status")).endswith("LOST")
        if after.get("bbox") is None:
            continue
        actor = row.get("accepted_actor")
        key = "A" if actor == "person_a" else ("unknown" if actor in (None, "unknown") else "WRONG")
        c[key] += 1
        if key == "A" and row["stage"].startswith("F") and now >= f_return:
            c["F_after_return_A"] += 1
            first = first or now
    return dict(accepted_A=c["A"], wrong=c["WRONG"], unknown=c["unknown"], F_after_return_A=c["F_after_return_A"],
                F_first_accept=first, lost_s=round(lost_s, 2), max_reference_count=max_refs)


sha = lambda p: hashlib.sha256(p.read_bytes()).hexdigest()
ret = rp.returns(CAPTURE)
f_return = ret.get("F", 1e9)
live = runtime(CAPTURE, f_return)
rp.manager = own_snapshot_manager
replay = rp.run(CAPTURE, "own_snapshot", f_return)
snapshot_sha, guard_sha = sha(CAPTURE / "target_identity_snapshot.py"), sha(GUARD)
keys = ("accepted_A", "wrong", "unknown", "F_after_return_A")
gate = dict(
    S0_valid=snapshot_sha == guard_sha and live["max_reference_count"] == 32 and "F" in ret,
    S1_safety=live["wrong"] == 0 and live["unknown"] == 0,
    S2_short_return=live["F_after_return_A"] >= 1,
    S3_continuity=(live["accepted_A"] > CONTROL["accepted_A"] * (1 + NOISE)
                   and live["lost_s"] < CONTROL["lost_s"]),
    S4_replay_fidelity=all(live[k] == replay[k] for k in keys),
)
print(json.dumps(dict(run=CAPTURE.name, returns=ret, snapshot_sha256=snapshot_sha, guard_sha256=guard_sha,
                      runtime=live, replay={k: replay[k] for k in (*keys, "lost_s", "nonA_max_app_lost_clean")},
                      control=CONTROL, gate=gate, all_pass=all(gate.values())), indent=2))
