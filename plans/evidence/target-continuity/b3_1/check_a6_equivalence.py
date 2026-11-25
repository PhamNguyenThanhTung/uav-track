"""A6 equivalence check: an implemented guard must replay exactly like the offline FIFO31+R1+R2 variant.

Replays each capture through GUARD (default: the repository's current production target_identity.py, with
its own defaults and no in-memory substitution), scores it with the same code as replay_policies.py, and
compares against the FIFO31+R1+R2 rows of policies_results.jsonl. Read-only.

Usage: check_a6_equivalence.py REPO_ROOT CAPTURE [GUARD_PY]
Prints one JSON line per capture with "match": true/false and the differing fields.
"""
import importlib.util
import json
import sys
import types
from pathlib import Path

ROOT = Path(sys.argv[1])
CAPTURE = Path(sys.argv[2])
GUARD = Path(sys.argv[3]) if len(sys.argv) > 3 else ROOT / "src/uav_perception/uav_perception/target_identity.py"
HERE = Path(__file__).resolve().parent
FIELDS = ("accepted_A", "wrong", "unknown", "F_after_return_A", "F_first_accept", "lost_s",
          "nonA_max_app_lost_clean", "nonA_over_min", "by_stage")

# replay_policies.py reads sys.argv[1] (REPO_ROOT) at import time.
spec = importlib.util.spec_from_file_location("b31_replay_policies", HERE / "replay_policies.py")
rp = importlib.util.module_from_spec(spec)
sys.argv = [str(HERE / "replay_policies.py"), str(ROOT)]
spec.loader.exec_module(rp)


def production_manager(_snapshot, _variant):
    mod = types.ModuleType("a6_guard")
    sys.modules[mod.__name__] = mod
    exec(compile(GUARD.read_text(), str(GUARD), "exec"), mod.__dict__)
    return mod.TargetIdentityManager(coasting_timeout_sec=2.5, debug_enabled=True)


rp.manager = production_manager
expected = {r["run"]: r for r in map(json.loads, (HERE / "policies_results.jsonl").open())
            if r["variant"] == "FIFO31+R1+R2"}
ret = rp.returns(CAPTURE)
got = rp.run(CAPTURE, "A6", ret.get("F", 1e9))
run = CAPTURE.name[-16:]
diff = {k: [expected[run][k], got[k]] for k in FIELDS if expected[run][k] != got[k]}
print(json.dumps(dict(run=run, match=not diff, diff=diff)), flush=True)
