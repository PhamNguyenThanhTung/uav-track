"""Score replay_policies.py output against the predeclared gate in gate.md (G1-G5) versus FIFO7.

Usage: evaluate_gate.py RESULTS.jsonl [B3_BASELINE.jsonl]
If the B3 results file is given, FIFO7 is first checked to reproduce the B3 Baseline numbers exactly.
"""
import json
import statistics
import sys
from collections import defaultdict

rows = [json.loads(line) for line in open(sys.argv[1])]
by = defaultdict(dict)
for r in rows:
    by[r["variant"]][r["run"]] = r
base = by["FIFO7"]
scored = sorted(run for run, r in base.items() if "F" in r["returns"])

if len(sys.argv) > 2:
    b3 = {r["run"]: r for r in map(json.loads, open(sys.argv[2])) if r["mode"] == "Baseline"}
    bad = [run for run in b3 if run in base and any(
        b3[run][k] != base[run][k] for k in ("accepted_A", "wrong", "unknown", "F_after_return_A", "lost_s"))]
    print("FIFO7 reproduces B3 Baseline on %d runs: %s" % (len(b3), "OK" if not bad else "MISMATCH %s" % bad))

print("scored captures: %d, safety-only: %d\n" % (len(scored), len(base) - len(scored)))
header = "%-12s %-4s %-4s %-4s %-4s %-4s | %-6s %-9s %-14s %-11s %-9s %s"
print(header % ("variant", "G1", "G2", "G3", "G4", "G5", "PASS", "SR rec", "sum dA", "worst %", "dLOST med", "nonA max"))
for variant in by:
    v = by[variant]
    if set(v) != set(base):
        print(variant, "incomplete:", len(v), "of", len(base))
        continue
    g1 = sum(v[r]["wrong"] + v[r]["unknown"] for r in v) == 0
    pct = {r: (v[r]["accepted_A"] - base[r]["accepted_A"]) / base[r]["accepted_A"] for r in scored}
    worst = min(pct.values())
    g2 = worst >= -0.05
    rec = sum(v[r]["F_after_return_A"] > 0 for r in scored)
    g3 = rec >= 8
    dsum = sum(v[r]["accepted_A"] - base[r]["accepted_A"] for r in scored)
    dlost = statistics.median(v[r]["lost_s"] - base[r]["lost_s"] for r in scored)
    g4 = dsum > 0 and dlost <= 0
    nonA = max(v[r]["nonA_max_app_lost_clean"] for r in v)
    g5 = nonA < 0.76
    ok = all((g1, g2, g3, g4, g5))
    f = lambda b: "ok" if b else "--"
    print(header % (variant, f(g1), f(g2), f(g3), f(g4), f(g5), "PASS" if ok else "FAIL", "%d/%d" % (rec, len(scored)),
                    "%+d" % dsum, "%+.1f%% %s" % (100 * worst, min(pct, key=pct.get)), "%+.1fs" % dlost, "%.3f" % nonA))

print("\nper-capture accepted A / short-return accepts:")
variants = list(by)
print("%-17s " % "run" + " ".join("%-13s" % x for x in variants))
for r in sorted(base):
    print("%-17s " % (r + ("" if r in scored else "*")) + " ".join(
        "%-13s" % ("%d/%d" % (by[x][r]["accepted_A"], by[x][r]["F_after_return_A"])) for x in variants))
print("* safety-only (incomplete capture)")
