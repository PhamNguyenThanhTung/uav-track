import json, sys, statistics as S
from collections import defaultdict
rows = [json.loads(l) for l in open(sys.argv[1])]
by = defaultdict(dict)
for r in rows: by[r["run"]][r["mode"]] = r
modes = ["Baseline", "R1", "R2", "R1+R2", "R2b"]
print("%-16s %-7s | %s" % ("run", "Fret", " | ".join("%-28s" % m for m in modes)))
agg = defaultdict(list)
for run in sorted(by):
    d = by[run]; b = d["Baseline"]
    if "F" not in b["returns"]: print(run, "no F return (incomplete)"); continue
    cells = []
    for m in modes:
        x = d[m]
        cells.append("Fa=%-3d tot=%-5d LOST=%-6.1f W/U=%d" % (x["F_after_return_A"], x["accepted_A"], x["lost_s"], x["wrong"] + x["unknown"]))
        agg[m].append(x)
    print("%-16s %-7.2f | %s" % (run, b["returns"]["F"], " | ".join(cells)))
print()
base = agg["Baseline"]
for m in modes:
    xs = agg[m]
    fa_rec = sum(x["F_after_return_A"] > 0 for x in xs)
    dtot = [x["accepted_A"] - b["accepted_A"] for x, b in zip(xs, base)]
    dlost = [x["lost_s"] - b["lost_s"] for x, b in zip(xs, base)]
    dG = [x["by_stage"]["G"] - b["by_stage"]["G"] for x, b in zip(xs, base)]
    print("%-8s n=%d  short-return recovered %d/%d  wrong+unknown=%d  d_total median=%+d [min %+d max %+d] wins=%d  d_LOST median=%+.1fs  d_G median=%+d" % (
        m, len(xs), fa_rec, len(xs), sum(x["wrong"] + x["unknown"] for x in xs), S.median(dtot), min(dtot), max(dtot),
        sum(v > 0 for v in dtot), S.median(dlost), S.median(dG)))
