"""B3: classify why each LOST frame in a window fails reacquisition (mirrors _evaluate_reacquisition gates)."""
import collections, json, sys
path, t0, t1 = sys.argv[1], float(sys.argv[2]), float(sys.argv[3])
MIN_APP, MARGIN, MIN_CONF, MIN_AUX = 0.76, 0.05, 0.60, 0.90
first_gate = collections.Counter(); reasons = collections.Counter(); stages = collections.Counter()
rows = []
with open(path) as f:
    for line in f:
        r = json.loads(line); t = r["source_time"]
        if t < t0: continue
        if t > t1: break
        g = r.get("guard") or {}
        if not g: reasons["<no guard>"] += 1; continue
        reasons[g.get("reason")] += 1; stages[r.get("stage")] += 1
        if (g.get("before") or {}).get("status") != "LOST": continue
        conf = {o["track_id"]: o["confidence"] for o in r.get("observations", [])}
        lab = {o["track_id"]: o.get("actor_label") for o in r.get("observations", [])}
        cands = g.get("candidates", [])
        a = [c for c in cands if lab.get(c["track_id"]) == "person_a"]
        if not r.get("visible", {}).get("person_a"):
            first_gate["A not visible"] += 1; continue
        if not a:
            first_gate["A visible, no A candidate (no fresh track)"] += 1; continue
        c = a[0]
        elig = [x for x in cands if x["clean_crop"] and not x["ambiguous_crop"] and conf.get(x["track_id"], 0) >= MIN_CONF and x["auxiliary_similarity"] >= MIN_AUX]
        if not c["clean_crop"]:
            gate = "A not clean_crop" + (" (truncated)" if c["truncated_crop"] else " (overlap)")
        elif c["ambiguous_crop"]: gate = "A ambiguous_crop"
        elif conf.get(c["track_id"], 0) < MIN_CONF: gate = "A conf<0.60"
        elif c["auxiliary_similarity"] < MIN_AUX: gate = "A aux<0.90"
        else:
            ranked = sorted(elig, key=lambda x: x["appearance"] + .25 * x["auxiliary_similarity"], reverse=True)
            if ranked[0]["track_id"] != c["track_id"]: gate = "other candidate ranked first"
            elif ranked[0]["appearance"] < MIN_APP: gate = "A appearance<0.76"
            elif len(ranked) > 1 and (ranked[0]["appearance"] + .25*ranked[0]["auxiliary_similarity"] - ranked[1]["appearance"] - .25*ranked[1]["auxiliary_similarity"]) < MARGIN: gate = "ambiguous margin"
            else: gate = "PASS frame gates (pending/confirmation)"
        first_gate[gate] += 1
        rows.append((t, c["track_id"], gate, round(c["appearance"], 3), round(c["auxiliary_similarity"], 3), g.get("reason")))
print("stages:", dict(stages)); print("reasons:", dict(reasons))
for k, v in first_gate.most_common(): print("%5d  %s" % (v, k))
print("--- frames passing aux & clean, or appearance>=0.76:")
for row in rows:
    if row[2].startswith("PASS") or row[2] in ("A appearance<0.76", "ambiguous margin", "other candidate ranked first") or row[3] >= 0.76:
        print(row)
