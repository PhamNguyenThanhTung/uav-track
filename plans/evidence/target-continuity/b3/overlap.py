"""B3: overlap fraction of person_a's box with other detections over a window."""
import json, sys
path, t0, t1, step = sys.argv[1], float(sys.argv[2]), float(sys.argv[3]), float(sys.argv[4])
def inter(a, b):
    w = min(a[2], b[2]) - max(a[0], b[0]); h = min(a[3], b[3]) - max(a[1], b[1])
    return max(0, w) * max(0, h)
def area(a): return (a[2]-a[0])*(a[3]-a[1])
last = -1e9
with open(path) as f:
    for line in f:
        r = json.loads(line); t = r["source_time"]
        if t < t0: continue
        if t > t1: break
        obs = r.get("observations", [])
        A = [o for o in obs if o.get("actor_label") == "person_a"]
        if not A or t - last < step: continue
        last = t; a = A[0]["bbox"]
        own = None; dets = r.get("detection_bboxes") or []
        out = []
        for d in dets:
            i = inter(a, d); u = area(a) + area(d) - i
            if u > 0 and i / u > 0.9: continue  # own detection
            if i > 0:
                lab = next((o.get("actor_label") for o in obs if inter(o["bbox"], d) / max(area(d), 1) > 0.9), "?")
                out.append("%s frac=%.2f" % (lab, i / area(a)))
        h = a[3]-a[1]
        print("%.3f A id=%s bbox=[%d %d %d %d] h=%d | %s" % (t, A[0]["track_id"], *a, h, ", ".join(out) or "no overlap"))
