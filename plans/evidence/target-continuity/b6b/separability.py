#!/usr/bin/env python3
"""B6b P3: Feature separability (AUC & quantiles) and threshold-free ranking upper bound."""

from __future__ import annotations

from collections import defaultdict
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from onsets import classify_onset
from replay import CAPTURES, extract_labels, load_manager, strip_observation_labels


def roc_auc(pos_scores: list[float], neg_scores: list[float]) -> float | None:
    """Exact Mann-Whitney U ROC-AUC (with 0.5 tie handling). Higher score = positive class (A)."""
    if not pos_scores or not neg_scores:
        return None
    pos = np.asarray(pos_scores, dtype=np.float64)
    neg = np.asarray(neg_scores, dtype=np.float64)
    # Vectorized pairwise comparison via sorting
    combined = np.concatenate([pos, neg])
    order = np.argsort(combined, kind="mergesort")
    sorted_vals = combined[order]
    n_pos = len(pos)
    n_neg = len(neg)

    # Compute average rank (1-based) for ties
    ranks = np.empty(len(combined), dtype=np.float64)
    i = 0
    n = len(combined)
    while i < n:
        j = i + 1
        while j < n and sorted_vals[j] == sorted_vals[i]:
            j += 1
        avg_rank = 0.5 * ((i + 1) + j)
        ranks[order[i:j]] = avg_rank
        i = j
    pos_rank_sum = float(ranks[:n_pos].sum())
    u = pos_rank_sum - n_pos * (n_pos + 1) / 2.0
    return float(u / (n_pos * n_neg))


def separated(bbox, dets) -> bool:
    """Same definition as b5/appearance_margin.py."""
    if not dets:
        return True
    x1, y1, x2, y2 = bbox
    area = max(1e-6, (x2 - x1) * (y2 - y1))
    h = max(1e-6, y2 - y1)
    ty1, ty2 = y1 + 0.15 * h, y1 + 0.55 * h
    t_area = max(1e-6, (x2 - x1) * (ty2 - ty1))
    for d in dets:
        if all(abs(a - b) < 1e-3 for a, b in zip(bbox, d)):
            continue
        ix1, iy1 = max(x1, d[0]), max(y1, d[1])
        ix2, iy2 = min(x2, d[2]), min(y2, d[3])
        if ix2 > ix1 and iy2 > iy1:
            if (ix2 - ix1) * (iy2 - iy1) / area > 0.18:
                return False
        tx1, ty1_i = max(x1, d[0]), max(ty1, d[1])
        tx2, ty2_i = min(x2, d[2]), min(ty2, d[3])
        if tx2 > tx1 and ty2_i > ty1_i:
            if (tx2 - tx1) * (ty2_i - ty1_i) / t_area > 0.20:
                return False
    return True


def _unit_cos(a: np.ndarray | None, b: np.ndarray | None) -> float | None:
    if a is None or b is None:
        return None
    na, nb = float(np.linalg.norm(a)), float(np.linalg.norm(b))
    if na < 1e-8 or nb < 1e-8:
        return None
    return float(np.dot(a, b) / (na * nb))


def _quantiles_10_50_90(vals: list[float]) -> dict | None:
    if not vals:
        return None
    q10, q50, q90 = np.quantile(np.asarray(vals, dtype=np.float64), [0.10, 0.50, 0.90])
    return {"n": len(vals), "q10": round(float(q10), 4), "q50": round(float(q50), 4), "q90": round(float(q90), 4)}


def analyze_capture(cap_name: str, cap_dir: Path, label_mode: str) -> dict:
    mgr, _ = load_manager(cap_dir / "target_identity_snapshot.py")
    enroll_t: float | None = None
    clean_10s_gallery: list[np.ndarray] = []

    signals = (
        "appearance_gallery",
        "appearance_anchor",
        "appearance_clean_10s",
        "auxiliary_similarity",
        "box_height_px_raw",
        "box_aspect_h_over_w_raw",
        "neg_motion_error_ratio",
    )
    pool = {"A": defaultdict(list), "BC": defaultdict(list)}

    # Threshold-free upper bound on wrong-accept onset frames containing both A and distractor
    prev_wrong_end: float | None = None
    onset_frames_both = 0
    onset_rank_a_higher = defaultdict(int)
    onset_rank_valid = defaultdict(int)

    with (cap_dir / "guard_trace.jsonl").open(encoding="utf-8") as f:
        for line in f:
            row = json.loads(line)
            now = float(row["source_time"])
            kind = row.get("kind")
            _, _, obs_key = extract_labels(row, label_mode=label_mode)
            obs_labels = {str(o["track_id"]): o.get(obs_key) for o in (row.get("observations") or [])}
            clean_obs = strip_observation_labels(row.get("observations") or [])
            dets = row.get("detection_bboxes") or [o["bbox"] for o in clean_obs]
            warp = np.array(row["camera_warp"]) if row.get("camera_warp") is not None else None
            img_size = tuple(row["image_size"]) if row.get("image_size") is not None else None

            if kind != "camera":
                mgr.mark_stream_stale(now, camera_warp=warp)
                continue

            state = mgr.update(clean_obs, now, row.get("detection_bboxes"), camera_warp=warp, image_size=img_size)
            if enroll_t is None and mgr._anchor_feature is not None:
                enroll_t = now
                clean_10s_gallery.append(mgr._anchor_feature.copy())

            # Collect clean gallery within 10s of enrollment (A only via production writes)
            if enroll_t is not None and now <= enroll_t + 10.0 and len(mgr._references) > 0:
                # Re-sync latest reference if added during initial 10s
                if state.bbox is not None and len(clean_10s_gallery) < 1 + len(mgr._references):
                    clean_10s_gallery = [mgr._anchor_feature.copy(), *[r.copy() for r in mgr._references]]

            cands = list(getattr(mgr, "_debug_candidates", []))
            st_char = row["stage"][:1]

            def cand_scores(c) -> dict[str, float | None]:
                w = max(1e-6, float(c.bbox[2] - c.bbox[0]))
                h = max(0.0, float(c.bbox[3] - c.bbox[1]))
                anc = _unit_cos(c.feature, mgr._anchor_feature)
                c10 = max((_unit_cos(c.feature, ref) or -1.0 for ref in clean_10s_gallery), default=None) if c.feature is not None else None
                m_ratio = -(float(c.motion_error) / float(c.motion_limit)) if (c.motion_limit and np.isfinite(c.motion_error)) else None
                aux = float(c.auxiliary_similarity) if c.auxiliary_similarity >= 0 else None
                return {
                    "appearance_gallery": float(c.appearance) if c.feature is not None else None,
                    "appearance_anchor": anc,
                    "appearance_clean_10s": c10,
                    "auxiliary_similarity": aux,
                    "box_height_px_raw": h,
                    "box_aspect_h_over_w_raw": h / w,
                    "neg_motion_error_ratio": m_ratio,
                }

            # Clean, separated, untruncated crops in C..G
            if st_char in "CDEFG":
                for c in cands:
                    lbl = obs_labels.get(str(c.track_id))
                    if (
                        lbl in ("person_a", "person_b", "person_c")
                        and c.feature is not None
                        and c.clean_crop
                        and not c.ambiguous_crop
                        and not c.truncated_crop
                        and separated(c.bbox, dets)
                    ):
                        grp = "A" if lbl == "person_a" else "BC"
                        sc = cand_scores(c)
                        for sig, val in sc.items():
                            if val is not None and np.isfinite(val):
                                pool[grp][sig].append(float(val))

            # Check wrong-accept onset frames
            if state.bbox is not None and obs_labels.get(str(state.tracker_id)) in ("person_b", "person_c"):
                is_onset = (prev_wrong_end is None) or (now - prev_wrong_end > 0.2)
                prev_wrong_end = now
                if is_onset:
                    a_cands = [c for c in cands if obs_labels.get(str(c.track_id)) == "person_a"]
                    bc_cands = [c for c in cands if obs_labels.get(str(c.track_id)) in ("person_b", "person_c")]
                    if a_cands and bc_cands:
                        onset_frames_both += 1
                        a_scores = [cand_scores(c) for c in a_cands]
                        bc_scores = [cand_scores(c) for c in bc_cands]
                        for sig in signals:
                            av = [s[sig] for s in a_scores if s[sig] is not None and np.isfinite(s[sig])]
                            bv = [s[sig] for s in bc_scores if s[sig] is not None and np.isfinite(s[sig])]
                            if av and bv:
                                onset_rank_valid[sig] += 1
                                if max(av) > max(bv):
                                    onset_rank_a_higher[sig] += 1

    signal_stats = {}
    for sig in signals:
        a_vals = pool["A"][sig]
        bc_vals = pool["BC"][sig]
        auc = roc_auc(a_vals, bc_vals)
        signal_stats[sig] = {
            "auc": round(auc, 4) if auc is not None else None,
            "A": _quantiles_10_50_90(a_vals),
            "BC": _quantiles_10_50_90(bc_vals),
            "onset_A_beats_BC_rate": (
                round(onset_rank_a_higher[sig] / onset_rank_valid[sig], 4)
                if onset_rank_valid[sig] > 0 else None
            ),
            "onset_A_beats_BC_counts": f"{onset_rank_a_higher[sig]}/{onset_rank_valid[sig]}",
        }

    return {
        "capture": cap_name,
        "clean_10s_gallery_size": len(clean_10s_gallery),
        "onset_frames_with_both_A_and_BC": onset_frames_both,
        "signals": signal_stats,
    }


def main() -> int:
    root = Path(".")
    out_dir = root / "plans/evidence/target-continuity/b6b/p3"
    out_dir.mkdir(parents=True, exist_ok=True)
    by_capture = {}
    for name, _, rel_cap, _ in CAPTURES:
        lmode = "hsv" if name == "color_b6p1" else "auto"
        by_capture[name] = analyze_capture(name, root / rel_cap, lmode)

    # Evaluate P3 conclusion across the 3 holdout runs
    holdout_names = [c[0] for c in CAPTURES if c[0].startswith("holdout_")]
    signal_keys = list(by_capture[holdout_names[0]]["signals"].keys())
    min_holdout_auc = {}
    max_holdout_auc = {}
    for sig in signal_keys:
        aucs = [by_capture[h]["signals"][sig]["auc"] for h in holdout_names if by_capture[h]["signals"][sig]["auc"] is not None]
        min_holdout_auc[sig] = min(aucs) if aucs else 0.0
        max_holdout_auc[sig] = max(aucs) if aucs else 0.0

    best_min_auc = max(min_holdout_auc.values())
    best_max_auc = max(max_holdout_auc.values())
    if best_min_auc >= 0.90:
        conclusion = "(a) có tín hiệu với AUC >= 0.90 trên cả 3 run holdout"
    elif best_max_auc >= 0.70:
        conclusion = "(b) có tín hiệu với AUC trong khoảng 0.70-0.90, chỉ đủ để abstain chứ không đủ để chọn"
    else:
        conclusion = "(c) không có tín hiệu nào vượt 0.70"

    report = {
        "note": (
            "Cảnh holdout chỉ khác nhau ở chi tiết nhỏ: sọc tay áo của A, túi ngực của B, C trơn; "
            "mesh copy từ cảnh cũ. Chiều cao và tỉ lệ box là giá trị thô (trace không lưu độ cao tức thời để chuẩn hoá)."
        ),
        "p3_conclusion": conclusion,
        "holdout_min_auc_by_signal": min_holdout_auc,
        "holdout_max_auc_by_signal": max_holdout_auc,
        "by_capture": by_capture,
    }
    (out_dir / "separability.json").write_text(json.dumps(report, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(report, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
