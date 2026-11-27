#!/usr/bin/env python3
"""B6b P1: Wrong-accept onset anatomy across the 3 B6 holdout captures."""

from __future__ import annotations

from collections import Counter
import csv
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from replay import CAPTURES, replay_capture

HOLDOUT_CAPTURES = [c for c in CAPTURES if c[0].startswith("holdout_")]


def classify_onset(
    before_status: str,
    before_tid: str | None,
    after_tid: str | None,
    reason: str | None,
    prev_reason: str | None,
) -> str:
    """Classify a wrong-accept onset frame into one of the 5 P1 mechanisms."""
    is_lost = before_status.endswith("LOST")
    if reason == "reacquired_enrolled_identity":
        return "reacquisition" if is_lost else "coasting_spatial"
    if reason == "accepted_continuation_or_reassociation":
        if before_tid is not None and after_tid is not None and str(before_tid) == str(after_tid):
            return "tracker_swap"
        if prev_reason == "pending_two_frame_confirmation" or str(before_tid) != str(after_tid):
            return "reassociation"
    return f"other:{reason}"


def _box_iou(a, b) -> float:
    ix1, iy1 = max(a[0], b[0]), max(a[1], b[1])
    ix2, iy2 = min(a[2], b[2]), min(a[3], b[3])
    if ix2 <= ix1 or iy2 <= iy1:
        return 0.0
    inter = (ix2 - ix1) * (iy2 - iy1)
    ua = max(1e-6, (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter)
    return inter / ua


def _overlap_pairs(cands: list, obs_labels: dict[str, str]) -> list[str]:
    pairs = []
    for i in range(len(cands)):
        for j in range(i + 1, len(cands)):
            if _box_iou(cands[i].bbox, cands[j].bbox) > 0.05:
                li = obs_labels.get(str(cands[i].track_id), "unknown")
                lj = obs_labels.get(str(cands[j].track_id), "unknown")
                pairs.append(f"{li}({cands[i].track_id})~{lj}({cands[j].track_id})")
    return pairs


def analyze_holdout_onsets(repo_root: Path) -> tuple[list[dict], dict, str]:
    all_onsets: list[dict] = []
    summary_by_run: dict[str, dict] = {}
    timelines_by_class: dict[str, list[str]] = {}

    for run_name, _, rel_cap, _ in HOLDOUT_CAPTURES:
        cap_dir = repo_root / rel_cap
        history_buf: list[dict] = []
        segments: list[dict] = []
        cur_seg: dict | None = None
        last_a_time: float | None = None
        last_a_tid: str | None = None
        last_vis_a_time: float | None = None
        prev_reason: str | None = None

        # Track G2 (accept when A absent) exit behavior
        g2_events: list[dict] = []
        g2_state = {"in_absent": False, "a_exit_t": None, "a_tid_at_exit": None, "saw_uncertain": False, "saw_lost": False, "accepted_wrong_in_gap": 0}

        def on_step(*, idx, row, mgr, mod, before_status, state, rp_actor, vis, obs_labels):
            nonlocal cur_seg, last_a_time, last_a_tid, last_vis_a_time, prev_reason
            now = float(row["source_time"])
            stage = row["stage"]
            kind = row.get("kind")
            reason = (mgr.last_debug or {}).get("reason") if kind == "camera" else "stream_stale"
            before_dict = (mgr.last_debug or {}).get("before", {}) if kind == "camera" else {}
            before_tid = before_dict.get("tracker_id")
            cands = list(getattr(mgr, "_debug_candidates", [])) if kind == "camera" else []
            vis_a = bool(vis.get("person_a"))
            if kind == "camera" and vis_a:
                last_vis_a_time = now

            # Track A exit & G2 transitions in F/G
            st_short = stage[:1]
            if kind == "camera" and st_short in ("F", "G"):
                if not vis_a and not g2_state["in_absent"]:
                    g2_state.update(
                        in_absent=True,
                        a_exit_t=now,
                        a_tid_at_exit=last_a_tid,
                        saw_uncertain=str(before_status).endswith("UNCERTAIN"),
                        saw_lost=str(before_status).endswith("LOST"),
                        accepted_wrong_in_gap=0,
                    )
                elif not vis_a and g2_state["in_absent"]:
                    if str(state.status).endswith("UNCERTAIN"):
                        g2_state["saw_uncertain"] = True
                    if str(state.status).endswith("LOST"):
                        g2_state["saw_lost"] = True
                    if state.bbox is not None and rp_actor in ("person_b", "person_c"):
                        g2_state["accepted_wrong_in_gap"] += 1
                elif vis_a and g2_state["in_absent"]:
                    if g2_state["accepted_wrong_in_gap"] > 0:
                        g2_events.append(dict(stage=stage, **g2_state, a_return_t=now))
                    g2_state["in_absent"] = False

            history_buf.append({
                "idx": idx,
                "t": now,
                "stage": stage,
                "kind": kind,
                "vis_a": vis_a,
                "before": before_status,
                "after": str(state.status),
                "tid": state.tracker_id,
                "actor": rp_actor,
                "reason": reason,
                "n_cands": len(cands),
            })
            if len(history_buf) > 45:
                history_buf.pop(0)

            if state.bbox is not None and rp_actor == "person_a":
                last_a_time = now
                last_a_tid = state.tracker_id

            if state.bbox is not None and rp_actor in ("person_b", "person_c"):
                if cur_seg is not None and (now - cur_seg["end_t"]) <= 0.2:
                    cur_seg["end_t"] = now
                    cur_seg["frames"] += 1
                    if not vis_a:
                        cur_seg["absent_frames"] += 1
                else:
                    if cur_seg is not None:
                        segments.append(cur_seg)
                    cls = classify_onset(before_status, before_tid, state.tracker_id, reason, prev_reason)
                    win_cand = next((c for c in cands if str(c.track_id) == str(state.tracker_id)), None)
                    a_cands = [c for c in cands if obs_labels.get(str(c.track_id)) == "person_a"]
                    best_a = max(a_cands, key=lambda c: c.appearance) if a_cands else None
                    sorted_apps = sorted([float(c.appearance) for c in cands], reverse=True)
                    app_gap = (sorted_apps[0] - sorted_apps[1]) if len(sorted_apps) >= 2 else None
                    ctx_1s = [h for h in history_buf if now - 1.05 <= h["t"] <= now]
                    cur_seg = {
                        "run": run_name,
                        "onset_t": round(now, 3),
                        "end_t": now,
                        "frames": 1,
                        "absent_frames": int(not vis_a),
                        "stage": stage,
                        "onset_class": cls,
                        "before_status": before_status.split(".")[-1],
                        "before_tid": before_tid,
                        "after_tid": state.tracker_id,
                        "actor": rp_actor,
                        "reason": reason,
                        "prev_reason": prev_reason,
                        "last_correct_a_t": round(last_a_time, 3) if last_a_time is not None else None,
                        "last_correct_a_tid": last_a_tid,
                        "dt_since_vis_a": round(now - last_vis_a_time, 3) if last_vis_a_time is not None else None,
                        "vis_a_at_onset": vis_a,
                        "n_cands": len(cands),
                        "overlaps": ";".join(_overlap_pairs(cands, obs_labels)),
                        "win_clean": bool(win_cand.clean_crop) if win_cand else None,
                        "win_ambig": bool(win_cand.ambiguous_crop) if win_cand else None,
                        "overlap_unresolved": bool(before_dict.get("overlap_unresolved")),
                        "win_app": round(float(win_cand.appearance), 4) if win_cand else None,
                        "win_aux": round(float(win_cand.auxiliary_similarity), 4) if win_cand else None,
                        "win_motion_ratio": round(float(win_cand.motion_error / max(1e-6, win_cand.motion_limit)), 4) if win_cand else None,
                        "win_motion_reason": win_cand.motion_reason if win_cand else None,
                        "a_app": round(float(best_a.appearance), 4) if best_a else None,
                        "a_aux": round(float(best_a.auxiliary_similarity), 4) if best_a else None,
                        "a_motion_ratio": round(float(best_a.motion_error / max(1e-6, best_a.motion_limit)), 4) if best_a else None,
                        "a_motion_reason": best_a.motion_reason if best_a else None,
                        "top1_top2_app_gap": round(app_gap, 4) if app_gap is not None else None,
                    }
                    if len(timelines_by_class.get(cls, [])) < 3:
                        tl_lines = [f"### {cls} — {run_name} @ t={now:.3f}s ({stage})"]
                        for h in ctx_1s[-12:]:
                            tl_lines.append(
                                f"- t={h['t']:.3f}s [{h['kind']}] visA={h['vis_a']} "
                                f"{h['before'].split('.')[-1]}->{h['after'].split('.')[-1]} "
                                f"tid={h['tid']} actor={h['actor']} reason={h['reason']}"
                            )
                        timelines_by_class.setdefault(cls, []).append("\n".join(tl_lines))

            if kind == "camera":
                prev_reason = reason

        replay_capture(cap_dir, on_step=on_step)
        if cur_seg is not None:
            segments.append(cur_seg)
        for seg in segments:
            seg["end_t"] = round(seg["end_t"], 3)
        all_onsets.extend(segments)

        by_cls = Counter(s["onset_class"] for s in segments)
        frames_by_cls = Counter()
        by_stage_cls: dict[str, Counter] = {}
        for s in segments:
            frames_by_cls[s["onset_class"]] += s["frames"]
            by_stage_cls.setdefault(s["stage"][:1], Counter())[s["onset_class"]] += 1

        summary_by_run[run_name] = {
            "total_segments": len(segments),
            "total_wrong_frames": sum(s["frames"] for s in segments),
            "segments_by_class": dict(by_cls),
            "wrong_frames_by_class": dict(frames_by_cls),
            "segments_by_stage_and_class": {k: dict(v) for k, v in sorted(by_stage_cls.items())},
            "g2_absent_episodes": g2_events,
        }

    # Aggregate across all 3 holdout runs
    agg_seg = Counter()
    agg_frames = Counter()
    for r in summary_by_run.values():
        agg_seg.update(r["segments_by_class"])
        agg_frames.update(r["wrong_frames_by_class"])

    summary = {
        "aggregate": {
            "total_segments": sum(agg_seg.values()),
            "total_wrong_frames": sum(agg_frames.values()),
            "segments_by_class": dict(agg_seg),
            "wrong_frames_by_class": dict(agg_frames),
        },
        "by_run": summary_by_run,
    }
    timeline_md = ["# B6b P1 — Ví dụ timeline mở đầu đoạn sai (≤ 10 ví dụ)\n"]
    shown = 0
    for cls in sorted(timelines_by_class):
        for blk in timelines_by_class[cls]:
            if shown >= 10:
                break
            timeline_md.append(blk + "\n")
            shown += 1
    return all_onsets, summary, "\n".join(timeline_md)


if __name__ == "__main__":
    root = Path(".")
    out_dir = root / "plans/evidence/target-continuity/b6b/p1"
    out_dir.mkdir(parents=True, exist_ok=True)
    onsets, summary, timelines = analyze_holdout_onsets(root)
    if onsets:
        with (out_dir / "onsets.csv").open("w", newline="", encoding="utf-8") as f:
            writer = csv.DictWriter(f, fieldnames=list(onsets[0].keys()))
            writer.writeheader()
            writer.writerows(onsets)
    (out_dir / "summary.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    (out_dir / "timelines.md").write_text(timelines + "\n", encoding="utf-8")
    print(json.dumps(summary, indent=2))
