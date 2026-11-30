# L1 diagnosis: why person A is not accepted (B7d follow runs, offline, no new run)

Source: `production_frames.csv` of the three B7d follow runs (`..T141115Z`, `..T141616Z`, `..T142127Z`), frames in 40–185 s with `visible_person_a == 1` (segmentation truth).

| Quantity | Result |
|---|---|
| Accepted / not accepted | 74–75 % / 25–26 % in all 3 runs |
| Not accepted with `raw_detection_count == 0` (YOLO miss) | **0** in all 3 runs |
| Not-accepted spells (run `..T142127Z`) | 153 in 145 s; median 0.10 s (about 3 frames); only 2 spells ≥ 1 s; max 1.4 s |
| Not accepted when A is within 3 m of B or C | 17 % vs 18 % of accepted frames: no relation to distractors |
| Not accepted with only one raw detection | 455 of 1146 such frames (40 %) |

Conclusion: YOLO always sees A. The losses are short, frequent rejections inside the identity guard (`target_identity.py`: appearance/motion/confirmation gates), not caused by crossings. They matter because `uav_follow` needs 20 consecutive valid frames (gap ≤ 0.15 s) to re-engage, and a rejection every ~1 s breaks that run, so `HOLD` lasts seconds.

Not yet known: which gate rejects each frame (`decision_reason`, `motion_reason`). The runs did not record it (`enable_guard_debug:=false`). Next step needs one run with `TRACKING_GUARD_DEBUG=true`.

## Guard-debug run (diagnostic, not a gate run)

Run `tracking_3_people_20261130T153631Z` (`TRACKING_FOLLOW=on TRACKING_GUARD_DEBUG=true`, SHA `f95d8aa`), `guard_trace.jsonl`. Frames 40–185 s with A visible and not accepted: 1,063 (matching A's box to the guard candidates by bbox):

| A's candidate state at rejection | Frames |
|---|---|
| `motion_reason = vertical_path`, clean crop | 660 (62 %) |
| `motion_reason = ok`, clean crop (rejected later: confirmation / appearance) | 321 (30 %) |
| `height_ratio` | 18 |
| dirty crop (`vertical_path` 14, `ok` 13) | 27 |

Guard `reason` of those frames: `no_candidate_passes_gates` 807, `pending_two_frame_confirmation` 116, `pending_reacquisition_confirmation` 68, `reacquisition_gates` 34.

Mechanism (example 100.44–100.87 s): A's box is stable (centre y 360–364 px, height 211–218 px) and the gimbal command is constant (1.107 rad), yet every frame is rejected as `vertical_path`. In those frames the ORB camera warp (`camera_warp`, row 2) has a noisy vertical translation, −37 to +30 px frame to frame. `_transform_motion_history` shifts the motion history by it, so the predicted centre moves by more than `vertical_limit = max(20 px, 0.10 × height + …)` (about 21–24 px here). The same ~75 % accept rate appears in shadow runs (UAV hovering: 75 %, 76 %) and in follow (74 %), so UAV motion is not the cause. Baseline with `TRACKING_FOLLOW=off` is 12 % (the gimbal does not track, A leaves the frame), so that number is not comparable.

Status: strong evidence for noisy ORB GMC translation feeding the `vertical_path` motion gate. Not yet proven by an intervention (e.g. replay the trace with the warp ignored or clamped). Any fix changes `target_identity.py`, which carries the identity-safety result (B6, 0 wrong accepts), so it needs its own plan and a full identity re-test; it is not part of B7.

## Offline replay (`replay_guard.py`)

`plans/evidence/b7/replay_guard.py` feeds the recorded `guard_trace.jsonl` of `..T153631Z` (observations with ReID features, detection boxes, camera warp, per frame) through an unmodified `TargetIdentityManager`, changing only the `camera_warp` argument. Frames 40–185 s with A visible (n = 4,236). The `recorded` replay reproduces the live result (74.9 % vs about 74 %), so the replay is faithful.

| Warp fed to the guard | A accepted | Wrong accepts | Accept while A absent |
|---|---|---|---|
| recorded (baseline) | 74.9 % | 0 | 0 |
| none (ignored) | **88.7 %** | 0 | 0 |
| translation clamped to ±10 px | 65.4 % | 0 | 0 |
| translation clamped to ±5 px | 55.6 % | 0 | 0 |
| translation clamped to ±3 px | 54.4 % | 0 | 0 |

Reading: the recorded warp costs about 14 points of A accepts in this trace, which supports the diagnosis. A simple clamp makes it worse, so the warp is not just additive noise: it carries real camera motion that the history needs. Recorded warp translation over 40–185 s: ty 5/50/95 % = −13.7 / 0.7 / 19.8 px, tx −22 / 0.2 / 25.3 px.

Limits: open loop (tracker IDs and features come from the live run); one run; this scene has color-distinct people and a mostly hovering UAV with a nearly constant gimbal, so dropping the warp is **not** a safe fix (it would break motion prediction during real gimbal slews and UAV motion). A fix needs a warp quality test (reject warps inconsistent with the commanded gimbal/IMU motion) plus the identity re-test (B6 holdouts); 11 % of A frames remain rejected even without warp.
