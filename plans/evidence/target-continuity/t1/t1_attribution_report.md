# T1 Attribution and Target Continuity Evidence (Corrected)

- Date: 2026-11-18
- Branch: `codex/verified-uavtrack-2026-11-17`
- HEAD: `c11deb18c843261c0e0606e8a1026e5aacd4a8b3`
- Capture: `evaluation/results/runs/tracking_3_people_20261118T014217Z`
- Target Actor: `person_a`
- Status: **T1 LOCAL FAIL after one correction** | **HISTORICAL AUDIT BLOCKED**
- Output Directories:
  - First-round evidence (preserved): `evaluation/results/runs/tracking_3_people_20261118T014217Z/continuity_analysis/`
  - Corrected output (v2): `evaluation/results/runs/tracking_3_people_20261118T014217Z/continuity_analysis_v2/`

## Independent acceptance review

The v2 artifacts below are retained for diagnosis. Row counts, accepted counts, source keys and native guard reasons reconciled against the trace. In yaw, 61 of 117 frames abstained. All 61 still have a fresh measurement labeled A. At 62.000 s the same raw ID has low appearance (0.731) and `vertical_path`. At 62.036 s appearance passes (0.784) and `vertical_path` remains. At 62.068 s the reason is `pending_two_frame_confirmation`. The raw trace supports guard-side loss on this run. Formal T1 acceptance failed on the following checks.

| Check | Observed after correction | Expected |
|---|---|---|
| Source intervals across stage boundaries | Per-stage LOST durations sum to **253.168 s** while the whole trace reports **67.268 s**. Per-stage visible interruption sums to **307.996 s** versus **122.256 s** overall. | Assign intervals before splitting by stage. Grouping by stage first joins the two disjoint warmup/outside ranges as if consecutive. |
| Unscored enrollment | `initial_selection` with a valid feature and default scores emits `appearance_low` and `aux_low`. | Appearance and auxiliary gate diagnostics are `unknown` until scored. |
| Actor evidence disagreement | Output actor `unknown` and raw-ID actor `person_a` are retained but produce no mismatch flag. | Report disagreement between the two label sources. |
| Interruption endpoint | A visible abstention followed five seconds later by a sample with unknown visibility is counted as five seconds of visible interruption. | Close the segment at the evidence gap without adding that interval. |
| Invalid trace shape | A second JSONL row with `observations: [1]` throws `AttributeError` and leaves an output directory. | Reject with the source file and line number before creating output. |

The independent focused suite passed 82 tests, including the eight T1 tests. The checks above used the full capture and additional minimal fixtures. The correction allowance has been used. T1 source and artifacts are preserved for review. T0 local remains **PASS**, and T2 has not started.

---

## 1. Unit Tests

```bash
source /opt/ros/jazzy/setup.bash && source ../software/ros2_ws/install/setup.bash && source install/setup.bash
YOLO_AUTOINSTALL=false ../software/venvs/yolo26/bin/python -m pytest -q evaluation/test_analyze_target_continuity.py
```
- **Exit code**: `0`
- **Result**: `8 passed in 0.48s`
- **Coverage**:
  - Actual `ProductionObserver.debug_cb` execution with JPEG image decoding, bbox ordering alignment in `detection_actor_labels`, no-image watchdog case, and legacy missing detection bbox case.
  - Recovery ambiguity handling: `reacquisition_ambiguous` / `competing_candidates` literals mapped to `guard_competition`; no sole gate inference from `reacquisition_gates` sentinels (remains `guard_multiple_or_unresolved`).
  - Continuation crop predicate: `clean_crop=False` outside overlap latch is not a continuation gate; only `ambiguous_crop=True` fails the crop gate.
  - Duplicate inputs (multiple fresh A tracks) flagged as ambiguous candidate; detector `no` vs tracker `yes` contradiction flagged as `detector_tracker_contradiction` and mapped to `detector_or_tracker_unknown`.
  - Visibility conflict handling: proxy false with target evidence flagged as `visibility_conflict`, excluded from known-visible denominator, and excluded from `accepted_correct_on_visible`.
  - Timestamp integrity: nonfinite times handled without rounding crashes (`time_or_session`); long valid interruption intervals (e.g. 5.0 s) preserved without arbitrary cutoffs.
  - Structural validation before opening output: malformed JSON and missing structural fields report exact source line numbers and abort prior to output directory creation.

---

## 2. CLI Execution on Local Baseline

```bash
YOLO_AUTOINSTALL=false ../software/venvs/yolo26/bin/python evaluation/analyze_target_continuity.py \
  --capture evaluation/results/runs/tracking_3_people_20261118T014217Z \
  --target-actor person_a \
  --output-dir evaluation/results/runs/tracking_3_people_20261118T014217Z/continuity_analysis_v2
```

### Attribution Matrix by Stage (Corrected)

| Stage | Camera Frames | Visible | No Target Det | No Target Trk | Appearance | Motion | Overlap | Pending | Other Guard | Unknown | Accepted Correct | Wrong | Unknown Acc |
|---|---|---|---|---|---|---|---|---|---|---|---|---|---|
| A (Static) | 353 | 353 | 0 | 0 | 19 | 63 | 0 | 19 | 0 | 22 | 230 | 0 | 0 |
| B (Yaw) | 117 | 117 | 0 | 0 | 32 | 1 | 0 | 7 | 0 | 21 | 56 | 0 | 0 |
| C (Crossing) | 386 | 386 | 12 | 1 | 53 | 19 | 6 | 17 | 0 | 198 | 80 | 0 | 0 |
| D (Occlusion) | 490 | 488 | 15 | 2 | 118 | 30 | 35 | 33 | 0 | 130 | 125 | 0 | 0 |
| E (Repeated) | 1475 | 1469 | 58 | 11 | 293 | 56 | 92 | 79 | 0 | 586 | 294 | 0 | 0 |
| F (Short Exit) | 655 | 403 | 22 | 3 | 81 | 3 | 6 | 15 | 0 | 206 | 67 | 0 | 0 |
| G (Long Exit) | 1282 | 489 | 55 | 5 | 26 | 4 | 1 | 8 | 0 | 363 | 27 | 0 | 0 |
| Warmup / Out | 369 | 369 | 0 | 0 | 43 | 26 | 0 | 9 | 0 | 25 | 266 | 0 | 0 |
| **TOTAL** | **5127** | **4074** | **162** | **22** | **665** | **202** | **140** | **187** | **0** | **1551** | **1145** | **0** | **0** |

---

## 3. Conservative Findings and Attribution Summary

1. **Continuity & Visibility**:
   - Total camera events: **5,127**; Watchdog events: **0**.
   - Target Visibility Proxy States:
     - `visible`: **4,074** (79.5%)
     - `not_visible`: **1,053** (20.5% proxy-negative during exit/reentry segments; this reflects the costume HSV mask proxy, not absolute proof of camera FOV exit)
     - `unknown`: **0**
     - `conflict`: **0**
   - Accepted on camera events: **22.3%** (1,145 / 5,127).
   - Accepted correct on known-visible: **28.1%** (1,145 / 4,074).
   - Reacquisitions (`LOST → TRACKING`): **11**.
   - Cumulative LOST duration: **67.268 s** across finite positive intervals; **0** invalid intervals.
   - Visible interruptions: **164** segments (total **122.256 s**), using preceding visible abstaining camera samples and closing at observed return or absence, without arbitrary 1-second truncation or tail extrapolation.

2. **Upstream Detection & Tracking on Visible Events**:
   - Target Detection: 3,898 YES / 162 NO / 14 UNKNOWN.
   - Target Fresh Track: 3,876 YES / 191 NO / 7 UNKNOWN.
   - Upstream Target Losses: 162 frames where detector missed person_a; 22 frames where detector found person_a but tracker had no fresh track for person_a.

3. **Provisional Gate Diagnostics (Joined Candidates = 3,849)**:
   - Appearance (`>= 0.76` with valid float32 feature): 1,629 PASS / 2,220 FAIL.
   - Auxiliary similarity (`>= 0.75`): 3,840 PASS / 9 FAIL.
   - Motion (`motion_valid && error <= limit`): 2,218 PASS / 1,630 FAIL / 1 UNKNOWN (`motion_reason=not_evaluated`).
   - Crop quality under continuation: 3,849 PASS / 0 FAIL (no candidate had `ambiguous_crop=True`; `clean_crop=False` outside overlap latch does not gate continuation).

4. **Conservative Attribution Across Stages**:
   - **Stage B (Yaw Motion)**: 56/117 accepted. Of the 61 abstentions: 32 proven appearance failure alone, 1 proven motion failure, 7 pending confirmation, and 21 multiple/unresolved (evidence does not justify inferring a single mechanism for the remaining 21).
   - **Stages C & D (Crossing & Occlusion)**: 35 overlap abstentions in D and 6 in C. The analyzer records appearance alone for 53 in C and 118 in D, and 198 and 130 frames respectively as unknown or unresolved.
   - **Stage E (Repeated Crossing)**: 294/1475 accepted. 293 proven appearance alone, 92 overlap, 79 pending, 58 detector miss, 56 motion alone, 11 tracker miss; 586 remain multiple/unresolved.
   - **Stages F & G (Exit & Re-entry)**: 1,053 frames have negative costume proxy; re-entry losses show a mixture of detector/tracker acquisition delay, pending confirmation, and multiple/unresolved candidate states (not solely pending).
   - `guard_multiple_or_unresolved` is conservatively retained wherever simultaneous gate failures or incomplete predicates exist, and is not treated as evidence of candidate competition.

5. **Safety**:
   - `accepted_wrong`: **0**
   - `accepted_unknown`: **0**
   - Replay raw ID vs accepted actor mismatches: **0**
   - Watchdog bounding box anomalies: **0**

6. **Historical Audit Status**:
   - The three 2026-10-14 historical trace directories remain absent locally; historical replay and frame audit remain **BLOCKED**.
