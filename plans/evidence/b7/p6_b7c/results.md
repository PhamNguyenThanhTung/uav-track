# B7c P5 + P6 results — **FAIL** (M2, follow run 1)

Code SHA for all 11 runs: `fb54167` (`src/` clean; `install/uav_follow` matched `src/`, checked by the runner guard). Commands as in `p5_b7b/results.md` and `p6_b7b/results.md` (`TRACKING_WORLD=b7_follow_test TRACKING_MODEL=custom_x500_gimbal_down_label TRACKING_LABEL_SOURCE=segmentation TRACKING_STOP_SIM_TIME=262`, plus `TRACKING_FOLLOW=shadow|off|on` and `TRACKING_FAULT_INJECT=F1..F4`; the baseline adds `TRACKING_SCRIPTED_MOTION=false`).

An earlier B7c batch at `25549ba` ran the stale B7b arbiter (install not rebuilt) and is **invalid**; it is not used (design §13.5a).

Run directories (gitignored under `evaluation/results/runs/`). Most were deleted after scoring; only the baseline and follow run 3 remain. Scores here were computed before deletion.

| Slot | Run | IMU gaps (C7) | Result |
|---|---|---|---|
| P5 shadow 1 | `tracking_3_people_20261130T063440Z` | 1 | S1–S4 PASS |
| P5 shadow 2 | `..T064009Z` | 0 | S1–S4 PASS |
| P5 shadow 3 | `..T064514Z` | 1 | S1–S4 PASS |
| Baseline (`off`) | `..T065009Z` | — | far-window accept 0 % |
| Follow 1 | `..T065453Z` | 1 | **M2 FAIL** (min distance to A 1.33 m at 147.8 s) |
| Follow 2 | `..T065949Z` | 0 | M1–M5 PASS (min distance to A 2.39 m) |
| Follow 3 | `..T070447Z` | 1 | M1–M5 PASS (min distance to A 2.59 m) |
| F1 perception kill | `..T070946Z` | 0 | PASS: HOLD in 0.304 s, speed ≤ 0.030 m/s |
| F2 arbiter kill | `..T071438Z` | 0 | PASS: `applied_xy` froze in 0.012 s, OFFBOARD kept |
| F3 bridge kill | `..T071931Z` | 0 | PASS: HOLD in 0.308 s, speed ≤ 0.068 m/s |
| F4 control kill | `..T072424Z` | 0 | PASS: RTL in 1.03 s, min actor distance 5.33 m |

All 11 runs are G0 VALID (`rtf_median` ≥ 0.9995).

Pooled: S1 n = 5,331, median 0.260 m, p95 0.535 m. M6 n = 6,783, median 0.240 m, p95 0.554 m (PASS).

Follow runs 1/2/3: M1 0 wrong; M2 speed 0.482 / 0.512 / 0.508 m/s and altitude PASS; M3 PASS (15 / 9 / 12 events); M4a 91.8 / 85.6 / 100 %; M4b gain +75.6 / +73.1 / +71.6 pp.

## Why M2 failed

Diagnosis (run 1 trace recorded before deletion; run 3 still available):

- `uav_follow` spent about a third of 33–185 s in `HOLD` (run 3: 31 spells, 50.9 s). Perception accepted A in 59–89 % of frames per 10 s window with A visible, with 49 dropouts of 0.3–1 s; each one exceeds `loss_timeout_s = 0.3`. Re-engage needs 20 valid frames with gaps ≤ 0.15 s, so HOLD spells last up to 5.4 s even though about half the measurements during them are valid.
- In `HOLD` the setpoint is frozen. When A walks toward the UAV (return leg 132–166 s, about 0.25 m/s), each HOLD spell closes the distance; after re-engage the UAV recovers at only 0.45 − 0.25 = 0.2 m/s. In run 1, HOLD 140.6–146.65 s and 149.15–150.2 s took the distance from about 4 m to 1.33 m at 147.8 s.
- This is limitation L2 (design §13.6) acting on A itself, not on a distractor.

`accept_mask_070447Z.csv` keeps run 3's per-frame accept sequence for offline checks.
