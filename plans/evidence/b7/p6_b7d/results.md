# B7d P5 + P6 results — all gates PASS

Code SHA `a2703ae` (B7d D1 hold-retreat, D2 M3 hold accepts, D3 R4; `install/uav_follow` rebuilt before the runs, runner guard enabled). Commands as in `p6_b7c/results.md` (`TRACKING_WORLD=b7_follow_test TRACKING_MODEL=custom_x500_gimbal_down_label TRACKING_LABEL_SOURCE=segmentation TRACKING_STOP_SIM_TIME=262`, plus `TRACKING_FOLLOW=shadow|off|on`, `TRACKING_FAULT_INJECT=F1..F4`; the baseline adds `TRACKING_SCRIPTED_MOTION=false`).

Design inputs: `design.md` §14. R4 prediction (`scenario_check.py`): min UAV–A distance 2.30 m without D1, 3.38 m with D1.

## Runs (run dirs gitignored under `evaluation/results/runs/`)

| Slot | Run | IMU gaps | Result |
|---|---|---|---|
| P5 shadow 1 | `..T135204Z` | 2 | S1–S4 PASS |
| P5 shadow 2 | `..T135651Z` | 2 | S1–S4 PASS |
| P5 shadow 3 | `..T140137Z` | 8 | **INVALID** (C7, > 2 gaps); replaced |
| P5 shadow 3 (replacement 1) | `..T144605Z` | 0 | S1–S4 PASS |
| Baseline (`off`) | `..T140630Z` | — | far-window accept 0 % |
| Follow 1–3 | `..T141115Z`, `..T141616Z`, `..T142127Z` | see below | M1–M6 PASS |
| F1 / F2 / F3 / F4 | `..T142622Z`, `..T143115Z`, `..T143604Z`, `..T144058Z` | 0 / 1 / 0 / 0 | PASS 4/4 |

Shadow pooled (valid runs only): S1 n = 4,776, median 0.306 m, p95 0.622 m.

## Follow runs

| Run | IMU gaps | M2 min distance to any actor (m) | M2 max speed (m/s) | M3 events | M4a | M4b gain |
|---|---|---|---|---|---|---|
| 141115Z | 1 | 2.61 | 0.483 | 1 | 100.0 % | +78.5 pp |
| 141616Z | 0 | 2.74 | 0.476 | 1 | 97.5 % | +78.4 pp |
| 142127Z | 1 | 2.90 | 0.457 | 2 | 100.0 % | +73.8 pp |

M1: 0 wrong, 0 unknown, 0 accept-when-absent in all 3. M5 PASS. Pooled M6 n = 7808, median 0.221 m, p95 0.485 m. All G0 VALID.

## Notes

- B7c failed M2 at 1.33 m; B7d minimum distance to any actor is 2.61 m (gate 2.0 m). Margin over the gate is small (0.61 m); the R4 model is optimistic (B7c: predicted 2.32 m, measured 1.33 m).
- M3 now has 1–2 events per run (D2 counts valid HOLD measurements as accepts), so it measures only true loss of all measurements. This is a measurement change, not a looser threshold.
- Scorer outputs: `shadow_scores.json` (with the INVALID run, overall false), `shadow_scores_valid.json` (replacement), `follow_scores.json`, `fault_F1..F4.json`.
- Ground truth for S1/M2/M6 is `world_snapshots.jsonl` (Gazebo poses of UAV and person_a/b/c), as recorded in the scorer output.
