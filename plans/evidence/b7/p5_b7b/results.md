# B7b P5: Shadow Runs (3/3 PASS), Scored on Real Gazebo Ground Truth

Code SHA for all 3 runs: `968b3da` (`src/` clean, `plans/evidence/b7/design.md` unchanged since B7b lock).

Command (each run):

```bash
TRACKING_WORLD=b7_follow_test TRACKING_MODEL=custom_x500_gimbal_down_label \
TRACKING_LABEL_SOURCE=segmentation TRACKING_STOP_SIM_TIME=262 \
TRACKING_FOLLOW=shadow simulation/run_tracking_3_people_test.sh
```

Runs (gitignored under `evaluation/results/runs/`):
- Run 1: `tracking_3_people_20261130T010256Z`
- Run 2: `tracking_3_people_20261130T010833Z`
- Run 3: `tracking_3_people_20261130T011353Z`

Ground truth: real 20 Hz Gazebo poses for `person_a`, `person_b`, `person_c` and `custom_x500_gimbal_down` recorded by the `Snapshots` plugin (`evaluation/t2d_plugin/snapshots.cc`) into each run's `world_snapshots.jsonl`, paired with `motion_arbiter.csv` and `production_frames.csv` by exact image source stamp `last_meas_source_stamp` (`t_src`). Full output is in `shadow_scores.json`; `nvidia-smi` snapshots before/after each run are in `nvidia/`.

## Gate Summary

| Gate | Verdict | Measured | Limit |
|---|---|---|---|
| **G0** | **PASS (3/3)** | `exit_status=0`, `landed=true`, `arming_state=1`, stock failsafes verified (`NAV_DLL_ACT: 2`, `COM_RCL_EXCEPT: 0`), `nvidia-smi` `0 %, 13 MiB` before/after, `rtf_median` = `1.000 / 1.000 / 1.000` (from `world_snapshots.jsonl`), same SHA `968b3da` | All true, `rtf_median >= 0.9` |
| **S1** | **PASS** | Pooled `n = 4,948` (`1,869 / 1,369 / 1,710` per run, `unmatched_frames = 0`): **median `0.255 m`**, **p95 `0.496 m`**. Per-run medians `0.249 / 0.243 / 0.281 m`, p95 `0.506 / 0.496 / 0.492 m`. Range `3–5 m` (`n = 3,376`): median `0.235 m`, p95 `0.468 m`; `5–8 m` (`n = 1,572`): median `0.304 m`, p95 `0.531 m` | `n >= 300` pooled, `>= 80`/run, median `<= 0.5 m`, p95 `<= 1.0 m` |
| **S2** | **PASS (3/3)** | (a) Max `FOLLOWING -> HOLD (loss_timeout)` latency `0.352 / 0.352 / 0.348 s`; (b) `0 / 0 / 0` stale `FOLLOWING` ticks; (c) `324 / 341 / 322` `HOLD (loss_timeout)` ticks inside out-of-FOV `[185, 202] s` (`0 pose_stale` ticks) | Latency `<= 0.4 s`, `0` stale, `> 0` out-of-FOV `HOLD` |
| **S3** | **PASS (3/3)** | `0` geofence violations and `0` min-distance violations across `4,526 / 4,607 / 4,606` ticks | `0` violations (`<= 8.0 m` geofence, `>= 2.5 m` from `est_filtered`) |
| **S4** | **PASS (3/3)** | Per-accept `target_actor_color` over `4,362 / 3,555 / 2,762` accepted frames: `0` wrong, `0` unknown, `0` accepts with `person_a` absent | `0 / 0 / 0` |

## Conclusion

All P5 gates (`G0`, `S1`–`S4`) pass cleanly across 3/3 runs on commit `968b3da` using real Gazebo actor/UAV ground truth. P6 (closed-loop follow runs `M1`–`M6` + baseline + fault injections `F1`–`F4` on the same code SHA `968b3da` with `src/` unchanged) is unblocked.
