# B7b P6: Closed-Loop Follow & Fault Injection — **FAIL**

**Overall P6 verdict: FAIL** (`M2` failed 3/3, `M4b` failed 3/3, `M3` failed 1/3).  
Fault-injection runs `F1`–`F4` passed 4/4, recorded here as **diagnostic evidence only, NOT acceptance** (per `plans/evidence/b7/design.md` §9, failing any gate stops acceptance and requires re-running all gates on a single locked code SHA after fixes).

Code SHA for all runs: `968b3da` (`src/` clean, `plans/evidence/b7/design.md` unchanged since B7b lock; evidence commit `ff73292` added P5 files only).

## 1. Run Manifest (Gitignored under `evaluation/results/runs/`)

- **Baseline (`TRACKING_FOLLOW=off`, `TRACKING_SCRIPTED_MOTION=false`):**
  - `evaluation/results/runs/tracking_3_people_20261130T012610Z`
- **Closed-loop follow (`TRACKING_FOLLOW=on`):**
  - Run 1: `evaluation/results/runs/tracking_3_people_20261130T013054Z`
  - Run 2: `evaluation/results/runs/tracking_3_people_20261130T013556Z`
  - Run 3: `evaluation/results/runs/tracking_3_people_20261130T014108Z`
- **Fault injection (`TRACKING_FOLLOW=on`, `TRACKING_FAULT_INJECT=F1..F4`, diagnostic only):**
  - `F1` (kill `perception`): `evaluation/results/runs/tracking_3_people_20261130T015210Z`
  - `F2` (kill `motion_arbiter`): `evaluation/results/runs/tracking_3_people_20261130T015704Z`
  - `F3` (kill `bridge`, keep `clock_bridge`): `evaluation/results/runs/tracking_3_people_20261130T020159Z`
  - `F4` (kill `altitude_control`): `evaluation/results/runs/tracking_3_people_20261130T020658Z`

Full machine-readable outputs are in `follow_scores.json` and `fault_scores.json`; pre/post `nvidia-smi` snapshots are in `nvidia/`.

## 2. Follow Gates (`M1`–`M6`, `G0`) — **FAIL**

Scored by:

```bash
python3 plans/evidence/b7/score_follow.py \
  evaluation/results/runs/tracking_3_people_20261130T013054Z \
  evaluation/results/runs/tracking_3_people_20261130T013556Z \
  evaluation/results/runs/tracking_3_people_20261130T014108Z \
  --mode follow \
  --baseline evaluation/results/runs/tracking_3_people_20261130T012610Z \
  --out plans/evidence/b7/p6_b7b/follow_scores.json
```

| Gate | Verdict | Measured (Runs 1 / 2 / 3) | Limit |
|---|---|---|---|
| **G0** | **PASS (3/3)** | `exit_status=0`, `landed=true`, `arming_state=1`, stock failsafes verified (`NAV_DLL_ACT: 2`, `COM_RCL_EXCEPT: 0`), `nvidia-smi` `0 %, 13 MiB` before/after, `rtf_median` = `1.000 / 1.000 / 0.999` | All true, `rtf_median >= 0.9` |
| **M1** | **PASS (3/3)** | `0` wrong, `0` unknown, `0` accepts with `person_a` absent over `1,026 / 843 / 715` accepted frames | `0 / 0 / 0` |
| **M2** | **FAIL (3/3)** | `speed_max_mps` = `0.465 / 0.497 / **0.557**` (Run 3 fails `<= 0.55`); `alt_pass` = **`false / false / false`** (Gazebo `base_link` height `2.532–3.474 m` outside `2.7–3.3 m`); `setpoint_geofence_pass` = `true / true / true`; `position_pass` = `true / true / true`; `min_actor_distance_m` = **`1.603 / 1.162 / 1.319 m`** (`actor_distance_pass` = **`false / false / false`**) | Speed `<= 0.55 m/s`, alt `3.0 +- 0.3 m`, geofence `<= 8.0 m`, pos `<= 8.5 m`, actor dist `>= 2.0 m` |
| **M3** | **FAIL (1/3)** | Run 1: `1` event (`72.92 s`, disp `0.414 m`, `late_speed = 0.049 m/s`, PASS). Run 2: `2` events — `67.30 s` (disp `0.471 m`, **`late_speed = 0.160 m/s`**, **FAIL**) and `73.43 s` (disp `0.397 m`, `0.051 m/s`, PASS). Run 3: `2` events (`66.10 s`, `71.22 s`, max disp `0.633 m`, max `late_speed = 0.077 m/s`, PASS) | Disp `<= 1.0 m`, `late_speed <= 0.1 m/s` after `2.0 s` |
| **M4a** | **PASS (3/3)** | `100.0% / 100.0% / 100.0%` of `FOLLOWING` samples (after 3 s skip) within `4.0 +- 1.5 m` (`n = 625 / 372 / 310`) | `>= 80%` |
| **M4b** | **FAIL (3/3)** | Far window `[75, 135] s`: follow `0 / 1,770`, `0 / 1,728`, `0 / 1,543` (`0.0%`); baseline `0 / 1,801` (`0.0%`); `gain_pp = 0.0` | `>= +10.0` percentage points |
| **M5** | **PASS (3/3)** | Inherited from `M1` (`0` setpoints from wrong accepts) | `0` |
| **M6** | **PASS** | Pooled `n = 2,413` (`1,003 / 756 / 654` per run, `unmatched_frames = 0`): **median `0.413 m`**, **p95 `0.858 m`** (`3–5 m`: `n = 1,860`, median `0.417 m`, p95 `0.896 m`; `5–8 m`: `n = 553`, median `0.402 m`, p95 `0.613 m`) | Pooled `n >= 300`, median `<= 0.5 m`, p95 `<= 1.0 m` |

## 3. Fault-Injection Gates (`F1`–`F4`, Diagnostic Only — NOT Acceptance)

Scored by:

```bash
python3 plans/evidence/b7/score_follow.py \
  evaluation/results/runs/tracking_3_people_20261130T015210Z \
  evaluation/results/runs/tracking_3_people_20261130T015704Z \
  evaluation/results/runs/tracking_3_people_20261130T020159Z \
  evaluation/results/runs/tracking_3_people_20261130T020658Z \
  --mode fault \
  --out plans/evidence/b7/p6_b7b/fault_scores.json
```

All four faults triggered around `51.7–52.8 s` while actively `FOLLOWING` and displaced `2.06 m` from the hold reference (prior to the `~71–73 s` tracking loss observed in full-length follow runs):

| Gate | Run | Precondition at Inject | Diagnostic Result | Limit |
|---|---|---|---|---|
| **F1** (`perception` killed) | `..T015210Z` | `52.64 s`, `FOLLOWING`, `2.065 m` from ref | `HOLD (loss_timeout)` in **`0.312 s`**, post-settle speed **`0.056 m/s`**, `OFFBOARD` `415/415`, `G0 PASS` (`rtf_median = 1.000`) — *diagnostic PASS* | `<= 0.5 s`, `<= 0.1 m/s`, `OFFBOARD` |
| **F2** (`motion_arbiter` killed) | `..T015704Z` | `51.70 s`, `FOLLOWING`, `2.057 m` from ref | `applied_xy` froze in **`0.072 s`**, `OFFBOARD` `417/417`, `G0 PASS` (`rtf_median = 1.000`) — *diagnostic PASS* | `<= 0.6 s`, `OFFBOARD` |
| **F3** (`bridge` killed, `clock_bridge` kept) | `..T020159Z` | `52.84 s`, `FOLLOWING`, `2.060 m` from ref | `HOLD (loss_timeout)` in **`0.312 s`**, post-settle speed **`0.034 m/s`**, `OFFBOARD` `415/415`, `G0 PASS` (`rtf_median = 1.000`) — *diagnostic PASS* | `<= 0.5 s`, `<= 0.1 m/s`, `OFFBOARD` |
| **F4** (`altitude_control` killed) | `..T020658Z` | `52.11 s`, `FOLLOWING`, `2.055 m` from ref | `AUTO_RTL` in **`1.012 s`**, landed & disarmed in `AUTO_RTL` at `63.96 s`, min actor distance **`4.654 m`** (`627` samples), `G0 PASS` (`rtf_median = 1.000`) — *diagnostic PASS* | `<= 8.0 s`, disarm in RTL, actor dist `>= 2.0 m` |

## 4. Next Step

Per `plans/evidence/b7/design.md` §9, B7b stops at **P6 FAIL**. Before drafting B7c, perform a read-only root-cause diagnosis on:
1. Target loss and non-reacquisition around `70–95 s` across baseline (`..T012610Z`), P5 shadow (`..T010256Z`), and P6 follow (`..T013054Z`..`T014108Z`).
2. Time-series comparison between PX4 EKF altitude and Gazebo ground-truth altitude (`M2 alt_pass`).
3. Horizontal speed / deceleration margin (`M2` `0.557 m/s`, `M3` `0.160 m/s`).
