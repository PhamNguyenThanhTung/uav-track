# B7 P5: shadow runs (3), scored against design.md section 9

Code SHA for the runs: `3497bed` (`src/` clean, `design.md` unchanged since its lock commit).
Command (each run): `TRACKING_WORLD=b7_follow_test TRACKING_MODEL=custom_x500_gimbal_down_label
TRACKING_LABEL_SOURCE=segmentation TRACKING_STOP_SIM_TIME=262 TRACKING_FOLLOW=shadow
simulation/run_tracking_3_people_test.sh`. Run dirs are gitignored under
`evaluation/results/runs/`; scores are in `shadow_scores.json`, `nvidia-smi` before/after in `nvidia/`.
Scored by `plans/evidence/b7/score_follow.py ... --mode shadow` (window: sim time <= 262 s).

Runs: `tracking_3_people_20261130T001338Z`, `..T001851Z`, `..T002359Z`.

**Caveat on S1.** Actor A's truth is the scripted waypoint path (linear interpolation), because
Gazebo does not publish scripted-actor poses. Design section 8 requires real poses. The S1
numbers below are therefore "scripted-truth" and not a clean pass of the gate as written.

## Verdict per gate

| Gate | Result | Detail |
|---|---|---|
| G0 | PASS (RTF approximated) | 3/3 exit 0, landed and disarmed, stock failsafe asserted by the runner, `nvidia-smi` before/after recorded, same SHA. RTF is the mean (sim span / wall), 1.13–1.16, not the median |
| S1 | PASS with caveat | pooled n = 4982, median 0.493 m (limit 0.5), p95 0.918 m (limit 1.0); each run n >= 1459. Per-run medians 0.479, 0.473, 0.531. The margin on the median is 0.007 m and the truth is scripted, so this is not robust |
| S2 | PASS | (a) 17+ loss_timeout transitions per run, max latency 0.352 s (limit 0.4); (b) 0 stale FOLLOWING ticks; (c) 3000+ HOLD ticks, including the out-of-FOV segment |
| S3 | **FAIL** | geofence violations 0. Min-distance violations: 14, 19, 25 ticks (min distance 2.02, 2.03, 1.58 m vs 2.5 m) |
| S4 | PASS | 0 wrong, 0 unknown, 0 accepts with A absent, 3/3 |

## S3 failure analysis (not tuned, not rescored)

All violations occur in the first 1.3–1.7 s after the first engage (t = 36–42 s). A starts the
scenario 2.2 m from the UAV hold point, so the initial setpoint, which is the hold point, is
already closer than 2.5 m to `est_filtered`. The arbiter's min-distance rule only blocks new
desired points; it does not move an existing setpoint that is too close, and the setpoint then
retreats at the slew limit until it is 2.5 m away. After that no tick violates (no
`min_distance_block` rows are among the violations). There are no violations later in the runs.

This is a conflict between the scenario start (A 2.2 m from the hold point) and the strict reading
of S3, and in part a design gap: the design never states what happens when the target is
already inside `min_target_distance_m` at engage. Per design section 9, a failed gate stops
this step; the runs are not to be re-tuned and rescored. A new B step must decide between
(a) starting A at 4 m or more from the hold point and re-running P5, (b) redefining S3 to
exclude the first seconds after engage, or (c) making the arbiter retreat explicitly.

## Other observations

- FOLLOWING ticks per run: 1374, 1385, 1160. Median 5 smoothing and jump rejection did not wrongly reject A.
- Shadow mode left the UAV hovering at the hold point, so S2, S3 and S4 numbers come from the
  would-be setpoints only; follow-mode effects (M gates) are not tested here.
