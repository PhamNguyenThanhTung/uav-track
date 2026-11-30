# B7 follow scenario (`simulation/worlds/b7_follow_test.sdf`)

The world is generated from `plans/evidence/b7/scenario_check.py` (single source for the
trajectories and the clearance prediction). Do not hand-edit the SDF; change the script and
regenerate:

```bash
python3 plans/evidence/b7/scenario_check.py --write-world simulation/worlds/b7_follow_test.sdf
```

Coordinates are Gazebo ENU metres. The UAV spawns at ENU (0, −2); the hold reference is NED
(0, 0) = ENU (0, −2). Actor z = 1.0, same convention as the existing worlds. Run with
`TRACKING_STOP_SIM_TIME=262`.

## Trajectories (waypoint times in sim seconds)

| Actor | Role | Path |
|---|---|---|
| `person_a` (target) | enrolled target | 0–40 s stand at (0, 1.8) (3.8 m from UAV); 40–75 walk north to (0, 10) (~0.23 m/s); 75–95 stop; 95–120 east to (6, 10) (0.24 m/s); 120–132 stop; 132–166 back to (0, 2) (~0.29 m/s); 166–185 stop; 185–192 **fast** east to (14, 2) (2.0 m/s, leaves the FOV); 192–199 stop out of view; 199–247 back to (0, 2) (~0.29 m/s); 247–262 stop (densified waypoints on 0.5–2.5 s steps to bound Catmull-Rom corner overshoot) |
| `person_b` | distractor | stands at (−6, 9) until 70 s; 70–100 s east to (6, 9) (crossing 1: passes A standing at (0, 10)); 100–135 s to (−3, 11) (crossing 2: passes A walking east); then stands |
| `person_c` | distractor | stands at (7, 3) until 140 s; 140–176 s to (−1, 9), crossing A's return path behind A; then stands |

A's true Catmull-Rom (`tension=0.25`) spline speed is ≤ 0.362 m/s (peak at 164.86 s) on every
follow/stationary section (target ≤ 0.38 m/s, design D9 limit 0.4 m/s). The only exception is
the deliberate fast out-of-FOV segment (185–192 s, spline peak 2.464 m/s). A starts 3.80 m from
the UAV (> 2.5 m `min_target_distance_m`, preventing S3 engage violations) and reaches 14.61 m
from the hold reference (design target about 12 m or more); the UAV stops at the 8 m geofence.

The three actors use the costumes `person_a/b/c` from `model://tracking_3_people_test`, which
have clearly different colors. Segmentation labels are injected by the runner when
`TRACKING_LABEL_SOURCE=segmentation` (actors are named `person_a/b/c`).

## Predicted UAV path and clearance

`scenario_check.py` evaluates all three actors on their Catmull-Rom (`tension=0.25`) spline
and predicts the UAV path with the design §4.3 / `arbiter_core._control` D4 law in simplified
kinematic form (perfect estimate within `max_estimate_range_m = 8.0` m and
`yaw_valid` `[−2.09, −1.03]` rad, `yaw_eq` clamped to `[−1.99, −1.13]` rad at NED heading
`1.6733` rad, 0.5 m/s slew, 8 m geofence, 2.5 m minimum target distance, 0.5 m deadband,
following A from 30 s). This is a planning aid, not evidence.

| Quantity | Predicted |
|---|---|
| Min UAV distance to B | 3.41 m (at 84.3 s) |
| Min UAV distance to C | 4.04 m (at 148.5 s) |
| Min UAV distance to A | 3.50 m (3.80 m at start; 3.50 m min while following) |
| Closest approach B to A | 0.41 m (crossing 2, 111.9 s) |
| Closest approach C to A | 2.04 m (154.4 s) |
| Max A spline speed outside 185–192 s | 0.3624 m/s (at 164.86 s; ≤ 0.38 m/s, D9 ≤ 0.4 m/s) |
| A max distance from reference | 14.61 m |
| UAV max distance from reference | 7.98 m |

B and C stay ≥ 3.0 m from the predicted UAV path (design requirement). No actor passes over
the UAV.

## RTL clearance (F4)

RTL from a displaced point flies back to home (the reference ENU `(0, −2)`).
`scenario_check.rtl_f4_clearance()` checks the minimum Euclidean distance from the straight
line segment `UAV(t) → home` to the Catmull-Rom (`tension=0.25`) spline positions of A, B,
and C at each time `t`.

| Quantity | Predicted |
|---|---|
| Safe F4 inject window (`FOLLOWING`, disp ≥ 2.0 m, line clearance ≥ 3.0 m) | **51.5–160.6 s** |
| Min line clearance in safe window | **3.41 m** (to `person_b` at 84.3 s) |
| Min line clearance across all displaced points (disp ≥ 2.0 m) | **3.41 m** (to `person_b` at 84.3 s) |

Any F4 inject time inside **51.5–160.6 s** satisfies both displacement ≥ 2.0 m and straight-line
RTL clearance ≥ 3.0 m to all actors on their spline paths.

## Ground truth

- **UAV:** Gazebo model pose from `actor_pose_trace.log` (runner already records
  `pose/info`); ENU to NED as in P0 (N = y + 2, E = x). `score_follow.parse_pose_trace`
  reads it.
- **Actors: open gap.** In the P4 dry run Gazebo did not publish scripted-actor poses on
  `pose/info`, `dynamic_pose/info`, `scene/info` or the `state` topic. Until a real source
  exists, `score_follow.py` uses `scenario_check.pos(name, t)`, which now evaluates the
  Catmull-Rom (`tension=0.25`) spline from `scenario_check.py` (matching Gazebo's scripted
  spline trajectory within < 1 mm, rather than the linear chord). design.md section 8 still
  requires real observed poses for S1/M6, so the S1/M6 verdict must be labelled scripted-truth
  unless a real pose source is used.

## Runner variables for B7

```bash
TRACKING_WORLD=b7_follow_test TRACKING_MODEL=custom_x500_gimbal_down_label \
TRACKING_LABEL_SOURCE=segmentation TRACKING_STOP_SIM_TIME=262 \
TRACKING_FOLLOW=off|shadow|on simulation/run_tracking_3_people_test.sh
```

`TRACKING_MODEL=custom_x500_gimbal_down_label` is required: the default model has no
segmentation camera, so the observer sees 0 frames. `TRACKING_FOLLOW` other than `off`
disables the observer's built-in yaw/altitude test commands. For the baseline `off` run set
`TRACKING_SCRIPTED_MOTION=false` too. The observer's built-in commands would otherwise
change the gimbal yaw at 62 s and the altitude at 140 s.

## P4 dry run (TRACKING_FOLLOW=off, does not count toward gates)

Run `tracking_3_people_20261129T165400Z` (gitignored): exit 0, landed and disarmed,
6719 frames observed, A selected, no wrong-actor events, no scripted motion. A first dry run
with the default model observed 0 frames (no segmentation camera); a world with
`tension="0.0"`/`loop=false` made the Gazebo server hang and was replaced.
