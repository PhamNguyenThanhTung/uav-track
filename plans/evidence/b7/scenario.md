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
| `person_a` (target) | enrolled target | 0–40 s stand at (0, 0.2); 40–75 walk north to (0, 10) (0.28 m/s); 75–95 stop; 95–120 east to (6, 10) (0.24 m/s); 120–135 stop; 135–165 back to (0, 2) (0.35 m/s); 165–185 stop; 185–192 **fast** east to (14, 2) (2.0 m/s, leaves the FOV); 192–202 stop out of view; 202–242 back to (0, 2) (0.35 m/s); 242–262 stop |
| `person_b` | distractor | stands at (−6, 9) until 70 s; 70–100 s east to (6, 9) (crossing 1: passes A standing at (0, 10)); 100–135 s to (−3, 11) (crossing 2: passes A walking east); then stands |
| `person_c` | distractor | stands at (7, 3) until 140 s; 140–176 s to (−1, 9), crossing A's return path behind A; then stands |

A speed is ≤ 0.35 m/s on every follow section (design D9 limit 0.4 m/s). The only exception
is the deliberate fast out-of-FOV segment (185–192 s). A reaches 14.6 m from the hold
reference (design target about 12 m or more); the UAV is expected to stop at the 8 m geofence.

The three actors use the costumes `person_a/b/c` from `model://tracking_3_people_test`, which
have clearly different colors. Segmentation labels are injected by the runner when
`TRACKING_LABEL_SOURCE=segmentation` (actors are named `person_a/b/c`).

## Predicted UAV path and clearance

`scenario_check.py` predicts the UAV path with the design §4.3 law in simplified kinematic
form (perfect estimate, 0.5 m/s slew, 8 m geofence, 2.5 m minimum target distance, 0.5 m
deadband, following A from 30 s while A is within 9 m). This is a planning aid, not evidence.

| Quantity | Predicted |
|---|---|
| Min UAV distance to B | 3.45 m (at 85 s) |
| Min UAV distance to C | 4.19 m (at 147 s) |
| Min UAV distance to A (after following starts) | 4.0 m standoff (2.2 m only at start, before follow) |
| Closest approach B to A | 0.45 m (crossing 2, 109.8 s) |
| Closest approach C to A | 1.71 m (153.3 s) |
| UAV max distance from reference | 7.98 m |

B and C stay ≥ 3.0 m from the predicted UAV path (design requirement). No actor passes over
the UAV.

## RTL clearance (F4)

RTL from a displaced point flies back to home (the reference). The predicted UAV path is
within 8 m of home and stays clear of B and C (≥ 3.45 m) by construction. The straight line
from the UAV to home is not separately simulated. F4 injects while the UAV is ≥ 2 m from the
reference; the inject time must be chosen by the P6 runner so that no actor is within 3.0 m
of that straight line. If that cannot be guaranteed, record it in the F4 report. This item is
open until P6.

## Ground truth

- **UAV:** Gazebo model pose from `actor_pose_trace.log` (runner already records
  `pose/info`); ENU to NED as in P0 (N = y + 2, E = x). `score_follow.parse_pose_trace`
  reads it.
- **Actors: open gap.** In the P4 dry run Gazebo did not publish scripted-actor poses on
  `pose/info`, `dynamic_pose/info`, `scene/info` or the `state` topic. Until a real source
  exists, `score_follow.py` uses the scripted waypoints from `scenario_check.py`, linearly
  interpolated at sim time ("scripted truth"). This is not the spline's real pose and can
  differ near waypoint corners. design.md section 8 requires real poses for S1/M6, so the
  S1/M6 verdict must be labelled scripted-truth, or a real source found before P5.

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
