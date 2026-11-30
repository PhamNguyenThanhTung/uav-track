# RC stick override drill (SITL, N = 1)

Command: `TRACKING_RC_OVERRIDE_DRILL=true TRACKING_RC_DRILL_DELAY_S=40 TRACKING_FOLLOW=on TRACKING_WORLD=b7_follow_test TRACKING_MODEL=custom_x500_gimbal_down_label TRACKING_LABEL_SOURCE=segmentation TRACKING_STOP_SIM_TIME=120 simulation/run_tracking_3_people_test.sh`
Run `tracking_3_people_20261130T130900Z` (gitignored), repo SHA `bee8251` plus the uncommitted drill.

Result: with `COM_RC_OVERRIDE=3` (set by the drill; the runner's default stays PX4's 1) a MAVLink
`MANUAL_CONTROL` roll stick (80 %, ramped over 0.5 s after 1.5 s of neutral) moved PX4 from
Offboard (14) to Position (2) in **0.061 s** while the arbiter was FOLLOWING; the mode stayed
POSCTL after release. Timeline: `nav_state_timeline.txt`; report: `rc_override_drill.json`.

Findings and limits:
- With the PX4 default `COM_RC_OVERRIDE=1` Offboard is **not** overridable. Real vehicles must set bit 1 (2 or 3) and the pilot must test it. The runner does not set it outside the drill.
- PX4 detects stick *movement*: a first sample already deflected (a step from no source) did not trigger the override until the stick was released (earlier attempt, same run setup).
- This is MAVLink `MANUAL_CONTROL`, not a real RC receiver, and the RC-loss path after the stick stream stopped entered Hold (nav 4) before the drill's land command.
- **Offboard-loss disable (commit `1638c98`), second run `tracking_3_people_20261130T131320Z`, N = 1:** takeover again took 0.060 s; the arbiter logged "PX4 left Offboard (nav_state=2): follow disabled" and went FOLLOWING -> DISABLED (`left_offboard`) at sim 79.2 s, and stayed DISABLED until the runner's own cleanup. The files in this directory are from this second run (the first run's report is replaced; its result was the same takeover, with the arbiter still running).
- Unit-tested: enable refused without vehicle status or outside Offboard; leaving Offboard disables; returning to Offboard does not re-enable.
- Not tested: the pilot returning to Offboard and re-enabling follow by hand in SITL.
