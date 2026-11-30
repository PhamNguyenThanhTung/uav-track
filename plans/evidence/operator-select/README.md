# Operator target selection: SITL check (N = 1)

Run `tracking_3_people_20261130T131933Z` (gitignored), default `tracking_3_people_test` world, `TRACKING_STOP_SIM_TIME=110`, no follow.
At about sim 75 s `/tmp` helper clicked the centre of a raw detection that was not the active target:
`ros2 run uav_perception select_target --click 737.0 358.6` -> `enrolled person id 2` (exit 0), `click_check.json`.

`production_frames.csv` (scored against the scripted actor colours): person_a was the enrolled target from 34.6 s
until 73.6 s; from 75.0 s to the end of the run (110 s) every accepted frame is on person_b, the clicked person,
while tracker ids churned (2, 40, 21, 62, 74, 83, 84, 86) and the identity guard kept the same person. The `wrong_actor=1`
column is relative to the initially enrolled actor, so it is expected here.

Limits: one run; click only (id selection is unit-tested, not run in SITL); the CLI reports the first id it sees
after the request, which can differ from the final id; no UI, the click needs pixel coordinates; follow was off.
Unit tests: `test_target_identity.py` (8 new), `test_select_target_cli.py` (3).
