# Provisional OFF / SHADOW feedback isolation

**RUNTIME NONDETERMINISM BLOCKS ATTRIBUTION**

OFF and SHADOW use the same build, runtime code/config/model hashes and Gazebo seed 0, but enrollment differs by 4.568 sim seconds. At the first common-time pair, command yaw differs by 0.579 rad and A's center by about 325 px.

SHADOW has 431 eligible records, including 34 yaw records, with 0 wrong/unknown. None is routed to the gimbal. All 10,687 predicate state-hash checks over both runs match, and both native replay mismatch counts are 0. Landing/disarm and owned-process cleanup pass.

ON is NOT RUN according to the requested stop gate. Three evaluation modes are implemented, with ON using the existing production predicate unchanged. Only evaluation routing, observation instrumentation, tests and optional simulator-seed forwarding were changed in this task.

[Full diagnosis and metrics](../../../../evaluation/results/runs/t2c_shadow_feedback_20261118T181529Z/feedback_diagnosis.md) · [OFF](../../../../evaluation/results/runs/t2c_shadow_feedback_20261118T181529Z/off_summary.json) · [SHADOW](../../../../evaluation/results/runs/t2c_shadow_feedback_20261118T181529Z/shadow_summary.json) · [ON stop record](../../../../evaluation/results/runs/t2c_shadow_feedback_20261118T181529Z/on_summary.json)

The earlier seedless exploratory run was interrupted with verified landing/disarm/cleanup and excluded. Four focused tests pass, including the actual node consumer under SHADOW routing.
