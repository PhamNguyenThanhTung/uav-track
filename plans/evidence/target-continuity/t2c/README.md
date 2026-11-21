# T2C production provisional continuation

**T2C FAIL — runtime short-return recovery gate unmet.**

Implementation and offline parity pass. The fresh SITL run with active gimbal has zero native accepts after the short return at 179.636 s. The same runtime observations replay identically through the unmodified native guard. This proves read-only output semantics on those inputs, while the effect of gimbal feedback on the incoming images and short recovery remains unresolved. The implemented patch remains a review candidate.

## Production changes

- New `src/uav_perception/uav_perception/target_output.py` provides immutable camera `TargetOutput`. The predicate reads the current frame's native decision and observations. It never invokes a guard update or acceptance method.
- `perception_node.py` captures native state before update, checks source age again immediately before camera output, and uses the additional bbox for gimbal control. Standard detection output remains native. A local result is recomputed every frame, so an absent/stale frame cannot reuse a previous provisional bbox.
- Guard debug JSON identifies trusted/provisional/none, source stamp, ID, eligibility, gimbal enablement and command. Native reason remains in `guard.reason`. No per-frame normal log was added.
- `observe_botsort_sim.py` classifies camera output from the same image masks used for native output.
- The simulation launcher accepts `TRACKING_GIMBAL_TRACKING` for this verification. Existing ripgrep checks use grep because ripgrep is unavailable on the host.
- Tests and replay/verification adapters are in evaluation and the perception test directory. Package README documents consumer semantics.

Native `target_identity.py` retains SHA-256 `96971aea7eca9a528b3af9fca05ea8d6fd6615970997712abfce583c133f786c`. Pre-existing working-tree changes were retained. No tracker, ReID, thresholds, pending counts, control source or flight behavior configuration was changed in this task.

## Eligibility and state proof

The native reason must be `no_candidate_passes_gates` in TRACKING/UNCERTAIN. The current source frame and same-ID observation must be fresh, crop clean/non-truncated/non-ambiguous, auxiliary above its existing continuation threshold, motion valid and within a finite limit. Appearance is scored and below the existing 0.76 minimum. Existing overlap must be clear and no other candidate may supply viable identity/motion evidence.

The result is camera/gimbal-only. Flight and trusted detection consumers continue to use native output. Watchdog, coasting timeout, `last_seen`, native state machine, pending, overlap, gallery, anchors and history receive no additional writes. Native acceptance always takes priority.

Production replay compares each output proposal to O1 and hashes 47 native fields before/after the read. All 20,508 state comparisons over four schedules match. T0 remains native yaw 56/117, camera yaw 88/117, native LOST 67.268 s, native short return 18, and event 3682 appearance 0.8253338932991028. Camera total is 1,362 with 217 provisional outputs and zero wrong/unknown. Crossing is 80 native +20 provisional; occlusion 125 +24; short return 18 +5.

[Offline matrix](../../../../evaluation/results/runs/tracking_3_people_20261118T014217Z/t2c_offline/output_only_matrix.csv) · [State parity](../../../../evaluation/results/runs/tracking_3_people_20261118T014217Z/t2c_offline/state_parity.csv)

## Verification

- `colcon build --packages-select uav_perception uav_control` passed.
- Requested pytest scope passed in the existing YOLO26 virtualenv with **273 passed, 4 skipped, 38 subtests passed**. System Python initially failed collection because torch/ultralytics were absent, retained in `pytest.log`.
- `colcon test --packages-select uav_control` and `colcon test-result --verbose` passed, 27 tests, 0 errors/failures, 2 skipped.
- `git diff --check` and launcher syntax passed.
- Tests cover native priority, same-ID dip, read-only repeated output with full manager snapshot equality, new/stale observations, explicit motion/crop gates, overlap, competitors, empty next frame and native watchdog LOST without extending `last_seen`. The existing gimbal test now checks the requested extra camera command while preserving all native-output/timer assertions.

## SITL

Command used the T0 world, lateral trajectory and guard debug, with active gimbal.

```bash
TRACKING_GUARD_DEBUG=true TRACKING_LATERAL=true \
TRACKING_WORLD=target_reacquisition_test TRACKING_GIMBAL_TRACKING=true \
bash simulation/run_tracking_3_people_test.sh
```

| Stage | Frames | Trusted | Provisional | Camera total |
|---|---:|---:|---:|---:|
| Static | 355 | 170 | 73 | 243 |
| Yaw | 120 | 75 | 29 | 104 |
| Crossing | 402 | 61 | 22 | 83 |
| Occlusion | 524 | 53 | 19 | 72 |
| Repeated crossing | 1590 | 278 | 66 | 344 |
| Short exit/re-entry, full F | 693 | 24 | 10 | 34 |
| Long exit/re-entry, full G | 1313 | 46 | 11 | 57 |
| Whole capture including warmup | 5374 | 905 | 297 | 1202 |

All trusted and provisional outputs carry actor A according to the image classifier. Zero wrong/unknown for each. The runtime native replay has zero state/output diagnostic mismatches. Provisional changes the gimbal command on 168 frames, including 20 yaw frames. Source stamps match the current camera frame; camera output is absent on watchdog events.

Short return is visible continuously from 179.636 s but obtains 0 native/provisional output before F ends. Long return from 220.9 s obtains 46 trusted +11 provisional. Therefore new-camera runtime short recovery is still an unmet acceptance gate. It would require a matched control capture to attribute camera feedback, and this task does not claim that runtime recovery passed.

Landing/disarm confirmed with land-command exit 0, landed=true, arming_state=1 and NED z=-0.01753 m. Observer and launcher exit 0. All recorded process IDs were absent after cleanup.

[Runtime verification](../../../../evaluation/results/runs/tracking_3_people_20261118T174738Z/provisional_verification.json) · [Runtime output metrics](../../../../evaluation/results/runs/tracking_3_people_20261118T174738Z/output_metrics.json) · [Cleanup](../../../../evaluation/results/runs/tracking_3_people_20261118T174738Z/cleanup_status.txt)

Offline implementation is verified. Runtime short-return behavior remains the blocking acceptance issue.

**T2C FAIL**
