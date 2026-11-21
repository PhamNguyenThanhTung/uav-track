# T2A — explain local yaw abstentions without changing policy

## Goal and boundary

Explain the executed guard decision for every one of the **61 fresh-A yaw abstentions** in the existing T0 capture. Deliver offline evidence only. This is the diagnostic prerequisite to a possible later T2 policy experiment, not T2 policy acceptance or a repair of T1.

Read-only input root: `evaluation/results/runs/tracking_3_people_20261118T014217Z` (below: `CAPTURE`). Canonical sprint context: `plans/target-continuity-sprint-spec.md`, section 5/T2. Review `plans/evidence/target-continuity/t0/t0_baseline_report.md` and `plans/evidence/target-continuity/t1/t1_attribution_report.md`, but resolve disagreements against the actual trace and source.

No edits to production sources, guard policy, thresholds, tracker, observer, T1 analyzer/tests, simulation, existing trace/snapshot/replay/T1 artifacts, or historical reports. No SITL, tracker rerun, recapture, policy ablation, threshold sweep, candidate rule, or claims of improved acceptance. Preserve all existing user changes. A small reproducible evidence-local script and its assert-based checks are permitted only within the owned evidence directory.

## Grounded starting state

- Branch `codex/verified-uavtrack-2026-11-17`, HEAD `c11deb18c843261c0e0606e8a1026e5aacd4a8b3`; working tree already contains perception, guard tests, simulation, docs and T1 evaluation changes. Recheck before work; do not clean or overwrite them.
- Current `src/uav_perception/uav_perception/target_identity.py` and `CAPTURE/target_identity_snapshot.py` are byte-identical at planning time. Use the capture snapshot as the baseline policy; record any later discrepancy rather than silently using another policy. `evaluation/replay_target_reacquisition.py:load_manager` sets `coasting_timeout_sec=2.5`, unlike the constructor default of 1.5. Match the recorded run, including this parameter.
- Trace: 5,127 camera events, initial `SEARCHING`, source time 37.400–236.000 s. Yaw stage is exactly `B_gimbal_yaw_motion`: events **722–838**, 62.000–65.968 s, 117 rows, 56 accepted A, 61 no-output rows. Each of the 61 has exactly one fresh observation labeled `person_a`, raw ID `1`.
- Native reasons on the 61: **37** `no_candidate_passes_gates`, **17** `reacquisition_gates`, **5** `pending_two_frame_confirmation`, **2** `pending_reacquisition_confirmation`. T1 outcomes are 32 appearance / 1 motion / 7 pending / 21 multiple-or-unresolved; these are comparison labels, not the T2A ground truth or proof of causation.
- Inspect all three preserved T1 outputs: `continuity_analysis_v2`, `continuity_analysis_duration_corrected`, and `continuity_analysis_duration_corrected_rerun`. Their yaw counts agree at planning time. The T1 report retains a failed historical review and duration issues; do not change its verdict or inherit its aggregate duration/gate claims without checking actual outputs.

## Evidence contract

### Read and replay the original sequence

Read `guard_trace.jsonl` in ingest order, assigning the existing 1-based `event_index`; retain exact `stamp_ns`, source timestamp, stage and source line. Validate nested shapes used by this analysis before publishing output. A duplicate/missing/ambiguous join is a reported discrepancy, never a guessed match. Join the unique fresh A observation to a guard candidate by normalized raw ID; keep all other candidates for selection/competition checks. Observer actor labels stay evaluation-only and must be stripped before calling the guard, as in the existing replay helper. Use `accepted_actor` on the recorded output bbox for safety, and report disagreements with raw-ID labels, including unknown versus known.

Run the unmodified snapshot from enrollment through **all 5,127 original events**, with the existing observation/GMC/image-size inputs and runtime parameters. Full history is necessary even though published detailed rows focus on yaw and its lead-in. Independently compare replay status, tracker ID, output presence, bbox (`np.allclose`, existing helper semantics), native reason, and recorded candidate diagnostics. Require source timestamps/IDs exact; document numerical comparison tolerances for floating diagnostics. Inspect replay-only internal state immediately before/after calls, with copies so later mutation cannot rewrite evidence. Observation-only instrumentation must not alter a predicate, input, state write, or update order. A parity failure blocks reconstructed-state conclusions; retain the discrepancy evidence.

### Explain the branch actually executed

For each yaw row retain recorded reason and before/after status, tracker ID, last accepted time, overlap latch, target candidate measurement and scored appearance/auxiliary/crop/motion diagnostics. Distinguish:

1. Continuation viability and selection, including overlap/candidate competition and the two-frame confirmation after `UNCERTAIN`, even when the raw ID is unchanged.
2. Recovery entered directly after `LOST`, versus the `not viable` fallback after at least 0.5 s since last acceptance. `_evaluate_reacquisition` uses `require_spatial=True` only on the latter path; it can run while the recorded before-status is not `LOST`. Account for timeout transitions and `_abstain` changing status during the call. Do not infer branch solely from before-status or native reason.
3. Recovery eligibility (clean, non-ambiguous, feature, confidence, auxiliary anchor-dependent gate, optional spatial residual), ranking/margin, appearance minimum, stable confirmation, and hold/reset. Motion hard gates such as `vertical_path` are distinct from the recovery spatial `error <= limit` test.

Emit applicable predicate results as `pass`, `fail`, `unknown`, or `not_applicable`, with field/state provenance and failed-predicate sets. Keep simultaneous failures; do not force a single root cause or count overlapping diagnostics as exclusive outcomes. Explain which executed branch emitted the no-output decision. Any independent calculation for an unexecuted branch is explicitly diagnostic and cannot replace this explanation.

### Trace geometry, references and confirmation before yaw

Start state reconstruction at enrollment. Publish a compact lead-in timeline beginning at the relevant last history/reference refresh before yaw (extend further back if needed to locate it), through yaw end. Identify each history append/reset, appearance-reference append/eviction, acceptance without refresh, and confirmation start/increment/hold/reset that explains the 61 rows; include timestamped source links. Do not assume history and appearance update together.

- `guard.before.history` is logged **before the current GMC transform**. Label it separately from transformed history used in `_motion_consistent`/`_accept`; `camera_warp` maps previous image coordinates to current image coordinates. Report measured and transformed boxes/heights/centers in pixels, source age in seconds, current affine and relevant cumulative transform. Apply the snapshot's float32 corner/min/max arithmetic. Avoid attributing accumulated camera motion to physical target motion.
- `_accept` geometry trust uses `abs(top_step-bottom_step) <= 0.02*previous_height + 2*min(abs(top_step),abs(bottom_step))`. It gates history append and appearance refresh, not acceptance itself. Calculate it for executed accepts and identify every other appearance-refresh prerequisite (`update_reference`, clean crop, feature, stable ID, confidence, motion confidence, appearance confidence). If calculated for an abstaining row, label it an unexecuted diagnostic.
- `reference_count` saturates at eight and cannot prove no reference update. Rolling reference vectors, auxiliary anchor, recovery warmup and pending counters/times are not logged. Reconstruct them only from a parity-verified full replay, identify which stored reference supplies the appearance maximum, and compare anchor versus rolling similarities. Associate reference members with insertion provenance where deterministically available; acknowledge ties. Never infer append/no-append solely from count.
- Separate two-frame continuation confirmation from configured three-frame recovery confirmation. For every pending yaw row identify its sequence, preceding counted/held evidence, reset/stability predicates, and subsequent acceptance or reset. For the 17 `reacquisition_gates` rows report the actual recovery gate failures plus any hold/reset; do not call all 17 motion failures.

### Unknowns and inference

Every field is tagged recorded, reconstructed, independently calculated, or unavailable. Missing/unlogged is `unknown`, not false/zero/pass. `not_evaluated`, default `-1` scores, `extent_ratio=null` after an earlier motion return, and nonfinite values are not evidence that a later predicate failed. Preserve nonfinite meaning using a flag/reason and JSON `null`, with strict JSON output. If motion evaluation returns early, later independent extent checks must be labeled unexecuted. Use exact float values from trace/replay for decisions, not the rounded T1 CSV.

The final account must distinguish **executed rejection mechanism**, **state/history provenance**, and **upstream physical hypothesis**. A measured-vs-GMC geometry difference or stale reference coinciding with rejection does not prove why ReID degraded, that GMC is faulty, or that refreshing geometry would safely restore acceptance. No counterfactual acceptance/safety claim without an authorized later policy experiment. If evidence cannot resolve a causal question, state the missing observation or experiment; an explicit justified limit is valid evidence, a guessed cause is not.

## Single workstream, ownership and dependencies

One bounded offline worker owns the new output directory `evaluation/results/runs/tracking_3_people_20261118T014217Z/t2a/` and the new evidence directory `plans/evidence/target-continuity/t2a/`; never overwrite an existing delivery. No useful parallel split: explanations depend on one parity-verified state sequence. Coordinator owns this spec and acceptance; worker must not dispatch more agents.

| Step | Depends on | Owned output | Required result |
|---|---|---|---|
| A: establish inputs/parity | none | `plans/evidence/target-continuity/t2a/diagnose_yaw.py`, `verification.json` | Reproducible evidence-local runner/self-checks; input paths, command/cwd/exit, baseline parameters, source equality and full replay parity/discrepancies |
| B: reconstruct and reconcile | A parity PASS | `evaluation/results/runs/tracking_3_people_20261118T014217Z/t2a/yaw_abstain_frames.csv`, `yaw_clusters.json` | Exactly 61 keyed abstention rows; compact pre-yaw/history/reference/pending provenance with recorded/reconstructed/diagnostic distinctions. Cluster JSON covers each contiguous abstain run and labels any pre/post-yaw context rows separately. |
| C: assess evidence | B | `evaluation/results/runs/tracking_3_people_20261118T014217Z/t2a/yaw_diagnosis.md`, evidence-local `README.md` | Gate evidence counts and T1 outcome comparison, all-61 explanation coverage, cluster links, supported findings and unknowns; no policy recommendation presented as validated. |

`verification.json` is completed after B/C. If replay parity fails, retain A and a concise blocked report; do not produce a misleading successful reconstruction. Keep commands/results in these files instead of adding infrastructure, full source copies, hash manifests, or duplicate trace dumps. The three required diagnostic artifacts use the exact filenames `yaw_abstain_frames.csv`, `yaw_clusters.json`, and `yaw_diagnosis.md` under the existing run directory's new `t2a/` subdirectory. The light evidence directory links to them and records the reproducible command and verification outcome.

## Acceptance checks

- [ ] Read-only scope: only the owned evidence directory added; original source/config/data/T1 artifacts and unrelated working-tree changes preserved. No SITL or policy mutation. Record exact offline command and exit code using `../software/venvs/yolo26/bin/python` or a proven compatible environment.
- [ ] Replay all 5,127 rows: zero status/ID/presence/bbox/native-reason mismatches; check joined candidate diagnostics and logged history/reference/anchor state against reconstruction where logged. Whole trace remains 1,145 accepted A, 0 wrong/unknown according to recorded output actor; yaw remains 56/117. Do not use a replay tool's exit code as the only parity evidence.
- [ ] Exact yaw event set 722–838, 117 rows; exact abstention subset 61, one unique fresh A measurement each. CSV joins round-trip to source index/stamp/stage and have no duplicate/missing keys. Native reason totals reconcile 37+17+5+2=61. Every abstention has branch, complete applicable failure/pending explanation, source evidence and confidence/unknown limits. T1 disagreements are explicit, not silently relabeled.
- [ ] Regression spot checks: event 722/62.000 s has appearance about 0.731 plus `vertical_path`; 723/62.036 s has appearance about 0.784 plus `vertical_path`; 724/62.068 s enters two-frame confirmation despite unchanged ID `1`. These are distinct mechanisms, and neither of the first two has motion residual above its limit. Inspect at least one recovery-gate row, one three-frame recovery pending sequence, one accepted-without-refresh row, and a pre-yaw refresh/geometry transition.
- [ ] Evidence self-checks assert counts/keys/parity, absent/unscored data remains unknown, nonfinite output is strict JSON, and overlapping gate failures do not become single-cause claims. Final report separates actual branch causation from independent diagnostics and unproved GMC/reference hypotheses. No global refresh conclusion from saturated reference counts; no conflation of two confirmation mechanisms.

## Blockers and limits

No blocker to local diagnostic work is currently known. The three historical October captures remain unavailable; historical yaw floors and any generalized policy/safety claim stay BLOCKED/out of scope. Missing replay parity, missing runtime parameters, or absent data required for a specific claim are concrete blockers to that claim; record them and do not expand into recapture or production instrumentation. The existing T1 verdict is not reopened by this evidence-only task.
