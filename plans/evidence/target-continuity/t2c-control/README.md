# T2C matched runtime control

**CONTROL ALSO FAILS**

Matched configuration OFF and ON both fail short-return recovery. Native replay mismatches are 0 in each run. Safety is 0 wrong/unknown for trusted and provisional output. Both runs landed, disarmed and cleaned up successfully.

The input streams differ, including a 4.668 s difference in enrollment time and different F framing/raw IDs. The pair establishes that OFF can reproduce the failure; the causal contribution of provisional camera feedback remains unresolved.

[Diagnosis and stage metrics](../../../../evaluation/results/runs/t2c_control_20261118T175652Z/diagnosis.md) · [Summary](../../../../evaluation/results/runs/t2c_control_20261118T175652Z/matched_control_summary.json) · [Input comparison](../../../../evaluation/results/runs/t2c_control_20261118T175652Z/input_comparison.csv) · [First divergence](../../../../evaluation/results/runs/t2c_control_20261118T175652Z/first_divergence.json)

Local provenance JSON and launcher logs accompany this index. Source/build/config hashes matched before and after each run. Evaluation switch and pending/source-age instrumentation apply equally to both runs. The ReID hash was first observed after CONTROL and rechecked after CANDIDATE, as documented in the diagnosis.

Reproduce with a fresh evidence location after inspecting the two evaluation entry points. Existing captures and evidence are create-once. The comparison tool is `evaluation/analyze_matched_provisional.py`; launcher orchestration is `evaluation/run_matched_provisional.py`. Two focused parser/timeline tests passed.
