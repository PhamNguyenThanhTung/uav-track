# T2D evaluation harness

**T2D PARTIAL — FIRST NONDETERMINISTIC LAYER IDENTIFIED**

The fixed startup contract removes enrollment-time drift. OFF-1/2/3 all enroll A at sim 40.000 s, stage transitions are within 20 ms, actor boundary poses match exactly, native replay mismatch is 0, and landing/disarm/cleanup pass.

The initial physical UAV condition still fails the predeclared 2 cm / 0.01 rad gate before tracking begins. At sim 39 s, pairwise UAV position differences are 2.88–11.04 cm and angular differences reach 0.0544 rad. The first observed nondeterministic layer is PX4/UAV initial condition. SHADOW and ON remain NOT RUN.

[Full diagnosis](../../../../evaluation/results/runs/t2d_reproducibility_20261118T184420Z/diagnosis.md) · [Gate summary](../../../../evaluation/results/runs/t2d_reproducibility_20261118T184420Z/reproducibility_summary.json) · [First divergence](../../../../evaluation/results/runs/t2d_reproducibility_20261118T184420Z/first_divergence.json) · [World poses](../../../../evaluation/results/runs/t2d_reproducibility_20261118T184420Z/actor_pose_comparison.csv)

The contract was written before scored repetitions. Provenance and launcher logs for each scored run are adjacent to this index. Calibration logs are under `calibration/` and excluded. Five focused tests pass. The only next task is canonical world-referenced UAV hold/readiness before the fixed enrollment epoch.
