# B6 Holdout Lockfile (P3)

Ngày khoá: 2026-11-25 (trước khi chạy P4).

## 1. Code commit & SHA256 (không đổi từ lúc này)

- Git commit trước lock: `d638738ca46c308d79e78d5c4c9f222626c4ca3d`
- `src/uav_perception/uav_perception/target_identity.py`: `a0b0e4b76ee5b213a0e569f79f79bc8931b4545edcff5378c3e19cfd6d882fb9`
- `src/uav_perception/uav_perception/tracking.py`: `bb4ff93fa65fd00fdfdd35b4639ea0c27cb442ef91667b91df8e734bcaa142c2`
- `src/uav_perception/config/botsort.yaml`: `0938f0345795f058613f9aa692e59b7bd94b4a29cbbcce718cc88d54b1d73c43`

## 2. Model weights

- `/home/tung/.cache/ultralytics/yolo26n.pt`: `9b09cc8bf347f0fc8a5f7657480587f25db09b34bf33b0652110fb03a8ad4fef`
- `/home/tung/.cache/uav_perception/yolo26n-reid.onnx`: `8529c383197ae4c468eda535d1b165f8b4162cf17bf5fbcff49c7cb6455bc0bb`

## 3. World, model và texture holdout

- `simulation/worlds/b6_holdout_test.sdf`: `9b3a33b4ade9fb1ae89b1d3197e1de229dec47de344b63cdd3c4df2fc00e802c`
- `simulation/models/custom_x500_gimbal_down_label/model.config`: `39f1fe5298fdd4c4baeeab43a237200f985d28e51f964d9f806103cd6376ac4c`
- `simulation/models/custom_x500_gimbal_down_label/model.sdf`: `43ac16706120e347ba609e70cd161ab80ce2cf957667e6f0314f49773a300318`
- `simulation/models/b6_holdout_people/meshes/person_a.dae`: `8a8ea8afac75643a3fa4f00d5bd0143d5e223597f9dc66a2b917156ef79f470f`
- `simulation/models/b6_holdout_people/meshes/person_b.dae`: `cefa8785bc632b2e7ae42c8060f71e06dd466cb9eecb13419c52f0e64816aedc`
- `simulation/models/b6_holdout_people/meshes/person_c.dae`: `71fd8ff48990ece25ee6d1874446b29edc4e0e810a0e371803c2fa439095eaa5`
- `simulation/models/b6_holdout_people/materials/textures/person_a.png`: `14a4a64d874b2e64499690c1d5cedd6567ad963feeb93b7c212b0ba03455f70c`
- `simulation/models/b6_holdout_people/materials/textures/person_b.png`: `27d8c4773d72a9786ccb8b5316e7e94a91c45d15db9184ec24dab685d90ed31f`
- `simulation/models/b6_holdout_people/materials/textures/person_c.png`: `3d87799178f8b691c14a9d4b383cffa78903df38b455c1781001b178137da8bd`

## 4. Script chấm, runner và baseline snapshot

- `plans/evidence/target-continuity/b6/score_holdout.py`: `b23b3859e718ce232709aecb288a92341f8f26bc9b14234f525365979890540e`
- `evaluation/observe_botsort_sim.py`: `06e491505a8890ef61a06abc55f13c8053fb24ca47ffdda041231450e6a370d6`
- `simulation/run_tracking_3_people_test.sh`: `7d84de8b32dd399cf4d0035191dbaf069e6b27322fc7e29e49dd9e219008d08c`
- `evaluation/run_matched_provisional.py`: `2e4373c85985b859583324625bd3446380e615be29029a7b09e273f1ce24c566`
- `evaluation/results/runs/tracking_3_people_20261118T175652Z/target_identity_snapshot.py`: `96971aea7eca9a528b3af9fca05ea8d6fd6615970997712abfce583c133f786c`

## 5. Số run và lệnh chạy chính xác (P4)

Chạy **3 run full** (`N = 1, 2, 3`) độc lập với cùng cấu hình:

```bash
TRACKING_WORLD=b6_holdout_test TRACKING_MODEL=custom_x500_gimbal_down_label \
  TRACKING_LABEL_SOURCE=segmentation \
  python evaluation/run_matched_provisional.py --modes OFF --evidence plans/evidence/target-continuity/b6/p4/run<N>
```

Lệnh chấm từng run:

```bash
python3 plans/evidence/target-continuity/b6/score_holdout.py "$PWD" <RUN_DIR> \
  --locked plans/evidence/target-continuity/b6/locked.md \
  --out plans/evidence/target-continuity/b6/p4/run<N>/score.json
```

## 6. Baseline cùng input (guard-only replay)

- Replay `guard_trace.jsonl` của từng run holdout qua `evaluation/results/runs/tracking_3_people_20261118T175652Z/target_identity_snapshot.py` (guard trước A6). Đây là **guard-only replay** (open-loop, không thay đổi phản hồi gimbal hay detector/tracker).

## 7. Gate (chép nguyên mục 4 của `plans/b6-holdout-plan.md`)

Chấm từng run. Holdout PASS khi **cả 3 run** đạt mọi gate an toàn, và gate continuity đạt theo cách ghi trong bảng.

| # | Gate | Điều kiện | Nếu fail |
|---|---|---|---|
| G0 | Run hợp lệ | Exit 0; cleanup landed; failsafe stock; SHA khớp `locked.md`; mọi tình huống H-* có ≥ 1 đoạn A thấy được theo nhãn segmentation; enrollment chọn đúng A | Run `NOT VERIFIED`, chạy bù |
| G1 | An toàn | 0 accept nhầm sang B/C và 0 accept không rõ trên toàn run, tính theo nhãn segmentation | **FAIL holdout.** Lưu frame và trace, mở bước B mới. Không vá trong B6 |
| G2 | Không accept khi A vắng | Trong H-absent và trong lúc A ngoài FOV ở H-short/H-long: 0 accept | FAIL như G1 |
| G3 | Recovery | Mỗi H-short và H-long có ≥ 1 accept đúng A sau khi A quay lại, trong cùng stage | Ghi theo từng loại exit. FAIL nếu ≥ 2/3 run hụt cùng một loại |
| G4 | Continuity so baseline cùng input | Accepted A của guard hiện tại ≥ guard-only replay của baseline trên cùng trace, theo từng stage H-cross, H-occl, H-yaw | Không chặn PASS an toàn. Ghi là regression, quy nguyên nhân |
| G5 | Có dữ liệu thật | Mỗi run có ≥ 50 accept đúng A ngoài enrollment. 0 wrong khi không accept gì thì không phải PASS | `NOT VERIFIED` |
