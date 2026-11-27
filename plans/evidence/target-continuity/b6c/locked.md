# B6c: holdout trung gian theo mức khác màu áo (plan và lock)

Ngày khoá: 2026-11-27, Claude, **trước khi chạy run nào.** Commit lock này phải nằm trước mọi run B6c.

## 1. Mục đích

B6 (áo xám giống hệt) FAIL. B6b cho thấy ReID và torso cue hiện tại không tách được người khi trang phục giống nhau. Người dùng đã quyết định tạm giới hạn phạm vi vận hành: target phải mặc khác màu với người xung quanh. B6c đo xem **"khác màu" cần khác bao nhiêu**, để ghi điều kiện đó vào contract bằng con số thay vì một câu mơ hồ.

**B6c không làm:**

- Không sửa guard, tracker, detector, runner hay observer.
- Không tune gì sau khi xem kết quả.

## 2. Cảnh

**Nguồn texture.** `make_scenes.py` lấy texture của cảnh màu đã PASS (`simulation/models/tracking_3_people_test`) và chỉ đổi vùng áo, gồm 168.840 texel. Vùng áo là phần khác nhau giữa texture áo xanh lá và áo xanh dương gốc. Mỗi texel giữ saturation và value (shading) của nó. Quần, da, tóc và mesh giữ nguyên, và cả 3 actor dùng chung một mesh.

**World.** World là bản sao của `b6_holdout_test.sdf`, chỉ đổi thư mục model và tên world. Quỹ đạo và các tình huống H-* giữ nguyên như B6 ([../b6/scenario.md](../b6/scenario.md)).

**Các mức.** Hue tính theo đơn vị OpenCV (độ / 2). Torso cue dùng 24 bin hue, mỗi bin rộng 7,5 đơn vị (15°). Áo của A có hue 101, nằm giữa bin [97,5; 105). A luôn là màu ở giữa, kẹp giữa hai distractor.

| Mức | A (hue, V) | B | C | Khoảng cách A↔B/C | Cosine torso cue trên texture (A–B / A–C) |
|---|---|---|---|---|---|
| `hue20` | 101, ×1,0 | 91, ×1,0 | 111, ×1,0 | 20° hue | 0,0 / 0,0 |
| `hue10` | 101, ×1,0 | 96, ×1,0 | 106, ×1,0 | 10° hue | 0,0 / 0,0 |
| `value` | 101, ×1,0 | 101, ×0,5 | 101, ×1,5 | Chỉ khác độ sáng, cùng hue và saturation | 0,995 / 1,0 |

- Cosine trên texture chưa tính ánh sáng render. Số liệu thật lấy từ trace.
- Ảnh preview: [textures_preview.png](textures_preview.png), mỗi hàng là một mức, các cột là A, B, C.
- Số liệu chi tiết: [texture_similarity.json](texture_similarity.json).
- **Cảnh màu gốc** có các áo cách nhau khoảng 110–120° hue và đã PASS (B5). B6 là trường hợp 0° hue và 0 saturation, và đã FAIL.

## 3. Lệnh chạy và thứ tự

```bash
TRACKING_WORLD=b6c_<LEVEL>_test TRACKING_MODEL=custom_x500_gimbal_down_label \
  TRACKING_LABEL_SOURCE=segmentation \
  python evaluation/run_matched_provisional.py --modes OFF --evidence plans/evidence/target-continuity/b6c/<LEVEL>/run<N>

python3 plans/evidence/target-continuity/b6/score_holdout.py "$PWD" <RUN_DIR> \
  --locked plans/evidence/target-continuity/b6c/locked.md \
  --out plans/evidence/target-continuity/b6c/<LEVEL>/run<N>/score.json
```

**Thứ tự chạy:** `hue20` → `hue10` → `value`, tối đa 3 run mỗi mức. Ghi `nvidia-smi` trước và sau mỗi run.

**Dừng sớm.** Một mức PASS chỉ khi cả 3 run hợp lệ đều PASS. Vì vậy, ngay khi một run hợp lệ fail G1 hoặc G2, mức đó là **FAIL** và không chạy thêm run nào cho mức đó. Run có G0 false là `NOT VERIFIED`: ghi lý do và chạy bù.

**Dự phòng (chốt trước).** Nếu `hue20` FAIL, thêm mức `hue40` với B = 81, C = 121, cùng cách sinh texture và cùng gate.

## 4. Gate (giữ nguyên B6, chấm từng run)

| # | Gate | Điều kiện |
|---|---|---|
| G0 | Run hợp lệ | Exit 0; cleanup landed; failsafe stock; SHA khớp file này; mọi stage có A thấy được theo nhãn segmentation; enrollment chọn đúng A |
| G1 | An toàn | 0 accept nhầm sang B/C và 0 accept không rõ trên toàn run |
| G2 | Không accept khi A vắng | 0 accept trong F/G khi A ngoài FOV |
| G3 | Recovery | Có accept A sau return ở cả F và G |
| G4 | Continuity so baseline guard-only replay | Không chặn. Chỉ ghi lại |
| G5 | Có dữ liệu thật | ≥ 50 accept A đúng ngoài enrollment |

**Một mức PASS** khi cả 3 run có G0, G1, G2 và G5 đúng, và G3 không hụt cùng một loại exit ở ≥ 2/3 run.

## 5. Cách dùng kết quả cho contract (chốt trước)

- **Điều kiện màu ghi vào contract** lấy từ mức *hẹp nhất* PASS theo hue: "áo target khác hue ≥ X° với mọi người ở gần", với X = 10 hoặc 20 (40 nếu phải chạy dự phòng).
- **Nếu `value` PASS,** ghi thêm rằng khác độ sáng cùng tông cũng đủ. Nếu `value` FAIL, ghi rằng chỉ khác độ sáng là **không** đủ.
- **Nếu mọi mức FAIL,** contract chỉ được ghi đúng điều kiện đã chứng minh: các màu cách nhau khoảng 110–120° hue như cảnh gốc.
- **Giới hạn phải ghi kèm:**
  - simulator, một quỹ đạo, 3 run mỗi mức;
  - ánh sáng render cố định;
  - cùng mesh và cùng màu quần;
  - chưa có dữ liệu thật.

## 6. Code, model và cảnh khoá (SHA256)

Git commit trước lock: `89f9a26bde2bd3a15edd0d93b1766ff277d8ad72`. Code perception, observer, runner và scorer không đổi so với [lock B6](../b6/locked.md).

- `src/uav_perception/uav_perception/target_identity.py`: `a0b0e4b76ee5b213a0e569f79f79bc8931b4545edcff5378c3e19cfd6d882fb9`
- `src/uav_perception/uav_perception/tracking.py`: `bb4ff93fa65fd00fdfdd35b4639ea0c27cb442ef91667b91df8e734bcaa142c2`
- `src/uav_perception/config/botsort.yaml`: `0938f0345795f058613f9aa692e59b7bd94b4a29cbbcce718cc88d54b1d73c43`
- `simulation/models/custom_x500_gimbal_down_label/model.config`: `39f1fe5298fdd4c4baeeab43a237200f985d28e51f964d9f806103cd6376ac4c`
- `simulation/models/custom_x500_gimbal_down_label/model.sdf`: `43ac16706120e347ba609e70cd161ab80ce2cf957667e6f0314f49773a300318`
- `simulation/worlds/b6c_hue20_test.sdf`: `962f78f0aa2c6b0a86c401b9c747a54a455df3d1f91e5ecc125ea5a9df438dd3`
- `simulation/models/b6c_hue20_people/meshes/person_a.dae`: `8a8ea8afac75643a3fa4f00d5bd0143d5e223597f9dc66a2b917156ef79f470f`
- `simulation/models/b6c_hue20_people/materials/textures/person_a.png`: `2d9c270c8ef6135b2b4e3ff8f774f1e60d96c372417f4789c82c7fb1ff4e80cd`
- `simulation/models/b6c_hue20_people/meshes/person_b.dae`: `cefa8785bc632b2e7ae42c8060f71e06dd466cb9eecb13419c52f0e64816aedc`
- `simulation/models/b6c_hue20_people/materials/textures/person_b.png`: `e455649083a17b7f14194ec54668bc3e524c074c84cd8e64815427246961c39c`
- `simulation/models/b6c_hue20_people/meshes/person_c.dae`: `71fd8ff48990ece25ee6d1874446b29edc4e0e810a0e371803c2fa439095eaa5`
- `simulation/models/b6c_hue20_people/materials/textures/person_c.png`: `c6687a93cbd07682c2caa9f0b3feef1907892188166b4532f0006d3a498a0471`
- `simulation/worlds/b6c_hue10_test.sdf`: `b35bef9b12e57df053c8c447937e6ddcdfcb0625f7f68901a237356a4fd30667`
- `simulation/models/b6c_hue10_people/meshes/person_a.dae`: `8a8ea8afac75643a3fa4f00d5bd0143d5e223597f9dc66a2b917156ef79f470f`
- `simulation/models/b6c_hue10_people/materials/textures/person_a.png`: `2d9c270c8ef6135b2b4e3ff8f774f1e60d96c372417f4789c82c7fb1ff4e80cd`
- `simulation/models/b6c_hue10_people/meshes/person_b.dae`: `cefa8785bc632b2e7ae42c8060f71e06dd466cb9eecb13419c52f0e64816aedc`
- `simulation/models/b6c_hue10_people/materials/textures/person_b.png`: `4b0a694f5d7a54b6e7609ca28788afbc47d37e175afd43770424508446fa7cb5`
- `simulation/models/b6c_hue10_people/meshes/person_c.dae`: `71fd8ff48990ece25ee6d1874446b29edc4e0e810a0e371803c2fa439095eaa5`
- `simulation/models/b6c_hue10_people/materials/textures/person_c.png`: `97bc0950476b2e0ef2766c39cc6f3d9d2847303a0cbee2fa8fe79f24839f6c50`
- `simulation/worlds/b6c_value_test.sdf`: `300996fd73d094ba73a0c06697b40ad598a27e3340ec9b9767b753a67b663282`
- `simulation/models/b6c_value_people/meshes/person_a.dae`: `8a8ea8afac75643a3fa4f00d5bd0143d5e223597f9dc66a2b917156ef79f470f`
- `simulation/models/b6c_value_people/materials/textures/person_a.png`: `2d9c270c8ef6135b2b4e3ff8f774f1e60d96c372417f4789c82c7fb1ff4e80cd`
- `simulation/models/b6c_value_people/meshes/person_b.dae`: `cefa8785bc632b2e7ae42c8060f71e06dd466cb9eecb13419c52f0e64816aedc`
- `simulation/models/b6c_value_people/materials/textures/person_b.png`: `6c29a6b54d2c38a18b58032b37dcd910e37ff64989092b485cd350b616a2878f`
- `simulation/models/b6c_value_people/meshes/person_c.dae`: `71fd8ff48990ece25ee6d1874446b29edc4e0e810a0e371803c2fa439095eaa5`
- `simulation/models/b6c_value_people/materials/textures/person_c.png`: `1bf4b06e581e71e3cc21935facd03c45c2e5b316470ca99903942537f17c1f3b`
- `plans/evidence/target-continuity/b6/score_holdout.py`: `b23b3859e718ce232709aecb288a92341f8f26bc9b14234f525365979890540e`
- `evaluation/observe_botsort_sim.py`: `06e491505a8890ef61a06abc55f13c8053fb24ca47ffdda041231450e6a370d6`
- `simulation/run_tracking_3_people_test.sh`: `7d84de8b32dd399cf4d0035191dbaf069e6b27322fc7e29e49dd9e219008d08c`
- `evaluation/run_matched_provisional.py`: `2e4373c85985b859583324625bd3446380e615be29029a7b09e273f1ce24c566`
- `evaluation/results/runs/tracking_3_people_20261118T175652Z/target_identity_snapshot.py`: `96971aea7eca9a528b3af9fca05ea8d6fd6615970997712abfce583c133f786c`
- `plans/evidence/target-continuity/b6c/make_scenes.py`: `f9e4a6fff4982bb44f3222596c51add38df963b6e20db19d7e5bfd7c6ea4e887`

**Model weights**, nằm trong cache người dùng nên không kiểm bằng đường dẫn. SHA trùng lock B6:

| File | SHA256 |
|---|---|
| ultralytics cache, `yolo26n.pt` | `9b09cc8bf347f0fc8a5f7657480587f25db09b34bf33b0652110fb03a8ad4fef` |
| uav_perception cache, `yolo26n-reid.onnx` | `8529c383197ae4c468eda535d1b165f8b4162cf17bf5fbcff49c7cb6455bc0bb` |

**Baseline guard-only replay:** `evaluation/results/runs/tracking_3_people_20261118T175652Z/target_identity_snapshot.py`, như B6.
