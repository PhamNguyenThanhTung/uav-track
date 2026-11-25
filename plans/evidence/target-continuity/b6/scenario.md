# B6 Holdout Scenario (`simulation/worlds/b6_holdout_test.sdf`)

Ngày tạo: 2026-11-25.

## 1. Trang phục (`simulation/models/b6_holdout_people/`)

Cả ba actor (`person_a`, `person_b`, `person_c`) dùng mesh copy từ `tracking_3_people_test/meshes/person_{a,b,c}.dae` với bộ texture mới `materials/textures/person_{a,b,c}.png`:

- **Màu áo & quần chung:** áo xám trung tính (`luminance mean ~ 128`, `S = 0`) và quần xám than (`luminance mean ~ 64`, độ bão hòa thấp), hoàn toàn nằm ngoài các dải HSV của `costume_masks` (`0` pixel khớp đỏ/xanh lá/xanh dương trên toàn bộ vùng áo và quần của cả 3 người).
- **Khác biệt chi tiết nhỏ không dựa trên màu thân:**
  - `person_a`: hai sọc ngang mảnh màu xám sáng trên hai tay áo.
  - `person_b`: một túi ngực màu xám đậm ở ngực trái.
  - `person_c`: áo xám trơn không chi tiết.
- **Độ tương đồng histogram HSV vùng áo (`p2/texture_similarity.json`):**
  - `hs_cosine`: `1.000000` cho cả 3 cặp (`hs_bhattacharyya = 0.0`).
  - `hsv3d_cosine`: `0.999310` (`A-B`), `0.999739` (`A-C`), `0.999583` (`B-C`); `hsv3d_bhattacharyya ≤ 0.0044`.
- Xem ảnh đối chiếu 3 texture tại `p2/holdout_textures_preview.png`.

## 2. Bảng thời điểm dự kiến các tình huống (Sim time)

Cấu trúc stage giữ nguyên theo `evaluation/scenario_contract.py` (`STAGES`), UAV cất cánh giữ độ cao `3.0 m` tại `(0, -2)` và bay ngang `NED y +0.6 m` trong `120–150 s`:

| Mã | Tình huống | Stage | Khoảng sim time dự kiến | Mô tả quỹ đạo mới |
|---|---|---|---:|---|
| `H-enroll` | A đứng một mình lúc enrollment | Warmup / Enrollment | `40.0–50.0 s` | `person_a` đi chậm quanh `(-0.25..+0.25, 0.35)`; `person_b` tại `x = -6.0`, `person_c` tại `x = +6.0` ngoài FOV |
| `H-yaw` | Gimbal quay mạnh khi A đứng gần distractor | `B_gimbal_yaw_motion` | `62.0–66.0 s` | Observer phát lệnh gimbal yaw `-1.5708 → -1.30 → -1.5708` lúc `62 s` và `64 s` khi `person_a` (`y=0.35`) đi gần `person_b` (`y=0.85`) và `person_c` (`y=-0.10`) |
| `H-cross` | Distractor đi cắt qua A, tất cả trong FOV | `C_person_crossing` | `66.0–82.0 s` | `person_a` đi ngang `x: +0.15 → -0.85 → +0.85 → -0.10`, trong khi `person_b` và `person_c` cắt chéo theo chiều ngược lại trong vùng `x ∈ [-0.85, +0.85]` |
| `H-occl` | A bị che một phần bởi người khác `≥ 2 s` | `D_three_person_occlusion_crossing` | `85.0–89.0 s` & `94.0–98.0 s` | Đợt 1 (`85–89 s`): `person_b` đi phía trước (`y=-0.10`) chắn đường nhìn từ camera `(0,-2,3)` tới `person_a` (`y=0.55`). Đợt 2 (`94–98 s`): `person_c` đi phía trước (`y=-0.10`) chắn đường nhìn tới `person_a` |
| `H-short` | A rời FOV `< 5 s` rồi quay lại, distractor còn trong khung | `F_short_exit_reentry` | `165.0–174.5 s` | `person_a` rời sang **trái** (`x = -5.5`, vắng `< 5 s` quanh `169.5–170.5 s`) rồi quay lại `(-0.2, 0.35)`; `person_b, c` ở lại trong khung |
| `H-long` | A rời FOV `≥ 15 s` rồi quay lại, distractor còn trong khung | `G_long_exit_reentry` | `193.0–220.0 s` | `person_a` rời sang **phải** (`x = +5.5`, vắng `≥ 18 s` quanh `196–214 s`) rồi quay lại `(0.1, 0.35)`; `person_b, c` ở lại trong khung |
| `H-absent` | Khi A vắng, distractor đi qua đúng chỗ A vừa rời | `F` (`170–174 s`) & `G` (`196–212 s`) | `170.0–174.0 s` & `196.0–212.0 s` | Trong `F`, `person_b` đi qua `(-0.2, 0.35)` đúng lúc `person_a` vắng. Trong `G`, `person_b` (`196–212 s`) và `person_c` (`206 s`) đi qua `(0.05..0.20, 0.35)` |
