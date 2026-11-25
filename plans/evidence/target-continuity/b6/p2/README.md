# B6 P2 — Cảnh Holdout trang phục giống nhau (`b6_holdout_test`) & Dry Run

Ngày hoàn thành: 2026-11-25.

## 1. Tài nguyên mới

- **Bộ model & texture:** `simulation/models/b6_holdout_people/` (`person_a.dae`, `person_b.dae`, `person_c.dae` và `materials/textures/person_{a,b,c}.png`).
  - Áo xám trung tính (`mean luminance ~ 128`, `S = 0`) + quần xám than (`mean luminance ~ 64`, độ bão hòa thấp).
  - Khác biệt chi tiết nhỏ: A có hai sọc ngang mảnh trên tay áo, B có túi ngực trái, C trơn.
  - Kiểm `costume_masks`: `0` pixel khớp đỏ/xanh lá/xanh dương trên vùng áo và quần của cả 3 người (`texture_similarity.json`).
  - Tương đồng histogram HSV vùng áo: `hs_cosine = 1.000000`, `hsv3d_cosine ≥ 0.999310`, `hsv3d_bhattacharyya ≤ 0.0044` (`holdout_textures_preview.png`).
- **World mới:** `simulation/worlds/b6_holdout_test.sdf` (validated `gz sdf -k` `Valid.`). Chi tiết thời điểm 7 tình huống `H-*` nằm trong `../scenario.md`.

## 2. Kết quả Dry Run (`DRY RUN`, chỉ kiểm `visible` và detection segmentation)

- Run directory: `evaluation/results/runs/tracking_3_people_20261125T044650Z` (exit `0`, `landed=true`, stock failsafes OK).
- Báo cáo số liệu `visible` & detection: `dry_run_visibility_report.json` (không đọc hay xuất số accepted của guard):
  - `H-enroll` (`40–50 s`): `person_a` visible `300/300`, `person_b` `0/300`, `person_c` `0/300`; detection `person_a: 300`.
  - `H-yaw` (`62–66 s`): cả 3 người đều visible trong khung khi gimbal quay.
  - `H-cross` (`66–82 s`): cả 3 người visible và cắt ngang nhau trong FOV.
  - `H-occl` (`82–102 s`): `person_a` visible `202` frame nhưng chỉ detect `127` frame (bị che khuất `≥ 2 s`).
  - `H-short` (`F`): khoảng vắng `person_a` = **`3.732 s`** (`168.068–171.800 s`, `< 5 s`); trong lúc đó `person_b` và `person_c` visible `103` frame.
  - `H-long` (`G`): khoảng vắng `person_a` = **`22.700 s`** (`194.368–217.068 s`, `≥ 15 s`); trong lúc đó `person_b` và `person_c` visible `583` frame.
