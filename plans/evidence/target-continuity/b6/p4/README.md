# B6 P4 — Kết quả thô 3 lần chạy Holdout (`b6_holdout_test`, nhãn `segmentation`)

Ngày chạy: 2026-11-25 → 2026-11-27. Lockfile: [`../locked.md`](../locked.md) (commit `e7ca7f8`).

## 1. Lệnh chạy

```bash
TRACKING_WORLD=b6_holdout_test TRACKING_MODEL=custom_x500_gimbal_down_label \
  TRACKING_LABEL_SOURCE=segmentation \
  python evaluation/run_matched_provisional.py --modes OFF --evidence plans/evidence/target-continuity/b6/p4/run<N>
```

## 2. Bảng số liệu thô (`score.json`)

| Chỉ số | Run 1 | Run 2 | Run 3 |
|---|---:|---:|---:|
| Run ID | `tracking_3_people_20261125T045424Z` | `tracking_3_people_20261127T013012Z` | `tracking_3_people_20261127T013457Z` |
| G0 (Exit 0 / Landed / Stock failsafes / SHA / Visible / Enroll A) | `true` | `true` | `true` |
| G1 (`accepted_A` / `wrong` / `unknown`) | `705` / **`860`** / `0` (`false`) | `387` / **`843`** / `0` (`false`) | `834` / **`535`** / `0` (`false`) |
| G2 (`absent_accept_count` trong F/G khi A vắng) | **`303`** (`false`) | **`297`** (`false`) | **`224`** (`false`) |
| G3 (`H-short` F / `H-long` G recovery) | `true` / `true` | `true` / `true` | `true` / `true` |
| G4 (`C`, `D`, `B` vs baseline guard-only replay) | `C:84≥43`, `D:0<3`, `B:45≥0` (`false`) | `C:38≥32`, `D:9≥6`, `B:0≥0` (`true`) | `C:78≥34`, `D:41≥2`, `B:61≥0` (`true`) |
| G5 (`accepted_A` ngoài enrollment `≥ 50`) | `575` (`true`) | `371` (`true`) | `729` (`true`) |
| `lost_s` | `15.536 s` | `9.312 s` | `6.368 s` |
| `observed_fps_wall` | `9.62 FPS` | `21.66 FPS` | `20.47 FPS` |
| `processing_ms` (mean / p95) | `42.88 / 91.05 ms` | `40.24 / 96.02 ms` | `43.41 / 99.91 ms` |
| Return → accept (`F` / `G`) | `8.768 s` / `7.232 s` | `7.700 s` / `6.400 s` | `3.264 s` / `5.364 s` |
| Strong → accept (`F` / `G`) | `6.968 s` / `3.864 s` | `6.232 s` / `3.768 s` | `2.532 s` / `2.600 s` |
| Appearance median (`A` vs `B/C`, clean separated) | `0.7371` vs `0.7511` | `0.7581` vs `0.7700` | `0.7463` vs `0.7473` |
| Aux median (`A` vs `B/C`, clean separated) | `0.9602` vs `0.9564` | `0.9673` vs `0.9695` | `0.9663` vs `0.9609` |
| Baseline guard-only replay (`A` / `wrong`) | `560` / `403` | `230` / `215` | `424` / `212` |

*(Ghi chú: Run 1 chạy ngay trước lúc server restart giữa chừng nên `observed_fps_wall` bị tính theo wall time gián đoạn là `9.62 FPS`, trong khi `processing_ms` mean `42.88 ms` tương đương Run 2 và Run 3.)*

## 3. Bằng chứng đi kèm từng run

- `run1/`, `run2/`, `run3/`: mỗi thư mục gồm `score.json`, `off.log`, `off_provenance.json`, `cleanup_status.txt`, `px4_failsafe_params.txt`, `nvidia_smi_before.txt`, `nvidia_smi_after.txt`.
- Phán quyết chính thức (`verdict.md`) thuộc bước **P5** (do người review chạy độc lập `score_holdout.py` và kiểm tra trực quan `≥ 20` frame accepted).
