# B6 P1 — Kiểm chéo nhãn Instance Segmentation so với HSV trên cảnh màu hiện có

Ngày chạy: 2026-11-25.
Code commit: `1b6bd5c` (`feat(eval): opt-in segmentation actor labels (B6 P1)`).
Run directory: `evaluation/results/runs/tracking_3_people_20261125T033438Z`.

## 1. Lệnh chạy

```bash
TRACKING_WORLD=target_reacquisition_test \
  TRACKING_MODEL=custom_x500_gimbal_down_label \
  TRACKING_LABEL_SOURCE=both \
  python evaluation/run_matched_provisional.py --modes OFF --evidence plans/evidence/target-continuity/b6/p1/sitl
```

Exit code: `0`.

Lệnh chấm P1:

```bash
python3 plans/evidence/target-continuity/b6/p1/evaluate_p1.py \
  evaluation/results/runs/tracking_3_people_20261125T033438Z \
  plans/evidence/target-continuity/b6/p1
```

## 2. Kết quả đối chiếu 4 ngưỡng P1 (`p1_crosscheck_results.json`)

Tổng số dòng camera trong `guard_trace.jsonl`: `4.415` (trong đó `4.408` dòng có đủ cả hai bộ nhãn HSV và segmentation; `7` dòng lẻ rơi message `BEST_EFFORT` lúc observer bận nén ảnh mẫu).

| Kiểm tra P1 (`b6-holdout-plan.md` mục 3.P1.6) | Ngưỡng quy định | Số liệu đo thực tế | Đạt ngưỡng |
|---|---:|---:|:---:|
| Nhãn segmentation trùng nhãn HSV trên detection có HSV `actor_fraction ≥ 0.9` | `≥ 99.0%` | Raw detections: **`99.73%`** (`8.095 / 8.117`, lệch `22`)<br>BoT-SORT observations: **`99.85%`** (`7.947 / 7.959`, lệch `12`) | **ĐẠT** |
| `visible` hai nguồn trùng nhau cho từng người | `≥ 98.0%` mỗi người | `person_a`: **`98.19%`** (`4.328 / 4.408`, lệch `80`)<br>`person_b`: **`99.91%`** (`4.404 / 4.408`, lệch `4`)<br>`person_c`: **`97.35%`** (`4.291 / 4.408`, lệch `117`) | **KHÔNG ĐẠT ở `person_c` (`97.35% < 98.0%`)** |
| FPS perception (`production_summary.json` → `observed_fps_wall`) | `≥ 16.5` | **`21.63 FPS`** (`21.626`, latency `processing_ms` mean `40.14 ms`, p95 `97.55 ms`) | **ĐẠT** |
| Guard runtime (accepted / wrong / unknown) | `0 wrong / 0 unknown` | HSV: `1.168 person_a`, `0 wrong`, `0 unknown`<br>Segmentation: `1.168 person_a`, `0 wrong`, `0 unknown` | **ĐẠT** |

Kiểm tra phụ hệ thống:
- Cleanup (`cleanup_status.txt`): `landed=true`, `arming_state=1`, `exit_status=0`.
- PX4 stock failsafes (`px4_failsafe_params.txt`): `gcs_connection_lost: False`, `NAV_DLL_ACT: 2`, `COM_RCL_EXCEPT: 0`.
- GPU (`nvidia_smi_before.txt`, `nvidia_smi_after.txt`): RTX 4060 hoạt động bình thường trước và sau lượt chạy; `0` dòng `FATAL` trong `perception.log`.

## 3. Phân loại chi tiết các ca lệch & ảnh mẫu (`samples/`)

Mỗi ảnh trong `samples/` gồm 3 khung ngang: **RGB gốc | HSV mask (`costume_masks`) | Instance Segmentation mask (`labels_map`)**.

1. **Lệch `visible` của `person_c` (`117 / 4.408` frame = `2.65%`):**
   - **Toàn bộ `117 / 117` frame đều có chiều `hsv=False, seg=True`** (`0` frame chiều ngược lại).
   - Phân bố theo stage: `A`: `4`, `D`: `14`, `E`: `41`, `F`: `24`, `G`: `34`.
   - Quan sát trên ảnh mẫu (`samples/vis_mismatch_person_c_01..06_*.png`):
     - Tại mép khung hình (`61.136–61.236 s` ở A, và lúc ra/vào khung ở F, G): bàn chân/ống chân `person_c` đã vào khung hình (`≥ 30` pixel trên mask toàn thân của segmentation) trong khi phần áo xanh dương chưa vào hoặc đã ra khỏi khung (`< 30` pixel HSV).
     - Khi bị che khuất một phần (`87.868–88.136 s` ở D và E): `person_c` đi phía sau `person_a` và `person_b`; phần đầu, cánh tay và bàn chân của `person_c` lộ rõ trên ảnh RGB và được segmentation gắn nhãn đúng (`seg=True`), còn phần thân áo xanh bị hai người trước che khuất nên HSV báo `False`.

2. **Lệch `visible` của `person_a` (`80 / 4.408` frame = `1.81%`):**
   - `38` frame `hsv=False, seg=True` (ở F: `19`, G: `19`): chân `person_a` chớm mép phải khung hình khi rời/quay lại khung, áo đỏ ngoài khung (`samples/vis_mismatch_person_a_04..06_*.png`).
   - `42` frame `hsv=True, seg=False` (ở E: `3`, F: `16`, G: `23`): `person_a` hoàn toàn **ngoài khung hình**, nhưng màu da tay/quần nâu của `person_b` và `person_c` tạo `≥ 30` pixel nhiễu rơi vào ngưỡng đỏ `hue <= 2 | hue >= 176` của `costume_masks` (`samples/vis_mismatch_person_a_01..03_*.png`), còn segmentation cho đúng `0` pixel (`seg=False`).

3. **Lệch `visible` của `person_b` (`4 / 4.408` frame = `0.09%`):**
   - Chỉ có tổng cộng `4` frame trong toàn bộ run (`61.600–61.700 s`, tất cả đều lưu trong `samples/vis_mismatch_person_b_01..04_*.png`), đều là `hsv=False, seg=True` khi chân `person_b` vừa bước vào mép khung hình.

4. **Lệch nhãn detection khi HSV `actor_fraction ≥ 0.9` (`22 / 8.117` = `0.27%`):**
   - Mẫu ảnh lưu tại `samples/det_hsv90_mismatch_01..06_*.png`.
   - Xảy ra ở các bbox chồng lấn mạnh giữa 2 người trong stage `C, D, E, F, G`: `classify_box` của HSV chỉ cắt dải giữa `[0.25..0.72]` theo chiều dọc nên chỉ thấy vai áo một người, trong khi trên toàn diện tích bbox thì pixel hai người xấp xỉ 50/50 (`seg_fraction` nằm vùng `0.45–0.54`, đa số trả về `"unknown"` do không có người nào chiếm đa số rõ rệt).

## 4. Điểm dừng theo quy tắc Plan B6

Theo mục 3.P1.6 và mục 6 của `plans/b6-holdout-plan.md` (*"`visible` hai nguồn trùng nhau ≥ 98% số frame cho mỗi người... Nếu không đạt: dừng. Không nới ngưỡng"*), thực thi dừng sau khi lưu và commit bằng chứng P1 để chờ người review quyết định trước khi sang P2.
