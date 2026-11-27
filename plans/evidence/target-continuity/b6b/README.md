# Báo cáo chẩn đoán B6b — Vì sao guard nhận nhầm distractor khi trang phục giống nhau

Ngày: 2026-11-27. Thực hiện: phân tích offline bằng replay trên 6 capture (`3` holdout B6 nhãn `segmentation`, `3` cảnh màu nhãn `HSV`), không sửa code production và không chạy SITL.

---

## 1. Kết luận chính (trả lời 5 câu hỏi mục 1 của Plan B6b)

1. **Đoạn sai bắt đầu bằng cơ chế nào?** (`p1/summary.json`, `p1/onsets.csv`):
   Trên tổng `261` đoạn nhận nhầm (`2.238` frame sai) ở 3 run holdout:
   - **`tracker_swap`** là cơ chế mở đầu lớn nhất: **`141/261` đoạn (`54,0%`)**, gây **`1.231/2.238` frame sai (`55,0%`)**. BoT-SORT tráo `tracker_id` từ `person_a` sang `person_b`/`person_c` khi cắt nhau hoặc gần nhau, và guard tiếp tục bám ID đó vì ngoại hình B/C trùng A.
   - **`coasting_spatial`** đứng thứ hai: **`70/261` đoạn (`26,8%`)**, **`749` frame sai (`33,5%`)** — khi chưa `LOST`, đường `_evaluate_reacquisition(..., require_spatial=True)` cho phép bắt sang B/C sau `0,5 s`.
   - **`reassociation`** (chuyển ID qua xác nhận 2 frame khi `TRACKING`/`UNCERTAIN`): **`37` đoạn (`14,2%`)**, `150` frame (`6,7%`).
   - **`reacquisition`** (từ `LOST`): **`13` đoạn (`5,0%`)**, `108` frame (`4,8%`).
2. **Khi A rời FOV (G2), vì sao guard không abstain mà tiếp tục accept B/C?**
   - Trong `F_short_exit_reentry` (`H-short`), trên **cả 3/3 run**, guard **không hề rơi về `LOST`** (`saw_lost = False`) khi A ra mép khung hình: nó đi qua `UNCERTAIN` rồi bám sang `person_b`/`person_c` bằng `tracker_swap` hoặc `coasting_spatial` (`30–60` frame sai mỗi run).
   - Trong `G_long_exit_reentry` (`H-long`), dù guard có đi qua `UNCERTAIN` và `LOST`, do đặc trưng B/C khớp gallery/anchor nên guard vẫn liên tục reacquire/swap sang `person_b`/`person_c` (`194–249` frame sai mỗi run).
3. **Gallery có học nhầm từ B/C không, và ảnh hưởng thế nào?** (`p2/summary.json`):
   - **Có, rất nặng trên holdout:** `47,0%` (`run1`: `172/366`), `64,8%` (`run2`: `169/261`) và `31,3%` (`run3`: `85/272`) số lần ghi vào `_references` đến từ B/C (tập trung lên tới `71–87%` ở các stage sau `102–188 s`).
   - Trên `run1` và `run3`, lần nhiễm đầu tiên xảy ra **sau** đoạn sai đầu tiên (`69,9 s` sau `61,0 s`; `74,5 s` sau `60,9 s`); trên `run2`, xảy ra **cùng frame** (`59,1 s`).
   - Sau khi nhiễm, gallery thổi phồng điểm appearance của B/C thêm trung vị **`+0,147` đến `+0,335`** so với chỉ dùng anchor (`gallery median ≈ 0,846–0,849` so với `anchor median ≈ 0,507–0,710`), khiến **`81%–97%` (`682/843`, `820/843`, `489/523`)** frame accept nhầm vốn dưới ngưỡng `0,76` nếu chỉ so anchor vẫn lọt qua ngưỡng nhờ gallery bị nhiễm.
   - Đối chứng cảnh màu (`color_a6`, `color_r3`, `color_b6p1`, nhãn HSV): **`0` lần ghi nhầm (`0,0%`)** trên cả 3 capture (`0/366`, `0/398`, `0/433`).
4. **Còn tín hiệu nào trong dữ liệu tách được A với B/C không?** (`p3/separability.json`):
   - **Kết luận P3: `(c)` — không có tín hiệu nào vượt `AUC = 0,70` trên holdout.**
   - Mọi tín hiệu ngoại hình và chuyển động đều tương đương đoán ngẫu nhiên (`AUC` cao nhất trên 3 run holdout: `appearance_gallery = 0,471–0,493`, `appearance_anchor = 0,473–0,525`, `appearance_clean_10s = 0,481–0,503`, `auxiliary_similarity = 0,489–0,528`, `box_height_px_raw = 0,589–0,632`, `neg_motion_error_ratio = 0,436–0,630`).
   - Trên cùng các frame mở đầu có cả A lẫn B/C, **không tín hiệu nào xếp A cao hơn B/C vượt `52%`**, riêng `appearance_gallery` chỉ xếp A cao hơn ở `8,6%–14,9%` vì gallery đã nhiễm B/C.
   - Lưu ý bối cảnh cảnh holdout: 3 người mặc áo xám trung tính và quần xám than giống hệt nhau, chỉ khác chi tiết nhỏ (sọc tay áo của A, túi ngực của B, C trơn) trên cùng mesh copy từ cảnh cũ. Trên cảnh màu đối chứng, chính màu áo tạo ra toàn bộ độ tách (`appearance AUC ≈ 0,998`, `aux AUC ≈ 0,9999`).
5. **Đánh giá các rule ứng viên chốt trước (`R1–R6` và tổ hợp, P4):** (`p4/locked.md`, `p4/results.json`, `p4/README.md`):
   - **`0/16` rule/tổ hợp đạt tiêu chí "có triển vọng".**
   - `R1` (chỉ so anchor khi chuyển ID/khác TRACKING) giảm wrong `62%–95%` nhưng vẫn sót `41–328` frame sai trên holdout và **làm sụp continuity cảnh màu còn `4,6%–19,0%`** (`accepted_A` giảm còn `53–258` frame vì embedding của A tự trôi xa anchor ban đầu tới `0,54–0,60 < 0,76`).
   - Các rule giữ gallery continuation (`R2`, `R3`, `R4`, `R5`, `R6`) giữ được nhiều continuity hơn trên cảnh màu nhưng chỉ giảm tối đa `~66–70%` wrong accept trên holdout (`R2+R3_m0.05+R6` vẫn còn `182–286` wrong accept). Tổ hợp tối đa `R1..R6` vẫn để sót `22–198` frame sai trên holdout, trượt G3 ở `holdout_run3` và giảm continuity cảnh màu còn `19,3%–24,2%`.

---

## 2. Tóm tắt số liệu qua các phase

### P0 — Độ trung thực replay (`p0/replay_fidelity.json`)

| Capture | Nhãn | Camera frames | Khớp `reason` | Runtime (A / wrong / unk) | Replay (A / wrong / unk) | Ghi chú |
|---|---|---:|---:|---|---|---|
| `holdout_run1` | segmentation | 4.106 | `100,0%` | `705 / 860 / 0` | `705 / 860 / 0` | `0,00%` lệch (wall FPS 9,6 do restart giữa chừng không ảnh hưởng trace) |
| `holdout_run2` | segmentation | 4.385 | `100,0%` | `387 / 843 / 0` | `387 / 843 / 0` | `0,00%` lệch |
| `holdout_run3` | segmentation | 4.125 | `100,0%` | `834 / 535 / 0` | `834 / 535 / 0` | `0,00%` lệch |
| `color_a6` | HSV | 4.885 | `100,0%` | `1295 / 0 / 0` | `1295 / 0 / 0` | `0,00%` lệch |
| `color_r3` | HSV | 4.824 | `100,0%` | `1356 / 0 / 0` | `1356 / 0 / 0` | `0,00%` lệch |
| `color_b6p1` | HSV | 4.415 | `99,64%` | `1174 / 0 / 0` | `1160 / 0 / 0` | `-1,19%` (`-14` frame do trace rớt message lúc lưu PNG mẫu ở `55,3–57,17 s`) |

### P1–P3 — Cơ chế mở đầu, nhiễm gallery và độ tách tín hiệu (3 run holdout, nhãn `segmentation`)

| Chỉ số | `holdout_run1` | `holdout_run2` | `holdout_run3` |
|---|---:|---:|---:|
| Đoạn sai / Frame sai | `91` / `860` | `104` / `843` | `66` / `535` |
| Mở đầu `tracker_swap` / `coasting_spatial` / `reassoc` / `reacq` (đoạn) | `52 / 28 / 7 / 4` | `57 / 28 / 13 / 6` | `32 / 14 / 17 / 3` |
| Reference ghi nhầm B/C | `47,0%` (`172/366`) | `64,8%` (`169/261`) | `31,3%` (`85/272`) |
| Wrong accept nhờ gallery cứu (`anchor < 0,76`) | `682 / 843` (`80,9%`) | `820 / 843` (`97,3%`) | `489 / 523` (`93,5%`) |
| `AUC` max (tín hiệu bất kỳ, C–G sạch tách rời) | `0,6130` (`box_height`) | `0,6298` (`motion`) | `0,6321` (`box_height`) |
| `AUC` `appearance_anchor` / `appearance_clean_10s` / `aux` | `0,473 / 0,481 / 0,525` | `0,473 / 0,503 / 0,489` | `0,525 / 0,491 / 0,528` |

---

## 3. Giới hạn

- **Overfit cảnh & quỹ đạo:** Cả 3 run holdout dùng cùng một cảnh `b6_holdout_test.sdf` và cùng quỹ đạo actor; 3 người chỉ khác ở chi tiết rất nhỏ (sọc tay áo / túi ngực / trơn).
- **Replay open-loop:** Không mô phỏng phản hồi gimbal theo quyết định mới của guard; ngoài đời các rule abstain nhiều sẽ khiến gimbal đứng yên và A dễ trượt khỏi FOV hơn nữa.
- **Hai nguồn nhãn:** Holdout dùng `segmentation`, cảnh màu dùng `HSV` (đã kiểm chéo khớp `99,73%` trên detection ở B6 P1).

---

## 4. Đề xuất hướng (chọn Hướng 3 theo kết luận P3 `(c)`)

Vì **P3 kết luận `(c)`** (không có tín hiệu nào trong stack hiện có vượt `AUC = 0,70` khi trang phục giống nhau) và **P4 cho `0/16` rule có triển vọng**, **không mở bước A chỉnh rule/ngưỡng guard đơn thuần** vì không giải quyết được gốc bài toán mà chỉ đánh đổi sụp continuity. Với cue hiện tại, bài toán nhận dạng danh tính giữa các người mặc đồ giống nhau ở độ cao/độ phân giải này là **không giải được bằng guard**.

Các phương án ở **cấp dự án** cần người dùng quyết định (không tự chọn):

1. **Nâng cấp ReID model mạnh hơn** (backbone/độ phân giải crop cao hơn, nhạy chi tiết cục bộ thay vì phụ thuộc màu áo như `yolo26n-reid.onnx`).
2. **Bổ sung đặc trưng mới độc lập màu áo** (ví dụ đặc trưng dáng đi / skeleton theo chuỗi thời gian, hoặc ước lượng chiều cao 3D tuyệt đối kết hợp độ cao UAV).
3. **Giới hạn phạm vi vận hành** (ghi rõ trong contract: hệ thống hiện tại yêu cầu target có trang phục/màu phân biệt với distractor; chưa hỗ trợ bài toán đồng phục).
4. **Yêu cầu người vận hành xác nhận lại thủ công** khi guard rơi vào trạng thái `UNCERTAIN`/`LOST` trong môi trường nhiều người mặc giống nhau.
