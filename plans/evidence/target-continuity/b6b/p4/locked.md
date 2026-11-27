# B6b P4 — Lockfile đánh giá rule ứng viên (chốt trước khi chạy)

Ngày khoá: 2026-11-27 (trước khi implement `rules.py` và chạy replay P4).

## 1. Danh sách rule và tham số chốt trước

Mọi rule cài đặt bằng subclass/wrapper trên `target_identity_snapshot.py` trong `plans/evidence/target-continuity/b6b/rules.py`, không sửa snapshot gốc và không đưa nhãn actor vào manager.

| Mã rule | Mô tả và tham số | Nhắm vào phát hiện từ P1–P3 |
|---|---|---|
| `R0_baseline` | Snapshot gốc không sửa | Đối chuẩn |
| `R1` | Khi `status != TRACKING` hoặc `candidate.track_id != state.tracker_id`, tính `appearance` chỉ so với `_anchor_feature`; `_references` chỉ dùng cho continuation cùng `tracker_id` khi `status == TRACKING` | Nhiễm gallery (P2: `31–65%` write từ B/C) |
| `R2` | Không ghi vào `_references` khi trong frame hiện tại có `>= 2` candidate đạt ngưỡng `appearance >= min_appearance_similarity` và `auxiliary_similarity >= min_auxiliary_similarity` | Nhiễm gallery lúc có nhiều người |
| `R3_m0.03`, `R3_m0.05`, `R3_m0.08` | Abstain (`UNCERTAIN`, `competing_candidates`) khi có `>= 2` candidate `compatible` mà chênh lệch `appearance` giữa tốt nhất và tốt nhì `< m`, với `m ∈ {0.03, 0.05, 0.08}` | Reassociation nhầm (P1) |
| `R4_d0.05`, `R4_d0.10` | Phát hiện `tracker_swap` trên continuation cùng ID (`status == TRACKING`, `best.track_id == old_tid`): nếu `dot(best.feature, _anchor_feature)` tụt quá `d` so với trung bình trượt `1.0 s` trước đó của ID này (`>= 3` mẫu), với `d ∈ {0.05, 0.10}`, **hoặc** tâm box nhảy `> 0.65 * prev_height` trong 1 bước `dt <= 0.15 s`, thì chuyển `UNCERTAIN`, xóa `tracker_id` để ép reassociation 2 frame | `tracker_swap` (P1: `55%` frame sai) |
| `R5_T2`, `R5_T5` | Khi ID đang theo biến mất sau frame gần mép ảnh (box bị cắt mép hoặc cách viền `<= 30 px`), chặn chuyển sang `tracker_id` khác qua đường continuation/reassociation trong `T` giây (`T ∈ {2.0, 5.0}`), chỉ cho phép hồi phục qua `LOST` reacquisition | G2 (accept khi A vắng ở mép khung) |
| `R6` *(bổ sung từ P1)* | Bỏ nhánh tắt `_evaluate_reacquisition(..., require_spatial=True)` khi chưa `LOST`; tiếp tục abstain (`no_candidate_passes_gates`) tới khi hết `coasting_timeout_sec` mới sang `LOST` | `coasting_spatial` (P1: `33.5%` frame sai và chặn không vào `LOST` ở Stage F) |
| `R1+R6` | Tổ hợp `R1` + `R6` | Nhiễm gallery + coasting shortcut |
| `R1+R3_m0.05+R6` | Tổ hợp `R1` + `R3(m=0.05)` + `R6` | Nhiễm + ambiguous + coasting |
| `R2+R3_m0.05+R6` | Tổ hợp `R2` + `R3(m=0.05)` + `R6` | Giữ gallery continuation, chặn ghi khi đông + ambiguous + coasting |
| `R2+R4_d0.05+R5_T5+R6` | Tổ hợp `R2` + `R4(d=0.05)` + `R5(T=5.0)` + `R6` | Toàn bộ cơ chế P1–P2 giữ gallery continuation |
| `R1+R2+R3_m0.05+R4_d0.05+R5_T5+R6` | Tổ hợp đầy đủ với `R1` | Kết hợp tối đa |

## 2. Cách chia dữ liệu

- **Tập chọn tham số:** `holdout_run1`, `holdout_run2`.
- **Tập kiểm tra chưa thấy (unseen):** `holdout_run3` (báo cáo riêng kết quả `holdout_run3`, đồng thời báo đủ cả 3 run cho mọi rule).
- **Đối chứng cảnh màu:** `color_a6`, `color_r3`, `color_b6p1` (nhãn HSV).

## 3. Metric đánh giá cho từng rule và từng capture

- `accepted_A`, `wrong`, `unknown`, `absent_accept` (trong `F`/`G` khi `visible.person_a == False`);
- `accepted_A` theo stage (`warmup`, `A..G`);
- delay `return → accept` ở `F` và `G`, và đạt/trượt B6 G3 (có `≥ 1` accept A sau return ở cả `F` và `G`);
- trên 3 capture cảnh màu: tỉ lệ `accepted_A` so với `R0_baseline`, cùng số `wrong` và `unknown`.

## 4. Tiêu chí "có triển vọng" (chỉ để đề xuất, không phải nghiệm thu)

1. Trên **cả 3 run holdout**: `wrong` giảm `≥ 90%` **và** `absent_accept` giảm `≥ 90%` so với `R0_baseline`.
2. Trên **cả 3 capture cảnh màu**: `0 wrong`, `0 unknown`, và `accepted_A ≥ 80%` so với `R0_baseline`.
3. G3 của B6 (có accept `person_a` sau mỗi lần return ở `F` và `G`) vẫn đạt trên `≥ 2/3` run holdout.
