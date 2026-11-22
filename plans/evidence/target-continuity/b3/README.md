# B3: nguyên nhân short return T2C trả 0 accept

Ngày 2026-11-22, Claude thực hiện bước B3 trong [next-phase-roadmap-spec.md](../../../next-phase-roadmap-spec.md).

- **Capture chính:** `evaluation/results/runs/tracking_3_people_20261118T174738Z` (T2C, gimbal active), xét từ 179,636 s.
- **Capture đối chiếu:**
  - T0 `…20261118T014217Z`: 18 accept sau short return.
  - Control OFF `…20261118T175652Z`.
  - Tổng cộng 19 capture cùng snapshot guard (SHA-256 `96971aea…`, trùng `target_identity.py` hiện tại), trong đó 13 capture chạy đủ tới F/G.

**Độ tin của replay:** replay snapshot guard trên cả 3 capture chính cho **0 diagnostic mismatch** so với trace ([pending_resets.txt](pending_resets.txt)). Replay baseline tái tạo đúng số runtime: T0 1.145 accept / 18 sau short return, T2C 905, control 884.

## Kết luận

**Nguyên nhân đã xác định ở mức predicate.** Short return trả 0 accept không phải do patch provisional. Lỗi nằm ở cổng reacquisition native khi đang LOST, kết hợp với việc A quay lại *giữa* B và C trong ảnh.

1. **Cổng chặn.** `_evaluate_reacquisition` (`src/uav_perception/uav_perception/target_identity.py`) chỉ đếm một frame khi crop của A thoả tất cả điều kiện sau:
   - `clean_crop`: phần box bị detection khác che ≤ 0,18 và không bị cắt mép;
   - không `ambiguous_crop`;
   - conf ≥ 0,60;
   - aux ≥ 0,90;
   - appearance ≥ 0,76 và đứng đầu với margin ≥ 0,05.

   Guard cần **3 frame đếm được** của cùng raw ID, bước dịch chuyển ổn định, trong 2,5 s. Frame bẩn chỉ được "giữ" (`_hold_reacquisition_evidence`), không được đếm. Một frame có aux < 0,90 hoặc conf < 0,60 sẽ **xoá toàn bộ pending**.
2. **T2C (179,5–188 s, 201 frame LOST).** Không frame nào qua đủ cổng, nên không có pending nào ([t2c_f_return_gates.txt](t2c_f_return_gates.txt)).

   | Lý do loại | Số frame |
   |---|---:|
   | Box A bị B/C che 20–48% (`clean_crop`) | 146 |
   | aux < 0,90 | 20 |
   | Bị cắt mép | 14 |
   | Không có track fresh | 10 |
   | appearance < 0,76 | 8 |
   | A không visible | 3 |

   Các frame có identity mạnh (181,37–182,0 s: appearance 0,77–0,87, aux 0,976–0,998) đều bị loại chỉ vì A bị C che 20–39%.
3. **T0 thành công là may.** T0 qua đúng 3/3 frame (180,268 → 180,336 s). Ở control, pending lên 2/3 lúc 186,536 s rồi bị xoá: lần đầu do aux dip 0,84–0,87, lần cuối do một box trùng của A có conf 0,29 ([pending_resets.txt](pending_resets.txt)).
4. **Đây là lỗi mãn tính.** Trên 13 capture đủ F, baseline chỉ hồi được short return ở **6/13**, phần lớn chỉ 3–8 accept. Kết quả này khớp với kết luận "CONTROL ALSO FAILS" của T2C-control.

**Phát hiện phụ (latent, hiện vô hại).** Khi LOST, `_transform_motion_history` vẫn áp GMC warp lên history ở mỗi frame. Warp có scale khoảng 1,007/frame, nên sau khoảng 16 s, bbox history phình thành cỡ (−10.800, −11.250, 12.370, 11.900). Nhánh LOST không dùng motion (`require_spatial=False`) và history bị xoá khi reacquire, nên hiện tại history này không ảnh hưởng quyết định. Đây vẫn là trạng thái rác không bị chặn, nên dọn khi động vào guard.

## Thử rule offline (counterfactual, chưa đổi code production)

Script: [counterfactual.py](counterfactual.py). Script vá snapshot của chính từng capture trong bộ nhớ và chấm theo nhãn actor của observer.

| Biến thể | Thay đổi |
|---|---|
| R1 | Giữ pending qua dip conf/aux. Frame giữ không đếm. Các ràng buộc age, dt, step và reset khi có cạnh tranh giữ nguyên |
| R2 | Khi LOST, chấp nhận crop không sạch nhưng không bị cắt mép, không ambiguous, nếu aux ≥ 0,95 |
| R2b | R2, nhưng không học reference khi trong chuỗi xác nhận có frame bẩn |

| Biến thể | Hồi short return (n=13) | Wrong / unknown | Δ accepted (median, min…max) | Δ LOST (median) |
|---|---:|---:|---|---:|
| Baseline | 6/13 | 0 | 0 | 0 |
| R1 | 8/13 | 0 | 0 (−12…+33) | 0,0 s |
| R2 | 7/13 | 0 | +14 (**−485**…+89) | −9,1 s |
| R1+R2 | 8/13 | 0 | +12 (**−485**…+70) | −9,2 s |
| R2b | 5/13 | 0 | −16 (−425…+25) | −1,8 s |

Chi tiết từng capture ở [counterfactual_summary.txt](counterfactual_summary.txt) và [counterfactual_results.jsonl](counterfactual_results.jsonl).

- **R2 cứu được T2C** (0 → 21 accept sau short return, accept đầu lúc 180,9 s, LOST −16 s) và T0 (18 → 20). Nhưng có một đuôi thảm hoạ: capture `183501Z` mất 485 accept, G giảm từ 401 về 0. Ở G, crop của A sạch trên 911 frame và aux ≥ 0,9, nhưng appearance median chỉ còn 0,398, so với 0,588 ở baseline.
- **R2b không sửa được đuôi đó** (`183501Z` vẫn G 401 → 6). Do đó nguyên nhân không chỉ là "học từ crop bẩn".
- **R1 là rule duy nhất có downside bị chặn** (−12…+33, 0 wrong). Lợi ích nhỏ: thêm 2 capture hồi được, và không cứu được T2C.

### Phát hiện cấu trúc: gallery FIFO làm kết quả phụ thuộc đường đi

`_references` là deque FIFO tối đa 7 phần tử; anchor được giữ riêng. Appearance là max cosine trên tập này. Khi một rule đổi một quyết định sớm, các reference bị đẩy ra cũng khác đi. Ví dụ:

- Ở control dưới R2, divergence đầu tiên xảy ra lúc 84,568 s (stage D). Đến stage E đã có 162 frame mất accept và 101 frame được thêm.
- Ở `183501Z`, khả năng long return phụ thuộc vào việc gallery còn giữ đúng các view phù hợp.

Hệ quả:

1. Gate kiểu "không stage nào giảm" trên một trace đơn **không đo được rule**, vì chỉ cần đổi một quyết định là các stage sau dao động hàng chục đến hàng trăm accept.
2. Chính sách gallery là nút thắt kế tiếp. Nó cũng là "reference contamination" mà B5 đã dự kiến.

Giới hạn: offline replay không mô hình hoá phản hồi gimbal. Input sau quyết định đầu tiên bị đổi vẫn là input đã ghi lúc chạy baseline. Nhãn actor đến từ phân loại màu của observer, chưa có ground truth mask.

## Đề xuất (chưa giao A6)

Chưa rule nào đủ an toàn để giao Anti implement. Thứ tự đề xuất:

1. **B3.1: chính sách gallery.** Ví dụ: không cho reference sinh ra khi recovery đẩy reference sạch ra khỏi gallery, hoặc giữ một tập reference đa dạng thay vì FIFO. Đánh giá trên bộ **13 capture offline**, với gate chốt trước khi chạy:
   - 0 wrong/unknown;
   - không capture nào mất quá 5% accepted;
   - số capture hồi short return ≥ baseline.
2. Sau đó đánh giá lại R1/R2 trên nền gallery mới, cùng gate.
3. **Thay thiết kế B2 (N run SITL) bằng bộ replay nhiều capture này cho vòng lọc rule.** Bộ này rẻ hơn nhiều và có sẵn N=13. SITL chỉ dùng để xác nhận cuối, vì replay không có phản hồi gimbal.

## Tái lập

Chạy từ repo root, dùng venv `yolo26`. Script chỉ đọc capture và không ghi vào capture.

```bash
CAP=evaluation/results/runs/tracking_3_people_20261118T174738Z
python3 -I plans/evidence/target-continuity/b3/gates.py "$CAP/guard_trace.jsonl" 179.5 188.0
python3 -I plans/evidence/target-continuity/b3/overlap.py "$CAP/guard_trace.jsonl" 179.6 188 0.3
../software/venvs/yolo26/bin/python -I plans/evidence/target-continuity/b3/replay_pending.py "$PWD" "$CAP" 169 188
../software/venvs/yolo26/bin/python -I plans/evidence/target-continuity/b3/counterfactual.py "$CAP" Baseline,R1,R2,R1+R2,R2b
```
