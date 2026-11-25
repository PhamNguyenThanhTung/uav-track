# B3.1: chính sách gallery reference, đánh giá offline trên 13 capture

Ngày 2026-11-25, Claude thực hiện bước B3.1 trong [next-phase-roadmap-spec.md](../../../next-phase-roadmap-spec.md), tiếp nối [B3](../b3/README.md).

Gate được chốt và commit **trước** khi chạy bất kỳ biến thể nào: [gate.md](gate.md) (commit `2319d3e`). Gate không được sửa sau khi xem kết quả.

## Kết luận

**PASS offline. Biến thể được chọn theo quy tắc của gate: `FIFO31+R1+R2`.** Kết quả này chỉ đủ điều kiện để viết A6 và chạy một run SITL xác nhận. Đây **chưa phải nghiệm thu**, và code production chưa thay đổi.

1. **Chỉ đổi gallery thì không đủ.** Không biến thể gallery nào đứng riêng mà qua được G3.
   - FIFO31 tăng accepted trên **mọi** capture (tổng +6.175, tức +37–76% mỗi capture) và giảm LOST (median −20,5 s), nhưng chỉ hồi được short return ở 7/13 capture.
   - Nguyên nhân: short return bị chặn bởi `clean_crop` (A bị B/C che), không phải bởi appearance.
2. **Gallery lớn hơn gỡ được đuôi thảm hoạ của R2.** Trên FIFO7, R2 làm `183501Z` mất 485 accept (G 401 → 0). Trên FIFO31+R2, cùng capture đó đạt G = 751 và tổng 1.934, so với baseline 1.244. Điều này xác nhận giả thuyết của B3: thảm hoạ do gallery FIFO 7 phụ thuộc đường đi, không phải do R2 nhận nhầm người.
3. **DIV (giữ tập đa dạng, loại phần tử dư thừa nhất) tệ hơn FIFO cùng kích thước.** DIV7 và DIV15 đều trượt G2, vì `183501Z` mất lần lượt 28% và 14%. Gallery đa dạng loại bỏ các view gần đây, trong khi các view đó chính là thứ continuation cần.
4. **An toàn.** Trên cả 19 capture, mọi biến thể đều có 0 wrong và 0 unknown. Candidate B/C với crop sạch trong frame LOST có appearance lớn nhất 0,669 dưới FIFO31+R1+R2, và chưa lần nào đạt 0,76. Margin còn khoảng 0,09.

## Kết quả theo gate

FIFO7 tái tạo đúng Baseline của B3 trên cả 19 run. Output đầy đủ ở [gate_evaluation.txt](gate_evaluation.txt).

| Biến thể | G1 | G2 | G3 hồi short return | Σ Δ accepted A | Capture tệ nhất | Median Δ LOST | Non-A max | Kết quả |
|---|---|---|---:|---:|---|---:|---:|---|
| FIFO7 (baseline) | ok | ok | 6/13 | 0 | — | 0 | 0,697 | — |
| FIFO15 | ok | ok | 7/13 | +3.136 | +15,2% | −10,9 s | 0,697 | FAIL G3 |
| FIFO31 | ok | ok | 7/13 | +6.175 | +36,7% | −20,5 s | 0,666 | FAIL G3 |
| DIV7 | ok | **−28,3%** | 4/13 | +1.939 | `183501Z` | −4,1 s | 0,694 | FAIL G2, G3 |
| DIV15 | ok | **−13,6%** | 6/13 | +4.481 | `183501Z` | −10,5 s | 0,694 | FAIL G2, G3 |
| FIFO15+R1 | ok | ok | 9/13 | +3.173 | +15,2% | −13,1 s | 0,697 | PASS |
| FIFO15+R2 | ok | ok | 10/13 | +4.026 | +21,9% | −21,9 s | 0,647 | PASS |
| FIFO15+R1+R2 | ok | ok | 11/13 | +4.091 | +21,9% | −21,9 s | 0,680 | PASS |
| FIFO31+R1 | ok | ok | 9/13 | +6.203 | +37,4% | −20,8 s | 0,666 | PASS |
| FIFO31+R2 | ok | ok | **12/13** | +7.585 | +48,4% | −35,6 s | 0,669 | PASS |
| **FIFO31+R1+R2** | ok | ok | **12/13** | **+7.783** | +48,4% | **−36,1 s** | 0,669 | **PASS, được chọn** |

Cột "Capture tệ nhất" là thay đổi accepted A nhỏ nhất trên 13 capture. Với các biến thể PASS, ngay cả capture tệ nhất cũng tăng.

**Áp quy tắc chọn:**

1. G3 cao nhất: FIFO31+R2 và FIFO31+R1+R2, cùng 12/13.
2. Δ LOST thấp nhất: FIFO31+R1+R2 (−36,1 s, so với −35,6 s).
3. Hai biến thể cùng gallery 31, nên không cần dùng tiêu chí thứ ba.

Chênh lệch giữa hai biến thể rất nhỏ (+198 accept, −0,5 s LOST). R1 gần như không đóng góp gì thêm khi đã có R2 và FIFO31. Quy tắc vẫn chọn `FIFO31+R1+R2`, và báo cáo này không đổi quy tắc. A6 có thể cân nhắc cấu hình đơn giản hơn là FIFO31+R2, nhưng đó là một quyết định riêng, phải nêu rõ và cần SITL cho chính cấu hình đó.

### Các capture chính dưới `FIFO31+R1+R2`

| Capture | Baseline: accepted / sau short return | FIFO31+R1+R2 | Accept đầu sau return | LOST |
|---|---|---|---|---|
| T2C `174738Z` | 905 / 0 | 1.477 / 30 | 180,936 s (return 178,868 s) | 101,2 → 57,5 s |
| Control `175652Z` | 884 / 0 | 1.441 / 22 | 180,968 s | 97,6 → 57,2 s |
| T0 `014217Z` | 1.145 / 18 | 1.699 / 29 | 180,936 s (baseline 180,336 s) | 67,1 → 47,1 s |
| `183501Z` | 1.244 / 0 | 1.934 / 0 | — | 64,2 → 47,9 s |

`183501Z` là capture duy nhất không hồi được short return dưới mọi biến thể. Return ở capture này là 186,768 s, muộn hơn các run khác khoảng 7 s. Chưa phân tích nguyên nhân.

Bảng từng capture cho mọi biến thể nằm cuối [gate_evaluation.txt](gate_evaluation.txt). Dữ liệu thô ở [policies_results.jsonl](policies_results.jsonl).

## Đo đạc trước khi chốt gate

- [gallery_stats.py](gallery_stats.py): trên baseline, reference được thêm khoảng 1,5 lần/s, nên gallery 7 phần tử chỉ bao phủ median 1,2–8 s gần nhất khi vào LOST.
- [oracle.py](oracle.py) → [oracle.jsonl](oracle.jsonl): ở frame LOST, so sánh gallery thực tế với gallery giữ toàn bộ lịch sử (cận trên, có tính nhân quả).
  - Tỷ lệ frame sạch của A đạt appearance ≥ 0,76 tăng từ khoảng 15% lên khoảng 45%. Ở T0 tăng từ 17% lên 82%.
  - B/C chưa lần nào đạt 0,76. Max 0,738, p99 ≤ 0,58.

## Giới hạn

- **Đánh giá in-sample.** R1 và R2 được thiết kế trong B3 khi xem chính các capture này. FIFO15/31 và DIV7/15 được chọn sau khi đo gallery trên cùng bộ dữ liệu. Vì vậy run SITL xác nhận là bắt buộc, và nên dùng một run mới chứ không chỉ replay lại.
- **Replay là open-loop.** Replay không có phản hồi gimbal. Sau quyết định đầu tiên khác baseline, input vẫn là input đã ghi lúc chạy baseline. LOST ngắn hơn ngoài đời sẽ đổi hướng camera, nên các con số sẽ khác.
- **Nhãn actor đến từ phân loại màu HSV của observer.** Chưa có ground truth mask. "0 unknown" nghĩa là mọi accept đều rơi vào track có nhãn A.
- **Chỉ một kịch bản.** Cả 13 capture đều là cùng một kịch bản 3 người. Ngoài kịch bản này, như crossing/occlusion T3 và re-entry T4 (B5), chưa có số liệu.
- **Gallery 31 làm tăng bề mặt khớp nhầm.** Margin an toàn của non-A còn 0,09 so với ngưỡng 0,76. Margin này cần được theo dõi trong SITL và trong T3.

## Đề xuất tiếp

A6, chưa giao, cần người dùng duyệt. Nội dung dự kiến:

1. Anti implement `FIFO31+R1+R2` vào `target_identity.py`, gồm:
   - `max_appearance_references` = 32 (31 reference + anchor), dạng parameter;
   - predicate R1 và R2 đúng như text substitution trong [../b3/counterfactual.py](../b3/counterfactual.py);
   - fixture replay tái tạo được số liệu của bảng trên.
2. Claude review diff.
3. Chạy một run SITL `tracking_3_people` mới. Run này đạt khi short return có accept, 0 wrong, và accepted không thấp hơn dải ±7% của các run OFF.

## Tái lập

Chạy từ repo root, dùng venv `yolo26`. Các script chỉ đọc capture, không ghi vào capture. `CAPS` là danh sách 19 thư mục `evaluation/results/runs/tracking_3_people_*` có `guard_trace.jsonl` và `target_identity_snapshot.py` với SHA `96971aea…`.

```bash
D=plans/evidence/target-continuity/b3_1
V=FIFO7,FIFO15,FIFO31,DIV7,DIV15,FIFO15+R1,FIFO15+R2,FIFO15+R1+R2,FIFO31+R1,FIFO31+R2,FIFO31+R1+R2
printf '%s\n' $CAPS | xargs -P 7 -I{} ../software/venvs/yolo26/bin/python -I $D/replay_policies.py "$PWD" {} "$V" > results.jsonl
python3 -I $D/evaluate_gate.py results.jsonl plans/evidence/target-continuity/b3/counterfactual_results.jsonl
```
