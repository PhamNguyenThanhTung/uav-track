# B3.1: gate chốt trước (viết trước khi chạy biến thể chính sách gallery)

Ngày 2026-11-25. Gate này được ghi lại trước khi chạy bất kỳ biến thể gallery nào. Không sửa gate sau khi đã thấy kết quả.

## Bộ dữ liệu

- **Bộ chấm:** 13 capture có đủ stage F/G, chính là danh sách run trong
  [../b3/counterfactual_results.jsonl](../b3/counterfactual_results.jsonl).
- **Bộ safety-only:** 6 capture chưa đủ stage (`181229Z`, `183905Z`, `184059Z`, `184420Z`, `184841Z`, `022554Z`). Bộ này chỉ dùng để chấm G1 và G5.
- Mọi capture đều được replay bằng chính snapshot `target_identity_snapshot.py` của nó (SHA `96971aea…`). Baseline phải tái tạo đúng số liệu của B3.

## Đã biết trước khi chốt gate

Đã biết từ đo đạc baseline (`gallery_stats`, `oracle`):

- Gallery FIFO 7 phần tử bao phủ median 1,2–8 s gần nhất khi vào LOST.
- Một gallery giữ toàn bộ lịch sử (cận trên, có tính nhân quả) nâng tỷ lệ frame LOST sạch của A đạt appearance ≥ 0,76 từ khoảng 15% lên khoảng 45%.
- Với gallery giữ toàn bộ lịch sử, B/C có appearance max 0,738 và không bao giờ đạt 0,76.

## Gate cho một biến thể

Biến thể PASS khi đạt **tất cả** các điều kiện sau so với baseline:

| # | Điều kiện |
|---|---|
| G1 | 0 wrong và 0 unknown trên toàn bộ 19 capture |
| G2 | Không capture nào trong 13 capture mất quá 5% accepted A |
| G3 | Số capture hồi được short return (≥ 1 accept A sau return trong F) **≥ 8/13**. Baseline là 6/13; R1 trong B3 đạt 8/13 |
| G4 | Tổng accepted A trên 13 capture tăng, và median Δ LOST ≤ 0 |
| G5 | Trên 19 capture, appearance lớn nhất của mọi candidate B/C có crop sạch trong frame LOST nhỏ hơn 0,76 |

## Quy tắc chọn biến thể

- Nếu nhiều biến thể PASS, chọn biến thể có **G3 cao nhất**, sau đó **Δ LOST thấp nhất**, sau đó **gallery nhỏ nhất**. Gallery nhỏ hơn nghĩa là bề mặt khớp nhầm nhỏ hơn.
- Nếu không biến thể nào PASS: báo FAIL, không giao A6, ghi lại số liệu.

## Giới hạn đã biết

- Replay offline không mô hình hoá phản hồi gimbal.
- Nhãn actor đến từ phân loại màu (HSV) của observer.
- Một biến thể PASS chỉ đủ điều kiện để làm A6 cùng một run SITL xác nhận. PASS chưa phải nghiệm thu.
