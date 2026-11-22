# B1 — Verdict T2D.2 (rerun OFF×3, canonical hold reference)

Ngày: 2026-11-22. Người đánh giá: Claude (B1 trong [next-phase-roadmap-spec.md](../../../next-phase-roadmap-spec.md)).
Dữ liệu: [README.md](README.md), `off{1,2,3}_provenance.json`, [analysis/](analysis/), và
`world_snapshots.jsonl`, `hover_ready.json`, `pre_enrollment_telemetry.csv` trong từng run dir.

## Kết luận

**T2D.2: FAIL** theo gate đã chốt trước trong [../t2d/contract.md](../t2d/contract.md)
(vị trí UAV ban đầu lệch ≤ 2 cm, attitude ≤ 0.01 rad, đo bằng Gazebo ground truth tại sim 39 s).

| Cặp | Δ vị trí 3D | Δ XY | Δ Z | Δ attitude |
|---|---|---|---|---|
| OFF-1 / OFF-2 | 0.0879 m | 0.0146 m | 0.0867 m | 0.0528 rad |
| OFF-1 / OFF-3 | 0.0902 m | 0.0070 m | 0.0899 m | 0.0330 rad |
| OFF-2 / OFF-3 | 0.0218 m | 0.0216 m | 0.0032 m | 0.0199 rad |

Đo lại độc lập từ `world_snapshots.jsonl`, trùng với `analysis/reproducibility_summary.json`
(max 0.0902 m / 0.0528 rad).

## Nguyên nhân: bias ước lượng của PX4, không phải controller

So sánh trạng thái **PX4 ước lượng** (`pre_enrollment_telemetry.csv`, NED) với **ground truth Gazebo**
tại sim ≈ 39 s:

| Run | PX4 ned_z | PX4 heading | Gazebo z | Gazebo yaw |
|---|---|---|---|---|
| OFF-1 | −3.0022 | 1.6760 | 2.9698 | −0.0120 |
| OFF-2 | −3.0026 | 1.6734 | 3.0565 | −0.0648 |
| OFF-3 | −2.9986 | 1.6736 | 3.0597 | −0.0449 |

- Theo ước lượng của chính PX4, ba run hội tụ về cùng một điểm: Z lệch ≤ 4 mm, heading lệch ≤ 3 mrad.
  Controller và hold reference làm đúng việc của chúng.
- Ground truth lệch 9 cm theo Z và 53 mrad theo yaw. Vậy sai số nằm ở offset giữa ước lượng
  EKF và thực tế, và offset này khác nhau giữa các run. ned_z lúc khởi động đã lệch nhau
  (−0.015 / +0.183 / +0.081 m), khớp với giả thuyết bias baro (Z) và mag (heading) được khởi tạo
  khác nhau mỗi run.
- Trong mỗi run, các offset này ổn định. Trong cửa sổ sim 30–39 s, Z sd chỉ 1.4–1.8 cm và yaw sd
  ≤ 1.6 mrad, nên phần lệch giữa các run không phải do dao động hover mà là offset cố định riêng
  của từng run.
- XY: lệch giữa các run 0.7–2.2 cm, nhỏ hơn dao động XY trong một run (range 4.7–12 cm trong
  sim 34–39 s). Hold reference đã giải quyết XY (T2D.1: 4.42 cm, T2D: tới 7.3 cm).

Hệ quả là gate 2 cm / 0.01 rad trên ground truth **không thể đạt được** chỉ bằng thay đổi phía
controller. Gate này cũng mâu thuẫn với contract readiness của chính dự án: `HOLD_TOLERANCE_Z_M=0.10`
và `HOLD_TOLERANCE_YAW_RAD=0.03` (trong `evaluation/scenario_contract.py`) chấp nhận các trạng thái
mà pairwise gate từ chối. Muốn đạt gate thì phải cố định nhiễu/bias cảm biến của PX4 SITL hoặc
dùng ground-truth/external-vision cho EKF. Cả hai đều chạm vào `../software` hoặc thay đổi mô hình
cảm biến, nằm ngoài phạm vi sprint.

## So sánh lịch sử (cùng phép đo, sim 39 s)

| Bộ | Max Δ vị trí | Max Δ XY | Max Δ Z | Max Δ attitude |
|---|---|---|---|---|
| T2D | 0.1104 m | 0.0731 m | 0.0828 m | 0.0544 rad |
| T2D.1 | 0.0442 m | 0.0441 m | 0.0136 m | 0.0199 rad |
| T2D.2 rerun | 0.0902 m | 0.0216 m | 0.0899 m | 0.0528 rad |

Δ Z và Δ attitude dao động mạnh giữa các bộ (T2D.1 tình cờ thấp), đúng như dự đoán khi bias
ngẫu nhiên theo từng run. Bộ T2D chỉ có snapshot tại sim 39 s nên không tính được dao động trong run.

## Các kiểm tra phụ

- **Cờ `replay_mismatch_zero=false` là lỗi của analyzer, không phải lỗi dữ liệu.**
  `evaluation/analyze_t2d1.py` lưu `native_replay_mismatches` dạng list (`[]`), sau đó so sánh
  `== 0`, nên luôn trả về False. Cả ba run đều có list rỗng, tức 0 mismatch. Nhãn verdict của
  analyzer ("T2D.1 FAIL …") cũng là tên cũ của script. Analyzer được giữ nguyên để không làm đổi
  evidence đã sinh ra.
- **A2 chạy đúng ở runtime:** ba run đều ở mode `off`, gimbal nhận 0 box provisional, land,
  disarm và cleanup đều OK, exit 0.
- **Readiness:** hover ready lúc sim 27.06 / 23.20 / 25.42 s, trước deadline 39 s. Enrollment
  person_a lúc 40.0 s ở cả ba run. Actor parity 0.0 m.
- **T2D.2 cũ (bộ GPU-failed):** hai run có `hover_ready.passed=true` (26.65 s, 32.79 s) nhưng vẫn
  có `contract_failure.json` "readiness deadline missed" lúc 39 s. Đây không phải mâu thuẫn:
  readiness bao gồm cả perception/camera, mà ở bộ đó perception không lên được do lỗi GPU. Bộ
  rerun thay thế bộ này.
- **Nhiễu kết quả tracking giữa các run OFF giống hệt nhau:** trusted accepted 767 / 884 / 782
  (±7% quanh trung bình), time LOST 99.3–112.8 s. Mọi so sánh OFF/SHADOW/ON sau này phải vượt
  được mức nhiễu này.

## Nhánh tiếp theo

Theo time-box trong spec: **dừng hướng pairwise reproducibility.** Không mở thêm vòng T2D nào để
cố đạt 2 cm.

1. **Làm B3 ngay.** Phân tích root cause short-return trên `tracking_3_people_20261118T174738Z`
   từ 179.636 s. Đây là phân tích log đơn lẻ, có tính quyết định, không phụ thuộc tính tái lập
   pairwise.
2. **Hoãn B2 (thiết kế thống kê N-run).** Với nhiễu ±7% trên accepted và ~4.5 phút mỗi run,
   muốn phát hiện một hiệu ứng nhỏ cần khoảng ≥ 8–10 run mỗi nhánh. Chỉ đáng làm khi đã có một
   thay đổi ứng viên (từ B3/B4) cần đo. Khi đó, so sánh theo phân phối metric (median, IQR, kiểm
   định rank), không theo gate pose 2 cm.
3. Nếu sau này cần lại tính tái lập pose, cách thực tế là đổi gate sang ước lượng PX4 (đã đạt
   ≤ 4 mm / 3 mrad) hoặc nới gate truth cho khớp với hold tolerance. Đó là quyết định của người
   dùng, không tự động áp dụng.
