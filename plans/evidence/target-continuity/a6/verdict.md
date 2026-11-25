# A6: phán quyết run SITL xác nhận `FIFO31+R1+R2`

Ngày 2026-11-25, Claude chấm theo gate S0–S4 đã chốt trước trong mục A6 của [next-phase-roadmap-spec.md](../../../next-phase-roadmap-spec.md) (commit `0db5bc4`).

**Đối tượng chấm:**

- Run: `evaluation/results/runs/tracking_3_people_20261125T015148Z`, dùng code commit `3f93914`.
- Số liệu thô: [README.md](README.md), [sitl/score.json](sitl/score.json).
- Đối chứng: T2C-control OFF `tracking_3_people_20261118T175652Z`, cùng runner `run_matched_provisional.py --modes OFF`, cùng seed 0 và cùng world.

## Phán quyết

**PASS. Run xác nhận đạt cả 5 gate.** Đề xuất giữ A6.

Đây không phải nghiệm thu T2C hay sprint continuity. N = 1 run, cùng một kịch bản; T3 crossing/occlusion và T4 re-entry chưa được đo.

| # | Điều kiện | Kết quả | Đạt |
|---|---|---|---|
| S0 | Run hợp lệ | SHA snapshot = SHA `target_identity.py` @ `3f93914` (`a0b0e4b7…`); `reference_count` runtime đạt 32; có return trong F (175,636 s); cleanup landed, exit 0, không còn process sống; 0 dòng `FATAL`; provenance `diff_sha256` rỗng (không có thay đổi tracked chưa commit); `camera_provisional_mode=off` | ✅ |
| S1 | 0 wrong, 0 unknown | 0 / 0 trên 1.295 accept | ✅ |
| S2 | ≥ 1 accept A sau short return | **46 accept**, accept đầu lúc 180,2 s (4,6 s sau return). Control: 0 | ✅ |
| S3 | Accepted A > 946 (884 × 1,07) và LOST < 97,6 s | **1.295** (+46%), LOST **63,9 s** (−33,7 s) | ✅ |
| S4 | Replay bằng snapshot của chính run khớp runtime | accepted, wrong, unknown, short return và LOST đều khớp tuyệt đối | ✅ |

**Kiểm độc lập ngoài script:**

- Review diff `3f93914`: logic khớp từng ký tự với bản vá Claude đã thử; chỉ docstring khác, đúng như spec.
- Test: pytest 322 passed (N0 = 317, cộng 5).
- Kiểm tương đương: 19/19 capture; Claude chạy lại riêng T2C cũng match.
- Bản cài đặt dưới `install/` có cùng SHA với source.

## Số liệu theo stage (runtime, accept A)

| Stage | A | B | C | D | E | F | G |
|---|---:|---:|---:|---:|---:|---:|---:|
| Control `175652Z` | 204 | 43 | 49 | 77 | 250 | 36 | 66 |
| A6 `015148Z` | 298 | 100 | 105 | 123 | 406 | 62 | **56** |

- Stage G có ít accept hơn control (56 so với 66), nhưng accept đầu tiên trong G đến sớm hơn: 222,5 s, tức 4,9 s sau return, so với 232,7 s ở control (11,8 s sau return).
- Đây là run closed-loop: gimbal nhìn theo hướng khác nên thời điểm return cũng khác (F 175,6 s so với 179,5 s; G 217,5 s so với 220,9 s). Vì vậy so sánh từng stage trên một run đơn lẻ không đủ để kết luận. Gate cũng không dựa trên con số này.
- Non-A appearance lớn nhất ở frame LOST có crop sạch: 0,619, còn cách ngưỡng 0,76 một khoảng 0,14.

## Hiệu năng

- Độ trễ mỗi frame, median / p95: `processing_ms` 29,4 / 80,9, so với 26,6 / 75,3 ở control; `tracker_ms` 12,0 / 65,7, so với 10,4 / 60,7.
- FPS 24,1, so với 26,0.
- Run `160754Z` (gallery 8, ngày 2026-11-21) cũng ở mức 28,3 / 78,8 ms và 22,5 fps. FPS của 15 capture có `production_summary.json` dao động 16,5–26,5. Vì vậy chưa thấy chi phí do gallery 32 tách được khỏi nhiễu giữa các run.

## Giới hạn và việc tiếp theo

- **N = 1.** Nhiễu accepted giữa các run OFF là ±7%, trong khi mức tăng đo được là +46%, lớn hơn nhiều. Nhưng một run chưa cho phân phối. Nếu cần con số có khoảng tin cậy, đó là việc của B2: một matrix N run so A6 với gallery 8.
- **Một kịch bản, nhãn actor theo màu HSV.** Gallery lớn hơn làm tăng bề mặt khớp nhầm. Tình huống rủi ro nhất là T3 crossing/occlusion (B5), lúc reference có thể bị nhiễm.
- Short return T2C đã hết là blocker ở mức một run SITL. Bước kế hợp lý:
  - A4: cập nhật `PROGRESS.md` cùng kết quả B1, B3, B3.1, A6;
  - sau đó B5: thiết kế T3/T4 với gate chốt trước.
