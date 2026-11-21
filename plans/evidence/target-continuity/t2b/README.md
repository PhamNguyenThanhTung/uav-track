# T2B — counterfactual replay trên capture T0

Replay từ enrollment khớp toàn bộ **5.127 event** giữa snapshot T0 và trace về state, raw ID, output bbox, reason và candidate diagnostics. Tổng baseline có **1.145 accepted đúng A**, 0 wrong và 0 unknown. Trong yaw có **117 visible A, 117 fresh A, 56 accepted đúng và 61 abstain**, tất cả frame abstain có raw ID A là `1`. Số liệu duration và từng stage khớp T1 đã hiệu chỉnh. [Summary tính từ replay](../../../../evaluation/results/runs/tracking_3_people_20261118T014217Z/t2b/summary.json)

## Counterfactual matrix

| Candidate | Total accepted đúng | Yaw accepted | Wrong | Unknown | LOST (s) | Visible interruption cả trace (s) | Static Δ | Crossing Δ | Occlusion Δ | Repeated crossing Δ | Re-entry Δ short / long |
|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| Baseline | 1.145 | 56/117 | 0 | 0 | 67,268 | 122,256 | 0 | 0 | 0 | 0 | 0 / 0 |
| A, refresh geometry | 1.220 | 93/117 | 0 | 0 | 83,432 | 119,368 | +70 | −21 | −45 | +24 | −18 / +19 |
| B, same-ID continuation | 1.271 | 97/117 | 0 | 0 | 76,700 | 117,228 | +7 | −1 | −3 | +68 | −18 / +6 |
| C, giữ pending qua một dip | 1.148 | 56/117 | 0 | 0 | 67,268 | 122,156 | +1 | 0 | +1 | +1 | 0 / 0 |
| A+B | 1.341 | 117/117 | 0 | 0 | 85,464 | 114,988 | +97 | −16 | −26 | +51 | −18 / +19 |

| Candidate | Yaw accepted Δ (tương đối so với 56) | Yaw interruption (s) | Yaw interruption Δ | Interruption cả trace Δ | LOST cả trace Δ | LOST → TRACKING |
|---|---:|---:|---:|---:|---:|---:|
| Baseline | 0 (0%) | 2,068 | 0 s (0%) | 0 s (0%) | 0 s (0%) | 11 |
| A | +37 (+66,07%) | 0,800 | −1,268 s (−61,32%) | −2,888 s (−2,36%) | +16,164 s (+24,03%) | 16 |
| B | +41 (+73,21%) | 0,700 | −1,368 s (−66,15%) | −5,028 s (−4,11%) | +9,432 s (+14,02%) | 10 |
| C | 0 (0%) | 2,068 | 0 s (0%) | −0,100 s (−0,08%) | 0 s (0%) | 11 |
| A+B | +61 (+108,93%) | 0,000 | −2,068 s (−100%) | −7,268 s (−5,94%) | +18,196 s (+27,05%) | 18 |

| Candidate | Static | Crossing | Occlusion | Repeated | Short exit/re-entry cả F | Long exit/re-entry cả G | Sau short return | Sau long return |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| Baseline | 230 | 80 | 125 | 294 | 67 | 27 | 18 | 27 |
| A | 300 | 59 | 80 | 318 | 27 | 46 | 0 | 46 |
| B | 237 | 79 | 122 | 362 | 30 | 33 | 0 | 33 |
| C | 231 | 80 | 126 | 295 | 67 | 27 | 18 | 27 |
| A+B | 327 | 64 | 99 | 345 | 40 | 46 | 0 | 46 |

Re-entry tính từ đầu cửa sổ visible liên tục sau exit đến hết stage F/G, lần lượt event 3648 @ 178,836 s và 4745 @ 219,668 s. Baseline accept đầu sau 1,500 s ở short và 1,700 s ở long. A, B và A+B mất toàn bộ 18 accept sau short return. Ở long return, accept đầu chậm tới 7,400 s với A và A+B, 13,568 s với B. C giữ mốc cả hai return. [Matrix CSV](../../../../evaluation/results/runs/tracking_3_people_20261118T014217Z/t2b/matrix.csv)

## Điều gì thay đổi

- **A — geometry/history và refresh.** Chỉ mở đường fallback cho geometry trust trong `_accept`, giữ các ngưỡng admission và reference refresh. Fallback xét same-ID fresh, clean và non-truncated, motion hợp lệ trong limit, auxiliary ≥ 0,90, overlap latch clear, không có competitor theo bằng chứng appearance/auxiliary hoặc motion/auxiliary. Nó đòi đúng một detection khớp IoU > 0,90 và raw bbox có chiều cao trong ±10%, chiều rộng trong ±25% so với raw bbox lúc history append gần nhất. Điều kiện dùng bbox trace làm proxy cho crop đủ đầy. A có 156 geometry refresh trực tiếp, 103 trong số đó đồng thời append reference. Yaw giảm A appearance dưới ngưỡng từ **53 xuống 21** (−32, −60,38%), tăng gallery append từ 42 lên 87 và có 46 event yaw khác baseline về reference update, tính cả nguồn composite. Tại 679 @ 60,336 s, A append history và reference ở nơi baseline giữ giá trị event 678. Tại 722 @ 62,000 s, A chấm 0,965 và accept, baseline chấm 0,731 và abstain với `vertical_path`. Thử nghiệm thay history và gallery qua cùng một điều kiện, nên mức đóng góp riêng của từng state chưa được tách.
- **Contamination audit của A.** Các update trực tiếp không có nguồn actor sai/unknown, ambiguous, truncated, crop bẩn, overlap latch hay competitor trong log. Tuy nhiên **14 lần append recovery thay đổi** so với baseline có overlap latch bật trước update, gồm 4 ở occlusion, 8 ở repeated crossing và 2 ở long re-entry. Cả 42 input của 14 composite đều mang nhãn A và crop flags sạch. Dấu latch đánh dấu bối cảnh dễ nhiễm. Capture thiếu ground truth ảnh/mask để kết luận mức nhiễm thực tế. [Reference updates của A](../../../../evaluation/results/runs/tracking_3_people_20261118T014217Z/t2b/A/reference_update_differences.jsonl) · [Các nguồn bị gắn cờ](../../../../evaluation/results/runs/tracking_3_people_20261118T014217Z/t2b/A/reference_risk_flags.jsonl)
- **B — same-ID continuation.** Chỉ cho qua predicate appearance của continuation khi A theo state guard vẫn là accepted raw ID, quan sát fresh duy nhất cho ID đó, crop sạch và không truncated, motion đạt cả hard gate và residual, auxiliary ≥ 0,90, không ambiguity, overlap latch hay competitor hợp lệ. Phạm vi gồm TRACKING/UNCERTAIN và dưới 0,5 s từ lần accept gần nhất. Nhánh LOST/recovery, new-ID và các confirmation count dùng policy snapshot. Yaw thêm 51 accept tại frame baseline abstain và mất 10 accept baseline, net +41. Nhánh B chấp nhận 29 yaw frame có điểm appearance dưới ngưỡng. [Quyết định thay đổi của B](../../../../evaluation/results/runs/tracking_3_people_20261118T014217Z/t2b/B/changed_decisions.jsonl)
- **C — một dip.** Giữ count 1 của same-ID continuation qua đúng một frame appearance dip, tối đa 100 ms từ frame positive trước. Frame tiếp theo vẫn phải vượt appearance và các gate của continuation, với same fresh ID và bằng chứng sạch để dùng count đã giữ. Yaw giữ count ở 725, 798 và 830, rồi reset ở 726, 799 và 831 khi appearance vẫn dưới ngưỡng. Baseline và C cùng có năm continuation pending, hai recovery pending và ba lần reset trong yaw. C thêm một accept ở mỗi stage static, occlusion và repeated crossing. [Timeline pending và appearance của C](../../../../evaluation/results/runs/tracking_3_people_20261118T014217Z/t2b/C/frames.jsonl)
- **A+B.** Hai hook thay đổi hai predicate riêng, nên tổ hợp được chạy sau khi cả A và B qua identity safety. Tổ hợp đạt 117/117 yaw nhưng làm giảm crossing và occlusion, mất accept sau short return và tăng LOST tổng 18,196 s. [Quyết định thay đổi của A+B](../../../../evaluation/results/runs/tracking_3_people_20261118T014217Z/t2b/A+B/changed_decisions.jsonl)

## Chấm và tái lập

Safety trên mỗi output có bbox: join đúng một observation fresh theo raw ID, kiểm bbox khớp chính xác với bbox đã được observer gắn nhãn. Với bbox trùng output gốc, kiểm thêm `accepted_actor` đã ghi. Nhãn HSV và stage ở phía evaluator. Cả bốn variant qua **0 wrong / 0 unknown** và mỗi thư mục có `safety_mismatches.jsonl` để lưu event/timestamp nếu phát sinh. Đây là kết quả safety trên capture local có trang phục phân biệt bằng màu. [Frames baseline](../../../../evaluation/results/runs/tracking_3_people_20261118T014217Z/t2b/Baseline/frames.jsonl)

Visibility lấy từ T1 gắn cố định theo source key. Duration cộng theo thứ tự toàn trace rồi gán về stage bằng helper T1. Gate chọn variant yêu cầu yaw accepted tăng, interruption ở yaw và toàn trace giảm, LOST tổng không tăng và từng stage A–G không giảm accepted hoặc tăng LOST/interruption. Hai cửa sổ re-entry cũng phải giữ số accept và thời điểm accept đầu. A, B và A+B fail stage/LOST. C fail yaw.

Code offline dùng snapshot capture, chèn hook trong bộ nhớ và chỉ ghi evidence mới. Mỗi candidate có toàn bộ `frames.jsonl` (reason, appearance, pending, gallery/history) cùng `changed_decisions.jsonl`, `reference_update_differences.jsonl`, `reference_risk_flags.jsonl` và `safety_mismatches.jsonl`. Replay dùng coasting 2,5 s. So khớp debug dùng `atol=rtol=1e-6`; identity join dùng bbox exact.

```bash
CAPTURE=evaluation/results/runs/tracking_3_people_20261118T014217Z
../software/venvs/yolo26/bin/python -B evaluation/replay_target_continuity.py \
  --capture "$CAPTURE" --output-dir "$CAPTURE/t2b"
```

Khi tái lập, truyền thư mục output mới. Kết quả kiểm tra **88 focused tests PASS** gồm harness, T1, target identity và target guard pipeline. Trace, snapshot và tracked diff có cùng SHA-256 trước/sau. Phạm vi kiểm chứng là một trace offline, chưa có holdout hoặc SITL.

**T2B INCONCLUSIVE — no candidate improves continuity safely**
