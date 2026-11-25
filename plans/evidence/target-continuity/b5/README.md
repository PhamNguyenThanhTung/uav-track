# B5: chẩn đoán crossing/occlusion (T3) và re-entry (T4) trên guard A6

Ngày 2026-11-25, Claude thực hiện bước B5 trong [next-phase-roadmap-spec.md](../../../next-phase-roadmap-spec.md), theo mục T3/T4 của [target-continuity-sprint-spec.md](../../../target-continuity-sprint-spec.md). B5 chỉ phân tích offline trên capture có sẵn, không sửa code và không chạy SITL mới.

## Kết luận

1. **Không có bằng chứng cho một rule guard mới ở T3 hay T4.** Trong cảnh hiện tại, các cơ chế mà T3/T4 định nhắm (overlap latch, reference contamination, pending/reset khi re-entry) đều không còn là nút thắt sau A6. Vì vậy B5 không đề xuất bước A sửa code nào.
2. **T3 đạt yêu cầu trên cảnh này,** với 2 run A6 so với 1 run control:
   - Accepted A tăng ở cả C, D và E.
   - 0 nhận nhầm, 0 không rõ.
   - Sau khi A tách khỏi người khác, guard bắt lại trong tối đa 0,63 s.
   - Không có reference nào học từ người khác hoặc từ crop lẫn.
3. **T4 đạt yêu cầu ở mọi return đo được.** Có 3 return: F và G của A6, G của R3. R3 không có return F hợp lệ, vì gimbal giữ A trong khung hình.
   - Từ lúc có candidate A mạnh tới lúc accept: 0,06–0,53 s. Control: 5,6 s ở G, và không accept được ở F.
   - Phần trễ còn lại (3,4–4,9 s sau return) nằm trước khi có candidate mạnh. Lúc đó A bị cắt ở mép khung hình hoặc chồng lên người khác, và abstain là đúng.
4. **Rủi ro thật chưa đo được trong cảnh này.** Phần mất còn lại trên frame A đã tách chủ yếu do ReID appearance tụt dưới 0,76. Tín hiệu duy nhất tách A khỏi B/C ở những frame đó là torso cue (aux), mà aux là mô tả màu áo, cùng loại tín hiệu với nhãn HSV dùng để chấm. Mọi rule dựa trên aux sẽ trông hoàn hảo ở đây, nhưng không chứng minh được an toàn. Câu hỏi này chỉ trả lời được bằng holdout có trang phục giống nhau và nhãn độc lập, tức B6/T6.

## Dữ liệu và phương pháp

**Capture:**

| Vai trò | Run | Code guard |
|---|---|---|
| A6 | `evaluation/results/runs/tracking_3_people_20261125T015148Z` | `3f93914`, SHA snapshot `a0b0e4b7…` |
| R3 (A7 full) | `evaluation/results/runs/tracking_3_people_20261125T022152Z` | Cùng SHA; failsafe stock |
| Control | `evaluation/results/runs/tracking_3_people_20261118T175652Z` | Guard trước A6 (gallery 8) |

**Cách làm:**

- Mỗi capture được replay bằng `target_identity_snapshot.py` của chính nó. Tổng accepted A của replay khớp runtime: 1.295 / 1.356 / 884; 0 wrong, 0 unknown.
- Nhãn actor lấy từ observer (HSV).
- "A tách" (separated) nghĩa là box A có overlap với detection khác ≤ 0,18 diện tích và overlap torso ≤ 0,20. Đây là đúng định nghĩa `clean_crop` / `ambiguous_crop` của guard, áp lên box có nhãn A.

**Script:**

- [profile.py](profile.py): số liệu theo stage, đoạn trễ sau khi tách, mọi lần ghi reference, timeline re-entry.
- [gate_breakdown.py](gate_breakdown.py): điều kiện đầu tiên làm candidate A bị loại trên các frame A đã tách.
- [appearance_margin.py](appearance_margin.py): phân bố appearance/aux của A so với B/C. Chỉ để thăm dò, không phải rule đề xuất.
- [reentry_window.py](reentry_window.py): trạng thái A từ lúc return tới candidate mạnh đầu tiên.
- Output nằm trong [out/](out/).

## T3: crossing (C), occlusion (D), crossing lặp lại (E)

Số liệu theo stage. Fresh A là frame có observation A mới. Tách là frame A tách khỏi người khác.

| Stage | Run | Fresh A | Trong đó A tách | Accepted A | Accepted khi A tách |
|---|---|---:|---:|---:|---:|
| C | Control | 368 | 156 | 49 | 44 |
| C | A6 / R3 | 319 / 321 | 142 / 146 | **105 / 97** | 86 / 79 |
| D | Control | 494 | 167 | 77 | 60 |
| D | A6 / R3 | 432 / 441 | 154 / 167 | **123 / 141** | 73 / 83 |
| E | Control | 1.449 | 534 | 250 | 202 |
| E | A6 / R3 | 1.255 / 1.288 | 475 / 499 | **406 / 376** | 256 / 236 |

**Overlap latch, sau khi tách:**

- Đoạn trễ sau tách là chuỗi frame A đã tách nhưng chưa được accept, ngay sau một frame A bị chồng.
- Số đoạn: control 112, A6 87, R3 85.
- Đoạn dài nhất: control 0,67 s, A6 0,44 s, R3 0,63 s.
- `unresolved_overlap_single_candidate` chỉ chiếm 35–39 frame trên khoảng 480 frame A tách ở E.
- Latch không phải nút thắt.

**Reference contamination:**

- Tổng số lần ghi reference: A6 365, R3 397, control 300.
- Tất cả đến từ crop có nhãn `person_a`.
- Không lần ghi nào có `actor_fraction` < 0,9.
- Cosine lớn nhất giữa một reference đã ghi và crop B/C sạch trong cùng stage: 0,683 (A6), 0,685 (R3), 0,645 (control). Cả ba đều dưới ngưỡng 0,76.

**Frame A tách nhưng không được accept** (C–E, A6 / R3):

| Trạng thái guard | Điều kiện loại đầu tiên | A6 | R3 |
|---|---|---:|---:|
| LOST | appearance < 0,76 | 84 | 88 |
| LOST | đang pending xác nhận reacquisition | 37 | 36 |
| TRACKING / UNCERTAIN | appearance < 0,76 | 119 | 123 |
| TRACKING / UNCERTAIN | motion, chủ yếu `vertical_path`; `height_ratio` ở R3 | 64 | 118 |
| TRACKING / UNCERTAIN | pending xác nhận hai frame | 47 | 33 |

Ở các frame A bị chồng (55–65% số frame có A), guard abstain là đúng theo thiết kế an toàn. T3 không nhắm tới các frame đó.

## Biên appearance / aux giữa A và B/C

Gộp hai run code A6, stage C–G, chỉ crop sạch, không mơ hồ, không bị cắt, đã tách.

| | n | Appearance trung vị | Appearance max | Aux trung vị | Aux max |
|---|---:|---:|---:|---:|---:|
| A | 2.126 | 0,815 | 0,975 | 0,980 | 1,000 |
| B/C | 5.573 | 0,411 | **0,683** | 0,337 | **0,820** |

- 661 crop A có appearance < 0,76.
- Ví dụ, một thanh "aux ≥ 0,90 và appearance ≥ 0,60" sẽ cứu thêm 418 crop A mà không cho crop B/C nào qua. Control cũng cho kết quả tương tự: thêm 317 crop A, 0 crop B/C.
- **Đây không phải đề xuất.** Aux là histogram màu vùng torso, còn nhãn actor được gán theo màu áo, nên biên sạch này là hệ quả của cách dựng cảnh.
- Sprint spec cấm hạ ngưỡng ReID toàn cục và đòi appearance độc lập. Một rule như vậy cần holdout có trang phục giống nhau mới đánh giá được.

## T4: re-entry

Return là thời điểm A thấy được trở lại sau ít nhất 1 s không thấy. Strong là candidate A đầu tiên sạch, không bị cắt, có conf ≥ 0,60, appearance ≥ 0,76 và aux ≥ 0,90.

| Return | Run | Fresh A sau return | Strong sau return | Accept sau return | Accept sau strong |
|---|---|---:|---:|---:|---:|
| F | Control | 0,30 s | 5,93 s | không accept trong F | — |
| F | A6 | 2,03 s | 4,50 s | **4,56 s** | **0,064 s** |
| G | Control | 0,17 s | 6,17 s | 11,77 s | 5,60 s |
| G | A6 | 2,83 s | 4,40 s | **4,93 s** | **0,532 s** |
| G | R3 | 1,50 s | 3,34 s | **3,40 s** | **0,064 s** |

- Mốc tham khảo trong sprint spec (trace final tháng 10, code khác) là 1,784 s cho short return và 0,728 s cho long return, tính sau strong. Cả ba return của code A6 đều dưới mốc này.
- Không accept B/C trong lúc A vắng mặt: 0 wrong.
- **Trạng thái A từ return tới strong:**

  | Run | Return | Không thấy A (nhấp nháy) | Không có detection A | Bị cắt mép | Bị chồng | Appearance < 0,76 |
  |---|---|---:|---:|---:|---:|---:|
  | A6 | F | 18 | 37 | 11 | 44 | 18 |
  | A6 | G | 62 | 14 | 17 | 19 | 0 |
  | R3 | G | 25 | 14 | 22 | 24 | 1 |

  Ở control, `not_clean` chiếm áp đảo (112 và 117 frame). Đây là trạng thái thật của cảnh: A đi vào gần người khác, hoặc ở mép khung hình. Không có bằng chứng cho một reset pending sai.
- **Return → fresh A ở A6 chậm hơn control** (1,5–2,8 s so với 0,2–0,3 s). Đây là run closed-loop: gimbal nhìn theo hướng khác, nên A trở lại khung hình theo cách khác, và trùng với lúc nhãn thấy A nhấp nháy. Một phần trễ thuộc detector/khung hình (T5), không thuộc guard. Với N nhỏ, chưa tách được phần này.

## Gate T3/T4 trong sprint spec, đối chiếu

| Gate | Kết quả | Ghi chú |
|---|---|---|
| T3: tăng accepted đúng hoặc rút gián đoạn sau tách; giữ baseline C/D; 0 wrong/unknown | Đạt trên 2/2 run | So khác run (closed-loop), không cùng input. Mức tăng +50% tới +114% lớn hơn nhiều so với nhiễu ±7% giữa các run OFF |
| T3: hai ca regression bắt buộc | Đã có sẵn | `test_strong_overlap_never_confirms_or_updates_gallery_even_with_unique_embedding`, `test_overlap_with_unconfirmed_detector_person_blocks_output_and_reference_updates`, `test_disappearing_neighbor_blocks_contaminated_crop_until_association_is_stable` trong `src/uav_perception/test/` |
| T4: mọi return về đúng A; delay sau strong giảm ở ≥ 1 return; delay khác không tăng; không accept distractor | Đạt trên 3 return | Delay return → fresh A tăng, nhưng thuộc upstream (xem trên). Delay return → accept giảm |
| Giữ gate T2 (yaw) | Không đo lại trong B5 | Stage B: A6 có 100 accept A, control 43 |

## Giới hạn

- **N nhỏ:** 2 run code A6, 1 run control, 3 return. Một cảnh, ba người mặc áo khác màu, nhãn HSV.
- **So khác run, không cùng input.** Sprint spec yêu cầu so cùng input cho policy guard. B5 không so policy mới nên không cần, nhưng các con số trên không phải so sánh cặp.
- **Định nghĩa "A tách" dựa trên detection box.** Một người che A mà detector không phát hiện sẽ không được tính là overlap. `actor_fraction` ≥ 0,9 ở mọi lần ghi reference là kiểm chéo cho trường hợp này.

## Đề xuất bước kế (chưa giao, cần người dùng duyệt)

**B6: thiết kế holdout T6.** Đây là bước duy nhất trả lời được câu hỏi an toàn còn mở:

- **Cảnh mới,** gồm người mặc gần giống nhau, A bị che một phần, crossing, short exit và long exit.
- **Nhãn độc lập với màu,** ví dụ instance/segmentation mask của Gazebo nếu có, hoặc nhãn từ pose actor chiếu lên ảnh. Phần này cần khảo sát trước.
- **Gate chốt trước khi chạy,** gồm 0 wrong/unknown, enrollment đúng, và coverage/recovery không thấp hơn baseline cùng cảnh.
- **Một bước A riêng cho world và actor.** Anti dựng theo spec Claude viết.

Một rule "aux + appearance thấp" chỉ nên xét sau khi holdout cho thấy aux vẫn tách được A khỏi người mặc giống. Nếu cần khoảng tin cậy cho các con số trên, đó là B2 (matrix N run). B2 không chặn B6.
