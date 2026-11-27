# B6b: phán quyết chẩn đoán offline distractor khi trang phục giống nhau

Ngày 2026-11-27, Claude review theo [b6b-distractor-diagnosis-plan.md](../../../b6b-distractor-diagnosis-plan.md). Một agent khác thực hiện P0–P5, gồm các commit `83bc232` → `6b21e8d`. Báo cáo của agent nằm ở [README.md](README.md).

## Phán quyết

**ACCEPT, có một sửa chữa ở P1.** Hai kết luận chính đứng vững sau khi kiểm độc lập:

- **P3 (c):** trên holdout, không tín hiệu nào trong stack hiện có tách được A với B/C. AUC cao nhất là 0,63.
- **P4:** 0/16 rule hoặc tổ hợp rule đạt tiêu chí "có triển vọng".

Vì vậy chọn **Hướng 3**. Không mở bước A chỉnh rule hay ngưỡng guard. Hướng đi tiếp là quyết định ở cấp dự án, xem mục cuối.

**Sửa P1.** Câu "BoT-SORT tráo ID là cơ chế mở đầu lớn nhất (55%)" **sai do định nghĩa.** Cơ chế chính là chính guard tự chuyển sang id của distractor, không phải tracker chuyển id. Chi tiết ở bên dưới.

## Kiểm độc lập

| Kiểm | Kết quả |
|---|---|
| Phạm vi | 7 commit chỉ thêm file dưới `b6b/`. Không chạm code production, evaluation hay simulation. `git diff --check` sạch | PASS |
| Test | `python3 -m pytest -q plans/evidence/target-continuity/b6b`: 8 passed | PASS |
| Rerun P0 `replay.py` | Output trùng byte với `p0/replay_fidelity.json` đã commit. Exit 1 như agent báo, do `color_b6p1` | PASS |
| Rerun P4 `rules.py` | Xem mục P4 | xem dưới |
| AUC appearance và aux tự tính | Code riêng: cosine feature với `guard.before.anchor` trong trace, trên crop `clean_crop`, `actor_fraction ≥ 0,9`, stage C–G. Holdout: anchor 0,454 / 0,471 / 0,527, aux 0,517 / 0,482 / 0,542. Cảnh màu A6 / R3: anchor 0,989 / 0,999, aux 1,000. Khớp `p3/separability.json` | PASS |
| Số đoạn sai P1 | 91 / 104 / 66 = 261 đoạn, khớp agent | PASS |
| Phân loại mở đầu P1 | Sai định nghĩa `tracker_swap`, xem dưới | FAIL, đã sửa ở đây |
| R5 | Kiểm vì sao rule đổi đúng 0,0% | Hợp lệ nhưng không thông tin, xem dưới |
| Claim "F không vào LOST" (P1.3) | Chưa kiểm độc lập | NOT RUN |

### Sửa P1: `tracker_swap` bị đếm thừa

- **Định nghĩa của agent.** `onsets.py` dòng 30–31 gán `tracker_swap` cho mọi frame mở đầu có `accepted_continuation_or_reassociation` và `before_tid == after_tid`. Nó không kiểm id đó có đang là A hay không.
- **Plan định nghĩa khác:** nhãn actor của id đang theo phải chuyển *từ A* sang B/C.
- **Đếm lại.** Trong 141 đoạn agent gọi là `tracker_swap`, chỉ có 12 đoạn có `before_tid` trùng `last_correct_a_tid`. 129 đoạn còn lại là guard accept lại một id sai mà nó đã giữ từ đoạn trước, sau một khoảng nghỉ abstain dài hơn 0,2 s. Chúng là phần tiếp nối của một lần nhầm cũ, không phải một lần nhầm mới.
- **Gộp theo episode.** Một episode tính từ lần accept A đúng tới lần accept A đúng kế tiếp. 261 đoạn gộp lại thành **34 episode**: run1 10, run2 10, run3 14. Phân loại theo đoạn đầu tiên của mỗi episode:

  | Cơ chế mở đầu episode | Episode | Frame sai | Tỉ lệ frame |
  |---|---:|---:|---:|
  | `coasting_spatial` (nhánh `require_spatial` khi chưa LOST) | 12 | 1.011 | 45% |
  | `reassociation` (chuyển id qua xác nhận 2 frame) | 15 | 769 | 34% |
  | `reacquisition` từ LOST | 3 | 321 | 14% |
  | `tracker_swap` thật (cùng id với A đúng gần nhất) | 4 | 137 | 6% |

  Episode mở đầu theo stage: A 3, C 6, D 4, E 14, F 3, G 4.
- **Tác động lên kết luận.** Không đổi hướng đi, vì P3 vẫn cho thấy không có cue để chọn đúng. Bộ rule P4 cũng đã có R6, nhắm `coasting_spatial`, và R3, nhắm `reassociation`. Cả hai đều không đạt. Riêng R4 nhắm vào một cơ chế chỉ chiếm 6% frame, nên kết quả yếu của R4 là đúng như kỳ vọng.

### R5 không bao giờ kích hoạt

- Probe trên run3: 0 accept có box gần mép, 0 lần `_r5_edge_lost_time` được đặt, 0 lần chặn.
- Trong cả run3, box được accept có x nằm trong 363–956 trên chiều rộng 1.280 và y trong 128–637 trên chiều cao 720. Gimbal luôn kéo target về giữa khung. Guard thường đã chuyển sang distractor trước khi A chạm mép, nên điều kiện của R5 không bao giờ xảy ra.
- Kết quả 0% của R5 là đúng với code, nhưng không cho biết gì về cách chặn G2. Nhận xét số 4 trong `p4/README.md` ("lỗi xảy ra trước hoặc ngay khi mất ID") đúng hướng, nhưng nguyên nhân cụ thể là box accept không bao giờ ở gần mép.

### P4

- **Chạy lại toàn bộ `rules.py`,** gồm 16 rule trên 6 capture, mất 2,5 phút. Exit 0, và `p4/results.json` sinh ra trùng byte với bản đã commit. **PASS.**
- **Chọn tham số đúng quy trình.** Tham số chọn trên run1 và run2, run3 báo cáo riêng.
- **Tiêu chí ≥ 90%.** Không rule nào giảm cả wrong lẫn accept khi A vắng ≥ 90% trên 3/3 run mà vẫn giữ ≥ 80% continuity ở cảnh màu.
  - Rule mạnh nhất về an toàn là tổ hợp đầy đủ R1..R6. Wrong giảm 77% / 83% / 96%, nhưng continuity ở cảnh màu chỉ còn 19–24%, và G3 trượt ở run3.
  - Rule giữ continuity tốt nhất là `R3_m0.08`, giữ 100% ở cảnh màu, nhưng wrong chỉ giảm 44–65%.
  - Sự đánh đổi này nhất quán với P3: khi không có cue tách được, an toàn chỉ có được bằng cách abstain nhiều hơn.
- **Lý do R1 sập continuity.** Ở cảnh màu, cosine của A so với anchor enrollment có median chỉ 0,52–0,58, theo phép đo riêng của Claude. Con số này dưới ngưỡng 0,76, vì embedding của A trôi xa anchor theo góc nhìn. Do đó guard cần gallery để giữ continuity, và cũng chính gallery là chỗ bị nhiễm ở holdout.

## Sai lệch so với plan

1. **Gate P0 lệch 1,19% ở `color_b6p1`,** vượt ngưỡng ±1%. Agent giải thích là trace rớt message `/yolo/guard_debug` lúc observer lưu ảnh mẫu P1, ở 55,3–57,17 s. Đây là capture đối chứng. Lệch nằm trước stage A, 0 wrong, và reason khớp 99,64%. Năm capture còn lại khớp 100%. **Chấp nhận.** Kết luận holdout không dựa vào capture này.
2. **R6 được thêm trước lock,** đúng như plan cho phép (tối đa 3 rule, có lý do). `locked.md` không đổi giữa `110f1bc` và `c477d18`.
3. **P1 phân loại sai `tracker_swap`,** đã sửa ở trên.

## Giới hạn

- **Một cảnh holdout cực đoan.**
  - Ba người có HS cosine 1,0, chỉ khác sọc tay áo, túi ngực, hoặc trơn. Box ở độ cao 3 m cao khoảng 300 px.
  - Kết luận (c) nghĩa là "ReID và torso cue hiện tại không tách được *cảnh này*". Nó không chứng minh guard sẽ fail khi trang phục chỉ *gần giống*, ví dụ cùng tông màu nhưng khác hoa văn, giày hay tóc.
  - Box height cho AUC 0,61–0,63. Đây là dấu hiệu yếu rằng mesh có khác nhau một chút.
- **Replay open-loop,** đúng như plan đã ghi. Rule nào abstain nhiều thì ngoài đời gimbal không bám nữa.
- **Chỉ 3 run** cùng một quỹ đạo actor.

## Hướng đi tiếp

Đây là quyết định ở cấp dự án, nên người dùng chọn. Không agent nào tự chọn.

1. **Giới hạn phạm vi vận hành.**
   - Ghi vào contract rằng an toàn identity hiện chỉ được chứng minh khi target có trang phục phân biệt về màu với distractor.
   - Mở lại B7 trong giới hạn đó, kèm failsafe mất target.
   - Chi phí nhỏ nhất.
2. **Đổi ReID hoặc thêm cue không dựa vào màu,** như dáng đi hay chiều cao 3D từ độ cao UAV.
   - Trước hết đo AUC offline của model mới trên chính crop B6. Các run B6 đã là dữ liệu phát triển, nên sau đó cần holdout mới B6c.
   - Tốn công, kết quả không chắc.
3. **Người vận hành xác nhận lại** khi guard chuyển id hoặc rời LOST trong cảnh nhiều người giống nhau. Hướng này đổi giao diện vận hành.
4. **Holdout trung gian** với trang phục cùng tông nhưng khác hoa văn. Mục đích là đo xem guard hỏng từ mức giống nhau nào, trước khi chọn giữa hướng 1 và 2.
