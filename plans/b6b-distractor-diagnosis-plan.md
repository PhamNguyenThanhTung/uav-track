# Plan B6b: chẩn đoán offline vì sao guard nhận nhầm distractor khi trang phục giống nhau

Ngày viết: 2026-11-27, Claude. Trạng thái: **PLAN, chưa triển khai.** Plan này viết để giao cho một agent khác thực hiện. Agent đó phải đọc `AGENTS.md` trước.

## 1. Vì sao cần bước này

B6 ([b6/verdict.md](evidence/target-continuity/b6/verdict.md)) FAIL ở cả 3 run holdout. Cảnh có ba người mặc cùng bộ đồ xám, nhãn chấm lấy từ segmentation của simulator.

| Run | Accept A | Nhận nhầm | Accept khi A vắng |
|---|---:|---:|---:|
| run1 | 705 | 860 | 303 |
| run2 | 387 | 843 | 297 |
| run3 | 834 | 535 | 224 |

**Những gì đã biết từ verdict:**

- Khoảng 96% accept nhầm có reason `accepted_continuation_or_reassociation`. Chỉ 17–34 frame mỗi run là `reacquired_enrolled_identity`.
- Accept nhầm bắt đầu từ rất sớm, lúc 59–61 s ở stage A/B, và dồn nhiều nhất ở E, F, G.
- Trên crop sạch, đã tách rời, appearance của A và B/C trùng nhau, median 0,74–0,77. Aux cũng vậy, 0,96–0,97. Ở cảnh màu (B5), A là 0,815 so với B/C tối đa 0,683, còn aux tách hoàn toàn.
- Baseline guard trước A6 cũng sai trên cùng trace (212–403 wrong).

**Câu hỏi B6b phải trả lời:**

1. Đoạn sai bắt đầu bằng cơ chế nào? Ứng viên:
   - BoT-SORT chuyển `tracker_id` đang theo sang người khác, và guard tiếp tục theo id đó.
   - Guard reassociate sang một id mới qua bước xác nhận 2 frame.
   - Guard reacquire từ LOST.
   - Đường coasting `require_spatial`.
2. Khi A rời FOV, tại sao guard không abstain mà tiếp tục accept B/C?
3. Sau accept nhầm đầu tiên, reference gallery có học từ B/C không, và điều đó có làm các lần sai sau dễ hơn không?
4. Trong dữ liệu đang có (ReID feature, torso cue, chuyển động, kích thước box), **có tín hiệu nào còn tách được A với B/C không?** Hay identity về bản chất không giải được bằng ngoại hình trong cảnh này, và an toàn chỉ đạt được bằng cách abstain?
5. Với một danh sách rule ứng viên **chốt trước**, mỗi rule đổi an toàn và continuity ra sao, trên cả holdout lẫn cảnh màu?

**B6b không làm:**

- Không sửa guard, tracker, detector, ngưỡng hay config production.
- Không chạy SITL mới.
- Không tuyên bố đã sửa được lỗi. Rule nào có triển vọng chỉ được ghi là **đề xuất**, sau đó cần một bước A có spec riêng và một holdout mới (B6c), vì 3 run B6 từ giờ là dữ liệu phát triển.

## 2. Ràng buộc chung

- **Chỉ tạo file mới dưới `plans/evidence/target-continuity/b6b/`.** Không sửa file nào khác, kể cả:
  - `src/uav_perception/**`, `evaluation/**`, `simulation/**`;
  - capture trong `evaluation/results/runs/`;
  - evidence cũ của B5 và B6.

  Muốn dùng lại script của B5 hay B6 thì copy sang `b6b/` rồi sửa bản copy.
- **Replay bằng `target_identity_snapshot.py` của chính capture,** giống cách `b5/profile.py` làm (`exec` snapshot vào module tạm). Rule ứng viên ở P4 cài bằng subclass hoặc wrapper trong script của `b6b/`, không sửa snapshot.
- **Script chạy được từ repo root bằng đường dẫn tương đối,** không chứa đường dẫn tuyệt đối theo máy. Chạy Python bằng `python3 -I`.
- **Mỗi script có test nhỏ** cho phần logic phân loại (đặt trong `b6b/`), chạy bằng `python3 -m pytest -q plans/evidence/target-continuity/b6b`.
- **Commit local theo từng phase,** không push.
- **Báo cáo mỗi phase** theo mẫu ở mục 5 của [next-phase-roadmap-spec.md](next-phase-roadmap-spec.md).

**Dữ liệu dùng:**

| Vai trò | Capture | Nhãn |
|---|---|---|
| Holdout run1 | `evaluation/results/runs/tracking_3_people_20261125T045424Z` | segmentation |
| Holdout run2 | `evaluation/results/runs/tracking_3_people_20261127T013012Z` | segmentation |
| Holdout run3 | `evaluation/results/runs/tracking_3_people_20261127T013457Z` | segmentation |
| Cảnh màu, A6 | `evaluation/results/runs/tracking_3_people_20261125T015148Z` | HSV |
| Cảnh màu, R3 (A7) | `evaluation/results/runs/tracking_3_people_20261125T022152Z` | HSV |
| Cảnh màu, B6 P1 | `evaluation/results/runs/tracking_3_people_20261125T033438Z` | segmentation và HSV |

Nhãn actor của mỗi box lấy từ `observations[].actor_label` trong `guard_trace.jsonl`, join theo `track_id`. **Nhãn chỉ dùng để chấm, không bao giờ được đưa vào manager khi replay.**

## 3. Các phase

Thứ tự bắt buộc là `P0 → P1 → P2 → P3 → P4 → P5`. P0 là cổng khả thi: nếu fail thì **dừng** và báo cáo.

### P0: Kiểm độ trung thực của replay

- Replay cả 6 capture bằng snapshot của chính nó.
- **Gate:** tổng accept A, wrong và unknown của replay trùng runtime trên từng capture. Lệch tối đa ±1% mỗi số, và phải giải thích được (ví dụ frame watchdog). Số runtime của 3 run holdout lấy từ `b6/p4/run*/score.json`.
- **Gate:** `reason` của replay trùng `guard.reason` trong trace ở ≥ 99% frame camera.
- Nếu không đạt: dừng. Mọi kết quả sau đều dựa trên replay.
- Output: `b6b/p0/replay_fidelity.json`.

### P1: Giải phẫu đoạn sai

Một **đoạn sai** là chuỗi frame liên tiếp mà guard accept B hoặc C, nghỉ không quá 0,2 s, giống cách verdict B6 dùng. Với từng đoạn, ghi frame **mở đầu** và frame accept A đúng gần nhất trước đó.

**1. Phân loại đường mở đầu**, mỗi đoạn vào đúng một lớp:

| Lớp | Điều kiện tại frame mở đầu |
|---|---|
| `tracker_swap` | `tracker_id` guard đang theo không đổi, nhưng nhãn actor của id đó chuyển từ A sang B/C, tức BoT-SORT gán id sang người khác |
| `reassociation` | Guard chuyển sang id mới sau `pending_two_frame_confirmation`, status trước là TRACKING hoặc UNCERTAIN |
| `reacquisition` | Status trước là LOST, reason `reacquired_enrolled_identity` |
| `coasting_spatial` | Đi qua `_evaluate_reacquisition(..., require_spatial=True)` khi chưa LOST |
| `other` | Ghi rõ |

**2. Ngữ cảnh tại frame mở đầu và 1 s trước đó:**

- A có thấy được không (`visible.person_a`), số candidate, và ai đang chồng box với ai;
- `clean_crop`, `ambiguous_crop`, `_overlap_unresolved`;
- `appearance`, `auxiliary_similarity`, `motion_error / motion_limit`, `motion_reason` của candidate thắng và của candidate A (nếu có);
- khoảng cách appearance giữa candidate tốt nhất và tốt nhì;
- stage, và khoảng cách thời gian tới lần thấy A gần nhất.

**3. Riêng cho G2 (accept khi A vắng):**

- Lúc A rời FOV, track A kết thúc thế nào: mất hẳn, hay id bị chuyển sang người khác ở mép khung?
- Guard có qua UNCERTAIN hay LOST trước khi accept B/C không?

**Output:**

- `b6b/p1/onsets.csv`: mỗi đoạn sai một dòng;
- `b6b/p1/summary.json`: bảng lớp × stage × run;
- tối đa 10 timeline ví dụ dạng văn bản, ưu tiên mỗi lớp một ví dụ.

Không cần ảnh, vì run P4 không lưu frame.

### P2: Reference gallery có bị nhiễm không

- Trong replay, ghi mọi lần ghi vào `_references` và `_anchor_feature`: thời điểm, đường ghi (continuation hay reacquisition), nhãn actor nguồn, `actor_fraction`.
- **Đo:**
  - tỉ lệ reference đến từ B/C theo thời gian ở mỗi run;
  - lần nhiễm đầu tiên xảy ra trước hay sau đoạn sai đầu tiên;
  - trong các đoạn sai sau đó, appearance của candidate thắng tính theo gallery bị nhiễm khác bao nhiêu so với khi chỉ tính theo anchor.
- **Đối chứng:** cùng phép đo trên 3 capture cảnh màu. B5 đã đo 0 reference nhiễm trên A6 và R3, nên đây là kiểm tra chéo.
- Output: `b6b/p2/reference_writes.csv`, `b6b/p2/summary.json`.

### P3: Còn tín hiệu nào tách được A không

Tính trên crop sạch, đã tách rời (định nghĩa giống `b5/appearance_margin.py`), cho từng run holdout và từng capture cảnh màu.

**Phép đo:** AUC A với B/C, cùng các quantile 10/50/90, cho từng tín hiệu:

| Tín hiệu | Ghi chú |
|---|---|
| Appearance so với gallery | Như guard đang dùng |
| Appearance chỉ so với anchor enrollment | |
| Max cosine so với gallery chỉ gồm reference học trong 10 s đầu | Gallery sạch |
| `auxiliary_similarity` | |
| Chiều cao box, tỉ lệ cao/rộng | Đã chuẩn hoá theo khoảng cách nếu được, nếu không thì ghi là thô |
| Lỗi chuyển động (`motion_error / motion_limit`) so với quỹ đạo A đã accept gần nhất | |

**Cận trên "không cần ngưỡng":** tại mỗi frame mở đầu đoạn sai có cả A lẫn distractor là candidate, tín hiệu nào xếp A cao hơn distractor? Đếm tỉ lệ.

**Kết luận P3 phải là một trong ba:**

- (a) có tín hiệu với AUC ≥ 0,90 trên cả 3 run holdout;
- (b) có tín hiệu với AUC trong khoảng 0,70–0,90, chỉ đủ để abstain chứ không đủ để chọn;
- (c) không có tín hiệu nào vượt 0,70.

Ghi rõ rằng cảnh holdout chỉ khác nhau ở chi tiết nhỏ: sọc tay áo của A, túi ngực của B, C trơn. Mesh copy từ cảnh cũ.

**Output:** `b6b/p3/separability.json`.

### P4: Đánh giá rule ứng viên (chốt trước)

**Trước khi chạy, commit `b6b/p4/locked.md`.** Ghi lại:

- danh sách rule và tham số của chúng;
- metric;
- cách chia dữ liệu;
- tiêu chí "có triển vọng" ở dưới.

Không được thêm rule hay đổi tham số sau khi đã xem kết quả. Nếu muốn thử thêm, ghi là **post-hoc** trong một mục riêng, và kết quả đó không được dùng làm căn cứ đề xuất.

**Rule ứng viên tối thiểu**, mỗi rule cài bằng wrapper hoặc subclass của snapshot. Agent có thể thêm tối đa 3 rule dựa trên P1–P3 trước khi lock, mỗi rule ghi rõ lý do.

| # | Rule | Nhắm vào |
|---|---|---|
| R1 | Appearance chỉ so với anchor enrollment, gallery chỉ dùng cho continuation cùng id | Gallery bị nhiễm (P2) |
| R2 | Không ghi reference khi có ≥ 2 candidate qua ngưỡng appearance/aux trong cùng frame | Gallery bị nhiễm |
| R3 | Abstain khi có ≥ 2 candidate compatible mà khoảng cách appearance giữa tốt nhất và tốt nhì nhỏ hơn `m` (thử `m` ∈ {0,03; 0,05; 0,08}) | Reassociation nhầm |
| R4 | Phát hiện tracker swap: cùng id nhưng appearance so với anchor tụt hơn `d` so với trung bình 1 s trước (thử `d` ∈ {0,05; 0,10}), hoặc box nhảy bất thường, thì chuyển UNCERTAIN và yêu cầu reassociation | `tracker_swap` (P1) |
| R5 | Khi A vừa mất ở mép khung, không accept id khác trong `T` giây (thử `T` ∈ {2; 5}) trừ khi qua đường reacquisition đầy đủ | G2 |

**Cách chia dữ liệu:**

- Chọn tham số trên run1 và run2. Báo cáo riêng kết quả run3 như dữ liệu chưa thấy.
- Báo cáo đủ cả 3 run cho mọi rule, kể cả rule tệ.

**Metric cho mỗi rule và tổ hợp rule, theo từng capture:**

- accept A, wrong, unknown, accept khi A vắng;
- accept A theo stage;
- delay return → accept ở F và G;
- trên cảnh màu: accept A so với guard hiện tại, và số wrong (phải vẫn là 0).

**Tiêu chí "có triển vọng"** (chỉ để đề xuất, không phải nghiệm thu):

- Trên cả 3 run holdout: wrong giảm ≥ 90% và accept khi A vắng giảm ≥ 90% so với guard hiện tại.
- Trên 3 capture cảnh màu: 0 wrong, 0 unknown, và accept A ≥ 80% so với guard hiện tại.
- G3 của B6 (có accept A sau mỗi lần return) vẫn đạt trên ≥ 2/3 run holdout.

**Output:** `b6b/p4/locked.md`, `b6b/p4/results.json`, `b6b/p4/README.md`.

### P5: Báo cáo và đề xuất

Agent thực hiện viết `b6b/README.md` gồm kết luận, số liệu và giới hạn, rồi chọn **một** trong các hướng:

1. **Có rule triển vọng:** đề xuất một bước A với nội dung rule, file sẽ sửa, rủi ro continuity, và yêu cầu holdout mới B6c (cảnh khác, chốt trước) để xác nhận.
2. **Không có rule chọn đúng nhưng có rule abstain an toàn:** nêu cái giá continuity (accept A mất bao nhiêu, LOST dài bao nhiêu) để người dùng quyết định có chấp nhận đổi continuity lấy an toàn hay không.
3. **Không tín hiệu nào đủ** (P3 kết luận (c)): ghi rằng với cue hiện có, identity không giải được trong cảnh này. Liệt kê các hướng cần quyết định ở cấp dự án, không tự chọn:
   - ReID model mạnh hơn;
   - feature mới (dáng đi, chiều cao tuyệt đối từ độ cao UAV);
   - giới hạn phạm vi vận hành, ví dụ target phải mặc khác distractor;
   - yêu cầu người vận hành xác nhận lại khi mất target.

Phán quyết review do Claude hoặc người dùng viết vào `b6b/verdict.md`. Người review chạy lại ít nhất P0 và P4 trên một capture.

## 4. Deliverable và commit

| Phase | File chính | Commit gợi ý |
|---|---|---|
| P0 | `b6b/replay.py` (helper dùng chung), `b6b/p0/` | `evidence(b6b): replay fidelity (P0)` |
| P1 | `b6b/onsets.py` cùng test, `b6b/p1/` | `evidence(b6b): wrong-accept onset anatomy (P1)` |
| P2 | `b6b/references.py`, `b6b/p2/` | `evidence(b6b): reference contamination (P2)` |
| P3 | `b6b/separability.py`, `b6b/p3/` | `evidence(b6b): A vs B/C separability (P3)` |
| P4 | `b6b/p4/locked.md` (commit riêng, trước khi chạy), rồi `b6b/rules.py` và kết quả | `docs(b6b): lock candidate rules (P4)`, rồi `evidence(b6b): candidate rule replay (P4)` |
| P5 | `b6b/README.md` | `docs(b6b): diagnosis report (P5)` |

Không sửa `PROGRESS.md`, spec hay `system_contract.md`. Việc đó do reviewer làm sau verdict.

## 5. Điểm dừng và rủi ro đã biết

- **Dừng ngay và báo cáo** nếu:
  - P0 fail;
  - cần sửa file ngoài `b6b/`;
  - replay cần nhãn actor để chạy đúng (tức là có rò nhãn vào manager).
- **Overfit vào 3 run.** Ba run cùng một cảnh và cùng quỹ đạo actor. Mọi rule có triển vọng ở P4 vẫn chỉ là giả thuyết cho tới khi qua B6c.
- **Replay không có vòng phản hồi gimbal.** Khi guard đổi quyết định, gimbal thật sẽ quay khác, nên frame sau sẽ khác. Replay chỉ cho thấy quyết định trên cùng chuỗi ảnh. Rule nào làm guard abstain nhiều hơn thì ngoài đời có thể mất A khỏi khung hình nhiều hơn số replay cho thấy. Ghi rõ giới hạn này trong P4.
- **Nhãn hai nguồn.** Holdout dùng segmentation, cảnh màu A6/R3 dùng HSV. B6 P1 đo hai nguồn khớp 99,7% trên detection. Phần lệch chủ yếu ở mép khung và khi bị che, nên đủ dùng để so sánh, nhưng ghi nguồn nhãn cạnh mọi số liệu.
- **Run1 có FPS wall 9,6** (verdict B6, sai lệch 4). Báo cáo run1 tách riêng nếu số của nó lệch hẳn so với run2 và run3.
