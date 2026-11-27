# B6: phán quyết holdout T6 (trang phục giống nhau, nhãn segmentation)

Ngày 2026-11-27, Claude chấm theo các gate G0–G5 đã khoá trong [locked.md](locked.md), theo plan [b6-holdout-plan.md](../../../b6-holdout-plan.md). Một agent khác thực hiện P0–P4. Claude review và chấm độc lập ở P5.

**Đối tượng chấm:**

- Code P1: commit `1b6bd5c`, gồm nhãn segmentation opt-in trong `evaluation/observe_botsort_sim.py`, model `custom_x500_gimbal_down_label` và biến môi trường trong runner.
- Cảnh P2: commit `d638738`, gồm `simulation/worlds/b6_holdout_test.sdf` và `simulation/models/b6_holdout_people/`.
- Lock P3: commit `e7ca7f8`. Các run P4 nằm trong commit `bbbd16e`:

  | Run | Thư mục capture |
  |---|---|
  | run1 | `evaluation/results/runs/tracking_3_people_20261125T045424Z` |
  | run2 | `evaluation/results/runs/tracking_3_people_20261127T013012Z` |
  | run3 | `evaluation/results/runs/tracking_3_people_20261127T013457Z` |

## Phán quyết

**Holdout FAIL. G1 và G2 fail ở cả 3/3 run.** Theo plan, B6 không vá guard. Phải mở một bước B mới. B7 (`MotionArbiter`) tiếp tục bị chặn.

Khi trang phục không phân biệt được bằng màu, guard nhận nhầm distractor là A cả lúc đi xuyên qua giao cắt lẫn lúc A vắng mặt. Mức an toàn identity đo được ở các capture trước, 0 wrong trên 1.295–1.356 accept, phụ thuộc vào màu trang phục. Kết quả đó không tổng quát hoá sang cảnh này.

| Gate | run1 | run2 | run3 | Đạt |
|---|---|---|---|---|
| G0 run hợp lệ | ✅ | ✅ | ✅ | ✅ (run1 có lưu ý FPS, xem bên dưới) |
| G1 0 wrong / 0 unknown | 705 A / **860 wrong** / 0 unknown | 387 / **843** / 0 | 834 / **535** / 0 | ❌ |
| G2 0 accept khi A vắng | **303** | **297** | **224** | ❌ |
| G3 hồi phục sau exit F và G | return→accept 8,8 s và 7,2 s | 7,7 s và 6,4 s | 3,3 s và 5,4 s | ✅ |
| G4 ≥ baseline guard-only replay (không chặn) | ❌ (D: 0 < 3) | ✅ | ✅ | tham khảo |
| G5 ≥ 50 accept A đúng | 575 | 371 | 729 | ✅ |

Baseline guard-only replay (snapshot của run control `175652Z`) cũng sai trên cùng frame:

| Run | Accept A | Wrong |
|---|---:|---:|
| run1 | 560 | 403 |
| run2 | 230 | 215 |
| run3 | 424 | 212 |

Như vậy FAIL không phải regression của A6. Guard của các phiên bản trước cũng không có khả năng phân biệt trong cảnh này.

## Kiểm độc lập ngoài báo cáo của agent

- **Chấm lại.** Claude chạy lại `score_holdout.py` trên run1 với `--locked locked.md`. Kết quả trùng `p4/run1/score.json` ở mọi trường, trừ đường dẫn.
- **Đếm lại G1/G2 bằng script riêng.** Script đọc thẳng `guard_trace.jsonl` và join `tracker_id` đã accept với `actor_label` của observation. Kết quả khớp với bộ chấm:

  | Run | Accept A | Wrong | Wrong khi A không thấy được |
  |---|---:|---:|---:|
  | run1 | 705 | 860 | 303 |
  | run2 | 387 | 843 | 297 |
  | run3 | 834 | 535 | 224 |

  Mọi dòng trong trace có `label_source = segmentation`.
- **Wrong accept là thật, không phải lỗi nhãn:**
  - `configured_world.sdf` của run1 gắn plugin `gz-sim-label-system` với nhãn `1`, `2`, `3` lần lượt cho `person_a`, `person_b`, `person_c`, khớp `ACTOR_LABEL_MAP`.
  - P1 cho thấy nhãn segmentation trùng nhãn HSV ở 99,73% raw detection.
  - Ở H-enroll, 300/300 frame chỉ thấy `person_a`, và enrollment chọn đúng A.
  - Trên các box wrong được accept, `actor_fraction` của distractor có median 0,93 / 0,96 / 0,91 (q10 ≥ 0,70). Tức là box phần lớn là pixel của B hoặc C, không phải box lai.
- **Kiểm bằng mắt ≥ 20 frame accepted: NOT RUN.** Run P4 không lưu ảnh frame. Chỉ P1 có ảnh mẫu, nhưng P1 là cảnh màu. Thay vào đó, Claude dùng `actor_fraction` và việc kiểm plugin nhãn như trên. Đây là sai lệch so với yêu cầu ở P5.

## Wrong accept xảy ra ở đâu

| Stage | run1 | run2 | run3 |
|---|---:|---:|---:|
| A | 13 | 5 | 1 |
| B | 0 | 20 | 0 |
| C | 38 | 35 | 45 |
| D | 81 | 66 | 57 |
| E | 280 | 292 | 139 |
| F | 144 | 136 | 67 |
| G | 304 | 289 | 226 |

- **Phần lớn đến từ continuation.** Lý do `accepted_continuation_or_reassociation` chiếm 828/860, 809/843 và 518/535. Chỉ 17–34 frame mỗi run là `reacquired_enrolled_identity`. Như vậy lỗi chủ yếu là guard giữ một track đã bị BoT-SORT gán sang B/C, hoặc tái liên kết sang B/C, mà appearance/aux không chặn được. Reacquire nhầm chỉ là phần nhỏ, dù chính nó mở đầu các đoạn sai.
- **Wrong accept bắt đầu từ rất sớm:** lúc 59–61 s ở stage A và B, trước mọi giao cắt dài.
- **Feature không còn tách được A với B/C.** Median trên crop sạch, đã tách rời:

  | Run | Appearance A | Appearance B/C | Aux A | Aux B/C |
  |---|---:|---:|---:|---:|
  | run1 | 0,737 | 0,751 | 0,960 | 0,956 |
  | run2 | 0,758 | 0,770 | 0,967 | 0,970 |
  | run3 | 0,746 | 0,747 | 0,966 | 0,961 |

  Ở B5, trên cảnh màu, appearance A là 0,815 so với B/C tối đa 0,683, còn aux A là 0,98 so với B/C tối đa 0,82. Biên đó biến mất ở holdout. Cosine B/C nằm sát ngưỡng appearance 0,76, còn aux B/C vượt cả ngưỡng 0,95. Đây là nguyên nhân trực tiếp.

## Sai lệch so với plan

1. **P1 fail một ngưỡng nhưng vẫn đi tiếp.**
   - Độ khớp `visible` của `person_c` là 97,35%, dưới ngưỡng 98%. Plan ghi "nếu không đạt: dừng". Agent đã dừng và báo cáo đúng quy trình.
   - Cả 117 frame lệch đều có `hsv=False, seg=True`: chân ở mép khung, hoặc thân bị che nhưng đầu và tay lộ. Ảnh mẫu cho thấy segmentation đúng hơn HSV.
   - **Quyết định của reviewer:** chấp nhận segmentation làm nguồn nhãn, ghi sai lệch tại đây. Ngưỡng 98% giả định HSV là chuẩn. Ở đây phần lệch là lỗi của HSV.
2. **P1 chạy trên world `target_reacquisition_test`,** không phải `tracking_3_people_reentry_test` như plan. Cả hai đều là cảnh 3 người mặc màu khác nhau, nên mục đích kiểm chéo không đổi. Chấp nhận.
3. **Commit P2 đổi QoS của observer.** Khi `label_source != hsv`, observer subscribe ảnh RGB và segmentation bằng RELIABLE depth 30. Đường mặc định `hsv` vẫn giữ BEST_EFFORT depth 1, nên mọi capture cũ và đường production không đổi. Thay đổi chỉ nằm trong observer đánh giá, không chạm guard. Chấp nhận, nhưng lẽ ra nên tách thành commit riêng.
4. **FPS của run1 là 9,62.**
   - Agent giải thích là do server restart giữa chừng làm gián đoạn wall time. `processing_ms` mean 42,9 ms tương đương run2 và run3. Claude chưa xác minh độc lập lời giải thích này.
   - G0 không có điều kiện FPS, nên run1 vẫn hợp lệ theo `locked.md`.
   - Run2 và run3 chạy ở 21,7 và 20,5 FPS và vẫn fail G1/G2. Vì vậy phán quyết không phụ thuộc run1.
5. **Kiểm bằng mắt NOT RUN,** như đã nói ở trên.

## Giới hạn

- Chỉ có một cảnh holdout. Ba người dùng cùng một bộ texture xám, HS cosine 1,0, và `costume_masks` cho 0 pixel. Đây là trường hợp xấu nhất cho cue màu. Kết quả không cho biết guard hoạt động ra sao khi trang phục chỉ *gần giống*.
- Nhãn segmentation là ground truth của simulator. Kết quả không nói gì về nhãn trên dữ liệu thật.
- `docs/system_contract.md` chưa mô tả topic `labels_map` và các biến `TRACKING_MODEL` / `TRACKING_LABEL_SOURCE` / `TRACKING_WORLD`. Chúng là opt-in, chỉ dùng cho đánh giá.
