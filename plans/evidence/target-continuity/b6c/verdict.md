# B6c: phán quyết holdout trung gian theo mức khác màu áo

Ngày 2026-11-27, Claude chạy và chấm theo [locked.md](locked.md). Lock nằm ở commit `1cd6382`, trước mọi run. Code perception, observer, runner và scorer không đổi. G0 của mọi run kiểm SHA khớp lock.

## Phán quyết

**Không mức nào PASS theo đúng luật đã chốt.**

| Mức | Kết quả theo lock | Lý do |
|---|---|---|
| `hue20` (A cách B/C 20° hue) | **Không PASS** | G1 và G2 đạt 3/3: 0 wrong, 0 unknown, 0 accept khi A vắng. G3 hụt exit F ở 3/3 run, trong đó 2 run exit F không xảy ra. Lock coi hụt cùng loại exit ở ≥ 2/3 run là fail |
| `hue10` (10° hue) | **FAIL** | Run 3 có 1 wrong accept, là box lẫn A và B lúc giao cắt. Dừng sớm theo lock |
| `value` (cùng hue, chỉ khác độ sáng) | **FAIL** | Run 1 có 383 wrong. Dừng sớm |

**Hệ quả cho contract**, theo lock §5:

- Vì mọi mức đều không PASS, contract chỉ được ghi điều kiện đã chứng minh trọn vẹn: các áo cách nhau khoảng 110–120° hue, như cảnh màu gốc (B5).
- Có thể ghi thêm rằng chỉ khác độ sáng là **không** đủ.
- Kết quả an toàn của `hue20` chỉ là bằng chứng bổ trợ, không dùng để nới điều kiện.

## Số liệu từng run

| Mức / run | Capture (`evaluation/results/runs/`) | Accept A | Wrong | Unknown | Accept khi A vắng | FPS | G0 | G3 F / G |
|---|---|---:|---:|---:|---:|---:|---|---|
| hue20 / 1 | `tracking_3_people_20261127T021622Z` | 1027 | 0 | 0 | 0 | 23,7 | ✅ | không có exit / 4,6 s |
| hue20 / 2 | `tracking_3_people_20261127T022104Z` | 767 | 0 | 0 | 0 | 20,5 | ✅ | không có exit / 2,2 s |
| hue20 / 3 | `tracking_3_people_20261127T022654Z` | 866 | 0 | 0 | 0 | 24,4 | ✅ | hụt / hụt |
| hue10 / 1 | `tracking_3_people_20261127T023406Z` | 1134 | 0 | 0 | 0 | 23,9 | ✅ | không có exit / 6,6 s |
| hue10 / 2 | `tracking_3_people_20261127T023928Z` | 1128 | 0 | 0 | 0 | 21,9 | ✅ | 1,3 s / 3,4 s |
| hue10 / 3 | `tracking_3_people_20261127T024436Z` | 869 | **1** | 0 | 0 | 21,8 | ✅ | 2,8 s / 4,2 s |
| value / 1 | `tracking_3_people_20261127T024931Z` | 719 | **383** | 0 | 0 | 24,1 | ✅ | không có exit / hụt |

- Các giá trị G3 là thời gian từ lúc A quay lại tới lúc được accept.
- Mọi run đều exit 0, cleanup landed, failsafe stock, và có G5 đạt (≥ 656 accept A ngoài enrollment). Mỗi thư mục `<mức>/run<N>/` có `score.json`, `off.log`, provenance, `nvidia-smi` trước và sau, và tham số failsafe.

## Tách A với B/C

Số liệu trên crop sạch, `actor_fraction ≥ 0,9`, stage C–G:

| Capture | Aux A median | Aux B/C median / max | AUC aux | AUC appearance so với anchor |
|---|---:|---:|---:|---:|
| hue20 / 1 | 0,989 | 0,180 / 0,244 | 1,000 | 0,802 |
| hue10 / 1 | 0,991 | 0,285 / 0,371 | 1,000 | 0,624 |
| hue10 / 2 | 0,985 | 0,277 / 0,379 | 1,000 | 0,590 |
| hue10 / 3 | 0,984 | 0,287 / 0,395 | 1,000 | 0,531 |
| value / 1 | 0,981 | 0,967 / 0,995 | 0,658 | 0,668 |

- **Cue phân biệt là torso cue màu áo**, không phải ReID: AUC appearance chỉ 0,53–0,80.
- **Ở 10° hue,** torso cue vẫn tách hoàn toàn, vì A và B/C rơi vào các bin hue khác nhau.
- **Torso cue bỏ qua kênh V,** nên ở mức `value` nó coi B/C giống A (aux ≥ 0,75 ở 100% crop B/C). Kết quả là giống B6.

## Phân tích các lần hụt

**Wrong duy nhất của `hue10` / 3, lúc 140,968 s, stage E (giao cắt lặp lại):**

- Track 107 vốn là A, nhưng khi B đi qua trước A, box dần thành pixel của B, với `actor_fraction` của B = 0,58.
- Trong frame đó không có detection riêng nào của A. Phần A còn trong box giữ aux ở 0,858, nên box qua được xác nhận 2 frame.
- Frame kế tiếp aux rơi xuống 0,54 và guard bỏ box. Tổng cộng 1 frame, khoảng 33 ms.
- Đây là box lẫn hai người, không phải nhầm danh tính kéo dài như B6. Nhưng G1 đã chốt là 0 wrong, nên vẫn tính FAIL.
- Cơ chế này không phụ thuộc mức hue. `hue20` không gặp trong 3 run, có thể chỉ do may mắn với 3 run.

**`value` / 1:** 383 wrong.

- Theo stage: A 2, B 35, C 63, D 88, E 184, F 11.
- 370 frame là `accepted_continuation_or_reassociation`, 13 frame là reacquire.
- Cùng cơ chế với B6.

**G3 ở `hue20`:**

- **Run 1 và run 2:** A không bao giờ ra khỏi khung trong F. Khi guard bám đúng, gimbal giữ A trong khung, nên exit ngắn không xảy ra.
- **Run 3:**
  - Ở F, A chập chờn trong và ngoài khung quanh 169–175 s, khoảng vắng dài nhất là 1,0 s. Guard vào LOST và không accept lại trong F.
  - Ở G, A quay lại lúc 220,968 s nhưng đứng bị cắt ở góc phải dưới khung (box khoảng x 1000–1280, y 490–720) tới hết run. Lúc đó gimbal đứng yên vì guard đang LOST. Appearance 0,44–0,67, không có candidate mạnh.
  - Guard abstain là đúng hành vi an toàn, nhưng là mất continuity.
- **Cảnh màu gốc ở B5 cũng vậy:** chỉ có 1 exit ngắn trong 2 run. Exit F của quỹ đạo này vốn khó xảy ra khi gimbal bám tốt.

## Sai lệch so với lock

1. **Luật G3 đếm "exit không xảy ra" là hụt.**
   - Lock không phân biệt "không có exit để kiểm" với "có exit nhưng không hồi phục".
   - Claude giữ đúng chữ của lock và không diễn giải lại. Vì vậy `hue20` không PASS dù an toàn đạt 3/3.
   - Lẽ ra lúc khoá nên ghi rõ trường hợp exit không xảy ra.
2. **Không chạy mức dự phòng `hue40`.**
   - Lock ghi "nếu `hue20` FAIL thì thêm `hue40`". Mục đích của mức này là tìm ngưỡng an toàn khi `hue20` fail G1 hoặc G2, điều không xảy ra.
   - `hue40` có cùng quỹ đạo, nên hầu như chắc chắn gặp cùng vấn đề G3 ở F. Vì vậy nó không đổi được điều kiện ghi vào contract.
   - Người dùng có thể yêu cầu chạy nếu muốn đủ chữ của lock.
3. **Kiểm bằng mắt NOT RUN.** Run không lưu ảnh frame. Wrong của `hue10` / 3 được xác định bằng `actor_fraction` và box trong trace.
4. **Script phân tích nằm ngoài repo.** Các script tính AUC, aux và khoảng vắng là script tạm, không commit. Số liệu ở trên lấy từ `guard_trace.jsonl` của các capture.

## Giới hạn

- Chỉ chạy trên simulator, một quỹ đạo, tối đa 3 run mỗi mức. Mức `value` chỉ có 1 run vì dừng sớm.
- Ánh sáng render cố định. Cả 3 actor dùng cùng mesh, cùng quần, cùng saturation áo.
- Chưa có dữ liệu thật. Cue màu ngoài đời chịu ảnh hưởng của white balance, bóng đổ và nén ảnh, nên ngưỡng 10–20° hue trong sim không chuyển thẳng ra ngoài đời được.
- Wrong do box lẫn hai người lúc che khuất có thể xảy ra ở bất kỳ mức màu nào. 0 lần trong 3 run của `hue20` không chứng minh là không bao giờ xảy ra.
