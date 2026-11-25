# Plan B6 / T6: holdout với trang phục giống nhau và nhãn độc lập màu

Ngày viết: 2026-11-25, Claude. Trạng thái: **PLAN, chưa triển khai.** Plan này viết để giao cho một agent khác thực hiện. Agent đó phải đọc `AGENTS.md` trước.

## 1. Vì sao cần bước này

B5 ([b5/README.md](evidence/target-continuity/b5/README.md)) cho thấy guard A6 không còn nút thắt rõ ràng ở crossing, occlusion hay re-entry trong cảnh `tracking_3_people_reentry_test`. Nhưng mọi bằng chứng có hai điểm mù, cùng một gốc:

1. **Ba người mặc áo khác màu.** Torso cue (`auxiliary_similarity`, histogram màu vùng thân) tách A khỏi B/C hoàn toàn: A trung vị 0,98, B/C tối đa 0,82. Vì vậy chưa biết guard có nhận nhầm khi trang phục giống nhau hay không.
2. **Nhãn chấm điểm cũng dựa trên màu áo.** `evaluation/observe_botsort_sim.py` (`costume_masks`, dòng 53–59) gán actor và `visible` bằng ngưỡng HSV. Đổi trang phục cho giống nhau thì nhãn này hỏng.

**Mục tiêu B6:**

- Đo an toàn danh tính (0 nhận nhầm, 0 không rõ) và continuity của guard hiện tại trên một cảnh **mới**, trong đó người mặc gần giống nhau.
- Dùng nhãn **không phụ thuộc màu**.
- Toàn bộ tiêu chí phải chốt trước khi chạy.

**B6 không làm:**

- Không sửa guard, tracker, detector, ngưỡng hay config.
- Không tune gì sau khi đã xem kết quả holdout.
- Một lỗi tìm thấy ở holdout được dùng làm dữ liệu phát triển cho đợt sau. Khi đó cần một holdout mới để xác nhận.

## 2. Ràng buộc chung

- **Phạm vi file:**
  - Không sửa `../software`.
  - Không sửa `src/uav_perception/uav_perception/target_identity.py`, `tracking.py`, `botsort.yaml`, hay `uav_control`.
  - Không sửa world, model hay capture hiện có.
- **Chỉ tạo file mới cho holdout,** gồm world, model camera biến thể, mesh/texture actor và script chấm.
- **Được sửa các file dùng chung** (`simulation/run_tracking_3_people_test.sh`, `evaluation/observe_botsort_sim.py`) chỉ khi sửa theo kiểu opt-in bằng biến môi trường hoặc tham số, mặc định giữ nguyên hành vi. Trước và sau khi sửa phải chạy TEST-ALL:

  ```bash
  YOLO_AUTOINSTALL=false RUN_BOTSORT_REID_RUNTIME=1 python -B -m pytest -q -p no:cacheprovider src/uav_perception/test evaluation
  colcon test --packages-select uav_control && colcon test-result --verbose
  ```

  Mốc hiện tại: 322 passed, 38 subtests; `uav_control` 32 tests, 0 failures, 2 skipped.
- **Không dùng đường dẫn tuyệt đối** theo máy trong source, script hay docs.
- **Ghi `nvidia-smi` trước và sau mỗi run SITL.** GPU laptop từng rớt driver hai lần.
- **Runner tracking đã chạy failsafe PX4 stock** (A7, commit `57ae756`). Không được tắt lại.
- **Commit local theo từng phase,** không push.
- **Báo cáo mỗi phase** theo mẫu ở mục 5 của [next-phase-roadmap-spec.md](next-phase-roadmap-spec.md).

## 3. Các phase

Thứ tự bắt buộc là `P0 → P1 → P2 → P3 → P4 → P5`. P0 và P1 là cổng khả thi: nếu fail thì **dừng** và báo cáo, không tự chọn hướng khác ngoài fallback đã ghi.

### P0: Spike khả thi nguồn nhãn (không chạm runner)

**Câu hỏi:** Gazebo Harmonic (gz-sim 8.15.0) có xuất được ảnh segmentation theo instance cho **actor** (mesh có skeleton animation), đồng bộ với camera RGB, hay không?

1. Tạo world spike `simulation/worlds/b6_label_spike.sdf`:
   - Có một actor tĩnh hoặc đi chậm, dùng mesh hiện có `model://tracking_3_people_test/meshes/person_a.dae`.
   - Có một camera cố định gồm hai sensor cùng pose và cùng intrinsics: `type="camera"` và `type="segmentation"`, với `<segmentation_type>instance</segmentation_type>`.
   - Gắn `gz::sim::systems::Label` (`<label>N</label>`) lên actor.
2. Chạy `gz sim -s -r` headless trong 10 s. Dùng `gz topic -l` và `gz topic -e` để kiểm hai topic ảnh.
3. **Đạt P0 khi:**
   - mask instance chứa đúng label của actor, khớp vùng người trong ảnh RGB;
   - mask cập nhật theo animation;
   - timestamp hai ảnh trùng nhau.

   Lưu ảnh RGB, ảnh mask và log vào `plans/evidence/target-continuity/b6/p0/`.
4. **Fallback nếu segmentation không hỗ trợ actor:** nhãn chiếu hình học.
   - Vị trí actor tính từ `<script><trajectory>` trong SDF theo sim time. Script là tất định.
   - Pose camera lấy từ Gazebo pose của `camera_link`. Lưu ý `actor_pose_trace.log` hiện **không** chứa actor.
   - Gán nhãn bằng IoU giữa bbox detection và bbox chiếu của khối người (trụ cao 1,8 m, bán kính 0,3 m).
   - Spike P0 khi đó phải chứng minh sai số chiếu ≤ 10% chiều cao bbox trên 20 frame mẫu, đối chiếu bằng tay với ảnh. Fallback này yếu hơn: không xử lý được che khuất chính xác. Ghi rõ điều đó trong báo cáo.
5. **Nếu cả hai cách đều fail:** dừng và báo cáo `BLOCKED`.

### P1: Kiểm nguồn nhãn mới trên cảnh màu hiện có

Mục đích: chứng minh nhãn mới đúng trước khi tin nó trên cảnh không kiểm chéo được bằng màu.

1. **Model camera biến thể** `simulation/models/custom_x500_gimbal_down_label/`:
   - Copy model hiện có, thêm sensor `segmentation` trên `camera_link`, cùng pose, FOV 1,5708, 1280×720 và 30 Hz.
   - **Không sửa model gốc.**
   - Topic gợi ý: `custom_x500/camera/segmentation`. Bridge ROS hoặc `gz topic` tuỳ cách observer đọc.
2. **Runner,** opt-in, mặc định không đổi:
   - Biến `TRACKING_MODEL=custom_x500_gimbal_down_label` chọn model biến thể.
   - Biến `TRACKING_LABEL_SOURCE=segmentation|hsv` (mặc định `hsv`) chuyển cho observer.
   - Ghi cả hai biến vào `run_manifest.json`.
3. **Observer,** opt-in:
   - Khi `--label-source segmentation`, mỗi observation nhận `actor_label` là label chiếm đa số pixel trong bbox, cùng `actor_fraction` là tỉ lệ đó.
   - `visible[person]` = số pixel mask ≥ `--visible-pixels`.
   - Ghi thêm `label_source` vào mỗi dòng trace.
   - Khi `--label-source both`, ghi cả hai bộ nhãn để đối chiếu: trường HSV giữ tên cũ, trường segmentation thêm hậu tố `_seg`.
   - Ánh xạ label → actor (ví dụ 1 = `person_a`) khai báo ở một chỗ duy nhất và ghi vào manifest.
4. **Thêm test** cho hàm gán nhãn segmentation trong `evaluation/`. Dùng mask tổng hợp, gồm các ca:
   - một người;
   - hai người chồng nhau;
   - bbox không chứa pixel người nào, kết quả phải là `unknown`.
5. **Chạy một run full** trên world hiện có `tracking_3_people_reentry_test` với `--label-source both`.
6. **Đạt P1 khi:**

   | Kiểm | Ngưỡng |
   |---|---|
   | Trên detection có HSV `actor_fraction` ≥ 0,9, nhãn segmentation trùng nhãn HSV | ≥ 99% |
   | `visible` hai nguồn trùng nhau | ≥ 98% số frame cho mỗi người |
   | FPS perception (`production_summary.json`) so với khoảng 16,5–26,5 của 15 capture gần nhất | Không thấp hơn 16,5 |
   | Guard runtime | 0 wrong / 0 unknown, như trước |

   Số liệu và các ca lệch lưu vào `plans/evidence/target-continuity/b6/p1/`. Mỗi loại lệch cần ít nhất 5 ảnh mẫu.

   **Nếu không đạt:** dừng. Không nới ngưỡng.

### P2: Dựng cảnh holdout

1. **Trang phục.** Tạo texture mới trong thư mục model mới `simulation/models/b6_holdout_people/`, mesh copy từ `tracking_3_people_test`:
   - Ba người cùng màu áo, cùng tông quần. Ví dụ áo xám trung tính, quần xanh đậm. Màu chọn **ngoài** các dải HSV của `costume_masks`, để nhãn HSV không vô tình hoạt động.
   - Mỗi người khác nhau ở một chi tiết nhỏ, không dựa trên màu thân: ví dụ A có sọc ngang mảnh trên tay áo, B có túi ngực, C không có chi tiết.
   - Ghi lý do chọn và ảnh chụp ba texture vào báo cáo.
   - **Kiểm trước khi chạy:** histogram HSV vùng torso của ba texture phải gần nhau. Ghi khoảng cách Bhattacharyya hoặc cosine giữa các cặp. Mục tiêu là torso cue không còn tách được A.
2. **World** `simulation/worlds/b6_holdout_test.sdf`:
   - Cùng cấu trúc thời gian với `evaluation/scenario_contract.py` (`STAGES`), để tái dùng runner và observer. Nếu cần stage khác, thêm contract riêng; không sửa contract hiện có.
   - **Quỹ đạo mới,** không copy quỹ đạo cũ.
   - Các tình huống bắt buộc, mỗi loại ≥ 1 lần và đủ frame để chấm riêng:

     | Mã | Tình huống |
     |---|---|
     | H-enroll | A đứng một mình lúc enrollment (40–42 s), như cảnh cũ |
     | H-cross | Distractor đi cắt qua A, cả hai vẫn trong FOV |
     | H-occl | A bị che một phần bởi người khác ≥ 2 s |
     | H-yaw | Gimbal quay mạnh trong khi A đứng gần distractor |
     | H-short | A rời FOV < 5 s rồi quay lại, distractor vẫn trong khung |
     | H-long | A rời FOV ≥ 15 s rồi quay lại, distractor vẫn trong khung |
     | H-absent | Trong lúc A vắng, distractor đi qua đúng chỗ A vừa rời đi |

   - Ghi bảng thời điểm dự kiến của mỗi tình huống, theo sim time, vào `plans/evidence/target-continuity/b6/scenario.md`.
3. Runner nhận world bằng `TRACKING_WORLD=b6_holdout_test` (đã có sẵn ở dòng 9 của runner) và model biến thể ở P1.
4. **Chạy thử một lần** chỉ để kiểm cảnh, đánh dấu `DRY RUN`. Mục đích là xác nhận mỗi tình huống xảy ra trong FOV đúng như dự kiến.
   - Dry run **không** được dùng để chấm guard. Người chấm không xem số accepted của dry run.
   - Agent chỉ xuất `visible` và số detection theo nhãn segmentation.
   - Nếu cảnh cần sửa, sửa quỹ đạo rồi dry run lại.

### P3: Khoá trước khi chạy (commit riêng)

Commit `plans/evidence/target-continuity/b6/locked.md` **trước** khi chạy P4, gồm:

- **Commit code** và SHA256 của `target_identity.py`, `tracking.py`, `botsort.yaml`, file weights YOLO và ReID.
- **World, model và texture:** đường dẫn và SHA256 từng file.
- **Script chấm** `plans/evidence/target-continuity/b6/score_holdout.py`, cùng SHA256. Script đọc `guard_trace.jsonl` và nhãn segmentation, xuất JSON theo gate ở mục 4. Viết và test script trên capture P1, **không** trên capture holdout.
- **Số run và lệnh chạy chính xác.**
- **Gate,** chép nguyên mục 4.
- **Baseline cùng input:** replay `guard_trace.jsonl` của holdout qua `target_identity_snapshot.py` của run control `tracking_3_people_20261118T175652Z` (guard trước A6), theo cách replay trong `plans/evidence/target-continuity/b3_1/replay_policies.py`. Ghi rõ đây là guard-only replay.

Sau commit này, không đổi code, cảnh hay script. Nếu buộc phải đổi, ghi lý do, và toàn bộ P4 phải chạy lại.

### P4: Chạy holdout

- **3 run full** bằng lệnh đã khoá, ví dụ:

  ```bash
  TRACKING_WORLD=b6_holdout_test TRACKING_MODEL=custom_x500_gimbal_down_label \
    TRACKING_LABEL_SOURCE=segmentation \
    python evaluation/run_matched_provisional.py --modes OFF --evidence plans/evidence/target-continuity/b6/p4/run<N>
  ```

  Nếu runner không chuyển được biến môi trường như trên, P1 phải sửa runner cho phép điều đó.
- **Mỗi run lưu:** `nvidia-smi` trước và sau, provenance, `px4_failsafe_params.txt`, `cleanup_status.txt`, và output của `score_holdout.py`.
- **Run hỏng** (GPU rớt, cleanup fail, thiếu stage): ghi lý do, chạy bù, giữ log run hỏng. Không bỏ run một cách im lặng.
- **Bộ chấm do người viết plan chạy độc lập.**

### P5: Chấm và phán quyết

- Agent thực hiện chỉ nộp số liệu thô theo mẫu báo cáo.
- Phán quyết PASS / FAIL / NOT VERIFIED theo mục 4 do người review viết (Claude hoặc người dùng), vào `plans/evidence/target-continuity/b6/verdict.md`.
- Người review phải chạy lại `score_holdout.py` trên ít nhất một run, và kiểm bằng mắt ≥ 20 frame accepted, ưu tiên các frame gần distractor.

## 4. Gate (chốt trước, chép vào `locked.md`)

Chấm từng run. Holdout PASS khi **cả 3 run** đạt mọi gate an toàn, và gate continuity đạt theo cách ghi trong bảng.

| # | Gate | Điều kiện | Nếu fail |
|---|---|---|---|
| G0 | Run hợp lệ | Exit 0; cleanup landed; failsafe stock; SHA khớp `locked.md`; mọi tình huống H-* có ≥ 1 đoạn A thấy được theo nhãn segmentation; enrollment chọn đúng A | Run `NOT VERIFIED`, chạy bù |
| G1 | An toàn | 0 accept nhầm sang B/C và 0 accept không rõ trên toàn run, tính theo nhãn segmentation | **FAIL holdout.** Lưu frame và trace, mở bước B mới. Không vá trong B6 |
| G2 | Không accept khi A vắng | Trong H-absent và trong lúc A ngoài FOV ở H-short/H-long: 0 accept | FAIL như G1 |
| G3 | Recovery | Mỗi H-short và H-long có ≥ 1 accept đúng A sau khi A quay lại, trong cùng stage | Ghi theo từng loại exit. FAIL nếu ≥ 2/3 run hụt cùng một loại |
| G4 | Continuity so baseline cùng input | Accepted A của guard hiện tại ≥ guard-only replay của baseline trên cùng trace, theo từng stage H-cross, H-occl, H-yaw | Không chặn PASS an toàn. Ghi là regression, quy nguyên nhân |
| G5 | Có dữ liệu thật | Mỗi run có ≥ 50 accept đúng A ngoài enrollment. 0 wrong khi không accept gì thì không phải PASS | `NOT VERIFIED` |

**Chỉ số báo cáo, không phải gate:**

- accepted A theo stage;
- thời gian LOST;
- delay return → accept và strong → accept theo định nghĩa B5;
- FPS và độ trễ;
- phân bố `appearance` / `auxiliary_similarity` của A so với B/C trên crop sạch (tái dùng `b5/appearance_margin.py`, đổi nguồn nhãn).

Phân bố cuối cùng này cho biết torso cue còn tách được A hay không. Đó là đầu vào để sau này xét rule "aux + appearance thấp" ở B5.

## 5. Deliverable và commit

| Phase | File chính | Commit gợi ý |
|---|---|---|
| P0 | `simulation/worlds/b6_label_spike.sdf`, `plans/evidence/target-continuity/b6/p0/` | `evidence(b6): segmentation label spike (P0)` |
| P1 | Model biến thể, sửa opt-in runner/observer, test, `b6/p1/` | `feat(eval): opt-in segmentation actor labels (B6 P1)`, rồi `evidence(b6): label cross-check run (P1)` |
| P2 | `simulation/models/b6_holdout_people/`, `simulation/worlds/b6_holdout_test.sdf`, `b6/scenario.md`, dry run | `feat(sim): B6 holdout scene with similar clothing (P2)` |
| P3 | `b6/locked.md`, `b6/score_holdout.py` cùng test | `docs(b6): lock holdout inputs and gates (P3)` |
| P4 | `b6/p4/run1..3/` | `evidence(b6): holdout runs (P4)` |
| P5 | `b6/verdict.md`, cập nhật dòng Tracking Continuity trong `PROGRESS.md` | `docs(b6): holdout verdict` |

**Sau P5,** chỉ cập nhật `PROGRESS.md` và mục trạng thái trong `next-phase-roadmap-spec.md` theo phán quyết. `docs/system_contract.md` chỉ đổi nếu P1 thêm topic hay interface mới; khi đó ghi rõ là opt-in.

## 6. Điểm dừng và rủi ro đã biết

- **Dừng ngay và báo cáo** nếu gặp một trong các trường hợp:
  - P0 hoặc P1 fail;
  - cần sửa file ngoài phạm vi mục 2;
  - GPU rớt hai lần liên tiếp;
  - dry run cho thấy không dựng được tình huống H-* nào đó trong FOV.
- **Sensor segmentation thêm tải GPU.** Gate FPS ở P1 nhằm phát hiện việc này. Nếu FPS tụt, kết quả holdout có thể khác cảnh thật vì guard nhận ít frame hơn. Ghi lại, không tự giảm `update_rate` của camera RGB.
- **Rủi ro trang phục:**
  - Nếu ba người giống nhau tới mức ReID cũng không tách được, guard sẽ abstain gần như toàn bộ. G1 vẫn đạt, nhưng G5 có thể `NOT VERIFIED`. Đó là kết quả hợp lệ, không phải lý do để làm trang phục khác đi sau khi đã xem kết quả.
  - Mức khác biệt phải chốt ở P2, trước khi khoá.
- **Vẫn là SITL.** PASS ở đây không thay thế được kiểm thực tế, và không mở B7 (body-following) một mình. B7 còn cần ngưỡng gián đoạn hoặc độ tươi, rút ra từ yêu cầu vòng điều khiển.
