# Plan B7: `MotionArbiter`, UAV tự bay theo target trong phạm vi target khác màu

Ngày viết: 2026-11-27, Claude. Trạng thái: **PLAN, chưa triển khai.** Plan này giao cho một agent khác thực hiện. Agent đó phải đọc `AGENTS.md` trước.

Đây là thay đổi **rủi ro cao**: UAV di chuyển ngang theo một quyết định của perception. Plan đi theo quy trình `PLAN → IMPLEMENT → TEST → RUNTIME VERIFY → REVIEW → ACCEPT`. Có ba cổng review của Claude, ở cuối P0, P1 và P6. Agent không tự qua cổng.

## 1. Bối cảnh và mục tiêu

**Hiện trạng.** Theo `docs/system_contract.md` §5:

- UAV hover cố định ở `(X_hold, Y_hold)`, độ cao 3 m trên đường tracking.
- Perception chỉ điều khiển gimbal.
- Không có lớp nào nối vị trí target với chuyển động của UAV.
- Khi target đi xa hơn tầm với của gimbal (pitch tối đa 70°, tức khoảng 8 m ở độ cao 3 m), target bị mất.

**Mục tiêu B7.** Thêm lớp `MotionArbiter`. Lớp này dời điểm hover ngang để giữ target ở một khoảng cách ổn định. Nó phải dừng an toàn khi mất target, mất camera, mất perception hay mất chính nó.

**Phạm vi vận hành (bắt buộc).** Target mặc màu khác rõ với người xung quanh. Trường hợp đã chứng minh là các áo cách nhau khoảng 110–120° hue, như cảnh B5, xem contract mục "Identity-safety operating scope". Cảnh có người mặc giống hoặc gần giống màu nằm **ngoài phạm vi**. B7 không cố xử lý cảnh đó. B6c còn cho thấy một frame sai đơn lẻ (box lẫn hai người lúc giao cắt) có thể xảy ra, nên arbiter phải chịu được một frame sai ngắn mà không gây chuyển động đáng kể.

**B7 không làm:**

- Không sửa guard, tracker, detector hay ngưỡng identity (`target_identity.py`, `tracking.py`, `botsort.yaml`).
- Không đổi yaw thân UAV, độ cao, hay logic arm / offboard / land của `altitude_control`.
- Không tắt failsafe PX4 stock (A7).
- Không xử lý cảnh trang phục giống nhau, không chạy trên phần cứng thật, không bay theo target ra sau thân UAV (xem mục 3.5).

## 2. Ràng buộc chung

- **Phạm vi file:**
  - Không sửa `../software` hay capture hay evidence cũ.
  - Không sửa các file đã liệt kê ở "B7 không làm".
  - `altitude_control.cpp` chỉ được sửa đúng phần ở P2.
  - File dùng chung (`simulation/run_tracking_3_people_test.sh`, `evaluation/observe_botsort_sim.py`, `evaluation/run_matched_provisional.py`) chỉ được sửa theo kiểu opt-in. Mặc định giữ nguyên hành vi.
- **TEST-ALL trước và sau mỗi phase có sửa code.** Lần đầu, ghi lại số passed / skipped làm mốc:

  ```bash
  YOLO_AUTOINSTALL=false RUN_BOTSORT_REID_RUNTIME=1 python -B -m pytest -q -p no:cacheprovider src/uav_perception/test evaluation
  colcon build --packages-select uav_control && colcon test --packages-select uav_control && colcon test-result --verbose
  ```

  Khi có package mới ở P3, thêm lệnh test của package đó vào TEST-ALL.
- **Không dùng đường dẫn tuyệt đối** theo máy trong source, script hay docs.
- **Ghi `nvidia-smi` trước và sau mỗi run SITL.**
- **Commit local theo từng phase,** không push. Báo cáo mỗi phase theo mẫu ở mục 5 của [next-phase-roadmap-spec.md](next-phase-roadmap-spec.md).
- **Dừng và báo khi:**
  - một gate fail;
  - TEST-ALL giảm;
  - một run làm UAV ra khỏi geofence hoặc tới gần actor dưới ngưỡng ở mục 3.4.

  Không đổi ngưỡng để cho qua.

## 3. Thiết kế đề xuất (P1 chốt lại sau khi có số liệu P0)

### 3.1 Kiến trúc: một nguồn ghi duy nhất vào PX4

```text
/yolo/detections (chỉ bbox đã accept) ─┐
/custom_x500/gimbal/{yaw,pitch}_cmd ───┼─> motion_arbiter ──> /motion_arbiter/follow_setpoint ──> altitude_control ──> /fmu/in/*
/fmu/out/vehicle_local_position_v1 ────┘                     (geometry_msgs/PointStamped, NED)    (nguồn ghi PX4 duy nhất)
```

- **`altitude_control` vẫn là node duy nhất ghi `/fmu/in/*`.** Nó nhận thêm một input tuỳ chọn, mặc định tắt: điểm hover ngang mong muốn.
  - Nếu input này stale hoặc không hợp lệ, `altitude_control` **giữ nguyên XY đã lệnh gần nhất**. Nó không quay về điểm xuất phát và không nhảy.
  - Vì `altitude_control` vẫn stream setpoint, việc arbiter chết **không** kích hoạt Offboard-loss → RTL của PX4. Failsafe PX4 chỉ còn là lớp cuối, khi chính `altitude_control` chết.
- **Phương án bị loại:** để arbiter tự ghi `/fmu/in/trajectory_setpoint` theo kiểu handoff của `evaluation/scripted_lateral_flight.py`. Pattern đó dừng `altitude_control` và chỉ dành cho test. Nếu áp vào arbiter thì có hai nguồn ghi PX4, và mọi lỗi của arbiter đều thành Offboard loss → RTL.
- **Node mới:** `motion_arbiter` trong package mới `src/uav_follow` (ament_python).
  - Logic thuần, không phụ thuộc ROS, nằm ở `uav_follow/arbiter_core.py`, test bằng pytest.
  - Node ROS mỏng nằm ở `uav_follow/motion_arbiter_node.py`.
  - Arbiter không đặt trong `uav_perception`, vì contract ghi rằng perception không ra lệnh cho thân UAV.

### 3.2 Ước lượng vị trí target trên mặt đất

**Giả định:** mặt đất phẳng, `z = 0`. Đầu vào gồm:

- **Bbox đã accept** trên `/yolo/detections`. Header stamp là thời điểm ảnh nguồn. Mảng rỗng nghĩa là không có target được accept.
- **Góc gimbal.** Không có feedback góc thực tế, chỉ có góc đã ra lệnh trên `/custom_x500/gimbal/{yaw,pitch}_cmd`. P0 xác định nên ghép frame `t` với lệnh nào, và độ trễ hay sai số do đó.
- **Pose UAV** trong PX4 local NED, gồm `x, y, z, heading`.
- **Intrinsics:** 1280×720, HFOV 90°, nên fx = fy ≈ 640 px. Lấy từ `camera_info` nếu có. Pose sensor theo contract §1: roll π, pitch π/2, mount `(0, 0.22, -0.165)` m so với `base_link`.

**Điểm dùng để chiếu** là điểm giữa cạnh dưới bbox (chân), hoặc tâm bbox cộng giả định chiều cao người. P0 chọn cách nào sai số thấp hơn.

**Lọc.** Ước lượng được lọc bằng EMA hoặc median ngắn, khoảng 5 frame. Một frame lệch xa hơn `jump_reject_m` so với ước lượng đã lọc thì bị bỏ, không cập nhật.

### 3.3 Luật điều khiển

- **Điểm mong muốn.** Arbiter đặt điểm hover mong muốn cách target một khoảng `standoff_m`, đo theo hướng từ target về UAV hiện tại. Mặc định đề xuất 4,0 m, tương ứng pitch khoảng 53° ở độ cao 3 m, trong tầm với của gimbal.
- **Deadband `deadband_m`** (0,5 m): không dời điểm hover khi sai lệch nhỏ hơn mức này.
- **Slew rate.** Setpoint gửi đi di chuyển tối đa `v_max` = 0,5 m/s. `altitude_control` áp **thêm một lần** giới hạn này làm lớp phòng thủ thứ hai.
- **Độ cao và yaw thân giữ nguyên.** Arbiter chỉ gửi XY. Lý do: gimbal yaw ±180° đã đủ để nhìn mọi hướng, và giữ yaw thân cố định tránh phải ghép thêm một frame quay.
- **Số học về frame sai ngắn.** Với `v_max` 0,5 m/s, một frame sai 33 ms dời setpoint tối đa khoảng 1,7 cm. Ngoài ra còn có yêu cầu nhiều frame xác nhận ở mục 3.4.

### 3.4 State machine và failsafe

| State | Vào khi | Output |
|---|---|---|
| `DISABLED` | Mặc định khi khởi động, hoặc khi gọi service disable | Không publish. `altitude_control` giữ XY hiện có |
| `WAIT_TARGET` | Đã enable, UAV đã hover ổn định | Publish XY giữ nguyên tại vị trí hiện tại |
| `FOLLOWING` | `engage_frames` (10, khoảng 0,33 s) frame liên tiếp có target đã accept, fresh, và ước lượng hợp lệ | XY theo luật ở 3.3 |
| `HOLD` | Đang `FOLLOWING` mà không có target accept fresh quá `loss_timeout_s` (0,3 s), hoặc ước lượng không hợp lệ, hoặc pose hay góc gimbal stale | XY = vị trí UAV lúc vào `HOLD`, đứng yên |
| `HOLD` → `FOLLOWING` | Lại đủ `engage_frames` frame liên tiếp hợp lệ | Như `FOLLOWING`, vẫn qua slew |

**Ràng buộc luôn áp dụng ở mọi state, không thể tắt trong runtime:**

- **Geofence:** XY setpoint nằm trong bán kính `geofence_m` (8 m) quanh điểm hold ban đầu. Setpoint ngoài vùng bị kẹp về biên. `altitude_control` cũng kiểm lại.
- **Khoảng cách tối thiểu tới target:** không gửi setpoint nào cách ước lượng target dưới `min_target_distance_m` (2,5 m) theo phương ngang.
- **Kiểm đầu vào:** mọi input phải hữu hạn. Stamp phải không lùi và không ở tương lai quá 0,1 s. Clock lùi đưa arbiter về `HOLD` và yêu cầu enable lại.
- **Freshness:** dùng sim time (`use_sim_time`) và so stamp nguồn với ROS time, giống `max_image_age_sec` của perception. Không dùng wall time để quyết định freshness.

**Mất target lâu** không kích hoạt gì thêm. UAV cứ `HOLD` tại chỗ, người vận hành hoặc runner quyết định land. B7 không tự RTL.

**Cách các lỗi được xử lý:**

| Lỗi | Đường xử lý |
|---|---|
| Mất camera hoặc mất GPU | Perception gửi mảng rỗng hoặc ngừng gửi → arbiter vào `HOLD` |
| Mất arbiter | `altitude_control` thấy follow setpoint stale quá `follow_timeout_s` (0,5 s) → giữ XY gần nhất |
| Mất `altitude_control` | PX4 stock Offboard loss → `AUTO_RTL` (A7) |

### 3.5 Giới hạn hình học

- **Gimbal yaw ngoài vùng đã kiểm.** Contract chỉ kiểm không bị càng đáp che khuất trong vùng yaw từ -2,14 tới -0,98 rad. P1 quyết định một trong hai:
  - arbiter vào `HOLD` khi gimbal yaw ra ngoài vùng đã kiểm, cộng biên an toàn;
  - hoặc agent kiểm thêm độ che khuất ở các góc khác trước khi mở rộng vùng.

  Đề xuất mặc định là cách thứ nhất. World test ở P4 giữ A trong vùng này.
- **Ground truth chỉ có ở simulator.** Ngoài đời, sai số độ cao và mặt đất không phẳng làm ước lượng lệch. B7 không bàn tới trường hợp đó.

## 4. Các phase

Thứ tự bắt buộc là `P0 → P1 → P2 → P3 → P4 → P5 → P6 → P7`. P0 không chạm code production. P2–P4 không làm UAV di chuyển ngoài pattern lateral có sẵn.

### P0: Kiểm hình học và frame offline trên capture có sẵn

**Câu hỏi:** từ bbox đã accept, góc gimbal đã lệnh và pose UAV, ước lượng vị trí A trên mặt đất sai bao nhiêu so với ground truth? Quy ước dấu và frame có đúng không?

1. **Dữ liệu.** Dùng capture màu có `TRACKING_LATERAL=true`, ví dụ `evaluation/results/runs/tracking_3_people_20261127T023928Z` (cảnh B6c, có nhãn segmentation) và các capture cảnh màu B5. Mỗi capture có:
   - `guard_trace.jsonl`: bbox đã accept và `gimbal_command` theo từng frame;
   - `actor_pose_trace.log`: pose ground truth của UAV và actor trong world ENU của Gazebo;
   - `lateral_flight.csv`: pose PX4 NED của UAV, dời 0,6 m trong 120–150 s.
2. **Viết `plans/evidence/b7/p0/geometry.py`**, có test nhỏ cho các phép đổi frame:
   - Đổi ENU của Gazebo sang PX4 NED. UAV spawn ở ENU `(0, -2)`, heading EKF khoảng 1,6733 rad. Phải xác minh bằng số liệu, không giả định.
   - Chiếu bbox ra mặt đất theo 3.2, thử cả hai cách chọn điểm chiếu và ba cách ghép lệnh gimbal: lệnh trước frame, lệnh sau frame, và nội suy theo thời gian.
   - So sánh với vị trí ground truth của A.
3. **Báo cáo** `plans/evidence/b7/p0/README.md` gồm:
   - sai số ngang theo median, p95 và max, tách theo khoảng cách ngang tới UAV (< 3, 3–5, 5–8 m) và theo đoạn hover / lateral;
   - dấu của các trục;
   - độ trễ hiệu dụng của gimbal ước lượng từ residual;
   - đề xuất cách chiếu và cách ghép lệnh.
4. **Gate P0, Claude chấm.** Lấy cách tốt nhất trên frame accept đúng A, khoảng cách 3–8 m:
   - median ≤ 0,5 m;
   - p95 ≤ 1,0 m;
   - không có lỗi dấu hoặc lỗi trục.

   **Nếu fail: dừng.** Fallback đã chốt: bridge opt-in joint state của gimbal để có góc thực tế, rồi đo lại. Không tự chọn hướng khác.

### P1: Chốt thiết kế, interface và gate (cổng review)

Viết `plans/evidence/b7/design.md`. Đây là lock cho P5–P6 và phải commit trước mọi run P5:

- **Interface.**
  - Topic `/motion_arbiter/follow_setpoint` (`geometry_msgs/msg/PointStamped`), `frame_id` = `px4_local_ned`. Bỏ qua `z`. Stamp là stamp ảnh nguồn của phép đo dùng để tính setpoint.
  - Service enable / disable.
  - Topic trạng thái `/motion_arbiter/status` (`std_msgs/msg/String` JSON) với state, lý do, ước lượng target và setpoint.
  - QoS của từng topic.
- **Tham số và giá trị.** Mọi tham số ở mục 3, chốt theo số liệu P0. Đặc biệt `standoff_m`, `jump_reject_m` và cách ghép lệnh gimbal.
- **State machine,** bảng chuyển state đầy đủ, gồm cả clock lùi và input không hợp lệ.
- **Quyết định về vùng yaw** theo 3.5.
- **Gate P5 và P6** theo mục 5, với số cụ thể. Đã chốt thì không đổi.

Claude review `design.md` trước khi agent viết code. Nếu bị từ chối thì sửa và review lại.

### P2: Input follow tuỳ chọn trong `altitude_control` (C++)

- Thêm tham số `enable_follow_input`, mặc định `false`, chỉ đặt lúc khởi tạo. Thêm `follow_timeout_s` (0,5), `follow_max_speed_mps` (0,5) và `follow_geofence_m` (8,0).
- **Khi `false`,** hành vi phải **trùng hoàn toàn** hiện tại: không subscribe, và setpoint như cũ.
- **Khi `true`:**
  - Chỉ dùng follow setpoint sau khi `has_taken_off_`, và khi telemetry fresh.
  - Setpoint phải hữu hạn, có `frame_id` đúng, tuổi ≤ `follow_timeout_s` theo ROS time, và nằm trong geofence quanh hold reference. Nếu không, giữ XY đã lệnh gần nhất.
  - XY đã lệnh tiến về setpoint với tốc độ tối đa `follow_max_speed_mps`. Z và yaw giữ như cũ.
  - Lệnh land (`target_altitude_m` = 0) vẫn hoạt động. Khi đang land, bỏ qua follow input và giữ XY hiện tại.
- **Test gtest:**
  - default off không đổi hành vi;
  - setpoint stale, NaN, sai frame, ngoài geofence;
  - giới hạn tốc độ;
  - chưa cất cánh;
  - đang land.
- Commit: `feat(uav_control): optional follow setpoint input (default off)`.

### P3: Package `uav_follow` với `arbiter_core` và node

- **`arbiter_core.py`** chứa logic thuần: chiếu hình học theo P0, lọc, luật điều khiển, state machine, geofence, khoảng cách tối thiểu, kiểm stamp.
- **Test pytest** bao phủ từng dòng của bảng state P1, cộng thêm:
  - một frame sai đơn lẻ dời setpoint ≤ `v_max × dt`;
  - chuỗi frame nhảy xa bị `jump_reject_m` chặn;
  - clock lùi;
  - pose stale;
  - gimbal yaw ra ngoài vùng;
  - target sát UAV.

  Dùng số liệu hình học từ ít nhất một capture thật làm fixture.
- **`motion_arbiter_node.py`** chỉ nối ROS với core, không chứa logic.
- Commit: `feat(uav_follow): motion arbiter core and node`.

### P4: Runner opt-in và world test

- **Biến `TRACKING_FOLLOW=off|shadow|on`,** mặc định `off`. Khi `off`, runner trùng hành vi cũ.
  - **`shadow`:** arbiter chạy và publish lên `/motion_arbiter/shadow_setpoint`. `altitude_control` để `enable_follow_input=false`. UAV không di chuyển.
  - **`on`:** `altitude_control` chạy với `enable_follow_input=true`, và arbiter publish lên topic thật.
  - **Loại trừ nhau:** `TRACKING_FOLLOW` khác `off` không được dùng cùng `TRACKING_LATERAL=true`. Runner exit lỗi nếu cả hai cùng bật.
- **World mới `simulation/worlds/b7_follow_test.sdf`:**
  - Dùng texture cảnh màu và model camera có nhãn segmentation.
  - Quỹ đạo của A:
    1. đứng yên;
    2. đi thẳng ra xa tới khoảng 12 m, ngoài tầm gimbal khi hover cố định;
    3. dừng;
    4. rẽ ngang;
    5. đi về gần, nhưng không vào dưới `min_target_distance_m`;
    6. có một đoạn A ra khỏi FOV nhanh để thử `HOLD`.
  - B và C mặc màu khác hẳn, đi cắt ngang đường A ít nhất hai lần.
  - Không actor nào đi qua điểm dưới vị trí UAV.
  - Ghi quỹ đạo vào `plans/evidence/b7/scenario.md`.
- **Log cho chấm điểm:**
  - arbiter ghi CSV gồm stamp, state, lý do, ước lượng target và setpoint;
  - `altitude_control` log setpoint đã áp dụng;
  - `actor_pose_trace.log` có sẵn cho ground truth.
- **Script chấm `plans/evidence/b7/score_follow.py`** và test của nó, tính đúng các metric của mục 5.
- **Dry run.** Chạy một lần `TRACKING_FOLLOW=off` trên world mới để kiểm cảnh và nhãn. Đây là dry run, không tính vào gate.
- Commit: `feat(sim): opt-in follow mode and B7 follow world`.

### P5: SITL shadow (UAV không bay theo)

3 run `TRACKING_FOLLOW=shadow`, chấm bằng gate S ở mục 5. Mục đích là kiểm ước lượng và state machine trên dữ liệu trực tiếp trước khi cho UAV di chuyển. **Nếu S fail: dừng.**

### P6: SITL follow thật và fault injection

- **3 run follow thật** `TRACKING_FOLLOW=on`, chấm bằng gate M.
- **4 run fault injection**, mỗi lỗi một run, inject khi đang `FOLLOWING` và UAV đã dời ít nhất 2 m khỏi điểm hold ban đầu:

  | Run | Lỗi inject |
  |---|---|
  | F1 | Kill perception, mô phỏng mất perception hoặc mất GPU |
  | F2 | Kill arbiter |
  | F3 | Dừng luồng ảnh camera bằng cách kill bridge. Ghi chú: lệnh gimbal cũng mất theo |
  | F4 | Kill `altitude_control`. Kỳ vọng PX4 stock → `AUTO_RTL` → land và disarm. Ghi đường RTL từ điểm đã dời |

- **Dừng ngay** nếu một run vi phạm geofence hoặc khoảng cách tối thiểu. Ghi lại và không chạy tiếp.
- Commit evidence: `evidence(b7): shadow, follow and fault-injection runs`. **Không ghi phán quyết.**

### P7: Review và phán quyết (Claude)

Claude chấm lại độc lập trong `plans/evidence/b7/verdict.md`, review diff P2–P4, và cập nhật contract §5, PROGRESS và spec nếu ACCEPT.

Trước khi có ACCEPT, contract không được ghi rằng follow đã hoạt động. Mặc định vẫn là `off`.

## 5. Gate (khung, P1 chốt số cuối)

**G0, run hợp lệ** (mọi run):

- exit 0 (F4 được phép kết thúc bằng RTL);
- cleanup landed;
- failsafe stock;
- SHA khớp `design.md`;
- `nvidia-smi` trước và sau.

**S, shadow (P5):**

| # | Điều kiện |
|---|---|
| S1 | Sai số ước lượng target so với ground truth khi `FOLLOWING`: median ≤ 0,5 m, p95 ≤ 1,0 m |
| S2 | State đúng: vào `HOLD` trong ≤ `loss_timeout_s` + 0,1 s sau frame accept cuối ở đoạn A ra khỏi FOV. Không có `FOLLOWING` khi không có accept fresh |
| S3 | Mọi shadow setpoint nằm trong geofence và cách target ước lượng ≥ `min_target_distance_m` |
| S4 | Identity: 0 wrong / 0 unknown accept, như các holdout trước |

**M, follow (P6, 3/3 run):**

| # | Điều kiện |
|---|---|
| M1 | Identity: 0 wrong / 0 unknown accept |
| M2 | Chuyển động: tốc độ ngang ≤ 0,55 m/s, độ cao 3 ± 0,3 m, luôn trong geofence. Khoảng cách ngang UAV tới **mọi** actor ≥ 2,0 m theo ground truth |
| M3 | Mất target: sau frame accept cuối mà không có accept mới, tốc độ ngang ≤ 0,1 m/s trong ≤ 2,0 s, và quãng dời sau lúc mất ≤ 1,0 m |
| M4 | Bám: khi `FOLLOWING`, khoảng cách ngang UAV–A nằm trong `standoff_m` ± 1,5 m ≥ 80% thời gian. Trong đoạn A đi ra xa, tỉ lệ frame có A accept đúng cao hơn baseline hover cố định (`off`) cùng world |
| M5 | Không có setpoint nào sinh ra từ frame accept sai. Nếu M1 đạt thì M5 tự đạt. Nếu M1 fail thì đo M5 riêng |

**F, fault injection (P6):**

| # | Điều kiện |
|---|---|
| F1 | Kill perception → `HOLD` trong ≤ 0,5 s, tốc độ ngang ≤ 0,1 m/s trong ≤ 2,0 s, PX4 vẫn OFFBOARD |
| F2 | Kill arbiter → `altitude_control` giữ XY trong ≤ `follow_timeout_s` + 0,1 s, PX4 vẫn OFFBOARD, không RTL |
| F3 | Kill bridge → `HOLD` như F1 |
| F4 | Kill `altitude_control` → `AUTO_RTL` trong ≤ 8 s, rồi land và disarm trong RTL. Không vi phạm M2 về khoảng cách tới actor trong lúc RTL |

**B7 ACCEPT khi:** G0, S1–S4, M1–M5 và F1–F4 đều đạt, và Claude review diff không có lỗi chặn. Fail bất kỳ gate nào sẽ mở một bước B mới. Không tune lại rồi chấm trên chính các run đó.

## 6. Rủi ro đã biết

- **Không có feedback góc gimbal thực tế.** P0 đo sai số do dùng góc đã lệnh. Nếu lớn thì phải bridge joint state.
- **Ước lượng mặt đất phẳng** chỉ đúng trong simulator.
- **Đã bỏ hướng handoff kiểu `scripted_lateral_flight.py`,** nên P2 phải sửa `altitude_control`. Đây là node ghi PX4 duy nhất. Sửa lỗi ở đây có thể làm hỏng hover cơ bản, vì vậy default-off phải được test là trùng hành vi cũ.
- **RTL ở F4 bay từ điểm đã dời về home.** Đường bay có thể cắt qua actor. World P4 phải đặt actor tránh đường đó, hoặc ghi rõ nếu không tránh được.
- **Phạm vi màu là giả định vận hành,** arbiter không tự kiểm được. Một frame sai được giảm thiểu bằng slew rate và `engage_frames`, không bị loại trừ hẳn.
- **Mỗi gate chỉ có 3 run và một quỹ đạo.** GPU laptop có thể rớt driver giữa run.
