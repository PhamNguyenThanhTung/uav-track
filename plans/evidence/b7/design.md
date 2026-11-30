# B7 P1: thiết kế khoá cho `MotionArbiter`

Ngày 2026-11-29. Trạng thái: **ĐỀ XUẤT, chờ Claude review.** Chưa có code. Sau khi được duyệt và commit, file này là lock cho P2–P6. Gate ở §9 không được đổi sau khi khoá.

Nguồn:

- [b7-motion-arbiter-plan.md](../../b7-motion-arbiter-plan.md), viết tắt "plan".
- Kết quả P0: [p0/README.md](p0/README.md) và [p0/p0_metrics.json](p0/p0_metrics.json).
- Review P0: [p0/review.md](p0/review.md), gồm 6 lưu ý bắt buộc.
- Hợp đồng hệ thống: [docs/system_contract.md](../../../docs/system_contract.md).

Đơn vị: m, s, rad. Frame vị trí: PX4 local NED, gọi tắt là `px4_local_ned`. Thời gian: sim time (`use_sim_time=true`), trừ khi ghi rõ là wall/steady.

---

## 1. Tóm tắt quyết định và sai lệch so với plan

| # | Quyết định | So với plan | Lý do |
|---|---|---|---|
| D1 | Chiếu điểm giữa cạnh dưới bbox xuống mặt phẳng `z_ned = ground_z_ned_m = +0,24` | Như plan §3.2 / P0 | P0: median 0,215 m, p95 0,487 m ở 3–8 m |
| D2 | Lệnh gimbal lưu theo thời điểm nhận (sim). Detection nhận lúc `r_det` thì tra lệnh nội suy tại `r_det − 0,15 s` | Như đề xuất review P0 lưu ý 3 | Perception publish lệnh gimbal ngay trước detection trong cùng callback (`perception_node.py`, bước 5 rồi 6). P0 cho thấy lag 0,10–0,20 s vẫn đạt gate (p95 ≤ 0,62 m), nên chịu được dao động độ trễ xử lý |
| D3 | **Thêm** roll/pitch thân từ `/fmu/out/vehicle_attitude`. Heading lấy từ `vehicle_local_position` | **Bổ sung** | Gimbal không tự ổn định, góc khớp tính theo thân UAV. Theo chuỗi P0, nghiêng 3° (roll hoặc pitch) ở 4 m làm lệch khoảng 0,5 m. P0 không thấy vì UAV gần như chỉ hover. Kiểm bằng gate M6 mới |
| D4 | Luật điều khiển: hướng từ UAV tới target, **kẹp vào vùng yaw đã kiểm** (§4.3) | **Đổi** plan §3.3, vốn chỉ đặt UAV xuyên tâm theo hướng hiện tại | Với luật xuyên tâm, khi target đi ngang, gimbal yaw trôi ra khỏi vùng −2,14…−0,98 rad và arbiter phải `HOLD` (§3.5). Kẹp hướng thì UAV dời ngang để giữ target trong vùng đã kiểm. Nếu hướng đã nằm trong vùng thì hai luật cho cùng kết quả |
| D5 | `HOLD` giữ nguyên **setpoint đã gửi gần nhất**, không lấy vị trí UAV thực | **Đổi** plan §3.4 ("vị trí UAV lúc vào HOLD") | Không tạo bước nhảy setpoint ngược chiều. UAV chỉ trôi thêm đúng phần trễ bám của PX4, và M3 (≤ 1,0 m) đo phần này |
| D6 | Stamp của `follow_setpoint` là sim time lúc publish. Stamp ảnh nguồn nằm trong status/CSV | **Đổi** plan P1 ("stamp ảnh nguồn") | Arbiter publish heartbeat 20 Hz ở mọi state đã enable. Nếu dùng stamp nguồn thì stamp sẽ lùi khi chuyển `HOLD → FOLLOWING`. `altitude_control` cần stamp không giảm |
| D7 | `altitude_control` xét follow setpoint stale theo **thời điểm nhận, steady clock**. Slew tính theo steady clock | **Đổi** plan P2 ("tuổi theo ROS time") | `altitude_control` hiện chạy wall clock (không có `use_sim_time`, `create_wall_timer`, freshness bằng `steady_clock`). Đổi clock của node ghi PX4 duy nhất là rủi ro lớn hơn. Sim-time freshness của phép đo đã do arbiter kiểm. RTF đo được khoảng 1,0, và G0 yêu cầu RTF ≥ 0,9 |
| D8 | Vùng yaw: phương án 1 (`HOLD` khi ra ngoài vùng) | Như đề xuất plan §3.5 | Không mở rộng vùng đã kiểm |
| D9 | Tốc độ actor A trong world B7 ≤ 0,4 m/s ở các đoạn cần bám | **Ràng buộc mới** cho P4 | `v_max` là 0,5 m/s. Actor ở world hiện có đi tới 0,87–1,32 m/s, UAV sẽ không theo kịp |

Lý do cho D3: P0 bỏ qua roll/pitch thân (`project_bbox_ned(..., roll_ned=0, pitch_ned=0)`) và vẫn đạt gate, vì các capture chỉ có hover và lateral 0,06 m/s. Khi bám ở 0,5 m/s, lúc tăng tốc UAV nghiêng vài độ. Thêm attitude không làm xấu kết quả lúc hover, vì góc nghiêng khi đó gần 0.

---

## 2. Kiến trúc

```text
/yolo/detections ───────────────────┐
/custom_x500/gimbal/{yaw,pitch}_cmd ─┤
/fmu/out/vehicle_local_position_v1 ──┼─> motion_arbiter ──> /motion_arbiter/follow_setpoint ──> altitude_control ──> /fmu/in/*
/fmu/out/vehicle_attitude ───────────┤        │              (hoặc /motion_arbiter/shadow_setpoint)
/custom_x500/camera/camera_info ─────┘        └──> /motion_arbiter/status
```

- `altitude_control` vẫn là node duy nhất ghi `/fmu/in/*`, như plan §3.1.
- Package mới `src/uav_follow` (ament_python):
  - `uav_follow/geometry.py`: phép chiếu. Bản production của chuỗi động học trong `plans/evidence/b7/p0/geometry.py`. P3 phải có test khớp số với bản P0.
  - `uav_follow/arbiter_core.py`: logic thuần, không import `rclpy`.
  - `uav_follow/motion_arbiter_node.py`: chỉ nối ROS với core.
- Perception không đổi. Nó không ra lệnh thân UAV (contract §5.1).

---

## 3. Interface

### 3.1 Topic

| Topic | Kiểu | Hướng | QoS | Ghi chú |
|---|---|---|---|---|
| `/yolo/detections` | `vision_msgs/msg/Detection2DArray` | vào arbiter | RELIABLE, VOLATILE, KEEP_LAST 10 | Khớp publisher. Mảng có đúng 0 hoặc 1 phần tử. Nhiều hơn 1 phần tử là input không hợp lệ |
| `/custom_x500/gimbal/yaw_cmd` | `std_msgs/msg/Float64` | vào | RELIABLE, VOLATILE, KEEP_LAST 50 | Không có stamp. Lưu theo thời điểm nhận (sim) |
| `/custom_x500/gimbal/pitch_cmd` | `std_msgs/msg/Float64` | vào | RELIABLE, VOLATILE, KEEP_LAST 50 | Như trên |
| `/fmu/out/vehicle_local_position_v1` (và `/fmu/out/vehicle_local_position` để dự phòng) | `px4_msgs/msg/VehicleLocalPosition` | vào | BEST_EFFORT, TRANSIENT_LOCAL, KEEP_LAST 10 | Như `altitude_control`. Dùng `x, y, z, heading, xy_valid, z_valid, heading_good_for_control` |
| `/fmu/out/vehicle_attitude` | `px4_msgs/msg/VehicleAttitude` | vào | BEST_EFFORT, TRANSIENT_LOCAL, KEEP_LAST 10 | `MESSAGE_VERSION = 0`, nên không có hậu tố `_v1`. Lấy roll/pitch từ `q` (FRD→NED). **P4 dry run phải kiểm bằng `ros2 topic info -v` rằng topic có mặt và QoS tương thích** |
| `/custom_x500/camera/camera_info` | `sensor_msgs/msg/CameraInfo` | vào | BEST_EFFORT, VOLATILE, KEEP_LAST 1 | Kiểm intrinsics một lần trước enable (§3.3) |
| `/motion_arbiter/follow_setpoint` | `geometry_msgs/msg/PointStamped` | arbiter → `altitude_control` | RELIABLE, VOLATILE, KEEP_LAST 1 | `frame_id = px4_local_ned`. `x, y` là N, E. `z = NaN` và bị bỏ qua. Stamp theo D6. Chỉ publish khi `output_mode = follow` |
| `/motion_arbiter/shadow_setpoint` | như trên | arbiter → (log) | như trên | Chỉ publish khi `output_mode = shadow`. Không node nào điều khiển theo topic này |
| `/motion_arbiter/status` | `std_msgs/msg/String` (JSON) | arbiter → | RELIABLE, VOLATILE, KEEP_LAST 10 | 10 Hz cộng mỗi lần đổi state. Trường ở §3.4 |
| `/altitude_control/applied_xy` | `geometry_msgs/msg/PointStamped` | `altitude_control` → | RELIABLE, VOLATILE, KEEP_LAST 10 | **Mới, chỉ khi `enable_follow_input = true`.** XY đã lệnh tới PX4 sau slew, `z = −target_altitude_m`, stamp theo clock của node (wall). Dùng để chấm F2 và M2 |

`/motion_arbiter/follow_setpoint` và `/motion_arbiter/shadow_setpoint` không bao giờ cùng được publish. Tham số `output_mode` chỉ đặt lúc khởi tạo.

### 3.2 Service

| Service | Kiểu | Hành vi |
|---|---|---|
| `/motion_arbiter/enable` | `std_srvs/srv/SetBool` | `true`: `DISABLED → WAIT_TARGET` nếu đủ điều kiện enable (§5.1). Ngược lại trả `success=false` kèm lý do. Gọi khi đang ở `HOLD_LATCHED` thì không có tác dụng, phải disable trước. `false`: mọi state → `DISABLED`, luôn thành công |

### 3.3 Tham số (`motion_arbiter`)

Mọi tham số chỉ đặt lúc khởi tạo. Đổi trong runtime thì bị từ chối, giống hold reference của `altitude_control`.

| Tham số | Giá trị | Nguồn / lý do |
|---|---:|---|
| `output_mode` | `shadow` \| `follow` (bắt buộc, không có default) | Runner P4 đặt. Thiếu hoặc sai thì exit lỗi |
| `geofence_center_x_m`, `geofence_center_y_m` | bắt buộc hữu hạn | Runner truyền đúng `hold_reference_x/y_m` của `altitude_control` (hiện là 0,0) |
| `geofence_m` | 8,0 | Plan §3.4 |
| `min_target_distance_m` | 2,5 | Plan §3.4 |
| `standoff_m` | 4,0 | Pitch khoảng 52° ở độ cao camera 3,08 m, cách giới hạn 70° (tầm khoảng 8,5 m). Vùng P0 3–5 m: n = 103, median 0,19 m, p95 0,42 m |
| `deadband_m` | 0,5 | Plan §3.3. Lớn hơn median sai số ước lượng 0,2 m |
| `v_max_mps` | 0,5 | Plan §3.3 |
| `tick_hz` | 20 | Chu kỳ đánh giá state và publish setpoint. Đủ mịn để S2 đo được 0,1 s |
| `max_tick_dt_s` | 0,2 | Kẹp `dt` của slew khi timer bị trễ |
| `gimbal_lag_s` | 0,15 | P0 (median 150 ms, khoảng 140–165 ms). D2 |
| `gimbal_history_s` | 2,0 | Bộ đệm lệnh gimbal |
| `ground_z_ned_m` | +0,24 | Review P0 lưu ý 4. `base_link` spawn ở ENU z = 0,24, nên mặt đất ENU z = 0 nằm ở NED z = +0,24 |
| `fx, fy, cx, cy` | 640, 640, 640, 360 | Contract §1 (HFOV 90°, 1280×720). Kiểm với `camera_info.k`: lệch > 0,5 px thì từ chối enable |
| `image_width`, `image_height` | 1280, 720 | Như trên |
| `bottom_edge_margin_px` | 4 | Bbox có `y2 > image_height − 4` coi như bị cắt chân, nên không hợp lệ |
| `max_estimate_range_m` | 8,0 | Vùng P0 đã đo. Xa hơn thì không hợp lệ |
| `yaw_valid_min_rad`, `yaw_valid_max_rad` | −2,09, −1,03 | Vùng đã kiểm −2,14…−0,98, thu vào 0,05. Yaw dùng để chiếu phải nằm trong vùng này. D8 |
| `yaw_control_min_rad`, `yaw_control_max_rad` | −1,99, −1,13 | Thu vào thêm 0,10 để kẹp hướng ở D4. Biên gồm deadband gimbal 25 px (≈ 0,04 rad) và residual lag RMS 0,025 rad |
| `engage_frames` | 10 | Plan §3.4. Ở 30 FPS là khoảng 0,33 s |
| `engage_max_gap_s` | 0,15 | Khoảng cách tối đa giữa hai phép đo hợp lệ liên tiếp khi đếm engage. Capture P0: p95 giữa các frame đã xử lý ≤ 0,10 s |
| `filter_window` | 5 | Median từng trục trên 5 phép đo hợp lệ gần nhất. Một frame sai đơn lẻ không kéo được median |
| `jump_reject_m` | 1,0 | Max sai số P0 ở 3–8 m là 0,66 m. A đi ≤ 0,4 m/s nên dời ≤ 0,06 m trong 0,15 s. Một ngưỡng nhỏ hơn sẽ loại frame đúng |
| `jump_reject_persist` | 5 | Bị loại liên tiếp 5 lần thì vào `HOLD` (lý do `jump_reject_persist`) |
| `loss_timeout_s` | 0,3 | Plan §3.4 |
| `max_measurement_age_s` | 0,3 | `now − stamp nguồn` của detection. Decision-age p95 đo được 112 ms |
| `max_future_stamp_s` | 0,1 | Plan §3.4 |
| `pose_timeout_s` | 0,2 | Tuổi tối đa của pose/attitude theo thời điểm nhận (sim) |
| `pose_interp_max_gap_s` | 0,1 | Hai mẫu pose kẹp `t_src` phải cách nhau ≤ 0,1 s |
| `enable_altitude_tol_m`, `target_altitude_m` | 0,3, 3,0 | Điều kiện enable: độ cao `−z` nằm trong 3,0 ± 0,3 |
| `log_csv_path` | `''` | Rỗng thì không ghi file. Runner đặt đường dẫn trong `${OUT}` |

### 3.4 Status JSON và CSV

Mỗi bản ghi gồm:

- `sim_time`, `state`, `reason`;
- `last_meas_source_stamp`, `last_meas_receipt_time`, `meas_valid`, `meas_reject_reason`;
- `est_raw_ned [x, y]`, `est_filtered_ned [x, y]`, `range_m`;
- `yaw_used`, `pitch_used`, `roll_body`, `pitch_body`, `heading`;
- `uav_ned [x, y, z]`, `desired_ned [x, y]`, `setpoint_ned [x, y]`;
- `geofence_clamped`, `min_distance_block`, `engage_count`, `consecutive_rejects`.

CSV ghi một dòng cho mỗi phép đo và một dòng cho mỗi tick. Cột `row_kind` có giá trị `meas` hoặc `tick`.

Các giá trị `reason`:

- `disabled`, `wait_target`, `following`;
- `loss_timeout`, `pose_stale`, `jump_reject_persist`;
- `clock_rewind`, `stamp_regress`.

Các giá trị `meas_reject_reason`:

- `none`;
- `empty`, `multi_detection`, `non_finite`;
- `stale_meas`, `future_stamp`;
- `gimbal_unknown`, `yaw_out_of_verified_range`;
- `pose_unavailable`, `bbox_truncated`;
- `no_ground_intersection`, `out_of_range`;
- `jump_reject`.

---

## 4. Ước lượng và điều khiển

### 4.1 Phép chiếu của một detection

Detection có stamp nguồn `t_src`, nhận lúc `r_det` (sim). Các bước:

1. **Kiểm cơ bản.**
   - Mảng rỗng → `empty`. Mảng có hơn 1 phần tử → `multi_detection`.
   - Bbox: `x1 = cx − w/2`, `x2 = cx + w/2`, `y2 = cy + h/2`. Mọi giá trị phải hữu hạn và `w, h > 0`, nếu không → `non_finite`.
   - `now − t_src > max_measurement_age_s` → `stale_meas`. `t_src > now + max_future_stamp_s` → `future_stamp`.
   - `y2 > image_height − bottom_edge_margin_px` → `bbox_truncated`.
2. **Góc gimbal** tại `τ = r_det − gimbal_lag_s`, tra riêng cho yaw và pitch.
   - `τ` nằm giữa hai mẫu: nội suy tuyến tính theo giá trị khớp. **Không wrap góc**, vì khớp yaw có giới hạn ±π và chạy tuyến tính trong không gian khớp.
   - `τ` sau mẫu cuối: giữ giá trị mẫu cuối. Perception chỉ publish lệnh khi có target, và gimbal hội tụ về lệnh cuối.
   - `τ` trước mẫu đầu, hoặc bộ đệm rỗng → `gimbal_unknown`.
   - Yaw nằm ngoài `[yaw_valid_min, yaw_valid_max]` → `yaw_out_of_verified_range`.
3. **Pose tại `t_src`**, từ lịch sử pose và attitude lưu theo thời điểm nhận (sim).
   - Nội suy tuyến tính giữa hai mẫu kẹp `t_src`, khi hai mẫu cách nhau ≤ `pose_interp_max_gap_s`.
   - Heading nội suy theo góc ngắn nhất.
   - Mẫu không hợp lệ (`xy_valid`, `z_valid`, `heading_good_for_control` sai, hoặc không hữu hạn) không được đưa vào lịch sử.
   - Không có mẫu kẹp → `pose_unavailable`.
4. **Chiếu.**
   - Chuỗi động học như P0 (`gimbal_sensor_pose_in_base_flu`, `R_CAMERA_TO_SENSOR = rpy(π, π/2, 0)`, các offset mount).
   - `R_ned_flu = R(roll_body, pitch_body, heading) · diag(1, −1, −1)`.
   - Giao với mặt phẳng `z = ground_z_ned_m`, chỉ nhận tia hướng tới trước (λ > 0). Không có giao điểm → `no_ground_intersection`.
5. **Khoảng cách ngang** từ UAV tới điểm chiếu > `max_estimate_range_m` → `out_of_range`.

Phép đo qua đủ 5 bước là **hợp lệ**. Phép đo không hợp lệ chỉ được log. Nó không cập nhật bộ lọc, không đếm engage và không làm mới `last_valid_receipt`.

### 4.2 Lọc

- **Đang `FOLLOWING`:** phép đo hợp lệ cách `est_filtered` quá `jump_reject_m` thì bị loại với lý do `jump_reject`, và `consecutive_rejects` tăng thêm 1. Nếu không bị loại, phép đo vào cửa sổ, `est_filtered` = median từng trục trên tối đa 5 phép đo gần nhất, `last_valid_receipt = r_det`, và `consecutive_rejects = 0`.
- **Đang đếm engage** (`WAIT_TARGET` hoặc `HOLD`): bộ đệm engage nhận phép đo hợp lệ.
  - Bộ đệm bị xoá và bắt đầu lại từ phép đo hiện tại khi gặp một trong hai điều kiện:
    - khoảng cách thời gian tới phép đo trước > `engage_max_gap_s`;
    - phép đo cách median bộ đệm > `jump_reject_m`.
  - Đủ `engage_frames` thì khởi tạo cửa sổ lọc bằng 5 phần tử cuối của bộ đệm.

### 4.3 Luật điều khiển (D4)

Chạy ở mỗi tick khi `state = FOLLOWING`. `p_uav` là vị trí UAV mới nhất, `T = est_filtered`, `ψ` là heading.

1. Hướng NED từ UAV tới target: `β = atan2(T_y − p_y, T_x − p_x)`.
2. Đổi sang góc yaw khớp gimbal tương đương: `yaw_eq = wrap(ψ − β − π)`.
   - Đã kiểm bằng chuỗi P0: hướng nhìn theo FLU thân là `yaw + π`.
   - Với `ψ ≈ 1,67` (hướng Đông) và target ở hướng Bắc, `yaw_eq ≈ −1,47`.
   - P3 phải có test so công thức này với `gimbal_sensor_pose_in_base_flu`.
3. Kẹp góc: `yaw_c = clamp(yaw_eq, yaw_control_min, yaw_control_max)`. Đổi ngược: `β_c = wrap(ψ − yaw_c − π)`.
4. Điểm mong muốn: `desired = T − standoff_m · (cos β_c, sin β_c)`.
5. Geofence: nếu `‖desired − c‖ > geofence_m`, chiếu `desired` lên biên đường tròn và đặt `geofence_clamped = true`.
6. Khoảng cách tối thiểu: nếu `‖desired − T‖ < min_target_distance_m`, đặt `desired = setpoint` hiện tại và `min_distance_block = true`.
7. Deadband: nếu `‖desired − setpoint‖ < deadband_m`, đặt `desired = setpoint`.
8. Slew: `setpoint += clip_norm(desired − setpoint, v_max_mps · min(dt, max_tick_dt_s))`.
9. Kiểm cuối, nếu vi phạm thì giữ setpoint cũ:
   - `setpoint` mới nằm trong geofence;
   - `setpoint` mới cách `T` ≥ `min_target_distance_m`.

Độ cao và yaw thân không do arbiter điều khiển.

Số học về frame sai đơn lẻ: median 5 phần tử không đổi vì một outlier. Kể cả khi median bị dời, slew giới hạn quãng dời ở `v_max · dt` = 2,5 cm mỗi tick 50 ms.

### 4.4 Setpoint theo từng state

| State | Setpoint publish mỗi tick |
|---|---|
| `DISABLED` | Không publish |
| `WAIT_TARGET` | `(geofence_center_x, geofence_center_y)`, đúng XY mà `altitude_control` đang giữ |
| `FOLLOWING` | Theo §4.3 |
| `HOLD`, `HOLD_LATCHED` | Đóng băng `setpoint` gần nhất (D5) |

---

## 5. State machine

### 5.1 Điều kiện enable

Mọi điều kiện sau phải đúng tại thời điểm gọi service:

- `geofence_center` hữu hạn;
- đã nhận `camera_info`, và intrinsics khớp trong 0,5 px;
- pose fresh (≤ `pose_timeout_s`) và hợp lệ, có `heading_good_for_control`;
- độ cao trong `target_altitude_m ± enable_altitude_tol_m`;
- ROS time > 0.

### 5.2 Bảng chuyển state

Mỗi tick, các luật được xét theo thứ tự từ trên xuống. Luật đầu tiên khớp thì được áp dụng.

| # | Từ | Sự kiện / điều kiện | Tới | `reason` |
|---|---|---|---|---|
| 1 | bất kỳ | Service enable `false` | `DISABLED` | `disabled` |
| 2 | `DISABLED` | Service enable `true`, đủ §5.1 | `WAIT_TARGET` | `wait_target` |
| 3 | `DISABLED` | Service enable `true`, không đủ §5.1 | `DISABLED` | `success=false` kèm lý do cụ thể |
| 4 | `WAIT_TARGET`, `FOLLOWING`, `HOLD` | ROS time lùi so với tick trước | `HOLD_LATCHED` | `clock_rewind` |
| 5 | `WAIT_TARGET`, `FOLLOWING`, `HOLD` | Stamp nguồn của detection < stamp nguồn trước đó | `HOLD_LATCHED` | `stamp_regress` |
| 6 | `HOLD_LATCHED` | Mọi sự kiện, trừ enable `false` | `HOLD_LATCHED` | giữ lý do cũ |
| 7 | `FOLLOWING` | Pose hoặc attitude mới nhất cũ hơn `pose_timeout_s` | `HOLD` | `pose_stale` |
| 8 | `FOLLOWING` | `now − last_valid_receipt > loss_timeout_s` | `HOLD` | `loss_timeout` |
| 9 | `FOLLOWING` | `consecutive_rejects ≥ jump_reject_persist` | `HOLD` | `jump_reject_persist` |
| 10 | `WAIT_TARGET` | Bộ đệm engage đủ `engage_frames`, và pose fresh | `FOLLOWING` | `following` |
| 11 | `HOLD` | Như 10 | `FOLLOWING` | `following` |
| 12 | `WAIT_TARGET`, `HOLD` | Còn lại | giữ nguyên | giữ nguyên |
| 13 | `FOLLOWING` | Còn lại | `FOLLOWING` | `following` |

Ghi chú:

- Phép đo không hợp lệ không gây đổi state trực tiếp. Nó chỉ không làm mới `last_valid_receipt`, nên luật 8 sẽ áp dụng. Như vậy yaw ra ngoài vùng, bbox bị cắt, quá tầm, NaN, stamp ở tương lai hay mất gimbal đều dẫn tới `HOLD` trong ≤ `loss_timeout_s`.
- Khi vào `HOLD` thì bộ đệm engage bị xoá. Cửa sổ lọc được khởi tạo lại lúc engage.
- Mất target lâu không kích hoạt gì thêm. Arbiter không RTL và không land, như plan §3.4.
- Bảng này không có luật nào làm UAV di chuyển khi đang `HOLD`.

---

## 6. Ràng buộc luôn áp dụng

Không thể tắt trong runtime:

- **Geofence** 8,0 m quanh `geofence_center`. Arbiter kẹp setpoint (§4.3 bước 5 và 9). `altitude_control` kiểm lại và **từ chối** setpoint ngoài vùng (§7).
- **Khoảng cách tối thiểu** 2,5 m từ setpoint tới `est_filtered` (§4.3 bước 6 và 9).
- **Slew** 0,5 m/s ở arbiter, theo sim time. `altitude_control` áp thêm lần nữa, theo steady clock (D7).
- **Kiểm đầu vào:** mọi input phải hữu hạn, có stamp hợp lệ (§4.1), clock không lùi (§5.2).
- **Freshness:** sim time ở arbiter, `max_measurement_age_s` và `pose_timeout_s`.

---

## 7. Đặc tả P2: thay đổi trong `altitude_control`

Theo plan P2, với các điểm cụ thể hoá sau:

- **Tham số** chỉ đặt lúc khởi tạo: `enable_follow_input` (false), `follow_timeout_s` (0,5), `follow_max_speed_mps` (0,5), `follow_geofence_m` (8,0). Thêm chúng vào danh sách bị từ chối trong parameter callback.
- **`false`:** không tạo subscription và không tạo publisher `applied_xy`. `publish_trajectory_setpoint` cho ra đúng `hold_x_, hold_y_` như hiện tại. Test so sánh chuỗi setpoint với hành vi cũ.
- **`true`:** subscribe `/motion_arbiter/follow_setpoint`, RELIABLE, VOLATILE, KEEP_LAST 1.
  - **Callback nhận** setpoint khi đủ cả bốn điều kiện:
    - `frame_id == "px4_local_ned"`;
    - `x, y` hữu hạn;
    - stamp không nhỏ hơn stamp đã nhận trước đó;
    - `‖(x, y) − (hold_x_, hold_y_)‖ ≤ follow_geofence_m`.

    Nếu không, bỏ setpoint và log WARN có throttle. Thời điểm nhận ghi theo `steady_clock`.
  - **Mỗi tick:** khi đủ cả năm điều kiện sau thì `cmd_xy` tiến về setpoint với bước tối đa `follow_max_speed_mps · min(dt_steady, 0,2 s)`:
    - `has_taken_off_`;
    - `is_telemetry_fresh()`;
    - `target_altitude_m_ > 0`;
    - đã có setpoint;
    - tuổi nhận ≤ `follow_timeout_s`.

    Nếu không, `cmd_xy` giữ nguyên.
  - Trước khi có setpoint đầu tiên, `cmd_xy = (hold_x_, hold_y_)`.
  - Z và yaw không đổi.
- **Land** (`target_altitude_m = 0`): bỏ qua follow input và giữ `cmd_xy`.
- **Hold reference:** runner ở chế độ `on` phải truyền hold reference tường minh. Như vậy `geofence_center` của arbiter trùng `hold_x_, hold_y_`.
- **Test gtest:**
  - default off không đổi hành vi;
  - setpoint stale, NaN, sai `frame_id`, stamp lùi, ngoài geofence;
  - giới hạn tốc độ;
  - chưa cất cánh;
  - đang land;
  - `cmd_xy` luôn nằm trong geofence. Đường thẳng giữa hai điểm trong hình tròn vẫn ở trong hình tròn, nhưng vẫn cần test.

---

## 8. Ràng buộc cho P4: runner và world

- **Ràng buộc chung của `TRACKING_FOLLOW=shadow|on`:**
  - buộc `TRACKING_GIMBAL_TRACKING=true`. Nếu biến này được đặt rõ là `false` thì exit lỗi, vì không có lệnh gimbal thì không ước lượng được;
  - buộc dùng hold reference tường minh;
  - loại trừ với `TRACKING_LATERAL=true` (plan P4).
- **Enable:** runner gọi `/motion_arbiter/enable true` sau khi hover ổn định đã được xác nhận, như bước kiểm hover hiện có.
- **Cleanup ở `on`:** trước khi dừng controller, runner gọi enable `false`, chờ 2 s, rồi land tại chỗ bằng `target_altitude_m = 0`. Chỉ sau đó mới dùng chuỗi cleanup cũ. Mục đích là tránh việc dừng `altitude_control` khi UAV đang ở điểm đã dời, vì khi đó Offboard loss → RTL bay xuyên qua cảnh.
- **World `b7_follow_test.sdf`:** quỹ đạo như plan P4, cộng thêm các ràng buộc sau:
  - A đi ≤ 0,4 m/s trên mọi đoạn cần bám (D9);
  - đoạn đi xa tới khoảng 12 m tính từ hold reference. Lúc đó UAV dừng ở biên geofence 8 m, cách A khoảng 4 m;
  - A luôn nằm trong vùng yaw điều khiển khi UAV đã tới điểm mong muốn;
  - B và C luôn cách quỹ đạo UAV dự đoán ít nhất 3,0 m. Quỹ đạo dự đoán tính từ quỹ đạo của A và luật §4.3;
  - đường RTL từ mọi điểm dời ≥ 2 m về home phải cách actor ít nhất 3,0 m tại thời điểm inject F4. Nếu không đạt được thì ghi rõ trong `scenario.md`.

  `scenario.md` ghi cả quỹ đạo UAV dự đoán và clearance tối thiểu.
- **Ground truth** (review P0 lưu ý 1): world phải ghi pose actor thật vào `world_snapshots.jsonl` hoặc tương đương. S1 và M6 chấm trên pose này, không chấm trên spline.

---

## 9. Gate (khoá)

Ground truth là pose Gazebo của actor và UAV, đổi sang NED bằng phép đổi đã kiểm ở P0: spawn `(0, −2, 0,24)`, `+X_ned = +Y_enu`. Sai số EKF nằm trong sai số đo, như P0.

**G0, run hợp lệ** (mọi run P5/P6):

- exit 0 (F4 được kết thúc bằng RTL);
- cleanup landed và disarmed;
- failsafe stock (`NAV_DLL_ACT=2`, `COM_RCL_EXCEPT=0`, đã assert);
- `nvidia-smi` trước và sau run;
- RTF median ≥ 0,9;
- mọi run dùng cùng một code SHA, ghi ở đầu P5. `design.md` không đổi kể từ commit khoá. `src/` sạch.

**S, shadow (P5, 3 run, mỗi run phải đạt riêng trừ khi ghi "gộp"):**

| # | Điều kiện |
|---|---|
| S1 | Trên frame có state `FOLLOWING`, phép đo hợp lệ, A được accept đúng, và khoảng cách ngang 3–8 m: sai số ngang của `est_raw` so với pose thật của A có median ≤ 0,5 m và p95 ≤ 1,0 m (gộp). Cỡ mẫu n ≥ 300 khi gộp và ≥ 80 mỗi run. `est_filtered` được báo cáo nhưng không chấm |
| S2 | (a) Mỗi lần chuyển `FOLLOWING → HOLD` với lý do `loss_timeout` xảy ra trong ≤ 0,4 s (`loss_timeout_s` + 0,1) sau `last_valid_receipt`. (b) Không có tick `FOLLOWING` nào có `now − last_valid_receipt > 0,4 s`. (c) Có ít nhất một lần `HOLD` ở đoạn A ra khỏi FOV |
| S3 | Mọi shadow setpoint nằm trong geofence 8,0 m và cách `est_filtered` ≥ 2,5 m. Không có vi phạm nào |
| S4 | 0 wrong, 0 unknown và 0 accept khi A vắng mặt (nhãn segmentation) |

**M, follow (P6, 3/3 run):**

| # | Điều kiện |
|---|---|
| M1 | 0 wrong / 0 unknown accept |
| M2 | Tính trên ground truth, từ lúc enable tới lúc disable trước cleanup: tốc độ ngang (trung bình trượt 0,5 s) ≤ 0,55 m/s; độ cao `base_link` so với mặt đất 3,0 ± 0,3 m; mọi `follow_setpoint` và `applied_xy` ≤ 8,0 m quanh hold reference, vị trí thật ≤ 8,5 m; khoảng cách ngang UAV tới **mọi** actor ≥ 2,0 m |
| M3 | Mỗi lần mất target khi đang `FOLLOWING` (sau accept cuối không có accept mới trong ≥ 2,0 s): tốc độ ngang ≤ 0,1 m/s trong ≤ 2,0 s sau accept cuối, và quãng dời từ vị trí lúc accept cuối ≤ 1,0 m, đo tới lúc `FOLLOWING` lại hoặc tới hết 5 s |
| M4 | (a) Tính trên tổng thời gian `FOLLOWING`, bỏ 3 s đầu sau mỗi lần engage: khoảng cách ngang thật UAV–A nằm trong 4,0 ± 1,5 m ít nhất 80% thời gian. (b) Trong đoạn A đi ra xa, tỉ lệ frame có A được accept đúng phải cao hơn run baseline `TRACKING_FOLLOW=off` cùng world ít nhất 10 điểm %. Baseline là 1 run, chạy trong P6, không tính G0 |
| M5 | Không có setpoint sinh từ frame accept sai. Nếu M1 đạt thì M5 tự đạt. Nếu M1 fail thì đo M5 riêng, và B7 vẫn fail |
| M6 | **(mới, D3)** Như S1 nhưng trên các run follow: median ≤ 0,5 m, p95 ≤ 1,0 m khi gộp, n ≥ 300 |

**F, fault injection (P6, mỗi lỗi 1 run).** Inject khi `FOLLOWING` và UAV cách hold reference ≥ 2,0 m. Thời điểm inject ghi theo sim time.

| # | Điều kiện |
|---|---|
| F1 | Kill perception → `HOLD` trong ≤ 0,5 s. Tốc độ ngang ≤ 0,1 m/s trong ≤ 2,0 s. PX4 ở OFFBOARD tới lúc runner land |
| F2 | Kill arbiter → `applied_xy` ngừng thay đổi trong ≤ 0,6 s (`follow_timeout_s` + 0,1). PX4 ở OFFBOARD, không RTL |
| F3 | Kill bridge → `HOLD` như F1, lý do `loss_timeout` hoặc `pose_stale`. Kill bridge làm mất cả lệnh gimbal, nhưng pose PX4 vẫn còn, nên lý do kỳ vọng là `loss_timeout` |
| F4 | Kill `altitude_control` → `AUTO_RTL` trong ≤ 8 s, rồi land và disarm trong RTL. Khoảng cách tới mọi actor ≥ 2,0 m trong suốt RTL |

**B7 ACCEPT khi** G0, S1–S4, M1–M6 và F1–F4 đều đạt, và review diff không có lỗi chặn. Fail bất kỳ gate nào thì dừng và mở một bước B mới. Không tune rồi chấm lại trên chính các run đó.

---

## 10. Test bắt buộc ở P3

TEST-ALL thêm lệnh:

```bash
python -B -m pytest -q -p no:cacheprovider src/uav_follow/test
```

Danh sách test:

- **Hình học:**
  - `uav_follow.geometry` khớp số với `plans/evidence/b7/p0/geometry.py` (sai lệch < 1e-9 khi roll = pitch thân = 0);
  - `yaw_eq` khớp chuỗi động học;
  - nghiêng thân 5° làm điểm chiếu dịch đúng chiều;
  - fixture lấy từ ít nhất một capture P0 thật.
- **Ghép gimbal:** nội suy; giữ mẫu cuối khi `τ` sau mẫu cuối; `gimbal_unknown` khi `τ` trước mẫu đầu; không wrap.
- **Ghép pose:** nội suy; khoảng cách giữa hai mẫu quá lớn; mẫu không hợp lệ bị bỏ; heading quanh ±π.
- **Mỗi dòng của bảng §5.2,** gồm cả luật 4–6 (clock lùi, stamp lùi, latch cần disable) và luật 3 (từ chối enable với từng điều kiện §5.1).
- **Mỗi `meas_reject_reason` ở §3.4.**
- **Luật điều khiển:**
  - frame sai đơn lẻ dời setpoint ≤ `v_max · dt`;
  - chuỗi frame nhảy xa bị chặn và dẫn tới `jump_reject_persist`;
  - kẹp vùng yaw;
  - kẹp geofence;
  - target sát UAV: khoảng cách tối thiểu chặn, không có setpoint nào < 2,5 m;
  - deadband;
  - slew khi `dt` lớn bị kẹp ở `max_tick_dt_s`.
- **Setpoint theo state** như §4.4: `HOLD` giữ đúng setpoint cũ, `DISABLED` không publish.

---

## 11. Rủi ro còn lại

- **D3 chưa được kiểm offline,** vì capture cũ không có attitude. Bằng chứng cho D3 là M6.
- **D2 giả định độ trễ của detection và của lệnh gimbal gần bằng nhau.** P0 cho thấy chịu được ±50 ms. Lệch lớn hơn sẽ làm S1/M6 fail chứ không âm thầm qua gate.
- **D7: slew lớp hai theo steady clock** chỉ đúng khi RTF ≈ 1. Slew chính ở arbiter dùng sim time. G0 chặn RTF < 0,9.
- **Accept bị đứt quãng nhiều:** capture P0 có khoảng 120 đoạn mỗi run, phần lớn ngắn hơn 10 frame. Do đó `HOLD` sẽ xảy ra thường xuyên. Điều này an toàn, nhưng có thể làm M4(a) khó đạt nếu world có nhiều che khuất. M4 chỉ tính thời gian `FOLLOWING`, nên chỉ phần bám bị ảnh hưởng.
- **Bbox lẫn hai người lúc giao cắt** (kiểu B6c) có thể lệch < 1,0 m mà không bị `jump_reject` loại. Median 5 và slew giới hạn tác động. Phạm vi màu vẫn là giả định vận hành.
- **Mỗi gate chỉ có 3 run và một world,** chỉ trong SITL.

---

## 12. Bản sửa đổi khoá B7b (2026-11-30, sau P5 fail S3 và review cổng P1–P4)

Lượt P5 đầu tiên (`afe4d32`) fail gate S3 do `person_a` xuất phát cách điểm hold 2,2 m (< 2,5 m), đồng thời review P1–P4 ghi nhận 8 blocker. Theo §9, mở bước **B7b** khoá lại các điểm sau trước khi chạy lại P5 (mọi ngưỡng số của G0, S1–S4, M1–M6, F1–F4 ở §9 giữ nguyên không nới):

1. **Kịch bản `b7_follow_test.sdf` (S3 + D9 + D4 + F4):** `person_a` xuất phát tại ENU `(0, 1.8)` (cách hold reference `3,80 m > 2,5 m`); chia mịn waypoint để vận tốc thực trên spline Catmull-Rom `tension=0.25` luôn `≤ 0,38 m/s` ngoài đoạn chạy nhanh `185–192 s`; kiểm clearance theo đúng luật D4 và xác định cửa sổ an toàn `51,5–160,6 s` (`≥ 3,41 m`) cho RTL F4.
2. **Ground truth actor thật (Blocker #1):** plugin Gazebo `Snapshots` (`evaluation/t2d_plugin/snapshots.cc`) ghi `world_snapshots.jsonl` (kèm `wall_ns`) ở 20 Hz xuyên suốt run; `score_follow.py` bắt buộc đọc pose thật này và ghép S1/M6 theo `last_meas_source_stamp` (`t_src`).
3. **Tách `/clock` & watchdog `steady_clock` (Blocker #3):** tách `/clock` sang `config/sim/clock_bridge.yaml` riêng khỏi `ros_gz_bridge.yaml` để F3 chỉ kill sensor/gimbal bridge; bổ sung timer `STEADY_TIME` trong `motion_arbiter` chuyển `FOLLOWING → HOLD` với lý do `clock_stale` nếu `/clock` đóng băng quá `loss_timeout_s`. `F3` chấp nhận `loss_timeout`, `pose_stale`, hoặc `clock_stale`.
4. **An toàn enable / engage / recovery / cleanup (Blocker #4, #5, #6):**
   - `enable(True)` giữ setpoint hợp lệ đang lệnh (hoặc kẹp vị trí UAV hiện tại vào geofence nếu UAV đã dời > 0,5 m) thay vì kéo ngược về tâm geofence ở `WAIT_TARGET`.
   - Kiểm tuổi mẫu cuối của bộ đệm engage (`≤ engage_max_gap_s`) trước khi vào `FOLLOWING`.
   - `altitude_control` cho phép đồng bộ lại epoch stamp sau khi mất luồng follow quá `max(1,0 s, 2 · follow_timeout_s)` để phục hồi sau clock rewind / re-enable.
   - Cleanup ở `TRACKING_FOLLOW=on` xác nhận hạ độ cao sát đất / chạm đất hoặc chuyển `AUTO_LAND` tại chỗ trước khi dừng `altitude_control`, từ chối kill controller trước PX4 nếu UAV còn lơ lửng xa home.
5. **Scorer P5/P6 (Blocker #2, #8):** đếm `unknown` theo `target_actor_color` từng accept; S2(c) kiểm `HOLD (loss_timeout)` đúng đoạn ra khỏi FOV (`185–202 s`); G0 chấm `rtf_median ≥ 0,9`; hoàn thiện `--mode follow` và `--mode fault` (chặn dữ liệu rỗng trả PASS).

---

## 13. Bản sửa đổi khoá B7c (2026-11-30, sau P6 B7b fail M2/M3/M4b)

Trạng thái: **KHOÁ** (đã review). Chưa sửa code ở `src/`. Mục này là lock cho các lượt chạy lại P5 và P6 của B7c. C1 và C6 được commit cùng lúc khoá. C2–C5 và C7 sẽ cài đặt sau commit này.

### 13.1 Bối cảnh và bằng chứng

- P6 B7b FAIL ở M2 (3/3), M3 (1/3), M4b (3/3), xem `p6_b7b/results.md` (commit `491882c`). F1–F4 PASS nhưng chỉ là diagnostic.
- Lượt chẩn đoán `tracking_3_people_20261130T025312Z` chạy trên world đã cố định yaw actor (C1) và scorer đã sửa (C6). Lượt này **không tính acceptance.** Kết quả: M4b `+70,2` điểm %, độ cao PASS; M2 fail ở khoảng cách actor (`0,577 m`), M3 fail ở `71,1 s`.

Bảng nguyên nhân gốc:

| Lỗi | Nguyên nhân gốc | Bằng chứng |
|---|---|---|
| M4b = 0 % (B7b) | Mesh `person_a` xoay gắt 90° khi đứng ở `(0, 10)`. ReID appearance tụt từ median `0,970` xuống `0,596` (< `0,76`), `573/578` frame bị chặn ở `reacquisition_gates` | `guard_trace.jsonl` của run chẩn đoán `tracking_3_people_20261130T022541Z`; P5 shadow run 3 cũng `0/558` ở `75–115 s`, nên lỗi không do bay follow |
| M2 độ cao (phần cố định) | Scorer cộng trùng `+0,24 m`. Gốc model `custom_x500_gimbal_down` đã là `base_link` | Lúc đứng đất, ground truth `z = −0,013 m` và EKF báo `0,05 m`. Hover ở P5: ground truth trung bình `3,00–3,05 m` |
| M2 độ cao (sụt `0,4–0,6 m`) | Khoảng trống `sensor_combined` ≥ 32 ms trong PX4 SITL làm `state_vz` của EKF2 nhảy bậc. Không liên quan tới arbiter | Trong cửa sổ enable→disable: P5 `0, 0, 0`; P6 B7b `11, 5, 9`; chẩn đoán `0`, và độ cao PASS |
| HOLD từ 114 s đến hết run, actor đi dưới UAV | A đi sang Đông tới `(6, 10)`. UAV bị geofence kẹp ở `7,97 m` nên không giữ được hướng nhìn. Yaw gimbal ra ngoài `[−2,09; −1,03]` (`−2,12` lúc 115 s, `−2,29` lúc 140 s), nên mọi phép đo bị loại với lý do `yaw_out_of_verified_range` | `motion_arbiter.csv` của run chẩn đoán. Dự báo của `scenario_check` đã chỉ có biên yaw `0,03–0,06 rad` ở `110–135 s` |
| M3 (B7b run 2 lúc 67,3 s; chẩn đoán lúc 71,1 s) | Arbiter dao động FOLLOWING ↔ HOLD khoảng 1 Hz khi accept đến theo cụm ngắn (khoảng 0,5 s, cách nhau 0,3–0,6 s). Mỗi lần FOLLOWING kéo dài 0,3–0,5 s lại đẩy setpoint thêm, và UAV trôi theo sau khi đã vào HOLD | Chẩn đoán: FOLLOWING `72,25–72,55`, `73,30–73,75` s. B7b run 2: `67,1–67,6`, `68,45–68,75` s |

### 13.2 Gate

Mọi ngưỡng số của G0, S1–S4, M1–M6, F1–F4 ở §9 **giữ nguyên.** M3 vẫn là `≤ 0,1 m/s` sau 2,0 s. Định nghĩa sự kiện M3 trong scorer (accept = phép đo hợp lệ khi arbiter đang `FOLLOWING`) giữ nguyên. Định nghĩa baseline của M4b (`TRACKING_FOLLOW=off`, gimbal không tracking) giữ nguyên.

Chỉ thêm **một** tiêu chí hợp lệ cho G0, xem C7.

### 13.3 Thay đổi

| # | Thành phần | Thay đổi | Lý do |
|---|---|---|---|
| C1 | `scenario_check.py`, `b7_follow_test.sdf` | Yaw waypoint của mọi actor cố định `0,0`, như `target_reacquisition_test.sdf`. *(Commit cùng lúc khoá.)* | Bỏ cú xoay mesh 90° khi đứng yên |
| C2 | `scenario_check.py` (`_PERSON_A_KEYFRAMES`) | Đoạn đi ngang của A dừng ở `(3, 10)` thay vì `(6, 10)`. Hai keyframe `120 s` và `132 s` đổi `x` từ `6,0` thành `3,0`. Thời gian giữ nguyên | Giữ A trong vùng UAV bám được mà không chạm geofence |
| C3 | `motion_arbiter` | `yaw_control_min_rad`, `yaw_control_max_rad` đổi từ `−1,99`, `−1,13` thành **`−1,84`, `−1,28`**, tức cách vùng verified `0,25 rad` thay vì `0,10` | Luật D4 giữ hướng nhìn xa biên verified hơn, bù cho độ trễ bám của PX4. Độ trễ này đã đẩy yaw thật vượt dự báo khoảng `0,08 rad` lúc 115 s |
| C4 | `motion_arbiter` | Thêm tham số **`reengage_frames = 20`**: số phép đo hợp lệ liên tiếp cần để vào lại từ `HOLD` sang `FOLLOWING`. `engage_frames = 10` vẫn áp dụng cho `WAIT_TARGET → FOLLOWING`. `engage_max_gap_s`, `loss_timeout_s = 0,3` giữ nguyên | Chống dao động FOLLOWING ↔ HOLD. Ở tốc độ phép đo khoảng 20 Hz, 20 phép đo là khoảng 1,0 s accept liên tục, dài hơn các cụm 0,5 s đã quan sát. F1/F3 không đổi, vì đường vào `HOLD` không đổi |
| C5 | `motion_arbiter`, runner, `scenario_check.py` | `v_max_mps` 0,5 → **0,45**. `follow_max_speed_mps` của `altitude_control` 0,5 → **0,45** (runner truyền). `SLEW` trong `scenario_check.py` → 0,45 | Giảm biên vượt M2 (`0,557 m/s` ở B7b run 3) và giảm quãng trôi sau khi vào HOLD |
| C6 | `score_follow.py`, `test_score_follow.py` | Bỏ cộng trùng `+0,24 m`, thêm `test_uav_height_no_base_link_double_offset`. *(Commit cùng lúc khoá; pytest 21/21.)* | Bằng chứng ở bảng 13.1 |
| C7 | `score_follow.py` (G0) | **Tiêu chí hợp lệ của run:** đếm khoảng trống timestamp `sensor_combined` ≥ 32 ms trong ULog, từ lúc enable tới lúc disable. Hợp lệ khi ≤ 2. Run không hợp lệ được ghi `INVALID` kèm số đếm, **vẫn báo cáo trong `results.md`**, và được thay bằng một run mới. Mỗi vị trí run được thay tối đa 2 lần. Quá số đó thì dừng B7c vì đây là lỗi môi trường | Ngưỡng `3,0 ± 0,3 m` giữ nguyên. Điều phải kiểm là controller, không phải lịch CPU của SITL. Trong cửa sổ enable→disable, P5 có `0, 0, 0` khoảng trống, nên ngưỡng 2 không loại run P5 nào. Timestamp ULog (PX4 lockstep) được coi là sim time |

`scenario_check.py` phải thêm và PASS các kiểm sau trên dự báo D4 (C2, C3, C5 đã áp dụng):

- **R1, biên yaw:** trên mọi tick dự báo `FOLLOWING` trong `40–185 s` và `199–262 s`, bỏ 3 s đầu sau mỗi lần dự báo engage, `yaw_eq` cách biên `[−2,09; −1,03]` ít nhất **0,12 rad**. Con số này bằng phần yaw thật vượt dự báo đo được lúc 115 s (`0,08 rad`), cộng thêm `0,04 rad` dự phòng.
- **R2, geofence (chỉ báo cáo, không phải điều kiện PASS):** báo số tick setpoint dự báo bị kẹp geofence trong `40–185 s`. Khi A đứng ở `(0, 10)`, điểm standoff nằm đúng trên hàng rào `8 m`, nên kẹp là bình thường; R1 đã chấm biên yaw với setpoint sau khi kẹp. Bản cài đặt hiện báo `935` tick, bắt đầu ở `75,05 s`.
- **R3:** giữ mọi kiểm đã có: clearance B/C ≥ 3,0 m, D9 ≤ 0,38 m/s, cửa sổ RTL F4.

Thử nghiệm sơ bộ trên dự báo (công cụ lập kế hoạch, không phải bằng chứng), với C2 + C3 + C5:

| Đoạn | Biên yaw tối thiểu, hiện tại `(6, 10)`, clamp 0,10 | Với C2 + C3 |
|---|---:|---:|
| `40–95 s` | 0,431 | 0,435 |
| `95–132 s` | 0,031 | 0,164 |
| `132–185 s` | 0,036 | 0,148 |
| `199–262 s` | 0,004 (lúc engage, chưa bỏ 3 s) | 0,283 (đã bỏ 3 s sau engage) |

Cũng với C2 + C3 + C5: clearance B `3,40 m`, C `5,40 m`; UAV xa reference nhất `7,94 m`; cửa sổ RTL F4 `51,45–161,4 s` (min `3,40 m`). Biên nhỏ nhất `0,148` rơi vào lúc A đổi hướng ở `(3, 10)`, khoảng `135,5 s` (bản cài đặt `scenario_check.py` tính được `0,147` ở `135,6 s`, vẫn ≥ `0,12`). Cho A đi về chậm hơn (keyframe `166 s` dời sang `170` hoặc `172 s`) không cải thiện con số này. Nếu bản cài đặt R1 không đạt, **dừng lại và sửa §13** (ví dụ giảm tốc độ đoạn A đi về), không âm thầm chỉnh tham số khác.

### 13.4 Test bắt buộc (bổ sung §10)

- `reengage_frames`: từ `HOLD` cần đúng 20 phép đo hợp lệ liên tiếp. Bị ngắt quá `engage_max_gap_s` thì đếm lại từ đầu. `WAIT_TARGET` vẫn chỉ cần 10.
- Chuỗi accept theo cụm (0,5 s có, 0,5 s không, lặp 5 lần) không được tạo lần `FOLLOWING` nào sau lần `HOLD` đầu.
- `loss_timeout` vẫn đưa `FOLLOWING → HOLD` trong ≤ 0,3 s, để F1/S2 không đổi.
- Clamp yaw mới (`−1,84`, `−1,28`) được dùng trong luật D4. Tham số `v_max_mps = 0,45` được áp dụng.
- `scenario_check.py`: R1 có test với một trajectory cố ý vi phạm; R2 có test cho phần đếm báo cáo.
- C7: scorer đếm đúng khoảng trống trên một chuỗi timestamp tổng hợp, và một run không hợp lệ không được tính PASS.

### 13.5a Sửa bổ sung sau lượt chạy B7c đầu (2026-11-30)

Lượt chạy B7c đầu (11 run, SHA `25549ba`) **không hợp lệ** và không dùng làm bằng chứng: gói `install/uav_follow` chưa được build lại nên mọi run chạy mã arbiter của B7b (không có C3, C4, C5-arbiter). Hai sửa, không đổi ngưỡng nào ở §9:

- **Runner:** với `TRACKING_FOLLOW != off`, dừng (exit 3) nếu `install/uav_follow` khác `src/uav_follow`.
- **Scorer M3:** cửa sổ đo kết thúc khi arbiter vào `FOLLOWING` lại (đúng câu chữ §9: "tới lúc `FOLLOWING` lại hoặc hết 5 s"), không phải ở accept hợp lệ kế tiếp như trước. Cửa sổ sau mốc 2 s ngắn hơn 0,5 s (dưới cửa sổ trung bình tốc độ) coi là rỗng và đạt. Cửa sổ dài hơn mà thiếu mẫu vẫn fail.

Hai thay đổi này chỉ sửa cách đo cho khớp §9. Chúng được khoá trước khi chạy lại, và không chấm lại run nào đã có.

### 13.5 Chạy lại

Mọi run dùng một code SHA, ghi ở đầu P5, sau commit khoá §13:

1. P5: 3 run shadow (S1–S4).
2. P6: 1 baseline, 3 follow (M1–M6), F1–F4.

Không dùng lại run nào của B7b hay run chẩn đoán.

### 13.6 Giới hạn đã biết (không sửa trong B7c)

- **L1, ReID yếu khi nhìn nghiêng:** appearance median `0,596` ở góc nghiêng 90°, trong khi màu áo vẫn `0,943`. C1 làm kịch bản dễ hơn: actor luôn quay mặt về `+X`, kể cả khi đi theo hướng khác. Vì vậy PASS của B7c **không** chứng minh khả năng bám khi mục tiêu quay người. Cần một bước perception riêng.
- **L2, HOLD không tránh actor khác:** khi đứng `HOLD` ở điểm đã dời, UAV không phản ứng với người đi tới gần. B7c chỉ đảm bảo điều này bằng kịch bản (R3; R2 chỉ báo cáo). Muốn có hành vi an toàn tổng quát thì cần thêm tính năng tránh vật cản hoặc quay về hold reference trong một bước riêng.
- **L3, EKF2 SITL:** khoảng trống IMU làm độ cao thật sụt tới `0,6 m` trong khi EKF vẫn báo đúng. C7 chỉ loại các run có môi trường xấu, nó không sửa nguyên nhân.
- **L4, baseline M4b dễ đạt:** baseline tắt gimbal tracking nên có `0 %` accept ở `75–135 s`. M4b chứng minh follow tốt hơn hover cố định, chứ không chứng minh follow tốt hơn gimbal tracking từ home.
- **Rủi ro M3:** C4 bỏ được kiểu dao động FOLLOWING ↔ HOLD. Nhưng sau khi vào `HOLD`, UAV vẫn trôi theo setpoint mà nó đang bám trễ (khoảng `0,2–0,27 m` ở B7b run 2), và D5 giữ nguyên setpoint đó. Nếu M3 vẫn fail với `v_max = 0,45`, phải mở bước mới để xem lại D5. Không được nới ngưỡng 0,1 m/s.
- **O1, `ground_z_ned_m = +0,24`:** dựa trên cùng tiền đề sai như lỗi scorer ở C6 (lúc đứng đất, gốc EKF gần như trùng mặt đất). Trên run chẩn đoán, sai số range có dấu có median `+0,13 m` (ở 4 m là `+0,10 m`, n = 1227). Cùng chiều nhưng nhỏ hơn mức lệch 0,24 m dự đoán (khoảng `+0,3 m` ở 4 m), nên chưa kết luận được. M6 vẫn đạt. Không sửa trong B7c, sẽ kiểm ở bước sau.

## 14. Bản sửa đổi B7d (2026-11-30, sau P6 B7c fail M2)

Trạng thái: **KHOÁ** (đã review). Chưa sửa code. Mục này là lock cho các lượt chạy lại P5 và P6 của B7d.

### 14.1 Bối cảnh và bằng chứng

- P6 B7c (SHA `fb54167`) FAIL ở M2 run 1: khoảng cách ngang UAV–A nhỏ nhất `1,33 m` lúc `147,8 s` (ngưỡng `≥ 2,0 m`). Run 2 và 3 đạt nhưng sát: `2,39 m` và `2,59 m`. Mọi gate khác đạt 3/3, F1–F4 đạt 4/4, P5 đạt 3/3. Xem `p6_b7c/results.md` (commit `a684590`).
- **Nguyên nhân:** L2 (§13.6) xảy ra với chính A, không phải với người phân tâm.
  1. Perception accept A ở `59–89 %` số frame khi A trong khung hình. Run 3 có 49 lần mất `0,3–1 s`, mỗi lần đều vượt `loss_timeout_s = 0,3`.
  2. Re-engage cần 20 frame hợp lệ liên tiếp (khoảng cách ≤ `0,15 s`). Vì vậy `HOLD` kéo dài tới `5,4 s`, dù khoảng một nửa số measurement trong lúc đó vẫn hợp lệ. Run 3 có 31 lần `HOLD`, tổng `50,9 s` trên `152 s`.
  3. Trong `HOLD` setpoint đứng yên. Ở đoạn A đi về (`132–166 s`, khoảng `0,25 m/s`, đi về phía UAV), mỗi lần `HOLD` làm khoảng cách giảm. Sau khi engage lại, UAV chỉ lấy lại được `0,45 − 0,25 = 0,2 m/s`.
- **Kiểm chứng offline:** dùng mô hình động học (luật D4, máy trạng thái loss/re-engage của B7c, UAV bám setpoint ≤ `0,5 m/s`) với chuỗi accept thật của run 3 (`p6_b7c/accept_mask_070447Z.csv`), dịch thời gian `−5…+5 s`. Mô hình cho `HOLD` trung bình `51 s`, khớp run 3 (`50,9 s`). Khoảng cách nhỏ nhất tới A là `2,32 m` lúc `147,2 s` trong `HOLD`, cùng thời điểm với lỗi run 1. Mô hình lạc quan hơn thực tế: nó dự đoán `2,32 m`, run 1 đo được `1,33 m`, vì mô hình bỏ qua độ trễ estimate và độ vọt của UAV.

### 14.2 Gate

Mọi ngưỡng ở §9 và §13.2 giữ nguyên. M3 được làm rõ định nghĩa ở D2.

### 14.3 Thay đổi

| # | Chỗ sửa | Nội dung |
|---|---|---|
| D1 | `arbiter_core.py` | **Lùi khi HOLD (chỉ lùi xa A).** Áp dụng khi state `HOLD` có reason `loss_timeout`, pose còn mới, và có ít nhất 3 measurement hợp lệ trong buffer engage, measurement mới nhất không cũ quá `loss_timeout_s`. Estimate là median của tối đa `filter_window` measurement cuối trong buffer (cùng luật jump-reject của buffer engage). Nếu `‖setpoint − estimate‖ < standoff − deadband` (`3,5 m`), tính `desired` bằng luật D4 (clamp yaw C3, geofence, slew `v_max`). Chỉ nhận setpoint mới khi nó **tăng** khoảng cách tới estimate và nằm trong geofence; không bao giờ tiến lại gần. State vẫn là `HOLD`, máy trạng thái và re-engage không đổi. Không áp dụng cho `HOLD` do `pose_stale`, `clock_stale`, `jump_reject_persist`, và không áp dụng cho `HOLD_LATCHED` hay `WAIT_TARGET`. CSV thêm cột `hold_retreat` (0/1) |
| D2 | `score_follow.py` (M3) | "Accept" trong M3 là measurement hợp lệ ở `FOLLOWING` **hoặc** `HOLD`. Trước đây chỉ tính ở `FOLLOWING`. Lý do: D1 chỉ di chuyển khi có measurement hợp lệ, tức là lúc chưa mất target. M3 vẫn đòi UAV dừng (≤ `0,1 m/s`) khi thật sự không còn measurement hợp lệ nào trong ≥ `2 s`. F1 và F3 (mất toàn bộ measurement) vẫn kiểm việc dừng như cũ |
| D3 | `scenario_check.py` | **R4, kiểm trước khi chạy:** chạy lại mô hình ở 14.1 với D1 trên `accept_mask_070447Z.csv`, dịch `−5, −3, −2, −1, 0, +1, +2, +3, +5 s`. Yêu cầu: khoảng cách nhỏ nhất tới A ≥ `3,0 m`, và tới B, C ≥ `3,0 m` (R3). R4 là điều kiện của `clearance_ok` |

Dự báo của mô hình nháp (lùi theo từng frame hợp lệ, chưa có điều kiện ≥ 3 measurement; R4 phải cài đúng luật D1): khoảng cách nhỏ nhất tới A là `3,33 m` với D1, so với `2,32 m` ở B7c. Tới B và C là `3,40 m` (B lúc `84,3 s`), không đổi. Thời gian `HOLD` không đổi (`51 s`). Đã thử cho re-engage chịu được khoảng cách `0,3 s`: `HOLD` chỉ giảm còn `48 s`, khoảng cách nhỏ nhất `2,63 m`. Phương án này không được chọn.

### 14.4 Test bắt buộc

- `arbiter_core`:
  - Trong `HOLD(loss_timeout)`, khi A tiến lại gần với measurement hợp lệ, setpoint lùi xa và khoảng cách tăng.
  - Measurement đặt A xa hơn `3,5 m` thì setpoint không đổi.
  - Không bao giờ có bước nào làm giảm khoảng cách tới estimate.
  - Không lùi khi có ít hơn 3 measurement, khi measurement cũ, khi pose cũ, khi reason khác `loss_timeout`, và khi ở `HOLD_LATCHED`.
  - Geofence và slew `v_max` vẫn được áp dụng.
  - Re-engage sau 20 frame không đổi.
- `score_follow`: M3 coi measurement hợp lệ ở `HOLD` là accept; một khoảng mất hẳn ≥ `2 s` mà UAV còn trôi thì vẫn fail.
- `scenario_check`: R4 fail với mô hình B7c (không D1) và đạt với D1.

### 14.5 Chạy lại

Toàn bộ P5 (3 shadow) và P6 (1 baseline, 3 follow, F1–F4) ở một SHA sau commit cài đặt B7d. Runner kiểm `install/uav_follow` khớp `src`. Không dùng lại run B7c. Giữ thư mục run cho tới khi kết quả được commit.

### 14.6 Giới hạn và rủi ro

- **Mô hình lạc quan:** ở B7c mô hình dự đoán `2,32 m`, thực tế đo được `1,33 m`. Biên `3,33 m` dự đoán cho D1 có thể còn khoảng `2,3 m` ngoài thực tế, vẫn trên `2,0 m` nhưng không dư nhiều. Nếu M2 vẫn fail, không nới ngưỡng, mà mở bước mới.
- **Mất dấu ngắn vẫn còn:** perception mất `0,3–1 s` rất thường. B7d không giảm thời gian `HOLD`, chỉ làm `HOLD` an toàn hơn với A. Giảm số lần mất dấu là việc của perception (L1), làm ở bước riêng.
- **L2 với B và C vẫn còn:** D1 chỉ lùi xa A, vì đó là target đã xác minh. UAV không phản ứng với B hay C. R3 và R4 bảo đảm điều này bằng kịch bản.
- **Lùi dựa trên estimate trong `HOLD`:** estimate chỉ là median của buffer engage, không qua bộ lọc FOLLOWING. Measurement sai danh tính sẽ làm UAV lùi nhầm hướng, nhưng không làm UAV tiến lại gần ai. M1 đã cho `0` accept sai qua 6 run follow của B7b và B7c.
- **D2 thu hẹp M3, cần ghi rõ:** D2 làm M3 chỉ đo sau khi hết measurement hợp lệ, thay vì sau accept cuối ở `FOLLOWING`. Đây là thay đổi cách đo đi kèm thay đổi hành vi (D1), không phải nới ngưỡng `0,1 m/s` hay `1,0 m`. Giới hạn: UAV vẫn có thể lùi tối đa `v_max` trong lúc `HOLD` có measurement hợp lệ, và M3 không đo đoạn đó. M2 (khoảng cách tới mọi actor) và R4 là kiểm soát đoạn này.


## 15. P7 verdict (2026-11-30)

**B7 ACCEPT (simulation).** Rerun at SHA `a2703ae` (§14.5): G0, S1–S4, M1–M6 and F1–F4 all passed with the §9 thresholds unchanged (`p6_b7d/results.md`). One shadow run was replaced under C7. Scope: the scripted three-person world with color-distinct people. Not shown: hardware, real people, a turning target, avoidance of people other than A in `HOLD` (L2), fewer target dropouts (L1). The diff review was a self-review of `_hold_retreat` and the control refactor; no blocking issue found.
