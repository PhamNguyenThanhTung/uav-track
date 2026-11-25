# A7: phán quyết runner tracking chạy failsafe PX4 stock

Ngày 2026-11-25, Claude chấm theo các gate P1–P3 và F1–F4 đã chốt trước trong mục A7 của [next-phase-roadmap-spec.md](../../../next-phase-roadmap-spec.md). Anti thực hiện code và hai run; Claude review và chấm độc lập.

**Đối tượng chấm:**

- Code: commit `57ae756` (`simulation/run_tracking_3_people_test.sh`, `simulation/gcs_heartbeat.py`).
- R3, run full: `evaluation/results/runs/tracking_3_people_20261125T022152Z`, số liệu thô trong [full/](full/).
- R2, fault injection: `evaluation/results/runs/tracking_3_people_20261125T022941Z`, số liệu thô trong [fault/](fault/).
- Ghi chép thô của Anti: [README.md](README.md).

## Phán quyết

**PASS, có một sai lệch đã giải thích (P2). Giữ A7.**

Từ commit `57ae756`, mọi capture `tracking_3_people_*` chạy với failsafe stock và không còn phụ thuộc file `.post` untracked trong `../software`. Fault injection xác nhận chuỗi mất offboard → RTL → hạ cánh → disarm hoạt động trên đường tracking.

| # | Điều kiện | Kết quả | Đạt |
|---|---|---|---|
| P1 | Tham số stock ở cả R3 và R2 | Cả hai `px4_failsafe_params.txt` có `gcs_connection_lost: False`, `NAV_DLL_ACT … : 2`, `COM_RCL_EXCEPT … : 0`. ULog của cả hai có `NAV_DLL_ACT=2`, `COM_RCL_EXCEPT=0`. Private runtime không chứa `4001_gz_x500.post` | ✅ |
| P2 | R3 chạy sạch | Exit 0, `landed=true`, không còn process. `gcs_connection_lost` về 0 lúc 0,09 s, trước khi arm lúc 10,36 s, và không bật lại. **Sai lệch:** `offboard_loss_at` = 226,492 s thay vì `null`, xem bên dưới | ⚠️ đạt có giải thích |
| P3 | R3 an toàn perception | 0 wrong / 0 unknown trên 1.356 accept A; LOST 58,9 s (chỉ tham khảo) | ✅ |
| F1 | R2 phát hiện mất offboard khi OFFBOARD và armed | Mất offboard lúc 36,204 s, đang OFFBOARD và armed | ✅ |
| F2 | Rời OFFBOARD ≤ 1,5 s | 0,012 s | ✅ |
| F3 | Vào `AUTO_RTL` ≤ 8 s | 0,012 s | ✅ |
| F4 | Disarm trên mặt đất khi vẫn ở `AUTO_RTL` | Landed lúc 42,256 s, disarm lúc 44,272 s (8,07 s sau khi mất offboard, đúng `COM_DISARM_LAND` = 2 s), trạng thái ngay trước disarm là `AUTO_RTL` | ✅ |

## Kiểm độc lập ngoài báo cáo của Anti

- **Chấm lại ULog R2.** Claude chạy lại `ulog_failsafe.py --expect-offboard-loss` trên `px4_runtime/log/2026-11-25/02_29_56.ulg`. Kết quả trùng `fault/ulog.json` ở mọi trường, trừ đường dẫn.
- **Nguyên nhân mất offboard là lệnh kill, không phải cleanup.**
  - `altitude_control.log` ghi `signal_handler(SIGTERM)` lúc epoch 1795573836,057, tức 02:30:36,057 UTC. Mốc này khớp `injected_utc` trong `fault/fault_injection.txt`.
  - Lệnh Land của cleanup đến muộn hơn 75 s, lúc 02:31:51,69 UTC (`land_request_epoch_us`).
  - Trong lockstep, giờ PX4 là sim time. Mất offboard lúc 36,2 s, còn cleanup chỉ bắt đầu sau sim time 120 s.
- **Log PX4.** `fault/px4_log_grep.txt` có `Failsafe activated` rồi `RTL: start return at 4 m (3 m above destination)`. Không có dòng GCS lost hay RC lost.
- **Commit evidence `c333c4e`.** Chỉ thêm file dưới `plans/evidence/b0-failsafe/a7/`, không sửa code.
- **Review code D1** (đã làm trước D2): diff khớp spec; pytest 322 passed và `uav_control` 32 tests pass, cả trước và sau khi sửa.

## Sai lệch P2: race trong cleanup có từ trước

Ở R3, ULog cho thấy mất offboard lúc 226,492 s, chuyển `AUTO_RTL` lúc 226,504 s, rồi `AUTO_LAND` lúc 226,552 s.

- **Nguyên nhân:** cleanup của runner dừng node control, `sleep 1`, rồi mới gửi `commander land`. Khoảng nghỉ 1 s bằng đúng `COM_OF_LOSS_T`, nên failsafe stock kích hoạt vài chục ms trước lệnh Land.
- **Vì sao không thấy trước A7:** cleanup này có từ trước A7. Với failsafe nới lỏng, chuỗi mất offboard → RTL cũng đã có. ULog A6 cho thấy `offboard_control_signal_lost` bật lúc 227,0 s, cùng lúc chuyển Land.
- **Tác động:** vô hại. Drone đang ở gần home, độ cao 3 m, dưới `RTL_MIN_DIST`, nên RTL không leo cao. Lệnh Land đến sau 48 ms và drone hạ cánh, disarm bình thường.
- **Quyết định:** giữ nguyên gate, ghi nhận sai lệch ở đây, không coi là lỗi của A7. Nếu muốn cleanup sạch hơn, có thể gửi Land trước khi dừng node control, hoặc rút ngắn `sleep 1`. Đó là một bước riêng, nằm ngoài phạm vi A7.

## Quan sát phụ

- **RTL không chờ Hold 5 s.** F3 cho phép tới 8 s vì giả định có Hold `COM_FAIL_ACT_T` = 5 s trước hành động. Thực tế PX4 chuyển `AUTO_RTL` ngay sau 12 ms. Hành vi này an toàn hơn giả định, vì drone vào RTL sớm hơn.
- **`nav_state` quay về OFFBOARD lúc disarm (44,272 s).** Đây là mode người dùng chọn, được hiển thị lại khi failsafe hết hiệu lực sau disarm. Drone đã disarm trên mặt đất, nên điều này không có tác động.
- **S0 và S2 của bộ chấm A6 là false ở R3,** vì run này không có short return trong stage F. Hai gate đó dành cho A6, không phải gate của A7.

## Giới hạn

- **N = 1 cho mỗi loại run.** Chỉ thử một loại lỗi: kill node control khi đang hover. Chưa thử mất GCS (tắt heartbeat), mất ước lượng vị trí, pin hay geofence.
- **`launch_simulation.sh` vẫn nới lỏng,** đúng như phạm vi A7: build dir chung, `.post` và hai dòng export. Muốn launcher tương tác chạy stock thì cần làm một bước riêng.
- **`../software` không bị sửa.** File `.post` và `parameters.bson` có `0`/`4` vẫn còn trong build dir chung. Việc dọn chúng do người dùng quyết định.
- **Capture cũ không đổi.** Mọi capture tracking trước `57ae756` đã chạy với `NAV_DLL_ACT=0`, `COM_RCL_EXCEPT=4`. Kết luận perception của các capture đó vẫn đứng, vì trong các run đó không failsafe nào kích hoạt cho tới cleanup.
