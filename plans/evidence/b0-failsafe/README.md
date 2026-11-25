# B0: review failsafe PX4 trong SITL

Ngày 2026-11-25, Claude thực hiện bước B0 trong [next-phase-roadmap-spec.md](../../next-phase-roadmap-spec.md). Bước này chỉ đọc code và log; không sửa code hay tham số PX4 nào.

Ba câu hỏi của B0:

1. Override `NAV_DLL_ACT=0` / `COM_RCL_EXCEPT=4` có cần không?
2. Nó có bị giới hạn trong SITL không?
3. Failsafe nào còn hoạt động?

## Kết luận

1. **Không có rủi ro cho phần cứng thật.** Cả hai cơ chế override chỉ có trong startup SITL posix của PX4. Repo này không có đường nào chạy trên phần cứng.
2. **Vấn đề thật lớn hơn hai dòng `export` trong `launch_simulation.sh`.** Có một file **untracked** nằm trong `../software/PX4-Autopilot` set cùng hai tham số đó, và file này áp dụng cho mọi lần boot SITL dùng airframe 4001 từ build dir chung:

   ```
   ROMFS/px4fmu_common/init.d-posix/airframes/4001_gz_x500.post
   ```

   - File tạo ngày 2026-11-16, có bản copy trong `build/px4_sitl_default/etc/`.
   - **Mọi capture `tracking_3_people_*` đã bay với failsafe nới lỏng**, kể cả run A6 `20261125T015148Z`.
   - Hai dòng `export` trong `launch_simulation.sh` hiện là thừa, vì `.post` chạy sau và ghi đè.
3. **`NAV_DLL_ACT=0` là cái thực sự cần** để runner arm được khi không có GCS. `COM_RCL_EXCEPT=4` thừa trong run headless.
4. **Failsafe còn lại quan trọng nhất cho bay tự động vẫn hoạt động:** mất offboard setpoint quá 1 s thì chuyển Position, và vì không có RC nên chuyển tiếp sang RTL. Chuỗi này chưa được thử bằng fault injection trên đường tracking.
5. **Tài liệu đang nói chưa đúng.** "Stock failsafes" chỉ đúng cho `run_live_demo.py` và `verify_sitl.py`, không đúng cho runner đánh giá. Dòng Limitations trong `PROGRESS.md` cũng chỉ nhắc tới `launch_simulation.sh`. Dòng đó đã được sửa trong bước này.

## Bằng chứng

### Giá trị mặc định và cơ chế áp tham số (PX4 v1.17.0, `d6f12ad1c4`, chỉ đọc)

| Tham số | Mặc định source | Airframe `4001_gz_x500` | Ý nghĩa |
|---|---|---|---|
| `NAV_DLL_ACT` | 0 | `set-default 2` (Return) | Hành động khi mất GCS datalink |
| `COM_RCL_EXCEPT` | 0 | — | Bitmask mode bỏ qua RC loss; bit 2 (= 4) là Offboard |
| `NAV_RCL_ACT` | 2 (Return) | — | Hành động khi mất RC/manual control |
| `COM_RC_IN_MODE` | 3 | rcS SITL `set-default 1` (chỉ MAVLink) | Nguồn manual control |
| `COM_OF_LOSS_T` | 1,0 s | — | Timeout mất offboard setpoint |
| `COM_OBL_RC_ACT` | 0 (Position) | — | Hành động khi mất offboard |
| `COM_DL_LOSS_T` | 10 s | — | Timeout mất GCS |

Thứ tự trong `ROMFS/px4fmu_common/init.d-posix/rcS`:

1. Airframe `set-default`.
2. Dòng 129–135: áp `PX4_PARAM_*` từ biến môi trường.
3. Dòng 363: `. "$autostart_file".post`.

Vì `.post` chạy sau cùng, nó ghi đè cả biến môi trường. `param set` còn **lưu bền** vào `build/px4_sitl_default/rootfs/parameters.bson`.

### Runtime

- **`parameters.bson`** (đọc bằng parser BSON 20 dòng, `python3 -I`): ghi lúc 2026-11-25 08:56 +07, tức trong run A6 `015148Z`. File chứa `NAV_DLL_ACT=0`, `COM_RCL_EXCEPT=4`, `SYS_AUTOSTART=4001`. Các tham số còn lại trong bảng không được lưu, tức đang ở mặc định.
- **ULog của run A6** (`build/px4_sitl_default/rootfs/log/2026-11-25/01_52_03.ulg`, đọc bằng [ulog_failsafe.py](ulog_failsafe.py)):
  - Tham số ban đầu: `NAV_DLL_ACT=0`, `COM_RCL_EXCEPT=4`, `COM_RC_IN_MODE=1`, `RTL_MIN_DIST=10`.
  - `gcs_connection_lost` và `manual_control_signal_lost` bật suốt run.
  - `offboard_control_signal_lost` chỉ bật lại lúc 227,0 s, cùng thời điểm runner chuyển `AUTO_LAND` khi cleanup.
- **Stock không arm được khi thiếu GCS.** `evaluation/results/runs/live_demo_20261116T125106Z_5681/px4.log:40` ghi `Preflight Fail: No connection to the GCS`. Run đó chỉ arm (`:85`) sau khi `run_live_demo.py` gửi heartbeat GCS. Điều này khớp với source:
  - `rcAndDataLinkCheck.cpp`: `gcs_connection_required = NAV_DLL_ACT > 0`.
  - `Commander.cpp:708`: `gcs_connection_lost` khởi tạo bằng `true`.
- **`px4.log` của run A6 không có dòng failsafe, RC lost hay GCS lost nào.** Lý do: không có gì kích hoạt, chứ không phải đã thử.

### Ba đường khởi động SITL trong repo

| Đường | PX4 runtime | `.post` | `PX4_PARAM_*` | GCS heartbeat | Failsafe |
|---|---|---|---|---|---|
| `simulation/run_live_demo.py` | Private copy của `etc/`, loại `.post` (`:227–230`), `-w` riêng | Bị loại; từ chối chạy nếu còn | Strip (`:232`) | Có (`:303`) | **Stock**, assert `NAV_DLL_ACT=2`, `COM_RCL_EXCEPT=0` (`:386`) |
| `evaluation/verify_sitl.py` | Như trên (`:52–55`) | Bị loại | Strip | Có (`:178`), có phase `no_gcs` | **Stock**, assert (`:291–292`) |
| `simulation/run_tracking_3_people_test.sh`: mọi capture đánh giá, gồm T2C, T2D, A6 | Build dir chung (`:266`) | **Áp dụng** | Không strip | Không | **Nới lỏng**: `NAV_DLL_ACT=0`, `COM_RCL_EXCEPT=4` |
| `launch_simulation.sh`, `launch_phase4a_review.sh` | Build dir chung | **Áp dụng** | Tự export hai tham số (`:284–285`, commit `e14981c`, không có lý do ghi lại) | Chỉ khi người dùng mở QGC | **Nới lỏng** |

## Trả lời từng câu hỏi

### 1. Có cần không?

- **`NAV_DLL_ACT=0`: cần cho hai đường dưới**, vì chúng không gửi heartbeat GCS. Với `NAV_DLL_ACT=2` của airframe, PX4 từ chối arm. Đây là lý do duy nhất tìm thấy cho override này. Live demo và verify đã giải bài này đúng cách bằng heartbeat GCS, không cần nới tham số.
- **`COM_RCL_EXCEPT=4`: không cần trong run headless.**
  - `failsafe.cpp` đặt `_manual_control_lost_at_arming` khi arm lúc không có manual control. Khi cờ này bật, RC loss bị bỏ qua cho tới khi có manual control trở lại.
  - Offboard cũng không yêu cầu manual control để arm.
  - Tham số này chỉ có tác dụng khi manual control xuất hiện rồi mất trong lúc Offboard, ví dụ joystick ảo QGC với `launch_simulation.sh`. Đúng lúc đó nó lại tắt một failsafe đáng có.

### 2. Có giới hạn trong SITL không?

**Có.** `init.d-posix` và cơ chế `PX4_PARAM_*` chỉ có trong build posix SITL. Nhưng có ba vấn đề:

- **Phụ thuộc ngầm.** Đây là một file untracked trong `../software`, không nằm trong repo và không có trong tài liệu nào. Trên một checkout PX4 sạch, `run_tracking_3_people_test.sh` sẽ không arm được, còn `launch_simulation.sh` vẫn chạy nhờ hai dòng export.
- **Lưu bền.** Xoá `.post` cũng **không** khôi phục stock cho build dir chung, vì `parameters.bson` vẫn giữ 0 và 4 cho tới khi reset tham số.
- **Không nhất quán.** Bằng chứng đánh giá (tracking) và bằng chứng demo (stock) chạy dưới hai cấu hình failsafe khác nhau.

### 3. Failsafe nào còn lại trên đường tracking?

| Sự kiện | Hành vi hiện tại | Đã kiểm runtime |
|---|---|---|
| Node control ngừng gửi offboard setpoint quá `COM_OF_LOSS_T` = 1 s | `COM_OBL_RC_ACT=0` chuyển Position. Vì không có RC, `checkModeFallback` chuyển tiếp sang `NAV_RCL_ACT=2`, tức RTL | **NOT RUN** trên đường tracking; chỉ đọc source |
| Mất GCS | Không làm gì (`NAV_DLL_ACT=0`). Trên đường tracking cũng chưa từng có GCS | — |
| Mất RC/manual control | Bị bỏ qua: không có RC lúc arm và Offboard được miễn | — |
| Pin, geofence, gió, giới hạn thời gian bay, mất ước lượng vị trí | Không bị hai tham số này ảnh hưởng. Mode Offboard cần ước lượng vị trí hợp lệ, nếu không sẽ fallback | Không kiểm trong B0 |
| Kết thúc run | Runner tự gửi `commander land`, rồi kiểm landed/disarmed (`cleanup_status.txt`) | Có, mỗi run |

## Đề xuất: A7, chưa giao, cần người dùng duyệt

Đây là thay đổi failsafe, thuộc nhóm rủi ro cao theo `AGENTS.md`, nên cần plan, review và bằng chứng runtime.

**A7: cho runner tracking chạy failsafe stock**, dùng lại đúng cơ chế đã được kiểm của `run_live_demo.py`:

1. **`simulation/run_tracking_3_people_test.sh`:**
   - Chạy PX4 từ private runtime `${OUT}/px4_runtime` (copy `etc/`, loại `4001_gz_x500.post`, `-w`).
   - Strip `PX4_PARAM_*`.
   - Gửi heartbeat GCS bằng helper Python nhỏ, dùng `pymavlink` đã có sẵn.
   - Ghi `NAV_DLL_ACT` / `COM_RCL_EXCEPT` thực tế vào `run_manifest.json`; fail nếu khác 2 / 0.
2. **`launch_simulation.sh`: giữ nguyên trong A7.** Đính chính đề xuất ban đầu: launcher này boot PX4 từ build dir chung, nơi `.post` vẫn áp `0` / `4`, nên bỏ hai dòng export không thay đổi gì. Muốn launcher tương tác chạy stock thì cần dùng private runtime như runner. Đó là một bước riêng, và chỉ làm khi người dùng cần.
3. **Tài liệu:** sau phán quyết, Claude cập nhật dòng SITL Failsafes trong `PROGRESS.md` và thêm một đoạn vào `docs/system_contract.md`.
4. **Bằng chứng runtime:**
   - Một run `TRACKING_STOP_SIM_TIME` ngắn phải arm được với stock, có param dump trong manifest, và cleanup landed.
   - Một test fault injection: kill node control khi đang hover. PX4 log phải có failsafe offboard loss rồi RTL trong khoảng vài giây.
   - Chạy thêm một run full `tracking_3_people` để thấy chỉ số perception không đổi, trong biên ±7%.
5. **Không làm trong A7:**
   - Xoá `.post` hoặc reset `parameters.bson` trong `../software`. Việc này nằm ngoài repo, nên để người dùng tự quyết.
   - Đổi các capture cũ.

**Ảnh hưởng tới kết quả đã có:** không làm mất hiệu lực các kết luận perception (B1, B3, B3.1, A6), vì trong các run đó không failsafe nào kích hoạt. Nhưng chúng phải được mô tả đúng: chạy với `NAV_DLL_ACT=0`, `COM_RCL_EXCEPT=4`.
