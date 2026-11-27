# Spec tổng hợp — trạng thái thật và lộ trình tiếp theo (2026-11-21)

Spec này thay cho phần "Next Steps" trong `PROGRESS.md` và nối tiếp `plans/target-continuity-sprint-spec.md`. Nó chia việc thành hai luồng:

- **Phần A — Anti làm:** các bước nhỏ, cơ học, có lệnh và kết quả mong đợi cụ thể. Anti **không** thiết kế thuật toán, không chọn ngưỡng, không ra phán quyết nghiệm thu.
- **Phần B — Claude (mình) làm:** thiết kế/thay đổi thuật toán guard, tracking, điều khiển; phân tích nhân quả; chốt gate và phán quyết. Khi cần code, mình viết diff hoặc giao Anti một bước A mới với predicate đã chốt từng dòng.

Anti làm **từng bước A một**, dừng sau mỗi bước, nộp báo cáo theo mẫu ở mục 5, chờ Claude duyệt rồi mới sang bước kế.

---

## 1. Trạng thái thật đã kiểm (2026-11-21, không dựa vào báo cáo cũ)

Branch `codex/verified-uavtrack-2026-11-17`, HEAD `c11deb1`. Working tree có **58 file chưa commit** (20 sửa, phần còn lại mới), bao gồm cả code production.

| Hạng mục | Kết quả kiểm thực tế |
|---|---|
| `colcon build` `uav_perception` + `uav_control` (thư mục tạm) | PASS |
| `colcon test` `uav_control` | PASS — 32 tests, 0 lỗi, 2 skipped |
| pytest venv `yolo26`, CUDA + ReID thật (`RUN_BOTSORT_REID_RUNTIME=1`) | PASS — 295 passed, 38 subtests |
| `colcon test` `uav_perception` | FAIL collection do Python hệ thống thiếu `ultralytics` (môi trường, đã biết từ T2C) |
| GPU RTX 4060 | Hiện khả dụng: `torch.cuda.is_available()=True`, có CUDA/TensorRT EP. Đã từng mất 2 lần (16/11, 20/11) |
| Plugin `/tmp/libt2d_snapshots.so` | **Mất sau reboot**; không có lệnh build ghi lại. Claude đã thử build bằng lệnh ở bước A3 — compile được |

### Sprint Target Continuity — phán quyết thật

| Đợt | Phán quyết | Ý nghĩa |
|---|---|---|
| T0 | PASS (local) | Baseline `tracking_3_people_20261118T014217Z`: 1.145/5.127 accepted, yaw 56/117, 0 wrong/unknown |
| T1 | FAIL (hết lượt correction) | Attribution CLI chưa đạt nghiệm thu |
| T2A | PASS | Cơ chế mất yaw đã giải thích (appearance < 0,76, `vertical_path`, pending) |
| T2B | INCONCLUSIVE | Không policy native nào cải thiện an toàn |
| T2B.2 | PASS offline | Output provisional O1: camera yaw 88/117, 0 wrong/unknown, không đổi trusted state |
| T2C | **FAIL runtime** | SITL: short return tại 179,636 s → 0 accept. Control OFF cũng fail |
| T2C-shadow | BLOCKED | Run không tái lập → không quy nhân quả được |
| T2D / T2D.1 | BLOCKED | Lệch tư thế UAV ban đầu (2,9–11 cm) vượt gate 2 cm |
| T2D.2 | BLOCKED | Thêm `hold_reference_*` vào `altitude_control`; perception chết do GPU (CUDA 101) |

**Kết luận:** guard native trên runtime **chưa cải thiện so với T0**. Ba ngày gần nhất dồn vào việc làm SITL tái lập, chưa quay lại thuật toán.

### Các điểm lệch giữa báo cáo và thực tế (phải xử lý)

1. **Patch provisional đang chạy mặc định.** `perception_node.py` (khoảng dòng 411–418) đưa bbox provisional của `camera_target()` thẳng vào gimbal, không có tham số bật/tắt, dù T2C FAIL. `src/uav_perception/README.md` mô tả nó như tính năng đã có. → bước A2.
2. **"Hover contract PASSED cả 3 run" của T2D.2 chỉ đúng với ngưỡng 5 cm** (`HOLD_TOLERANCE_XY_M=0.05` trong `evaluation/scenario_contract.py`). Sai lệch đo được 3,1/4,5/4,5 cm. Gate tái lập giữa các run là 2 cm (`plans/evidence/target-continuity/t2d/contract.md`) và chưa từng được đo ở T2D.2. 2/3 run có `contract_failure.json` ghi `readiness deadline missed`. → bước A3 + B1. Không sửa báo cáo cũ.
3. **`PROGRESS.md` dừng ở 16/11**, không có T0–T2D.2. → bước A4 (văn bản cập nhật tới A6).
4. **`launch_simulation.sh` (chưa commit) đặt `PX4_PARAM_NAV_DLL_ACT=0` và `PX4_PARAM_COM_RCL_EXCEPT=4`** — tắt failsafe mất datalink/RC trong SITL. Chưa có review. → B0 (Claude).

### Cập nhật sau A0–A3 và B1 (2026-11-22)

- **A1:** working tree đã được commit theo nhóm (local, chưa push).
- **A2:** đã xong, tham số `camera_provisional_mode` mặc định `off`.
  - Lỗi trong spec gốc: ROS 2 parse `:=off` và `:=on` thành bool YAML 1.1, làm perception crash.
  - Claude sửa ở commit `c9b2d41` (`dynamic_typing` + `normalize_provisional_mode`), đã kiểm bằng CLI ROS thật.
- **A3:** đã xong, 3 run OFF land/disarm/cleanup OK.
  - Anti vi phạm luật "tối đa 1 lần tự sửa": thử 3 lần trước khi workaround, và báo cáo chỉ nhắc 1 lần.
  - Bước A sau phải yêu cầu Anti liệt kê **mọi** lần chạy thất bại.
- **B1:** T2D.2 **FAIL** gate 2 cm / 0,01 rad (max 9,0 cm / 0,053 rad). Chi tiết ở [t2d2-rerun/verdict.md](evidence/target-continuity/t2d2-rerun/verdict.md).
  - Nguyên nhân: bias ước lượng EKF (baro/mag) khác nhau giữa các run.
  - Theo ước lượng của chính PX4, 3 run trùng nhau tới ≤ 4 mm / 3 mrad. XY truth đã đạt ≤ 2,2 cm.
  - Gate truth này không đạt được bằng thay đổi controller → **dừng hướng pairwise reproducibility**.
- **Bước tiếp:** B3 (short return), sau đó A4.
  - B2 thống kê hoãn đến khi có một thay đổi ứng viên cần đo.
  - Nhiễu accepted giữa các run OFF là ±7%.
- **B3 (2026-11-22):** đã xác định nguyên nhân. Chi tiết ở [b3/README.md](evidence/target-continuity/b3/README.md).
  - Khi LOST, reacquisition cần 3 frame sạch liên tiếp. A quay lại giữa B và C nên box bị che 20–48% (146/201 frame); một dip aux/conf duy nhất là xoá hết pending.
  - Baseline chỉ hồi short return ở 6/13 capture. Lỗi này không do provisional gây ra.
  - Đã thử offline 3 rule trên 13 capture, tất cả 0 wrong.
    - R1 (giữ pending qua dip): an toàn, nhưng lợi nhỏ.
    - R2 (cho phép crop có torso sạch khi aux ≥ 0,95): cứu được T2C nhưng có một capture mất 485 accept.
    - R2b: tệ hơn R2.
  - Nguyên nhân sâu hơn: gallery FIFO 7 phần tử làm kết quả phụ thuộc đường đi. Vì vậy gate "không stage nào giảm" trên một trace đơn không đo được rule.
  - **Chưa giao A6.** Bước kế: B3.1, thiết kế chính sách gallery, đánh giá trên bộ replay 13 capture với gate chốt trước. Bộ replay này thay B2 SITL N-run cho vòng lọc rule.
- **B3.1 (2026-11-25): PASS offline.** Chi tiết ở [b3_1/README.md](evidence/target-continuity/b3_1/README.md). Gate chốt trước ở [b3_1/gate.md](evidence/target-continuity/b3_1/gate.md).
  - Chỉ đổi gallery thì trượt G3. FIFO31 tăng accepted trên mọi capture, nhưng short return chỉ hồi 7/13 vì bị chặn bởi `clean_crop`. DIV7/DIV15 trượt G2.
  - Gallery kết hợp rule: 6 biến thể PASS, tất cả 0 wrong/unknown trên 19 capture. Quy tắc chọn ra **`FIFO31+R1+R2`**: hồi 12/13, Σ accepted +7.783, median LOST −36,1 s, non-A max 0,669 < 0,76.
  - FIFO31 gỡ được đuôi thảm hoạ của R2: `183501Z` 1.934 accept, baseline 1.244.
  - Giới hạn: đánh giá in-sample, replay open-loop, chỉ một kịch bản.
  - **Bước kế:** spec A6 đã viết (mục 3), gồm implement, test, kiểm tương đương 19 capture, một run SITL với gate S0–S4 chốt trước. Chỉ giao Anti sau khi người dùng duyệt. Sau A6, Claude chấm `a6/verdict.md`.
- **A6 (2026-11-25): PASS run SITL xác nhận.** Chi tiết ở [a6/verdict.md](evidence/target-continuity/a6/verdict.md).
  - Code commit `3f93914`; kiểm tương đương 19/19.
  - Run `20261125T015148Z`: 0 wrong/unknown, 46 accept sau short return (control 0), accepted 1.295 (control 884), LOST 63,9 s (control 97,6 s). Replay khớp runtime.
  - Giới hạn: N = 1, một kịch bản. Đây chưa phải nghiệm thu sprint.
  - **Bước kế:** A4 (`PROGRESS.md`), sau đó B5 (T3/T4).
- **B0 (2026-11-25): review failsafe xong.** Chi tiết ở [b0-failsafe/README.md](evidence/b0-failsafe/README.md).
  - Override chỉ có trong SITL, nhưng nằm ở hai nơi: hai dòng export trong `launch_simulation.sh`, và một file untracked `4001_gz_x500.post` trong `../software/PX4-Autopilot`. File này áp cho mọi capture `tracking_3_people_*`, kể cả A6, và lưu bền vào `parameters.bson`.
  - `NAV_DLL_ACT=0` cần để arm khi không có GCS; `COM_RCL_EXCEPT=4` thừa trong run headless. Failsafe mất offboard → RTL vẫn còn, nhưng chưa thử bằng fault injection.
  - Không ảnh hưởng tới kết luận perception đã có, vì không failsafe nào kích hoạt.
  - **Bước kế:** A7 (mục 3), người dùng đã duyệt 2026-11-25: runner tracking chạy stock, gửi heartbeat GCS, assert tham số, kèm fault injection. `launch_simulation.sh` giữ nguyên.
- **A7 (2026-11-25): PASS, giữ.** Phán quyết ở [a7/verdict.md](evidence/b0-failsafe/a7/verdict.md).
  - Code `57ae756` (Anti): runner tracking chạy private PX4 runtime không có `.post`, strip `PX4_PARAM_*`, gửi heartbeat GCS, assert `NAV_DLL_ACT=2`, `COM_RCL_EXCEPT=0`.
  - R3 full run: tham số stock, 0 wrong / 0 unknown. R2 fault injection: mất offboard → `AUTO_RTL` sau 12 ms → hạ cánh, disarm trong RTL; F1–F4 đạt.
  - Sai lệch P2: cleanup dừng node control 1 s trước lệnh Land, nên failsafe stock kích hoạt lúc cuối run. Vô hại, có từ trước A7.
  - **Bước kế:** B5 (T3/T4).
- **B5 (2026-11-25): chẩn đoán T3/T4 xong, không có rule mới.** Chi tiết ở [b5/README.md](evidence/target-continuity/b5/README.md).
  - Trên 2 run code A6: overlap latch giữ tối đa 0,63 s sau khi tách; 0 reference học từ B/C hoặc crop lẫn; accept sau candidate mạnh khi re-entry 0,06–0,53 s.
  - Phần mất còn lại trên frame A đã tách chủ yếu do appearance < 0,76. Tín hiệu tách được là torso cue màu áo, cùng nguồn với nhãn HSV, nên không chứng minh an toàn được trong cảnh này.
  - **Bước kế:** B6, holdout T6 (trang phục giống nhau, nhãn độc lập màu). Plan cho agent thực hiện: [b6-holdout-plan.md](b6-holdout-plan.md).
- **B6 (2026-11-27): holdout FAIL.** Chi tiết ở [b6/verdict.md](evidence/target-continuity/b6/verdict.md).
  - Cảnh 3 người mặc cùng bộ đồ xám, nhãn segmentation của simulator. Cả 3 run fail G1 và G2: 535–860 wrong accept, 224–303 accept khi A vắng. G0, G3 và G5 đạt.
  - Khoảng 96% wrong accept là continuation hoặc reassociation sau khi tracker chuyển sang distractor. Appearance và torso cue của A và B/C trùng nhau, median 0,74–0,77.
  - Baseline guard-only replay cũng sai (212–403 wrong), nên đây không phải regression của A6.
  - Theo plan, B6 không vá guard. B7 vẫn bị chặn.
  - **Bước kế:** B6b, chẩn đoán offline trên 3 run B6 về cách loại distractor khi không có cue màu. Plan cho agent thực hiện: [b6b-distractor-diagnosis-plan.md](b6b-distractor-diagnosis-plan.md).
- **B6b (2026-11-27): chẩn đoán xong, ACCEPT, có một sửa chữa ở P1.** Chi tiết ở [b6b/verdict.md](evidence/target-continuity/b6b/verdict.md).
  - Trên holdout, không tín hiệu nào tách được A với B/C: AUC cao nhất 0,63, còn ở cảnh màu khoảng 0,99. 0/16 rule đã chốt trước đạt tiêu chí. An toàn chỉ có được bằng cách đổi lấy mất continuity.
  - 34 episode nhầm: mở đầu bằng `coasting_spatial` chiếm 45% frame, `reassociation` 34%, `reacquisition` 14%, tracker swap thật chỉ 6%.
  - **Bước kế:** người dùng chọn hướng ở cấp dự án: giới hạn phạm vi vận hành, đổi ReID hay cue, người vận hành xác nhận, hoặc holdout trung gian. B7 vẫn bị chặn cho tới khi có quyết định.
- **Quyết định của người dùng (2026-11-27):** tạm giới hạn phạm vi vận hành ở cảnh target mặc khác màu với người xung quanh. Hỗ trợ trang phục giống nhau để sau. Trước đó chạy holdout trung gian B6c để đo mức khác màu cần thiết.
- **B6c (2026-11-27): không mức nào PASS theo lock.** Chi tiết ở [b6c/verdict.md](evidence/target-continuity/b6c/verdict.md).
  - `hue20`: an toàn 3/3 (0 wrong, 0 accept khi A vắng), nhưng G3 hụt exit F ở 3/3 run, trong đó 2 run exit không xảy ra.
  - `hue10`: 1 wrong, là box lẫn hai người lúc giao cắt.
  - `value` (chỉ khác độ sáng): 383 wrong.
  - Contract ghi phạm vi đã chứng minh là các áo khác nhau khoảng 110–120° hue (cảnh B5), và ghi rằng chỉ khác độ sáng là không đủ.
  - **B7 được mở trong phạm vi đó.** Phạm vi màu là giả định vận hành của B7, cùng với failsafe mất target. Hỗ trợ cảnh trang phục giống hoặc gần giống chưa có.
  - **Bước kế:** B7, `MotionArbiter`. Plan cho agent thực hiện: [b7-motion-arbiter-plan.md](b7-motion-arbiter-plan.md). Trạng thái: PLAN, chưa triển khai.
- **B7 P0 (2026-11-27): PASS.** Sai số chiếu ở 3–8 m: median 0,215 m, p95 0,487 m. Review: [b7/p0/review.md](evidence/b7/p0/review.md). **Bước kế:** P1 `design.md`.

---

## 2. Luật chung cho Anti (áp dụng mọi bước A)

- Chỉ sửa đúng file bước đó liệt kê. Không `git add -A`/`git add .`; luôn add theo đường dẫn.
- **Cấm sửa:** logic/ngưỡng trong `target_identity.py`, `tracking.py`, `botsort_adapter.py`, `gimbal_controller.py`; logic điều khiển trong `altitude_control.cpp`; hằng số trong `evaluation/scenario_contract.py`; mọi thư mục evidence/run đã tồn tại; `../software`; báo cáo lịch sử dưới `docs/simulation/` và `plans/evidence/*` có sẵn.
- Không đổi ngưỡng, gain, timeout hay gate để test pass. Test fail → dừng và báo, không "sửa cho qua".
- Mỗi bước tối đa **một lượt tự sửa**. Vẫn FAIL → dừng, ghi blocker, chờ Claude.
- Không tự chạy thêm thí nghiệm, không tự kết luận nhân quả, không ghi "PASS nghiệm thu". Anti chỉ ghi số liệu và lệnh.
- SITL fail vì GPU/CUDA → chạy `nvidia-smi` và `../software/venvs/yolo26/bin/python -c "import torch;print(torch.cuda.is_available())"`, lưu output, dừng. Không retry quá 1 lần.
- Không dùng đường dẫn tuyệt đối máy cá nhân trong source/docs.

Môi trường chuẩn cho mọi lệnh:

```bash
source ../software/venvs/yolo26/bin/activate
source /opt/ros/jazzy/setup.bash
source ../software/ros2_ws/install/setup.bash
```

Bộ test chuẩn (gọi là **TEST-ALL** ở dưới), chạy từ repo root sau khi `colcon build --packages-select uav_perception uav_control` và `source install/setup.bash`:

```bash
YOLO_AUTOINSTALL=false RUN_BOTSORT_REID_RUNTIME=1 python -B -m pytest -q -p no:cacheprovider src/uav_perception/test evaluation
colcon test --packages-select uav_control && colcon test-result --verbose
```

Mốc hiện tại: pytest **295 passed, 38 subtests**; `uav_control` **32 tests, 0 errors, 0 failures, 2 skipped**.

---

## 3. Phần A — các bước Anti làm

### A0 — Preflight (chỉ đọc)

1. `git status --short > /tmp/a0_status.txt`, `git rev-parse HEAD`.
2. `nvidia-smi --query-gpu=name,driver_version --format=csv` và kiểm `torch.cuda.is_available()`.
3. Chạy TEST-ALL.

**Xong khi:** số liệu khớp mốc ở mục 2 và GPU khả dụng. Không khớp → dừng, báo.

### A1 — Commit nguyên trạng working tree theo nhóm (không sửa code)

Mục tiêu: lưu công việc hiện có vào git trước khi đổi gì. Commit **đúng nội dung đang có**, không sửa. Thứ tự và file:

| # | Message | File |
|---|---|---|
| 1 | `docs: phase 3 metadata boundary documentation` | `README.md`, `docs/project_overview.md`, `docs/system_contract.md`, `plans/phase3-metadata-boundary-docs.md`, `plans/evidence/phase3-metadata-boundary-docs/` |
| 2 | `chore(sim): latency profiling and launcher overrides` | `launch_simulation.sh`, `simulation/run_live_demo.py`, `simulation/run_sim_phase3.sh`, `src/uav_perception/package.xml`, `evaluation/profile_perception_pipeline.py`, `evaluation/test_profile_perception_pipeline.py`, `plans/vif-camera-ai-latency.md`, `plans/gazebo-camera-lag-followup.md`, `plans/evidence/vif-camera-ai-latency/` |
| 3 | `feat(control): optional init-only hold reference parameters` | `src/uav_control/src/altitude_control.cpp`, `src/uav_control/test/test_altitude_control.cpp` |
| 4 | `feat(perception): provisional camera target candidate (T2C review candidate)` | `src/uav_perception/uav_perception/perception_node.py`, `src/uav_perception/uav_perception/target_identity.py`, `src/uav_perception/uav_perception/target_output.py`, `src/uav_perception/test/test_target_output.py`, `src/uav_perception/test/test_target_guard_pipeline.py`, `src/uav_perception/test/test_target_identity.py`, `src/uav_perception/README.md` |
| 5 | `chore(eval): target continuity T0-T2D evaluation harness` | Toàn bộ file `evaluation/*.py` còn lại chưa commit (sửa + mới, trừ `__pycache__`), `evaluation/t2d_plugin/`, `simulation/run_tracking_3_people_test.sh` |
| 6 | `docs(plans): target continuity specs and evidence T0-T2D.2` | `plans/target-continuity-sprint-spec.md`, `plans/target-continuity-t2a.md`, `plans/evidence/target-continuity/`, `plans/next-phase-roadmap-spec.md` |

Thân message commit 4 phải ghi rõ: `T2C runtime acceptance FAILED; provisional output is currently unconditional and will be gated in the next commit.`

**Xong khi:** `git status --short` chỉ còn file ignored/`__pycache__`; TEST-ALL vẫn đạt mốc. Báo danh sách hash 6 commit. Nếu file nào không thuộc nhóm nào → không commit file đó, liệt kê trong báo cáo.

### A2 — Thêm cờ `camera_provisional_mode` (mặc định `off`)

Mục tiêu: hành vi mặc định trở lại đúng phần đã nghiệm thu (gimbal chỉ dùng bbox trusted). Không đổi predicate của `camera_target()`.

**2a. `src/uav_perception/uav_perception/target_output.py`** — thêm hàm thuần, không sửa `camera_target`:

```python
PROVISIONAL_MODES = ("off", "shadow", "on")


def route_camera_output(output, mode):
    """Return the output allowed to drive the gimbal for the given mode."""
    if mode not in PROVISIONAL_MODES:
        raise ValueError(f"camera_provisional_mode must be one of {PROVISIONAL_MODES}, got {mode!r}")
    if output is not None and output.provisional and mode != "on":
        return None
    return output
```

**2b. `src/uav_perception/uav_perception/perception_node.py`**

- Cạnh các `declare_parameter` khác: `self.declare_parameter('camera_provisional_mode', 'off')`.
- Cạnh chỗ đọc `enable_gimbal_tracking`: đọc thành `self.camera_provisional_mode = str(...).lower()` và gọi `route_camera_output(None, self.camera_provisional_mode)` một lần để giá trị sai làm node lỗi ngay khi khởi động. Thêm một dòng log `Camera provisional mode: ...` cạnh log `Gimbal Tracking`.
- Import `route_camera_output` cùng dòng `camera_target`. **Giữ nguyên lời gọi `camera_target(...)` qua tên module** (eval harness monkeypatch `perception_node.camera_target`).
- Thay dòng `camera_bbox = camera_output.bbox if camera_output is not None else None` bằng:

```python
gimbal_output = route_camera_output(camera_output, self.camera_provisional_mode)
camera_bbox = gimbal_output.bbox if gimbal_output is not None else None
```

- Trong `_emit_guard_debug(...)` truyền thêm `candidate_output=camera_output` và truyền `camera_output=gimbal_output`. Trong record JSON: `camera_target` và `camera_target_kind` lấy từ `gimbal_output` (cái thực sự đi gimbal); `provisional_eligible` lấy từ `candidate_output` (`candidate_output is not None and candidate_output.provisional`); thêm field `camera_provisional_mode`.

**2c. Test**

- `src/uav_perception/test/test_target_output.py`: test tham số hoá 3 mode × 3 input (`None`, trusted, provisional) = 9 ca, cộng 1 ca mode sai → `ValueError`. Kết quả đúng: provisional chỉ đi qua ở `on`; trusted và `None` không đổi ở mọi mode.
- `src/uav_perception/test/test_target_guard_pipeline.py`: trong `_node_harness` thêm `node.camera_provisional_mode = "off"`. Trong `test_provisional_gimbal_continuation_keeps_native_output_and_timer` và `test_provisional_is_not_carried_into_empty_frame_or_watchdog` đặt `node.camera_provisional_mode = "on"` ngay sau khi tạo harness (giữ nguyên ý nghĩa cũ). Thêm một test copy của test thứ nhất với mode `"off"`, assert `gimbal_controller.calls == 1` sau frame thứ hai, các assert native còn lại giữ nguyên.
- `evaluation/test_shadow_gimbal.py`: không cần sửa nếu vẫn pass. Nếu fail → dừng, báo.

**2d. Runner**

- `simulation/run_tracking_3_people_test.sh`: trong lệnh `start perception ...` thêm `-p camera_provisional_mode:=${TRACKING_CAMERA_PROVISIONAL:-off}`.
- `evaluation/run_matched_provisional.py`: trong `env.update(...)` thêm `TRACKING_CAMERA_PROVISIONAL=("on" if switch == "ON" else "off")`.
- Không sửa runner T2D/T2D.1/T2D.2 (chúng chạy OFF, mặc định `off` là đúng).

**2e. Docs (current source of truth)**

- `src/uav_perception/README.md`, mục "Provisional camera continuation": thêm câu đầu tiên "Disabled by default (`camera_provisional_mode:=off`). `shadow` records candidates without driving the gimbal; `on` routes them to the gimbal. T2C runtime acceptance failed; `on` is for evaluation only."
- `docs/system_contract.md`, gần dòng mô tả `enable_gimbal_tracking=false`: thêm một bullet về `camera_provisional_mode` với cùng nội dung.

**Xong khi:** TEST-ALL pass (pytest = 295 + số test mới, 0 fail); `git diff --check` sạch; `bash -n simulation/run_tracking_3_people_test.sh` OK. Commit `feat(perception): gate provisional camera output behind camera_provisional_mode (default off)`. Runtime evidence của thay đổi này lấy ở A3.

### A3 — Build lại plugin + chạy lại T2D.2 OFF×3

1. Build plugin (lệnh Claude đã thử compile được):

```bash
g++ -std=c++17 -shared -fPIC -O2 evaluation/t2d_plugin/snapshots.cc -o /tmp/libt2d_snapshots.so $(pkg-config --cflags --libs gz-sim8 gz-plugin2)
```

   Ghi lệnh này vào `evaluation/t2d_plugin/README.md` (file mới, 5–10 dòng: plugin dùng làm gì, lệnh build, runner nào đọc `/tmp/libt2d_snapshots.so`). Commit riêng `docs(eval): document T2D snapshot plugin build`.
2. Preflight GPU như A0. Không có GPU → dừng.
3. Chạy (khoảng 3 × 4 phút sim; chạy nền và theo dõi log):

```bash
python evaluation/run_t2d2_off.py --evidence plans/evidence/target-continuity/t2d2-rerun
```

4. Chạy analyzer có sẵn, output vào thư mục con mới:

```bash
python evaluation/analyze_t2d1.py --evidence plans/evidence/target-continuity/t2d2-rerun --output plans/evidence/target-continuity/t2d2-rerun/analysis
```

5. Tạo `plans/evidence/target-continuity/t2d2-rerun/README.md` gồm: lệnh, exit code, đường dẫn 3 run, `nvidia-smi` trước/sau, và **bảng số thô** cho mỗi run: `hover_ready.json` (sim_time, xy_err, yaw_err), có `contract_failure.json` không (nội dung), có dòng `FATAL` trong `perception.log` không, số dòng `guard_trace.jsonl`, `cleanup_status.txt`, và giá trị khác biệt cặp vị trí/góc UAV tại sim 39 s lấy từ output analyzer. **Không ghi phán quyết**. Ghi rõ "diagnosis.md trong `analysis/` do script sinh (nhãn verdict của script ghi `T2D.1 ...` vì analyzer viết cho T2D.1), chưa phải phán quyết". Không sửa analyzer.

**Xong khi:** 3 run kết thúc với landed/disarm/cleanup OK (hoặc dừng đúng luật GPU), README có đủ bảng. Commit evidence nhẹ (bỏ file > 1 MB, ghi tên và kích thước trong README). Dừng, chờ B1.

### A4 — Cập nhật `PROGRESS.md` (văn bản Claude chốt, cập nhật 2026-11-25 sau A6)

Anti chỉ chép nguyên văn các khối dưới đây vào `PROGRESS.md`. Không viết lại câu chữ, không thêm số liệu. Các khối viết bằng tiếng Anh cho khớp với phần còn lại của file.

**4a.** Chèn khối sau ngay dưới dòng `## Dated Verified Milestones` và dòng trống sau nó, **trước** mục `### 2026-11-16: ...` (mốc mới nhất đặt lên đầu):

```markdown
### 2026-11-18 → 2026-11-25: Target Continuity T0–A6
- Baseline T0 (`tracking_3_people_20261118T014217Z`): 1,145 accepted target frames, 0 wrong/unknown. Provisional camera continuation (T2B.2/T2C) passed offline but **failed at runtime** (short return at 179.6 s: 0 accepts); it is disabled by default (`camera_provisional_mode:=off`).
- T2D.2 reproducibility (B1): **FAIL** against the 2 cm / 0.01 rad pose gate (max 9.0 cm / 0.053 rad), caused by per-run EKF baro/mag bias; PX4's own estimates agree to ≤ 4 mm / 3 mrad. Pairwise-run reproducibility was dropped. See the [T2D.2 verdict](plans/evidence/target-continuity/t2d2-rerun/verdict.md).
- Short-return root cause (B3): while `LOST`, reacquisition required three clean crops; person A returned between B and C (box 20–48% overlapped) and one auxiliary-cue dip cleared pending evidence. Baseline recovered the short return in 6/13 captures. See [B3](plans/evidence/target-continuity/b3/README.md).
- Offline gallery/rule evaluation (B3.1) on 13 captures against a predeclared gate selected `FIFO31+R1+R2`: 12/13 short returns recovered, 0 wrong/unknown on 19 captures. See [B3.1](plans/evidence/target-continuity/b3_1/README.md).
- Implemented (A6, commit `3f93914`): anchor plus 31 FIFO references, occlusion-tolerant `LOST` reacquisition (untruncated, unambiguous crop with torso-cue similarity ≥ 0.95), and weak frames of the pending track held without counting. Replay of 19 captures matched the offline variant exactly; test suite **322 passed, 38 subtests**; `uav_control` 32 tests, 0 failures, 2 skipped.
- One SITL confirmation run (`tracking_3_people_20261125T015148Z`) against the matched OFF control: 46 short-return accepts (control 0), 1,295 vs 884 accepted, `LOST` 63.9 s vs 97.6 s, 0 wrong/unknown; replay matched runtime exactly. See the [A6 verdict](plans/evidence/target-continuity/a6/verdict.md). This is N = 1 in one scenario, not sprint acceptance.
```

**4b.** Trong `## Current Limitations`, thay nguyên bullet bắt đầu bằng `- **Tracking Continuity**:` bằng khối sau. Giữ nguyên bullet `- **Decoupled Flight Authority**: ...` ở sau khối.

```markdown
- **Tracking Continuity**: Short-return reacquisition is confirmed in one SITL run only (N = 1, one scenario, HSV costume labels). Crossing/occlusion (T3) and re-entry (T4) are not yet measured with the larger gallery, which increases the false-match surface.
- **Provisional Camera Output**: Disabled by default (`camera_provisional_mode:=off`); `on` is evaluation-only after the T2C runtime failure.
- **SITL Reproducibility**: SITL does not reproduce pose truth below 2 cm across runs because of per-run EKF bias (B1: max 9.0 cm / 0.053 rad; XY ≤ 2.2 cm). Compare runs statistically, not pairwise.
- **GPU Stability**: The RTX 4060 has dropped off the driver twice during runs (2026-11-16, 2026-11-20); record `nvidia-smi` before and after each SITL run.
- **SITL Failsafes**: `simulation/run_tracking_3_people_test.sh` (all tracking evaluation captures) and `launch_simulation.sh` boot PX4 from the shared build directory, where an untracked local `4001_gz_x500.post` in the PX4 tree sets `NAV_DLL_ACT=0` and `COM_RCL_EXCEPT=4`; `launch_simulation.sh` also exports the same values. Datalink-loss action is disabled and RC loss is ignored in Offboard; offboard-setpoint loss (1 s) still falls back to RTL, but this is not runtime-tested on the tracking path. Only `run_live_demo.py` and `verify_sitl.py` run stock failsafes (private PX4 runtime, GCS heartbeat, asserted values). Review: [B0](plans/evidence/b0-failsafe/README.md); proposed fix A7 is not implemented.
```

**4c.** Thay toàn bộ nội dung dưới `## Next Steps` (danh sách 1–3) bằng khối sau. Mục 1 cũ (camera viewing check) được giữ lại, vì roadmap không có mục này.

```markdown
1. **Camera Viewing Check**: In the simulator, compare `/custom_x500/camera/image_raw` with `/yolo/annotated_image` in `rqt_image_view` under the same scene. Record whether the raw stream or only the annotated stream appears delayed before changing the pipeline.
2. **Roadmap**: Tracking continuity, SITL failsafe review, and chassis following are ordered in the [next-phase roadmap spec](plans/next-phase-roadmap-spec.md) (next: B5 crossing/occlusion and re-entry; A7 stock SITL failsafes). `MotionArbiter` remains blocked until continuity acceptance.
```

**Xong khi:**

- `git diff --stat` chỉ chạm `PROGRESS.md`.
- Cả 5 link tương đối trong khối 4a và 4c đều trỏ tới file tồn tại. Kiểm bằng:

  ```bash
  grep -o '](plans/[^)]*)' PROGRESS.md | tr -d '()]' | xargs -I{} test -f {}
  ```

  Exit code phải là 0.
- `git diff --check` sạch.

Commit `docs: record target continuity T0-A6 status`. Không cần chạy TEST-ALL, vì A4 chỉ sửa docs.

### A6 — Implement `FIFO31+R1+R2` vào guard, kiểm tương đương, chạy 1 run SITL xác nhận

Mục tiêu: đưa biến thể đã PASS gate offline ở B3.1 ([b3_1/README.md](evidence/target-continuity/b3_1/README.md)) vào production, **đúng từng ký tự logic đã replay**. A6 không thiết kế gì mới.

**Ngoại lệ luật mục 2.** A6 là bước duy nhất được sửa logic trong `target_identity.py`, và chỉ được sửa đúng các khối dưới đây. Không đổi ngưỡng nào khác. Không sửa `perception_node.py`, `tracking.py`, `botsort_adapter.py` hay `gimbal_controller.py`.

Claude đã thử trước toàn bộ diff này trên một bản export của HEAD `d533a95`:

- Replay 19/19 capture khớp tuyệt đối với `FIFO31+R1+R2` ([b3_1/a6_pretrial_equivalence.jsonl](evidence/target-continuity/b3_1/a6_pretrial_equivalence.jsonl)).
- pytest chỉ có 1 lỗi môi trường: entry point chưa được `colcon install` trong bản export.
- Đúng 1 test cũ đổi kết quả. Test đó được thay ở 6c.

**6a. Trước khi sửa**

1. Chạy A0: GPU và TEST-ALL. **Phải `colcon build` trước**, vì `install/` hiện đang cũ hơn commit `c9b2d41` và pytest sẽ lỗi import `normalize_provisional_mode`.
2. Ghi số passed làm mốc `N0`.

**6b. `src/uav_perception/uav_perception/target_identity.py`.** Có 6 chỗ sửa. Mỗi khối "cũ" xuất hiện đúng 1 lần trong file.

1. Trong `__init__`: `max_appearance_references: int = 8,` → `max_appearance_references: int = 32,`. Giá trị 32 gồm 31 reference cộng anchor.
   - Đổi **default của class**, không truyền tham số từ node. Snapshot replay (`load_manager`) dựng manager bằng default, nên đổi default thì replay của capture mới vẫn khớp runtime.
2. Thêm tham số ngay sau `reacquisition_min_auxiliary_similarity: float = 0.90,`:

   ```python
           reacquisition_occluded_min_auxiliary_similarity: float = 0.95,
   ```

   Thêm dòng gán ngay sau dòng gán `self.reacquisition_min_auxiliary_similarity = ...`:

   ```python
           self.reacquisition_occluded_min_auxiliary_similarity = float(reacquisition_occluded_min_auxiliary_similarity)
   ```

3. **R2.** Trong `_evaluate_reacquisition`, thay dòng đầu của list `eligible`:

   ```python
   # cũ
           eligible = [c for c in candidates if c.clean_crop and not c.ambiguous_crop
   # mới
           eligible = [c for c in candidates if (c.clean_crop or self._occluded_reacquisition_crop(c))
                     and not c.ambiguous_crop
   ```

   Các dòng còn lại của list giữ nguyên.
4. Đổi lời gọi `self._hold_reacquisition_evidence(candidates, now, minimum)` thành `self._hold_reacquisition_evidence(candidates, now)`.
5. Thêm method ngay trước `def _hold_reacquisition_evidence`, rồi đổi chữ ký của hàm đó (bỏ `minimum_appearance`):

   ```python
       def _occluded_reacquisition_crop(self, candidate: _Candidate) -> bool:
           """Allow a partly overlapped, untruncated crop while LOST on a strong torso cue."""
           return (not candidate.truncated_crop and self._auxiliary_anchor is not None
                   and candidate.auxiliary_similarity >= self.reacquisition_occluded_min_auxiliary_similarity)

       def _hold_reacquisition_evidence(self, candidates: Sequence[_Candidate], now: float) -> bool:
   ```

6. **R1.** Trong `_hold_reacquisition_evidence`, thay docstring và khối kiểm candidate:

   ```python
   # docstring mới
           """Retain pending positives across uncounted frames of the same fresh track for a bounded time.

           Low-confidence, weak-cue, or overlapped frames of the pending track never count as positive
           evidence, teach references, or emit a target bbox. Competing matches reset above.
           """
   # cũ (7 dòng)
           if candidate is None or candidate.feature is None or candidate.confidence < self.reacquisition_min_confidence:
               return False
           if self._auxiliary_anchor is not None:
               if candidate.auxiliary_similarity < self.reacquisition_min_auxiliary_similarity:
                   return False
           elif candidate.appearance < minimum_appearance:
               return False
   # mới
           if candidate is None or candidate.feature is None:
               return False
   ```

   Giữ nguyên phần còn lại của hàm (kiểm timeout, `dt`, `step`).

**6c. Test.** Đây là code đã chạy thử, chép nguyên văn.

`src/uav_perception/test/test_target_reacquisition.py`:

- **Xoá** `test_counterevidence_resets_positive_sequence_and_bad_frames_never_count`. Test này khẳng định hành vi cũ, tức một dip aux xoá pending, và R1 cố ý bỏ hành vi đó.
- Thêm vào cùng vị trí:

```python
def test_aux_or_confidence_dip_holds_pending_without_counting():
    manager = lost()
    strong = observation(tid='new')
    manager.update([strong],12.1)
    for now in (12.2,12.3):
        assert manager.update([observation(tid='new',feature=(.65,.76))],now).bbox is None
    assert manager.update([observation(tid='new',aux=(0.,1.))],12.4).bbox is None
    assert manager.update([observation(tid='new',confidence=.29)],12.5).bbox is None
    assert manager.update([strong],12.6).bbox is None
    assert manager.update([strong],12.7).is_active


TARGET_BOX = [100, 100, 200, 300]
OCCLUDER = [100, 240, 200, 440]  # covers 30% of the target box, none of its torso


def occluded_recovery(manager, aux, bbox=TARGET_BOX, occluder=OCCLUDER, image_size=None):
    for now in (12.1, 12.2, 12.3):
        state = manager.update([observation(tid='new', aux=aux, bbox=list(bbox))], now,
                               detection_bboxes=[list(bbox), list(occluder)], image_size=image_size)
    return state


def test_lost_recovery_accepts_overlapped_untruncated_crop_with_strong_torso_cue():
    state = occluded_recovery(lost(), (1., 0.))
    assert state.is_active and state.tracker_id == 'new'


def test_overlapped_crop_with_ordinary_torso_cue_cannot_recover():
    state = occluded_recovery(lost(), (.93, .3676))  # cosine 0.93: above 0.90, below 0.95
    assert state.status == TrackingStatus.LOST and state.bbox is None


def test_overlapped_truncated_crop_cannot_recover_even_with_strong_torso_cue():
    manager = TargetIdentityManager(default_target_id='physical-target')
    manager.update([observation()], 10., image_size=(1280, 720))
    manager.update([], 12., image_size=(1280, 720))
    state = occluded_recovery(manager, (1., 0.), bbox=[0, 100, 100, 300], occluder=[0, 240, 100, 440],
                              image_size=(1280, 720))
    assert state.status == TrackingStatus.LOST and state.bbox is None


def test_overlapped_crop_without_enrolled_torso_cue_cannot_recover():
    manager = TargetIdentityManager(default_target_id='physical-target')
    manager.update([observation(aux=None)], 10.)
    manager.update([], 12.)
    state = occluded_recovery(manager, None)
    assert state.status == TrackingStatus.LOST and state.bbox is None
```

`src/uav_perception/test/test_target_identity.py`: thêm vào cuối file.

```python
def test_default_reference_budget_is_thirty_one_references_plus_anchor():
    manager = TargetIdentityManager()
    assert manager.max_appearance_references == 32
    manager.update([MockTrack("target", [100, 100, 200, 300], feature=[1, 0], auxiliary=[1, 0])], 10.0)
    for i in range(1, 60):
        manager.update([MockTrack("target", [100, 100, 200, 300], feature=[0.98, 0.199], auxiliary=[1, 0])], 10.0 + i*.1)
    assert manager.appearance_reference_count == 32
```

Kỳ vọng:

- Trên code cũ, đúng 3 test mới fail: `aux_or_confidence_dip`, `overlapped_untruncated`, `thirty_one`. Anti không bắt buộc kiểm lại điều này.
- Trên code mới, cả 6 test pass.
- Không sửa test nào khác. Có test khác fail → dừng, báo.

**6d. Docs (current source of truth)**

- `docs/system_contract.md`: thay bullet bắt đầu bằng `- Ordinary \`LOST\` preserves bounded identity references` bằng:

  > - Ordinary `LOST` preserves bounded identity references (enrollment anchor plus up to 31 FIFO references) and can recover the same logical target after three fresh stable identity confirmations, including a new tracker ID. While `LOST`, a confirmation frame needs a clean crop, or an untruncated, unambiguous crop whose torso-cue similarity is at least 0.95; low-confidence or weak-cue frames of the pending track are held without counting. Appearance ambiguity produces no bbox. Clock rewind/invalid source time invalidates the session and requires reset.

- `src/uav_perception/README.md`, bullet `target_identity.py`: thay câu `Reacquisition needs strong identity evidence, clean stable crops, and three fresh confirmations.` bằng:

  > Reacquisition needs strong identity evidence and three fresh stable confirmations on clean crops (or, while `LOST`, an untruncated unambiguous crop with torso-cue similarity ≥ 0.95); weak frames of the pending track are held, never counted. The gallery keeps the anchor plus up to 31 references.

**6e. Kiểm và commit code**

1. `colcon build --packages-select uav_perception uav_control` và `source install/setup.bash`.
2. Chạy TEST-ALL. Kỳ vọng pytest passed = `N0 + 5` (thêm 6 test, xoá 1), 0 fail. `uav_control` không đổi.
3. `git diff --check`.
4. Commit chỉ 5 file trên: `feat(perception): 31-reference gallery and occlusion-tolerant LOST reacquisition (B3.1 FIFO31+R1+R2)`.

**6f. Kiểm tương đương offline (bắt buộc trước SITL).** Danh sách 19 capture nằm ở [b3_1/captures.txt](evidence/target-continuity/b3_1/captures.txt).

```bash
mkdir -p plans/evidence/target-continuity/a6
xargs -P 7 -I{} python -I plans/evidence/target-continuity/b3_1/check_a6_equivalence.py "$PWD" {} \
  < plans/evidence/target-continuity/b3_1/captures.txt > plans/evidence/target-continuity/a6/equivalence.jsonl
grep -c '"match": true' plans/evidence/target-continuity/a6/equivalence.jsonl
```

- Lệnh chạy khoảng 3 phút.
- **Phải đúng 19.** Nếu khác 19 → dừng, không chạy SITL, nộp file jsonl. Diff đang khác với bản Claude đã thử.

**6g. Run SITL xác nhận (1 run, cùng runner với T2C-control OFF `175652Z`)**

1. Preflight GPU như A0. Không được có thay đổi tracked chưa commit: runner ghi provenance và assert source không đổi giữa lúc bắt đầu và kết thúc.
2. Chạy nền, khoảng 4–5 phút sim:

   ```bash
   python evaluation/run_matched_provisional.py --modes OFF --evidence plans/evidence/target-continuity/a6/sitl
   ```

3. Chấm điểm. `<RUN>` là thư mục in ở dòng `OFF 0 <RUN>` của runner:

   ```bash
   python -I plans/evidence/target-continuity/b3_1/score_a6_sitl.py "$PWD" <RUN> > plans/evidence/target-continuity/a6/sitl/score.json
   ```

4. Tạo `plans/evidence/target-continuity/a6/README.md` gồm:
   - hash commit 6e, `N0`, kết quả TEST-ALL;
   - số dòng match của 6f;
   - lệnh và exit code SITL, đường dẫn run, `nvidia-smi` trước và sau;
   - `cleanup_status.txt`, có dòng `FATAL` trong `perception.log` không;
   - nguyên văn `score.json`.

   **Không ghi phán quyết.** Commit evidence nhẹ: `evidence(a6): equivalence check and SITL confirmation run`.

**Gate SITL, chốt trước khi chạy.** Claude chấm trong `a6/verdict.md`. `score_a6_sitl.py` tính sẵn các gate, nhưng kết quả script chưa phải phán quyết.

| # | Điều kiện | Nếu trượt |
|---|---|---|
| S0 | Run hợp lệ, gồm 4 điều kiện: (1) SHA `target_identity_snapshot.py` của run = SHA `target_identity.py` đã commit, (2) `reference_count` runtime đạt 32, (3) có return trong F, (4) cleanup OK. Điều kiện (4) lấy từ README vì script không kiểm | Run vô hiệu, không chấm S1–S4 |
| S1 | 0 wrong, 0 unknown (runtime) | **Revert A6** |
| S2 | ≥ 1 accept A sau short return | FAIL, không mở rộng |
| S3 | Accepted A > 884 × 1,07 (control OFF cộng nhiễu ±7%) và LOST < 97,6 s | FAIL, không mở rộng |
| S4 | Replay capture mới bằng chính snapshot của nó cho đúng số runtime (accepted, wrong, unknown, short return) | Không tin replay; điều tra trước khi dùng bộ 13 capture tiếp |

Thứ tự không đổi được:

- Dù kết quả S thế nào, Anti **không tự revert**. Claude ra phán quyết, rồi người dùng duyệt revert hay giữ.
- Một run SITL chỉ xác nhận hướng đi. Không có nghĩa là nghiệm thu T2C, và không thay được T3/T4.

**Xong khi:** 6e và 6f đạt, run SITL kết thúc (hoặc dừng đúng luật GPU), README có đủ số liệu thô. Sau đó dừng và chờ Claude chấm.

### A7 — Runner tracking chạy failsafe PX4 stock

Bối cảnh ở [b0-failsafe/README.md](evidence/b0-failsafe/README.md). Hiện mọi capture `tracking_3_people_*` boot PX4 từ build dir chung. Ở đó có file untracked `4001_gz_x500.post` set `NAV_DLL_ACT=0` / `COM_RCL_EXCEPT=4`, và runner không gửi heartbeat GCS.

**Mục tiêu:** runner dùng đúng cơ chế đã kiểm của `simulation/run_live_demo.py` (dòng 226–233, 303–310, 374, 386–398):

- private runtime;
- loại `.post`;
- strip `PX4_PARAM_*`;
- heartbeat GCS;
- assert tham số stock.

A7 không thiết kế gì mới.

**Ngoại lệ luật mục 2.** Chỉ được sửa `simulation/run_tracking_3_people_test.sh` và tạo `simulation/gcs_heartbeat.py`. Không được sửa:

- `launch_simulation.sh`. Lý do ở review B0 mục "Đề xuất", ý 2.
- `../software`: không xoá `.post`, không reset `parameters.bson`.
- `altitude_control`, `scripted_lateral_flight.py`, các runner `evaluation/run_*.py`, và docs. Claude cập nhật docs sau phán quyết.

**7a. Preflight**

1. `git status --short` chỉ được có file untracked `pre_enrollment_pose.csv`.
2. Chạy GPU check như A0.
3. Chạy `colcon build --packages-select uav_perception uav_control`, sau đó `source install/setup.bash`.

**7b. `simulation/gcs_heartbeat.py` (mới, khoảng 25 dòng)**

- Script độc lập, dùng `pymavlink`. Gói này đã import được từ venv `yolo26` và từ `python3` hệ thống.
- Kết nối `mavutil.mavlink_connection("udpout:127.0.0.1:18570", source_system=255, source_component=190)`. Gọi `heartbeat_send(MAV_TYPE_GCS, MAV_AUTOPILOT_INVALID, 0, 0, MAV_STATE_ACTIVE)` mỗi 0,8 s, giống `run_live_demo.py:303–310`.
- Chạy tới khi nhận SIGTERM hoặc SIGINT, đóng kết nối, rồi exit 0. In ra một dòng lúc bắt đầu. Không có tham số bắt buộc.

**7c. `simulation/run_tracking_3_people_test.sh`.** Các thay đổi theo thứ tự trong file.

1. Ngay sau dòng `export PX4_GZ_WORLD=...`, strip mọi biến môi trường `PX4_PARAM_*` được thừa hưởng, ví dụ `while IFS= read -r n; do unset "$n"; done < <(compgen -e | grep '^PX4_PARAM_' || true)`. Kèm comment một dòng: "stock PX4 failsafes (B0/A7)".
2. Trước dòng `start px4 ...`, tạo private runtime:
   - `PX4_RUNTIME="${OUT}/px4_runtime"`;
   - `cp -RL "${PX4_DIR}/build/px4_sitl_default/etc" "${PX4_RUNTIME}/etc"`, sau khi `mkdir -p`;
   - xoá `${PX4_RUNTIME}/etc/init.d-posix/airframes/4001_gz_x500.post` trong **bản copy**;
   - kiểm lại file đó không còn; nếu còn, `exit 10`.
3. Đổi lệnh PX4 thành `start px4 bash -c "cd '${PX4_RUNTIME}' && exec '${PX4_BIN}' -d -w '${PX4_RUNTIME}'"`. Dòng ngay sau đó, thêm `start gcs_heartbeat python3 "${PROJECT_DIR}/simulation/gcs_heartbeat.py"`.
4. Sau vòng chờ `/fmu/out/vehicle_local_position_v1`, và **trước** khi publish gimbal hay start `altitude_control`, kiểm hai điều kiện. Đặt `PX4_TOOLS="${PX4_DIR}/build/px4_sitl_default/bin"`.
   - **GCS được nhận:** chờ tối đa 15 lần × 1 s, cho tới khi `(cd "${PX4_RUNTIME}" && timeout 4 "${PX4_TOOLS}/px4-listener" vehicle_status -n 1)` có dòng `gcs_connection_lost: False`. PX4 in bool dạng `True` / `False` (`platforms/common/uORB/uORB.cpp:353`). Anti phải xem output thật trước khi dựa vào định dạng này. Lưu output cuối vào `${OUT}/px4_failsafe_params.txt`.
   - **Tham số stock:** `px4-param show NAV_DLL_ACT` và `px4-param show COM_RCL_EXCEPT`, chạy trong `${PX4_RUNTIME}`, append output vào cùng file. Mỗi tham số phải có một dòng chứa tên tham số và kết thúc bằng `: 2` (NAV_DLL_ACT) hoặc `: 0` (COM_RCL_EXCEPT), sau khi bỏ khoảng trắng cuối dòng. Logic giống `run_live_demo.py:386–398`.
   - Nếu một trong hai điều kiện không đạt, in lý do ra stderr và `exit 10`.
5. Trong heredoc `run_manifest.json`, thêm field `"px4_failsafes": "stock: private runtime without 4001_gz_x500.post, PX4_PARAM_* stripped, GCS heartbeat; see px4_failsafe_params.txt"`.
6. Không đổi gì khác: cleanup, thứ tự kill, exit code cũ, các nhánh T2D và lateral.

**7d. Kiểm và commit code**

1. `bash -n simulation/run_tracking_3_people_test.sh` và `shellcheck -S warning simulation/run_tracking_3_people_test.sh`.
2. `python3 -m py_compile simulation/gcs_heartbeat.py`.
3. Chạy TEST-ALL. Số passed phải bằng số trước khi sửa, 0 fail. `evaluation/test_scenario_contract.py` đọc block `gazebo_args` của runner, nên không được đụng block này.
4. `git diff --check`. Commit chỉ 2 file: `fix(sim): run tracking SITL with stock PX4 failsafes and a GCS heartbeat (A7)`.

**7e. Run R3: full, đường đánh giá bình thường.** Cùng runner với A6. Chạy nền, khoảng 6–8 phút wall.

```bash
E=plans/evidence/b0-failsafe/a7
python evaluation/run_matched_provisional.py --modes OFF --evidence $E/full
RUN=<thư mục in ở dòng "OFF 0 <RUN>">
python -I plans/evidence/target-continuity/b3_1/score_a6_sitl.py "$PWD" $RUN > $E/full/score.json
python3 -P plans/evidence/b0-failsafe/ulog_failsafe.py "$(find $RUN/px4_runtime/log -name '*.ulg' | head -1)" --expect-offboard-loss > $E/full/ulog.json
cp $RUN/px4_failsafe_params.txt $E/full/
```

Với R3, `--expect-offboard-loss` dùng để **chứng minh không có** offboard loss trong lúc bay. Kỳ vọng `offboard_loss_at: null`.

**7f. Run R2: fault injection mất offboard.** Runner thường, `altitude_control`, world mặc định.

1. Chạy nền `TRACKING_STOP_SIM_TIME=120 bash simulation/run_tracking_3_people_test.sh > $E/fault/runner.log 2>&1`. Lấy `RUN` từ dòng `Artifact directory:`.
2. Chờ tới khi `$RUN/startup_resume.log` có `data: true`, rồi chờ thêm 10 s wall.
3. Ghi `date -u +%FT%T.%NZ` vào `$E/fault/fault_injection.txt`, rồi chạy `kill -TERM -- -$(cat $RUN/altitude_control.pid)`. **Chỉ kill đúng một lần.** Không can thiệp gì thêm.
4. Chờ runner tự kết thúc, rồi ghi exit code. Exit code khác 0 là chấp nhận được vì đây là chế độ lỗi chủ động, nhưng phải ghi lại.
5. Chạy `ulog_failsafe.py "<ulg của RUN>" --expect-offboard-loss > $E/fault/ulog.json`. Copy `px4_failsafe_params.txt` và `cleanup_status.txt`. Ghi lại `grep -n -i "failsafe\|return\|offboard" $RUN/px4.log`.
6. Sau run, kiểm không còn process nào: không còn pid nào trong `$RUN/*.pid` sống.

**7g. Evidence.** Tạo `plans/evidence/b0-failsafe/a7/README.md`, chỉ chứa số liệu thô:

- commit 7d;
- TEST-ALL trước và sau;
- lệnh, exit code và đường dẫn của R3 và R2;
- `nvidia-smi` trước và sau;
- nguyên văn hai file `px4_failsafe_params.txt`;
- các khối `fault_injection_gate`, `params`, `failsafe_flags` của hai `ulog.json`;
- `gate` và `runtime` của `full/score.json`.

**Không ghi phán quyết.** Commit `evidence(a7): stock failsafe SITL runs`. Không commit file `.ulg`, vì nằm trong `evaluation/results/runs/` đã gitignore.

**Gate, chốt trước khi chạy.** Claude chấm trong `a7/verdict.md`.

| # | Điều kiện | Nếu trượt |
|---|---|---|
| P1 | Cả R3 và R2: `px4_failsafe_params.txt` có `gcs_connection_lost: False`, `NAV_DLL_ACT … : 2`, `COM_RCL_EXCEPT … : 0`. `params` trong ULog có `NAV_DLL_ACT=2`, `COM_RCL_EXCEPT=0` | Revert A7 |
| P2 | R3: exit 0, cleanup `landed=true`, không còn process. `offboard_loss_at` là `null`. Trong `failsafe_flags.gcs_connection_lost`, giá trị cuối trước lần arm đầu là 0 và không bật lại trước khi disarm | Revert A7, điều tra |
| P3 | R3: `score.json` S1, tức 0 wrong và 0 unknown. Các chỉ số perception khác chỉ để tham khảo, vì tham số failsafe không đi vào đường perception và N = 1 | Điều tra; không do A7 trừ khi có failsafe kích hoạt |
| F1–F4 | R2, theo `fault_injection_gate`. (F1) phát hiện mất offboard khi đang OFFBOARD và armed. (F2) rời OFFBOARD trong ≤ 1,5 s. (F3) vào `AUTO_RTL` trong ≤ 8 s, gồm 5 s Hold của `COM_FAIL_ACT_T`. (F4) disarm trên mặt đất khi vẫn ở `AUTO_RTL`, tức trước lệnh Land của cleanup | Giữ A7, vì stock vẫn đúng hơn override. Ghi failsafe thực tế và mở bước B mới |

Thứ tự không đổi được:

- Anti không tự revert và không tự kết luận.
- Nếu 7d fail hoặc R3 exit 10, dừng và báo. Không đổi điều kiện kiểm để cho qua.

**Giao theo 2 delivery:**

- **D1:** 7a → 7e. Dừng sau khi commit evidence tạm với phần README của R3.
- **D2:** 7f → 7g. README hoàn chỉnh, rồi commit evidence lần cuối.

### A5+ — Bước thực thi do Claude giao sau

Các bước dạng "chạy matrix N run", "thêm fixture theo timeline đã chốt", "implement diff predicate đã viết sẵn" sẽ được Claude viết thành A5, A6… theo đúng mẫu trên **sau** khi xong bước B tương ứng. Anti không bắt đầu chúng khi chưa có mô tả.

---

## 4. Phần B — Claude (mình) làm

| Bước | Nội dung | Đầu vào | Đầu ra |
|---|---|---|---|
| B0 | Review `PX4_PARAM_NAV_DLL_ACT=0`, `COM_RCL_EXCEPT=4` trong `launch_simulation.sh`: có cần, giới hạn trong SITL, failsafe nào còn lại. Ghi kết luận vào docs hoặc giao Anti revert | A1 | Ghi chú review, có thể kèm bước A mới |
| B1 | Đọc evidence A3, ra phán quyết T2D.2 theo gate 2 cm / 0,01 rad **đã chốt trước** trong `t2d/contract.md`. Đối chiếu `hover_ready` với `contract_failure`. Review runtime A2 (gimbal không nhận bbox provisional khi `off`) | A2, A3 | `plans/evidence/target-continuity/t2d2-rerun/verdict.md` |
| B2 | **Nhánh tái lập.** Nếu B1 PASS → spec matched OFF/SHADOW/ON. Nếu B1 FAIL → bỏ so cặp run đơn lẻ, thiết kế so sánh thống kê: số run mỗi mode, metric chính (yaw accepted, thời điểm accept đầu sau short return, wrong/unknown), cách ghép cặp seed, khoảng tin cậy bootstrap, gate chốt trước khi chạy | B1 | Spec A5 (Anti chạy matrix) |
| B3 | **Short return T2C.** Lần theo từng frame của run `tracking_3_people_20261118T174738Z` từ 179,636 s: nhánh guard nào chặn (pending reset, recovery gate, appearance, spatial), reference/anchor lúc đó. Chỉ thiết kế rule khi đã xác định predicate. Viết rule thành predicate + state update chi tiết | Trace có sẵn | Báo cáo chẩn đoán; nếu có rule → spec A6 (Anti implement + fixture), mình review diff |
| B4 | Quyết định số phận provisional: giữ `off`, giữ `shadow`, hay đề xuất `on` mặc định. Điều kiện tối thiểu: B2 cho thấy ON tốt hơn OFF có ý nghĩa thống kê, 0 wrong/unknown trên mọi run | B2 | Quyết định + diff docs |
| B5 | T3 crossing/occlusion, T4 re-entry theo `target-continuity-sprint-spec.md` mục 5. Mình thiết kế rule thoát overlap, xử lý reference contamination, pending/reset | B3, B4 | Spec A cho fixture/replay |
| B6 | T5 (chỉ khi upstream là nút thắt), T6 holdout: cảnh mới, trang phục không phân biệt bằng màu, dữ liệu giữ riêng | B5 | Phán quyết nghiệm thu sprint |
| B7 | `MotionArbiter` (UAV tự bay theo target): thiết kế điều khiển, frame NED/ENU, giới hạn vận tốc, failsafe mất target/mất camera/mất GPU. Rủi ro cao: PLAN → IMPLEMENT → TEST → RUNTIME VERIFY → REVIEW | Mở 2026-11-27 trong phạm vi target khác màu (B6 FAIL, B6c, quyết định của người dùng) | Spec riêng |

Giới hạn thời gian: nếu B2 nhánh thống kê vẫn không cho tín hiệu rõ sau một vòng matrix, mình dừng hướng attribution provisional và chuyển thẳng sang B3 (sửa guard native), vì đó là nút thắt thật.

---

## 5. Mẫu báo cáo Anti nộp sau mỗi bước

```text
Bước: A<n>
Trạng thái: DONE | STOPPED (lý do)
File đã sửa/tạo: <danh sách>
Lệnh đã chạy: <lệnh + exit code>
Kết quả kiểm: TEST-ALL <số passed/failed>, git diff --check <OK/FAIL>, ...
Commit: <hash> <message>
Bất thường / chưa làm: <liệt kê, không suy diễn nguyên nhân>
```

## 6. Rủi ro đã biết

- GPU laptop có thể mất kết nối driver giữa chừng; mọi run SITL phải lưu `nvidia-smi` trước/sau.
- Toàn bộ số liệu continuity mới chỉ trên **một cảnh**, trang phục phân biệt bằng màu; chưa khái quát được.
- `hold_reference_yaw_rad=1.6733` là heading EKF quan sát được (declination của world), không phải giá trị tính từ SDF; nếu đổi world phải đo lại.
- `evaluation/results/` (5,2 GB) bị ignore; trace T0 `tracking_3_people_20261118T014217Z` chỉ có trên máy này — cần sao lưu ngoài git.
