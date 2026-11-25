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
3. **`PROGRESS.md` dừng ở 16/11**, không có T0–T2D.2. → bước A4.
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
  - **Bước kế:** viết spec A6, gồm implement, fixture và một run SITL xác nhận. Chỉ giao Anti sau khi người dùng duyệt.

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

### A4 — Cập nhật `PROGRESS.md` (sau khi Claude xong B1)

Claude sẽ đưa bảng phán quyết cuối cùng. Anti chỉ:

- Thêm mục `### 2026-11-18 → 2026-11-21: Target continuity T0–T2D.2` dưới "Dated Verified Milestones", chép nguyên bảng ở mục 1 của spec này cộng dòng kết quả B1.
- Thêm vào "Current Limitations": provisional camera output tắt mặc định; SITL không tái lập pose truth dưới 2 cm do bias EKF mỗi run (B1: max 9,0 cm / 0,053 rad, XY ≤ 2,2 cm); GPU từng mất kết nối 2 lần.
- Thay "Next Steps" bằng một dòng trỏ tới spec này.

**Xong khi:** diff chỉ chạm `PROGRESS.md`; các link tương đối mở được. Commit `docs: record target continuity T0-T2D.2 status`.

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
| B7 | `MotionArbiter` (UAV tự bay theo target): thiết kế điều khiển, frame NED/ENU, giới hạn vận tốc, failsafe mất target/mất camera/mất GPU. Rủi ro cao: PLAN → IMPLEMENT → TEST → RUNTIME VERIFY → REVIEW | Chỉ mở sau B6 PASS | Spec riêng |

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
