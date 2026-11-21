# T2D.2 OFF Re-run Evidence (with Canonical Hold Reference)

## 1. Lệnh đã chạy và mã thoát

### Thiết lập môi trường
```bash
source ../software/venvs/yolo26/bin/activate
source /opt/ros/jazzy/setup.bash
source ../software/ros2_ws/install/setup.bash
colcon build --packages-select uav_perception uav_control
source install/setup.bash
export TRACKING_CAMERA_PROVISIONAL='\"off\"'
```

### Chạy runner T2D.2 OFF × 3
```bash
python evaluation/run_t2d2_off.py --evidence plans/evidence/target-continuity/t2d2-rerun
```
- **Exit code**: `0`

### Chạy analyzer
```bash
python evaluation/analyze_t2d1.py --evidence plans/evidence/target-continuity/t2d2-rerun --output plans/evidence/target-continuity/t2d2-rerun/analysis
```
- **Exit code**: `0`

> [!NOTE]
> File `analysis/diagnosis.md` do script `analyze_t2d1.py` tự động sinh ra; nhãn verdict trong file đó ghi `T2D.1 ...` vì script analyzer được viết cho T2D.1. Đây là output của script phân tích kỹ thuật, **chưa phải phán quyết nghiệm thu** (phán quyết do Claude đưa ra ở bước B1).

---

## 2. Đường dẫn 3 run

1. **OFF-1**: `/home/tung/workspace/job/robotic/uavtrack/evaluation/results/runs/tracking_3_people_20261121T155912Z` (exit code: 0)
2. **OFF-2**: `/home/tung/workspace/job/robotic/uavtrack/evaluation/results/runs/tracking_3_people_20261121T160333Z` (exit code: 0)
3. **OFF-3**: `/home/tung/workspace/job/robotic/uavtrack/evaluation/results/runs/tracking_3_people_20261121T160754Z` (exit code: 0)

---

## 3. Trạng thái GPU

### Trước khi chạy (`gpu_before.txt` - 2026-11-21 22:40:13)
```text
NVIDIA-SMI 580.178.04, Driver: 580.178.04, CUDA: 13.0
GPU 0: NVIDIA GeForce RTX 4060 Laptop GPU, 42C, P3, 3W / 60W, 13MiB / 8188MiB, 0%
torch.cuda.is_available(): True
```

### Sau khi chạy (`gpu_after.txt` - 2026-11-21 23:12:45)
```text
NVIDIA-SMI 580.178.04, Driver: 580.178.04, CUDA: 13.0
GPU 0: NVIDIA GeForce RTX 4060 Laptop GPU, 41C, P3, 3W / 60W, 13MiB / 8188MiB, 0%
torch.cuda.is_available(): True
```

---

## 4. Bảng số liệu thô từng run

| Hạng mục kiểm tra | OFF-1 (`155912Z`) | OFF-2 (`160333Z`) | OFF-3 (`160754Z`) |
| :--- | :---: | :---: | :---: |
| `hover_ready.json` sim_time (s) | 27.064 | 23.196 | 25.424 |
| `hover_ready.json` xy_err (m) | 0.047533 | 0.045520 | 0.045400 |
| `hover_ready.json` yaw_err (rad) | 0.000765 | 0.000609 | 0.003505 |
| `hover_ready.json` passed | true | true | true |
| `contract_failure.json` | Không có (None) | Không có (None) | Không có (None) |
| Dòng `FATAL` trong `perception.log` | 0 | 0 | 0 |
| Số dòng `guard_trace.jsonl` | 5107 | 4987 | 4840 |
| `cleanup_status.txt` | `landed=true`, `exit_status=0`, `arming_state=1` | `landed=true`, `exit_status=0`, `arming_state=1` | `landed=true`, `exit_status=0`, `arming_state=1` |

---

## 5. Giá trị khác biệt cặp vị trí / góc UAV tại sim 39.0 s (từ Analyzer)

| Chỉ số tại sim 39.0 s | OFF-1 | OFF-2 | OFF-3 | Max Pair Delta | Ngưỡng Gate |
| :--- | :---: | :---: | :---: | :---: | :---: |
| UAV X (m) | -0.01117 | 0.00335 | -0.01790 | 0.02125 | <= 0.02 m |
| UAV Y (m) | -1.98333 | -1.98151 | -1.98531 | 0.00380 | <= 0.02 m |
| UAV Z (m) | 2.96980 | 3.05651 | 3.05971 | 0.08990 | <= 0.02 m |
| **UAV 3D Position Delta (m)** | *ref* | *pair* | *pair* | **0.09018** (9.02 cm) | <= 0.0200 m (2 cm) |
| **UAV Attitude Delta (rad)** | roll=-0.0009<br>pitch=0.0031<br>yaw=-0.0120 | roll=-0.0001<br>pitch=0.0019<br>yaw=-0.0648 | roll=-0.0008<br>pitch=0.0014<br>yaw=-0.0449 | **0.05282** | <= 0.0100 rad |
| Linear velocity (m/s) | 0.03716 | 0.02723 | 0.00984 | 0.03716 | <= 0.0500 m/s |
| Angular velocity (rad/s) | 0.01074 | 0.00277 | 0.00340 | 0.01074 | <= 0.0500 rad/s |
| Camera pose [X, Y, Z] (m) | [-0.008, -1.763, 3.065] | [0.018, -1.762, 3.151] | [-0.008, -1.765, 3.155] | 0.09070 | <= 0.0200 m |
| Enrollment sim_time (s) | 40.000 | 40.000 | 40.000 | 0.000 | cố định 40.0 s |
| Actor max delta (m) | 0.000 | 0.000 | 0.000 | 0.00000 | <= 0.0100 m |
| Native accepted count | 767 | 884 | 782 | 117 | informational |

---

## 6. Danh sách file loại trừ khỏi commit (> 1 MB)

- `plans/evidence/target-continuity/t2d2-rerun/analysis/pre_enrollment_pose.csv` (kích thước: 3.4 MB)
