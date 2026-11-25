# A6 Evidence — Equivalence Check and SITL Confirmation Run (`FIFO31+R1+R2`)

## 1. Commit 6e, `N0`, và kết quả `TEST-ALL`

- **Commit 6e**: `3f93914f9736d09299ecbf11a77cba221cfe4204` (`feat(perception): 31-reference gallery and occlusion-tolerant LOST reacquisition (B3.1 FIFO31+R1+R2)`)
- **`N0`**: Mục 6a–6e đã hoàn tất trước phiên làm việc này (không đo trực tiếp `N0` trước 6b trong phiên hiện tại; suy ra từ kết quả sau 6e trừ chênh lệch `+6/-1` test của mục 6c là `317`, còn mốc lịch sử ở mục 2 của spec là `295`).
- **Kết quả `TEST-ALL` kiểm trên HEAD `3f93914`**:
  - `YOLO_AUTOINSTALL=false RUN_BOTSORT_REID_RUNTIME=1 python -B -m pytest -q -p no:cacheprovider src/uav_perception/test evaluation`: **`322 passed, 38 subtests passed`** (exit code `0`)
  - `colcon test-result --verbose` (từ `log/test_2026-11-25_08-49-02`): **`Summary: 32 tests, 0 errors, 0 failures, 2 skipped`** (exit code `0`)

## 2. Kiểm tương đương offline (mục 6f)

- File kết quả: [equivalence.jsonl](equivalence.jsonl)
- `grep -c '"match": true' plans/evidence/target-continuity/a6/equivalence.jsonl`: **`19`** (19/19 capture khớp).

## 3. Run SITL xác nhận (mục 6g)

- **Môi trường chuẩn**:
  ```bash
  source ../software/venvs/yolo26/bin/activate
  source /opt/ros/jazzy/setup.bash
  source ../software/ros2_ws/install/setup.bash
  ```
- **Lệnh chạy SITL**:
  ```bash
  python evaluation/run_matched_provisional.py --modes OFF --evidence plans/evidence/target-continuity/a6/sitl
  ```
- **Exit code**: `0`
- **Dòng runner in ra**: `OFF 0 evaluation/results/runs/tracking_3_people_20261125T015148Z` (đường dẫn run trong repo: `evaluation/results/runs/tracking_3_people_20261125T015148Z`)
- **`owned_processes_still_alive`** (trong [sitl/off_provenance.json](sitl/off_provenance.json)): `[]`

### `nvidia-smi` trước khi chạy ([sitl_nvidia_before.txt](sitl_nvidia_before.txt))

```text
Wed Nov 25 08:51:34 2026
+-----------------------------------------------------------------------------------------+
| NVIDIA-SMI 580.178.04             Driver Version: 580.178.04     CUDA Version: 13.0     |
+-----------------------------------------+------------------------+----------------------+
| GPU  Name                 Persistence-M | Bus-Id          Disp.A | Volatile Uncorr. ECC |
| Fan  Temp   Perf          Pwr:Usage/Cap |           Memory-Usage | GPU-Util  Compute M. |
|                                         |                        |               MIG M. |
|=========================================+========================+======================|
|   0  NVIDIA GeForce RTX 4060 ...    Off |   00000000:01:00.0 Off |                  N/A |
| N/A   43C    P8              1W /   60W |      13MiB /   8188MiB |      0%      Default |
|                                         |                        |                  N/A |
+-----------------------------------------+------------------------+----------------------+

+-----------------------------------------------------------------------------------------+
| Processes:                                                                              |
|  GPU   GI   CI              PID   Type   Process name                        GPU Memory |
|        ID   ID                                                               Usage      |
|=========================================================================================|
|    0   N/A  N/A            2906      G   /usr/bin/gnome-shell                      2MiB |
+-----------------------------------------------------------------------------------------+
```

- Preflight bổ sung trước chạy: `NVIDIA GeForce RTX 4060 Laptop GPU, 580.178.04`, `torch.cuda.is_available(): True`.

### `nvidia-smi` sau khi chạy ([sitl_nvidia_after.txt](sitl_nvidia_after.txt))

```text
Wed Nov 25 08:56:38 2026
+-----------------------------------------------------------------------------------------+
| NVIDIA-SMI 580.178.04             Driver Version: 580.178.04     CUDA Version: 13.0     |
+-----------------------------------------+------------------------+----------------------+
| GPU  Name                 Persistence-M | Bus-Id          Disp.A | Volatile Uncorr. ECC |
| Fan  Temp   Perf          Pwr:Usage/Cap |           Memory-Usage | GPU-Util  Compute M. |
|                                         |                        |               MIG M. |
|=========================================+========================+======================|
|   0  NVIDIA GeForce RTX 4060 ...    Off |   00000000:01:00.0 Off |                  N/A |
| N/A   44C    P8              3W /   60W |      13MiB /   8188MiB |      0%      Default |
|                                         |                        |                  N/A |
+-----------------------------------------+------------------------+----------------------+

+-----------------------------------------------------------------------------------------+
| Processes:                                                                              |
|  GPU   GI   CI              PID   Type   Process name                        GPU Memory |
|        ID   ID                                                               Usage      |
|=========================================================================================|
|    0   N/A  N/A            2906      G   /usr/bin/gnome-shell                      2MiB |
+-----------------------------------------------------------------------------------------+
```

## 4. `cleanup_status.txt` và kiểm tra `FATAL` trong `perception.log`

- **`cleanup_status.txt`** (`evaluation/results/runs/tracking_3_people_20261125T015148Z/cleanup_status.txt`):
  ```text
  landed=true
  land_command_exit=0
  land_request_epoch_us=1795571752706705
  telemetry_checked_at_us=1795571774085502
  telemetry_landed=true
  arming_state=1
  local_z_m=0.0273282527923584
  land_timestamp_us=1795571773824866
  status_timestamp_us=1795571773432866
  position_timestamp_us=1795571772992698
  observer_exit=0
  exit_status=0
  ```
- **`grep -c FATAL evaluation/results/runs/tracking_3_people_20261125T015148Z/perception.log`**: **`0`** (không có dòng `FATAL`).

## 5. Kết quả chấm điểm ([sitl/score.json](sitl/score.json))

Lệnh chạy:
```bash
python -I plans/evidence/target-continuity/b3_1/score_a6_sitl.py "$PWD" evaluation/results/runs/tracking_3_people_20261125T015148Z > plans/evidence/target-continuity/a6/sitl/score.json
```

Nguyên văn `score.json`:
```json
{
  "run": "tracking_3_people_20261125T015148Z",
  "returns": {
    "F": 175.636,
    "G": 217.536
  },
  "snapshot_sha256": "a0b0e4b76ee5b213a0e569f79f79bc8931b4545edcff5378c3e19cfd6d882fb9",
  "guard_sha256": "a0b0e4b76ee5b213a0e569f79f79bc8931b4545edcff5378c3e19cfd6d882fb9",
  "runtime": {
    "accepted_A": 1295,
    "wrong": 0,
    "unknown": 0,
    "F_after_return_A": 46,
    "F_first_accept": 180.2,
    "lost_s": 63.9,
    "max_reference_count": 32
  },
  "replay": {
    "accepted_A": 1295,
    "wrong": 0,
    "unknown": 0,
    "F_after_return_A": 46,
    "lost_s": 63.9,
    "nonA_max_app_lost_clean": 0.6189
  },
  "control": {
    "run": "20261118T175652Z",
    "accepted_A": 884,
    "lost_s": 97.64
  },
  "gate": {
    "S0_valid": true,
    "S1_safety": true,
    "S2_short_return": true,
    "S3_continuity": true,
    "S4_replay_fidelity": true
  },
  "all_pass": true
}
```

Giá trị gate do script tính (**script-computed, chưa phải phán quyết**):
- `S0_valid`: `true` (điều kiện (4) `cleanup_status.txt` xác nhận ở mục 4: `landed=true`, `arming_state=1`, `exit_status=0`)
- `S1_safety`: `true`
- `S2_short_return`: `true`
- `S3_continuity`: `true`
- `S4_replay_fidelity`: `true`
- `all_pass`: `true`

## 6. File > 1 MB loại trừ khỏi commit

- Không có file nào trong `plans/evidence/target-continuity/a6/` vượt quá 1 MB (tất cả đều ≤ 5 KB).
