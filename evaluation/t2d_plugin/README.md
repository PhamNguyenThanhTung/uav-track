# T2D World Snapshot Gazebo Plugin

Plugin `Snapshots` (`snapshots.cc`) ghi lại tư thế ground-truth của UAV, gimbal và các diễn viên trong Gazebo Sim vào `$T2D_OUT/world_snapshots.jsonl` tại các mốc sim_time kế hoạch và chu kỳ 20 Hz (0–40 s) để phục vụ kiểm tra tính tái lập của kịch bản T2D.

## Lệnh build

```bash
g++ -std=c++17 -shared -fPIC -O2 evaluation/t2d_plugin/snapshots.cc -o /tmp/libt2d_snapshots.so $(pkg-config --cflags --libs gz-sim8 gz-plugin2)
```

## Runner sử dụng

Plugin được nạp qua biến môi trường `TRACKING_T2D_PLUGIN=/tmp/libt2d_snapshots.so` và được đọc / kiểm tra mã băm SHA-256 bởi các runner:
- `evaluation/run_t2d_off.py`
- `evaluation/run_t2d1_off.py`
- `evaluation/run_t2d2_off.py`
