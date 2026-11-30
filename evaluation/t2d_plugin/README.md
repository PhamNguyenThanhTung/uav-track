# T2D World Snapshot Gazebo Plugin

Plugin `Snapshots` (`snapshots.cc`) ghi lại tư thế ground-truth của UAV, gimbal và các diễn viên trong Gazebo Sim vào `$SNAPSHOTS_OUT/world_snapshots.jsonl` (hoặc `$T2D_OUT/world_snapshots.jsonl`) tại các mốc sim_time kế hoạch và chu kỳ 20 Hz từ `0` đến `T2D_CONTINUOUS_MAX_S` (mặc định `40.0` s cho T2D; các run follow P5/P6 đặt theo `STOP_SIM_TIME`, ví dụ `262` s).

## Lệnh build

```bash
mkdir -p build/t2d_plugin
g++ -std=c++17 -shared -fPIC -O2 evaluation/t2d_plugin/snapshots.cc -o build/t2d_plugin/libt2d_snapshots.so $(pkg-config --cflags --libs gz-sim8 gz-plugin2)
cp build/t2d_plugin/libt2d_snapshots.so /tmp/libt2d_snapshots.so
```

## Runner sử dụng

Plugin được nạp qua biến môi trường `TRACKING_SNAPSHOTS_PLUGIN` / `TRACKING_T2D_PLUGIN` hoặc tự tìm tại `build/t2d_plugin/libt2d_snapshots.so` / `/tmp/libt2d_snapshots.so`:
- `simulation/run_tracking_3_people_test.sh` (khi `TRACKING_FOLLOW != off` hoặc `TRACKING_T2D=true`)
- `evaluation/run_t2d_off.py`
- `evaluation/run_t2d1_off.py`
- `evaluation/run_t2d2_off.py`
