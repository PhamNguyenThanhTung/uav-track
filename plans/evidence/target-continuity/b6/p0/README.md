# B6 P0 — Gazebo 8.15 Actor Instance Segmentation Spike

Ngày chạy: 2026-11-25.

## Lệnh chạy

```bash
gz sdf -k simulation/worlds/b6_label_spike.sdf
PYTHONPATH="../software/venvs/yolo26/lib/python3.12/site-packages:${PYTHONPATH:-}" \
  /usr/bin/python3 plans/evidence/target-continuity/b6/p0/run_p0_spike.py
```

Exit code: `0`.

## Cấu hình kiểm tra (`simulation/worlds/b6_label_spike.sdf`)

- Gazebo Harmonic: `gz-sim 8.15.0`, render engine `ogre2` (headless `gz sim -s -r`).
- Actor: `person_a` dùng mesh có skeleton animation `model://tracking_3_people_test/meshes/person_a.dae`, đi bộ từ `x = -1.2 m` sang `x = +1.2 m` trong 10 s, gắn plugin `gz::sim::systems::Label` với `<label>1</label>`.
- Hai sensor đặt trùng pose và trùng intrinsics (`1280×720`, `horizontal_fov = 1.57079632679`, `update_rate = 30`):
  - `type="camera"` → `/b6_spike/camera/image_raw`
  - `type="segmentation"` (`<segmentation_type>instance</segmentation_type>`) → `/b6_spike/camera/segmentation/labels_map` và `/b6_spike/camera/segmentation/colored_map`

## Số liệu đo thực tế (`summary.json`)

- Thời lượng mô phỏng thu nhận: `10.2 s` (`307` frame RGB, `307` frame `labels_map`).
- **Đồng bộ timestamp (`header.stamp.sec`, `header.stamp.nsec`):** khớp tuyệt đối `307/307` frame toàn lượt chạy (`286/286` = `100.0%` trong cửa sổ `0.5–10.0 s`).
- **Định dạng `labels_map`:** `RGB_INT8` (`1280×720×3`), trong đó:
  - kênh `2` (`rgb[:, :, 2]`, tương ứng `bgr[:, :, 0]` nếu qua `image_to_bgr`) chứa semantic `<label>` (`0` cho nền/mặt đất không gắn label, `1` cho `person_a`);
  - kênh `0..1` chứa chỉ số instance (`[1, 0, 1]` cho `person_a`, `[0, 0, 0]` cho nền).
- **Khớp vùng người với ảnh RGB:** trên toàn bộ `286` frame trong cửa sổ `0.5–10.0 s`, tỉ lệ pixel áo đỏ của `person_a` trên ảnh RGB nằm bên trong mask `label == 1` đạt min = `1.000000`, median = `1.000000` (bóng đổ dưới sàn mang giá trị `0`, không lẫn vào mask).
- **Cập nhật theo chuyển động và skeleton animation:**
  - Tâm mask dịch chuyển ngang từ `x = 372.91 px` đến `x = 909.11 px` (`Δx = 536.20 px`).
  - Sau khi dịch chồng tâm về cùng một gốc, IoU hình dáng (silhouette) giữa các mẫu liên tiếp `1.5 s → 5.0 s → 8.5 s` là `0.3037` và `0.2635`, xác nhận mask cập nhật theo chuyển động tay/chân của skeleton animation ở từng frame.
- **Tương thích `ros_gz_bridge`:** kiểm thử bridge `/b6_spike/camera/segmentation/labels_map@sensor_msgs/msg/Image[gz.msgs.Image` sang ROS 2 xuất đúng message `sensor_msgs/msg/Image` (`1280×720`, `rgb8`).

## Danh sách file bằng chứng

- `summary.json`: toàn bộ số liệu tổng hợp và kết quả kiểm 3 tiêu chí P0.
- `actor_rgb_mask_overlay_t1p5s.png`, `actor_rgb_mask_overlay_t5p0s.png`, `actor_rgb_mask_overlay_t8p5s.png`: ảnh cắt 3 cột (RGB | instance mask `label == 1` | overlay viền vàng) tại `1.5 s`, `5.0 s`, `8.5 s`.
- `rgb_full_t5p0s.png`, `labels_map_vis_full_t5p0s.png`: ảnh toàn khung `1280×720` tại `5.0 s`.
- `gz_topic_check.log`: output của `gz topic -l` và header `gz topic -e -n 1`.
- `gazebo_headless.log`: log tiến trình `gz sim -s -r`.
- `nvidia_smi_before.txt`, `nvidia_smi_after.txt`: trạng thái GPU RTX 4060 trước và sau lượt chạy.
- `run_p0_spike.py`: script thu thập và kiểm chứng P0.
