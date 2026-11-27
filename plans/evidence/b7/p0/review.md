# B7 P0: review cổng hình học (Claude)

Ngày 2026-11-27. Review commit `e6be779` theo [b7-motion-arbiter-plan.md](../../../b7-motion-arbiter-plan.md) §4 P0. Báo cáo của agent nằm ở [README.md](README.md).

## Phán quyết

**P0 PASS. Được sang P1.**

Gate chốt trong plan: trên frame accept đúng A ở khoảng cách 3–8 m, median ≤ 0,5 m, p95 ≤ 1,0 m, và không có lỗi dấu hay trục.

Kết quả với cách đề xuất (pose PX4 NED, điểm giữa cạnh dưới bbox, lệnh gimbal nội suy tại `t_src − 0,15 s`):

| Chỉ số | Giá trị | Gate |
|---|---:|---:|
| Median | 0,215 m | ≤ 0,5 m |
| p95 | 0,487 m | ≤ 1,0 m |
| Max | 0,658 m | không có ngưỡng |

`n` = 122. Chưa thấy lỗi dấu hay lỗi trục.

## Kiểm độc lập

| Kiểm | Kết quả |
|---|---|
| Phạm vi commit | Chỉ thêm 4 file dưới `plans/evidence/b7/p0/`. Không chạm `src/`, `simulation/`, `evaluation/` | PASS |
| Test | `pytest plans/evidence/b7/p0/test_geometry.py`: 8 passed | PASS |
| Chạy lại `geometry.py` | `p0_metrics.json` sinh ra trùng byte với bản đã commit | PASS |
| Ground truth của A (spline tự cài lại) | Đối chiếu `ActorTrajectory` với `world_snapshots.jsonl` trên 14 capture B5, t ≥ 39 s: median 0,0003 m, max 0,0103 m. Riêng `20261118T184059Z` lệch 0,82 m, chưa rõ lý do; capture này không dùng trong P0 | PASS, kèm lưu ý 1 |
| Kiểm chéo ground truth trên quỹ đạo B6c | Phép chiếu dùng pose `camera_link` thật của Gazebo khớp spline với median 0,17 m, max 0,30 m ở 3–8 m. Nếu spline sai đáng kể thì sai số này phải lớn hơn | PASS, gián tiếp |
| Độ nhạy theo lag | Lag 0,10 / 0,12 / 0,18 / 0,20 s cho p95 ở 3–8 m lần lượt 0,499 / 0,488 / 0,549 / 0,619 m, median 0,20–0,22 m. Kết quả không phụ thuộc việc chọn đúng 0,15 s | PASS |
| Lag không bị fit theo sai số chiếu | 0,15 s ước lượng từ góc khớp gimbal thật so với lệnh, không phải chọn để sai số chiếu nhỏ nhất | PASS |

## Lưu ý cho P1 (bắt buộc đưa vào `design.md`)

1. **Ground truth ở 3–8 m chưa được đối chiếu trực tiếp.** Toàn bộ 122 frame 3–8 m đến từ quỹ đạo B6c (`b6c_hue20/hue10`), khác quỹ đạo B5 đã có snapshot. Kiểm chéo bằng pose camera thật bù được phần lớn, nhưng không thay thế được.
   - **Yêu cầu:** world B7 ở P4 phải ghi pose actor thật, bằng `world_snapshots` hoặc tương đương. Gate S1 ở P5 phải chấm trên pose thật, không chấm trên spline.
2. **Mẫu nhỏ ở xa.** Vùng 5–8 m chỉ có 19 frame. Vùng 3–5 m, gồm standoff 4 m, có 103 frame. P0 đủ để đi tiếp, nhưng S1 phải có ít nhất vài trăm frame ở 3–8 m trên world B7.
3. **Cách ghép lệnh gimbal ở runtime phải định nghĩa rõ.**
   - `/custom_x500/gimbal/{yaw,pitch}_cmd` là `std_msgs/Float64`, không có stamp. Lag 0,15 s ở P0 tính so với `source_time` của frame đã sinh ra lệnh, còn arbiter chỉ biết thời điểm nhận.
   - **Đề xuất:** arbiter lưu lịch sử lệnh theo thời điểm nhận. Với detection của frame `t_src` nhận lúc `r_det`, tra lệnh tại `r_det − 0,15 s`. Cách này giả định độ trễ xử lý và vận chuyển của detection và của lệnh gimbal gần bằng nhau, vì perception publish cả hai trong cùng callback.
   - P1 ghi rõ cách này, hoặc chọn cách khác có lý do. P3 phải có test cho cách đã chọn.
4. **Độ cao mặt đất.** P0 dùng mặt phẳng `z_enu = 0`, tương đương `z_ned = +0,24 m` so với gốc PX4, lấy từ pose spawn. Đây phải là tham số có tên trong P1, ví dụ `ground_z_ned_m`, kèm nguồn gốc. Không được nhúng hằng số.
5. **Heading.** Bias heading EKF 0,03–0,07 rad đã nằm trong số liệu PX4 NED. Ở 8 m, bias này cho sai số ngang khoảng 0,5 m. Arbiter dùng heading trực tiếp từ `vehicle_local_position`, không dùng giá trị cleanup.
6. **Đường dẫn world của capture B5** lấy từ `run_manifest.json` vì capture không có `configured_world.sdf`. File world không đổi từ 2026-10-16 (`a05c3cf`), trước các capture, nên chấp nhận được.

## Sai lệch so với plan

- Ngoài ba cách ghép lệnh plan yêu cầu, agent thêm cách `interp(t − lag)`, và cách này được chọn. Chấp nhận: có lý do vật lý, lag không fit theo metric của gate, và đã kiểm độ nhạy.
- README viết bằng tiếng Anh. Không ảnh hưởng nội dung.

## Bước kế

P1: agent viết `plans/evidence/b7/design.md` theo plan §4 P1, kèm 6 lưu ý ở trên. Claude review trước khi có code.
