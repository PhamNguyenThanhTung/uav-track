# Kế hoạch đo lag camera Gazebo và rà file dư

Repo `uavtrack`, HEAD `451c93d`, có thay đổi đang làm trong worktree. Phạm vi là một máy RTX 4060, một camera Gazebo RGB 1280 × 720, một viewer `rqt_image_view`. Gazebo phát `/custom_x500/camera/image_raw`; máy nhận ảnh qua ROS 2, chạy pipeline YOLO/BoT-SORT hiện có và xuất `/yolo/annotated_image`.

Ba lượt trước đo khoảng 30 FPS nguồn, trung vị 23,3 FPS AI và tuổi quyết định p95 104 ms theo đồng hồ mô phỏng. Tối ưu vẽ HUD đã bị loại sau một lượt thử. Kết quả paint của profiler Qt dùng để tham khảo, còn triệu chứng cần xác minh ngay trên rqt. [Đặc tả và ngưỡng nghiệm thu trước đây](vif-camera-ai-latency.md) · [Báo cáo b1–b3 và c1](evidence/vif-camera-ai-latency/verification.md)

## 1. Tái hiện bằng demo hiện có

- [ ] Chạy [demo hiện có](../launch_live_demo.sh) với `--hover-time 25`. Lặp cùng cảnh, đoạn hover sau warm-up, cấu hình camera, CUDA và kích thước cửa sổ. Mỗi lượt chỉ mở một viewer. Lượt thứ nhất chọn `/custom_x500/camera/image_raw`, lượt thứ hai chọn `/yolo/annotated_image`. Ghi topic đang xem, đoạn xuất hiện giật và kết quả demo. Nếu triệu chứng lặp lại, xác nhận bằng một cặp nữa với thứ tự đảo lại.
- [ ] Ghi RTF (tốc độ mô phỏng so với thời gian thật), FPS nguồn Gazebo, FPS ảnh thô đến ROS và FPS AI hoàn thành. Khi có người xem ảnh có box, cơ chế vẽ theo nhu cầu được bật; phép so hai lượt phản ánh cả phần tải đó. Giữ cùng lượng subscriber giữa các lượt nếu cần cô lập riêng khâu viewer.
- [ ] Dùng [runner cảnh ba người](../simulation/run_tracking_3_people_test.sh) nếu cảnh demo ngắn chưa tái hiện được triệu chứng. Với lượt nào có bay SITL, ghi lại tình trạng hạ cánh, disarm và thoát phiên.

**Đạt khi** xác định được ảnh thô, ảnh có box hay cả hai bị giật, hoặc ghi rõ điều kiện đã thử và chưa tái hiện được. Bước này dùng launcher và viewer hiện có.

## 2. Làm gọn phép đo nếu cần số liệu định lượng

- [ ] Chỉ sửa [profiler hiện có](../evaluation/profile_perception_pipeline.py) và [test liên quan](../evaluation/test_profile_perception_pipeline.py). Ghép ảnh thô và ảnh có box theo cùng stamp và thời điểm nhận trên đồng hồ monotonic. Báo p95, số mẫu khớp và số mẫu bị loại. Mẫu trùng hoặc không xác định được thứ tự diễn ra phải được xử lý rõ ràng. Gọi kết quả là độ trễ đến lúc observer nhận ảnh có box.
- [ ] Tính RTF từ clock độc lập với paint, kiểm tra import ROS/Gazebo trước khi khởi tạo ROS. Nếu dùng tuổi ảnh theo clock cho paint, giới hạn độ cũ của mẫu clock theo nhịp đã đo và báo mẫu bị loại. Bỏ tự đoán PID trong phần đo tối thiểu; lấy tài nguyên theo PID rõ ràng nếu cần. Nếu báo độ trễ tới cửa sổ rqt, đo tại rqt hoặc từ hình ghi lại màn hình có dấu mốc thời gian.
- [ ] Kiểm tra bằng stream đã lưu của `b1`, `b2`, `b3`, `c1`. Ghi lệnh tính lại và mẫu số nếu báo coverage. Chạy test tập trung cho stamp lặp, clock cũ và capture không viewer vẫn có RTF. Sau đó dùng một demo ngắn để kiểm tra bộ đo chạy cùng đường ảnh thực tế.

**Đạt khi** số liệu có thể tính lại từ dữ liệu thô, mỗi metric ghi rõ clock và điểm đầu cuối. Các báo cáo paint cũ tiếp tục mô tả đúng viewer đã dùng trong lượt đo đó.

## 3. Chỉ chọn một thay đổi khi có bằng chứng

| Kết quả đo | Việc ưu tiên |
|---|---|
| RTF hoặc FPS nguồn giảm cùng lúc với giật | Kiểm tra tải Gazebo và nhịp sinh ảnh ở cùng cấu hình. |
| Nguồn ổn định nhưng ảnh thô đến ROS thưa hoặc không đều | Kiểm tra bridge và đường truyền ảnh ROS với cùng tải. |
| Ảnh thô đều, AI hoàn thành không đều | Xem theo từng frame ở đoạn bị giật để tách YOLO, tracker/ReID và thời gian vẽ. |
| Ảnh có box đến ROS đều nhưng rqt vẫn giật | Kiểm tra đường hiển thị trong rqt. |

- [ ] Chọn một thay đổi nhỏ dựa trên kết quả lặp lại. Dùng cùng kịch bản để đo trước và sau. Nếu giữ một tối ưu runtime, áp dụng tiêu chí từ đặc tả trước gồm ba cặp chạy, cải thiện p95 trên 10% và vượt dao động nền, đồng thời giữ chất lượng tracking và các kết quả xác minh SITL.

Phạm vi kỹ thuật của bài thử là Gazebo, ROS 2 và rqt trên máy hiện có. Phần video qua mạng được kiểm tra khi có nhu cầu thử riêng đường truyền.

## 4. Rà file dư

| Phát hiện | Xử lý đề xuất |
|---|---|
| `evaluation/results/runs/` chiếm khoảng 790 MiB và đã được Git ignore. Riêng `actor_pose_trace.log` chiếm khoảng 543 MiB. Runner thu toàn bộ pose khi topic có mặt, và rà trong repo chỉ thấy tên trace ở nơi ghi file. | Giữ cặp profiler/runner của b1–b3 và c1, các lượt demo/SITL được báo cáo dẫn chiếu, cùng CSV, manifest và log dùng cho replay. Rà từng lượt cũ trước khi dọn. Nếu cần giảm dung lượng lượt mới, xác nhận trace pose không dùng trong kiểm chứng rồi chuyển riêng trace này thành tùy chọn của runner. |
| `male02_diffuse_black-unmodified.png` khoảng 4,2 MiB, khác nội dung file đang dùng. World nạp `standing.dae`, và mesh trỏ tới `male02_diffuse_black.png`. Rà trong repo không thấy tham chiếu tên bản `-unmodified`. | Ứng viên dọn trong mã nguồn. Xác nhận giá trị làm bản gốc để chỉnh texture và kiểm tra render trước khi quyết định gỡ. [Tham chiếu texture trong mesh](../simulation/models/target_person/meshes/standing.dae#L29) |
| Các review Phase 4A có phần tóm tắt trùng và đã chuyển vào `docs/archive/pre-botsort/`. Nhóm `project_audit*` trong `docs/notes/` có phần lặp nhưng ghi các mốc và kiểm chứng khác nhau. Toàn bộ `docs/` chỉ khoảng 492 KiB. | Dẫn người đọc qua `README.md` để chạy, `PROGRESS.md` để xem tiến độ và `docs/system_contract.md` để tra interface. Giữ các báo cáo lịch sử làm bằng chứng. Báo cáo camera phụ có kết quả riêng từ sáu lượt thử. |
| `simulation/run_sim_phase1.sh` còn được hướng dẫn milestone Phase 1 gọi. Hai file Python cùng tên ở gốc là symlink tới `evaluation/`. `launch_live_demo.sh`, `launch_simulation.sh` và runner cảnh ba người phục vụ ba cách chạy khác nhau. | Dùng demo cho bài đo này. Giữ các đường dẫn đã công bố và những công cụ đánh giá đang được tham chiếu. |

`build/`, `install/`, `log/` và cache là đầu ra sinh tự động đã được ignore. `install/` đang được launcher dùng để nạp workspace. Các texture xe, bộ nhãn trùng và file lịch sử đã có thay đổi staged từ đợt trước; xử lý theo diff đã có. Đợt rà này dùng kiểm tra tĩnh ở Git root, theo luồng demo và các tham chiếu asset, báo cáo và bằng chứng. Danh sách dọn cần đối chiếu thêm với file lưu ngoài repo nếu bạn có dùng chúng trong báo cáo.
