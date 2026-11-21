# T2A — evidence đã kiểm lại

**T2A PASS — mechanism sufficiently identified**

Capture `tracking_3_people_20261118T014217Z`. Replay từ enrollment với snapshot của capture và coasting 2.5 s khớp 5.127 event. So khớp source key và attribution của cả ba bản T1 trên 117 frame yaw. CSV có đúng 61 source key abstain, JSON chia thành bốn cụm và lưu timeline event 678–842. Ghi bằng chứng đã kiểm lại vào thư mục con `t2a/verified/` của capture để bảo toàn bản xuất đã có.

- [yaw_diagnosis.md](../../../../evaluation/results/runs/tracking_3_people_20261118T014217Z/t2a/verified/yaw_diagnosis.md)
- [yaw_abstain_frames.csv](../../../../evaluation/results/runs/tracking_3_people_20261118T014217Z/t2a/verified/yaw_abstain_frames.csv)
- [yaw_clusters.json](../../../../evaluation/results/runs/tracking_3_people_20261118T014217Z/t2a/verified/yaw_clusters.json)

Khi kiểm lại bản xuất cũ, bước diagnostic recovery đã lọc appearance trước ranking và phần diễn giải gộp 17 fallback gate rejection vào `motion_valid=false`. Bản đã kiểm tính lại eligibility và ranking theo snapshot. Cả 17 frame đều lọt eligibility, A đứng đầu và fail appearance. Trong đó 11 có motion hard gate false. Các phép kiểm chạy trên bản replay offline trong thư mục tạm. File trace, snapshot và mã manager được đối chiếu SHA-256 trước và sau replay.
