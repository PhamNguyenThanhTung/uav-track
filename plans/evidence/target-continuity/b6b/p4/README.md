# B6b P4 — Kết quả đánh giá rule ứng viên (chốt trước trong `locked.md`)

Ngày chạy: 2026-11-27. Lockfile: [`locked.md`](locked.md) (`110f1bc`). Toàn bộ số liệu chi tiết nằm trong [`results.json`](results.json).

> **Giới hạn vòng phản hồi:** Replay là **open-loop** trên chuỗi frame đã ghi. Khi một rule làm guard abstain nhiều hơn, ngoài đời gimbal thật sẽ đứng yên hoặc không bám theo mục tiêu, khiến A có thể trượt khỏi khung hình nhiều hơn con số replay bên dưới.

## 1. Kết quả tổng hợp 16 rule / tổ hợp rule

Cột `Giảm wrong (R1 / R2 / R3*)` và `Giảm vắng (R1 / R2 / R3*)` tính phần trăm giảm so với `R0_baseline`; trong đó `R1, R2` là tập chọn tham số và **`R3*` (`holdout_run3`) là tập chưa thấy**. Cột cảnh màu báo tỉ lệ `accepted_A / R0_baseline` (mọi rule đều giữ `0 wrong, 0 unknown` trên cả 3 capture cảnh màu).

| Rule | Đạt "có triển vọng" | Giảm wrong holdout (`run1` / `run2` / **`run3*`**) | Giảm accept lúc vắng (`run1` / `run2` / **`run3*`**) | G3 holdout đạt | Cảnh màu `A / base` (`a6` / `r3` / `b6p1`) |
|---|---:|---|---|---:|---|
| `R0_baseline` | `false` | `0.0% / 0.0% / 0.0%` (`860 / 843 / 535`) | `0.0% / 0.0% / 0.0%` (`303 / 297 / 224`) | `3/3` | `1.00 / 1.00 / 1.00` |
| `R1` | `false` | `61.9% / 95.1% / 80.0%` | `61.4% / 90.9% / 69.6%` | `2/3` | `0.057 / 0.190 / 0.046` |
| `R2` | `false` | `15.8% / 17.1% / 5.6%` | `15.5% / -6.7% / 9.4%` | `3/3` | `1.000 / 1.000 / 1.000` |
| `R3_m0.03` | `false` | `39.4% / 54.1% / 8.0%` | `44.2% / 53.2% / 27.2%` | `3/3` | `1.000 / 1.000 / 1.000` |
| `R3_m0.05` | `false` | `50.5% / 56.1% / 31.2%` | `54.5% / 51.2% / 41.1%` | `3/3` | `1.000 / 1.000 / 1.000` |
| `R3_m0.08` | `false` | `65.0% / 52.5% / 43.5%` | `76.6% / 60.9% / 38.8%` | `3/3` | `1.000 / 1.000 / 1.000` |
| `R4_d0.05` | `false` | `15.8% / 4.5% / -7.1%` | `14.2% / 18.5% / 16.5%` | `3/3` | `0.910 / 0.819 / 0.884` |
| `R4_d0.10` | `false` | `0.5% / 11.4% / -2.1%` | `2.0% / 22.9% / 23.7%` | `3/3` | `0.927 / 0.904 / 0.939` |
| `R5_T2` | `false` | `0.0% / 0.0% / 0.0%` | `0.0% / 0.0% / 0.0%` | `3/3` | `1.000 / 1.000 / 1.000` |
| `R5_T5` | `false` | `0.0% / 0.0% / 0.0%` | `0.0% / 0.0% / 0.0%` | `3/3` | `1.000 / 1.000 / 1.000` |
| `R6` | `false` | `40.1% / 48.0% / 32.3%` | `34.0% / 41.4% / 37.5%` | `3/3` | `0.667 / 0.416 / 0.738` |
| `R1+R6` | `false` | `64.6% / 95.3% / 87.5%` | `58.1% / 90.9% / 82.1%` | `2/3` | `0.042 / 0.122 / 0.037` |
| `R1+R3_m0.05+R6` | `false` | `71.1% / 96.0% / 87.7%` | `62.4% / 92.9% / 82.6%` | `2/3` | `0.042 / 0.122 / 0.037` |
| `R2+R3_m0.05+R6` | `false` | `69.5% / 66.1% / 66.0%` | `84.5% / 71.4% / 67.0%` | `3/3` | `0.667 / 0.416 / 0.738` |
| `R2+R4_d0.05+R5_T5+R6` | `false` | `38.8% / 37.2% / 4.3%` | `34.3% / 51.5% / 12.0%` | `3/3` | `0.623 / 0.566 / 0.679` |
| `R1+R2+R3_m0.05+R4_d0.05+R5_T5+R6` | `false` | `77.0% / 82.6% / 95.9%` | `77.6% / 88.2% / 98.7%` | `2/3` | `0.242 / 0.193 / 0.218` |

## 2. Số liệu riêng trên tập chưa thấy (`holdout_run3`) cho các rule tiêu biểu

| Rule | Accept A | Wrong | Unknown | Accept vắng | LOST (s) | F delay (s) | G delay (s) | Accept A theo stage (`warmup / A..G`) |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| `R0_baseline` | 834 | 535 | 0 | 224 | 6.37 | 3.264 | 5.364 | `105 / 86 / 61 / 78 / 41 / 217 / 94 / 152` |
| `R1` | 135 | 107 | 0 | 68 | 101.84 | 11.732 | 6.964 | `35 / 30 / 21 / 6 / 9 / 10 / 4 / 20` |
| `R3_m0.08` | 580 | 302 | 0 | 137 | 4.80 | 2.132 | 3.900 | chi tiết trong `results.json` |
| `R6` | 394 | 362 | 0 | 140 | 42.10 | 3.264 | 6.200 | chi tiết trong `results.json` |
| `R2+R3_m0.05+R6` | 346 | 182 | 0 | 74 | 34.60 | 3.264 | 6.200 | `27 / 31 / 6 / 23 / 13 / 49 / 48 / 149` |
| `R1+R2+R3_m0.05+R4_d0.05+R5_T5+R6` | 76 | 22 | 0 | 3 | 128.24 | `null` | 6.932 | `15 / 8 / 10 / 6 / 7 / 20 / 0 / 10` |

## 3. Nhận xét từ số liệu P4

1. **Không có rule hay tổ hợp nào đạt tiêu chí "có triển vọng" (`0/16` đạt).**
2. **Mọi rule dựa vào anchor (`R1`) đều đánh sập continuity cảnh màu (`4.6%–24.2%` so với baseline)** vì embedding ReID của A tự biến đổi xa anchor ban đầu (`P3: appearance_anchor median = 0.54–0.60 < 0.76` trên cảnh màu), trong khi ở cảnh holdout vẫn để lọt `22–328` frame sai vì B/C thỉnh thoảng khớp anchor ban đầu `≥ 0.76`.
3. **Các rule không chạm anchor (`R2`, `R3`, `R4`, `R5`, `R6`)** giữ được nhiều continuity hơn trên cảnh màu (`R3_m0.08` giữ `100%`), nhưng chỉ giảm được tối đa `~66–69%` wrong accept khi ghép lại (`R2+R3_m0.05+R6` vẫn còn `182–286` wrong accept trên 3 run holdout), không chạm tới ngưỡng `≥ 90%`.
4. **`R5` không đổi kết quả (`0.0%`)** vì ở Stage F/G khi A đi ra mép, lỗi xảy ra qua `tracker_swap` hoặc `coasting_spatial` trước/ngay khi mất ID chứ không phải nhảy sang ID mới ngay sau khi ID cũ mất ở viền `< 30 px`.
