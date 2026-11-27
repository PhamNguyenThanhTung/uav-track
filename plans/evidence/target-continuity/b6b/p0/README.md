# B6b P0 — Replay Fidelity (`replay_fidelity.json`)

| Capture | Nguồn nhãn | Camera frames | Reason match | Runtime (A / wrong / unk) | Replay (A / wrong / unk) | Lệch max |
|---|---|---:|---:|---|---|---:|
| `holdout_run1` | segmentation | 4.106 | `1.000000` (`4106/4106`) | `705 / 860 / 0` | `705 / 860 / 0` | **`0.00%`** |
| `holdout_run2` | segmentation | 4.385 | `1.000000` (`4385/4385`) | `387 / 843 / 0` | `387 / 843 / 0` | **`0.00%`** |
| `holdout_run3` | segmentation | 4.125 | `1.000000` (`4125/4125`) | `834 / 535 / 0` | `834 / 535 / 0` | **`0.00%`** |
| `color_a6` | HSV | 4.885 | `1.000000` (`4885/4885`) | `1295 / 0 / 0` | `1295 / 0 / 0` | **`0.00%`** |
| `color_r3` | HSV | 4.824 | `1.000000` (`4824/4824`) | `1356 / 0 / 0` | `1356 / 0 / 0` | **`0.00%`** |
| `color_b6p1` | HSV (`both`) | 4.415 | `0.996376` (`4399/4415`) | `1174 / 0 / 0` | `1160 / 0 / 0` | `1.19%` (`-14` frame) |

- **Giải thích `color_b6p1` (`14` frame = `1.19%`):** ở `t = 55.3..57.168 s`, `/yolo/guard_debug` bị rớt một số message khi observer bận lưu PNG mẫu đối chiếu P1 (xác nhận qua `history[-1]` ở frame `536`: runtime có `57.168 s`, trace ghi được chỉ tới `55.3 s`). Hệ quả là 14 frame `57.568–58.100 s` trong replay bị `height_ratio` và mất 14 accept trước khi bắt lại ở `58.136 s`.
- Cả 3 run holdout và 2 run cảnh màu chính (`color_a6`, `color_r3`) khớp **tuyệt đối 100%** cả số accept lẫn `reason`.
