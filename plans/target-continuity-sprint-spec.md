# Spec sprint Target Continuity — V1

**Phạm vi đợt triển khai kế tiếp:** T0 + T1, chẩn đoán offline và thu bằng chứng SITL. T2–T6 là các đợt sau, có điều kiện mở và tiêu chí nghiệm thu riêng. Spec này chưa triển khai hay chạy nghiệm thu đợt nào.

## 1. Mục tiêu và điểm xuất phát

Đo được mỗi lần hụt target bắt đầu ở đâu trên chuỗi `visibility → detector → BoT-SORT → guard → accepted`. Dùng bằng chứng cùng input để quyết định thay đổi nhỏ nhất có thể tăng continuity và giảm thời gian quay lại đúng target. Mọi ứng viên policy phải có **0 wrong-target và 0 unknown-target accepted** trên từng trace nghiệm thu đầy đủ. Kết quả này chỉ áp dụng cho các cảnh và nhãn đã kiểm tra.

- Repo là `robotic/uavtrack`, branch `codex/verified-uavtrack-2026-11-17`, HEAD `c11deb1` tại lúc viết spec. Working tree có Phase 3 và các chỉnh sửa latency/simulation đang làm dở. Chênh lệch trực tiếp trong guard là accessor `last_update_time`; node watchdog đọc accessor này. Lấy working tree hiện tại làm nguồn cho baseline mới và giữ nguyên các chỉnh sửa có sẵn.
- Trace final lịch sử `tracking_3_people_20261014T100720Z` có 237/1.508 accepted (15,7%), 25 `LOST → TRACKING`, 76,636 s LOST, 0 wrong/unknown. Báo cáo ghi nhận 30 `crowded_or_ambiguous_target_crop`, 29 `unresolved_overlap_single_candidate` và 884 quyết định recovery thiếu bằng chứng. Đây là mốc lịch sử. [Báo cáo reacquisition](../docs/tracking/target_reacquisition_report.md)
- Báo cáo yaw đã khoanh nguyên nhân trên 12 frame khác biệt giữa hai policy. Cả 12 có A được đo mới với raw ID 1. GMC tích lũy làm lệch geometry dùng để kiểm tra extent, khiến history/reference khó được cập nhật. Trace original hụt chủ yếu ở `vertical_path`; trace final hụt thêm ở ReID và pending. Bản sửa cũ đạt cả hai mốc yaw nhưng làm tụt các stage khác và bị rollback. Bản sửa geometry/appearance tiếp theo cũng bị rollback dù qua hai ca tái hiện nhỏ. [Báo cáo yaw](../docs/tracking/camera_yaw_regression_report.md) · [Báo cáo geometry/appearance](../docs/tracking/geometry_appearance_robustness_report.md)
- Luồng hiện tại nằm ở `tracking.py` (detector và tracker), `botsort_adapter.py` (observation có measurement hiện tại), `target_identity.py` (guard) và `perception_node.py` (freshness/output/debug). BoT-SORT dùng ORB GMC và ONNX ReID, `track_buffer=30`, `match_thresh=0.8`, `proximity_thresh=0.5`, `appearance_thresh=0.8`. Guard có ngưỡng và nhánh xác nhận riêng. [Tracking](../src/uav_perception/uav_perception/tracking.py) · [Guard](../src/uav_perception/uav_perception/target_identity.py) · [Config](../src/uav_perception/config/botsort.yaml)
- Chưa tìm thấy thư mục của ba trace 14/10 dưới thư mục người dùng trên máy này. Các số lịch sử có nguồn trong báo cáo; việc kiểm chứng từng frame cần lấy đúng capture và snapshot. T0 có đường chạy độc lập để tạo baseline local mới.

## 2. Thứ tự và người phụ trách

| Đợt | Mình (Codex/Luna) phụ trách | Anti chỉ làm phần đã chốt | Điều kiện mở |
|---|---|---|---|
| T0 — Baseline | Chọn trace đủ điều kiện, kiểm tra provenance, quyết định replay nào so với runtime nào và giữ hai baseline lịch sử/local riêng | Chạy lệnh capture/replay đã ghi, lưu log và số liệu, kiểm tra runner thoát sạch | Dùng SITL và source local hiện tại |
| T1 — Attribution | Định nghĩa nhãn, đơn vị đếm và quy tắc quy nguyên nhân; kiểm tra frame mẫu, xử lý điểm mù và kết luận stage nào đáng sửa | Hiện thực CLI, xuất CSV/JSON, viết test theo bảng ca, bổ sung nhãn raw bbox trong observer và chạy lại lệnh đã chốt | CLI có thể viết với fixture; nghiệm thu cần capture đủ của T0 và dữ liệu nhãn tương ứng |
| T2 — Yaw | Tái hiện lỗi, thiết kế đối chứng geometry/reference/confirmation và quyết định rule nào đủ bằng chứng | Chạy batch replay và điền bảng kết quả; thêm regression test hoặc hiện thực diff nhỏ khi mình đã ghi rõ từng predicate và cập nhật state | T1 chỉ ra lỗi guard và có trace đủ để so cùng input |
| T3 — Crossing/occlusion | Phân tích merge, thời điểm tách thật, overlap latch và reference contamination; tự quyết rule thoát overlap | Trích trace theo timestamp, thêm fixture merge/separation và chạy replay theo chỉ định | T2 được chấp nhận |
| T4 — Re-entry | Xác định strong candidate đầu tiên, lý do pending bị giữ/reset và thiết kế rule nếu cần | Xuất timeline, thêm fixture theo chuỗi mình chốt và chạy replay | Có baseline sau T3 và hai lần A thực sự quay lại |
| T5 — Tracker A/B | Quyết định có cần mở T5, chọn đúng biến và phân tích ảnh hưởng upstream | Chạy matrix đã chốt trên cùng input và tổng hợp sự kiện | T1–T4 chứng minh còn mất coverage đáng kể ở detector-to-track; nếu thiếu bằng chứng thì bỏ qua T5 |
| T6 — Holdout | Chốt cảnh, nguồn nhãn, tiêu chí và phán quyết nghiệm thu; giữ riêng dữ liệu holdout | Chạy kịch bản SITL đã chốt, xuất số liệu và đối chiếu log | Đã khóa candidate và baseline từ T2–T4, hoặc từ T5 nếu T5 mở |

Thứ tự nghiệm thu là `T0 → T1 → T2 → T3 → T4 → [T5 nếu đủ điều kiện] → T6`. Anti nhận một gói tuần tự cho T0/T1 khi bắt đầu triển khai. Gói sửa phát sinh có tối đa một lượt correction cho cả task theo workflow đã chốt. Mình review diff, fixture và evidence thực tế. Nếu vẫn FAIL sau correction, dừng đúng phạm vi và ghi blocker.

## 3. T0 — Đóng băng baseline và kiểm replay

### T0.1 — Dữ liệu cần giữ

| Capture lịch sử | Vai trò | Guard baseline hiện hành trên cùng input theo báo cáo |
|---|---|---|
| `tracking_3_people_20261014T100720Z` | Final, mốc chính, có A rời FOV thật và lateral SITL | 237/1.508; yaw 15/36; replay khớp output runtime 0 mismatch |
| `tracking_3_people_20261014T093757Z` | Original, đối chứng yaw có guard cũ khi capture | 406/1.510; yaw 28/35; runtime của guard cũ có 145 accepted |
| `tracking_3_people_20261014T144151Z` | Input runtime độc lập, đã thu bằng candidate yaw bị rollback | 186/1.467; yaw 14/35; runtime của candidate bị rollback có 112 accepted |

Mỗi capture cần `guard_trace.jsonl` từ `SEARCHING` đến hết scenario và `target_identity_snapshot.py` đã chạy. Giữ `production_summary.json`, log runner và model/config provenance nếu có. Khi lấy được capture lịch sử, chạy snapshot của chính nó để kiểm parity; chạy guard local riêng để đo baseline trên cùng input. Chênh lệch giữa guard local và runtime của guard khác là kết quả so policy. Kiểm cả `status`, raw tracker ID, presence/bbox (`np.allclose` như helper hiện có); đối chiếu thêm `reason` từ `before/frames.csv` với `guard.reason` cho replay snapshot phù hợp. Kiểm từng summary, vì replay hiện in mismatch nhưng có thể thoát 0.

Nếu trace lịch sử chưa lấy được, dùng số trong báo cáo làm mốc cần tái kiểm và tạo capture `local_v1` bằng runner hiện có. Yêu cầu baseline mới có trace đầy đủ, đủ các stage A–G, nhìn thấy quá trình enrollment, không bắt đầu giữa phiên, runner/observer exit 0, landing/disarm có xác nhận và đóng process của run. Đối chiếu snapshot với guard local đã chạy. Số frame và coverage của run mới có thể khác do nhịp xử lý và input; so policy trên cùng trace mới bằng replay. T0 local PASS vẫn cho phép T1 chạy, nhưng gate phục hồi yaw lịch sử vẫn chờ đúng trace cũ.

### T0.2 — Lệnh và deliverable

Chạy từ repo root. Runner mặc định lấy source từ `src/uav_perception` và dùng overlay install cho package share/config. Xác nhận đường dẫn thực tế tương ứng, ROS/CUDA và config đang nạp trước khi gắn tên baseline. Giữ cùng setting nếu T1 cần thu lại capture sau patch observer.

```bash
bash -n simulation/run_tracking_3_people_test.sh
TRACKING_GUARD_DEBUG=true TRACKING_LATERAL=true TRACKING_WORLD=target_reacquisition_test \
  ./simulation/run_tracking_3_people_test.sh

# CAPTURE là thư mục run đã chọn; REPLAY_OUT là thư mục output mới.
../software/venvs/yolo26/bin/python evaluation/replay_target_reacquisition.py \
  --capture "$CAPTURE" --output-dir "$REPLAY_OUT"
```

Anti lưu đường dẫn run, branch/HEAD và danh sách file đang sửa, nguồn guard được import, config/model, tham số chạy, lệnh/exit code và `before/after` summary. Evidence nhẹ vào `plans/evidence/target-continuity/t0/`; trace lớn và replay CSV để ở `evaluation/results/runs/`. Ghi baseline lịch sử và baseline local ở hai dòng riêng. Đánh dấu rõ `PASS`, `FAIL` hoặc `BLOCKED` cho từng parity check và từng trace lịch sử còn thiếu. Mình kiểm ít nhất một frame accepted, một frame guard abstain và tính tổng stage trước khi dùng baseline cho T1.

## 4. T1 — CLI attribution offline

### T1.1 — Input dựa trên dữ liệu đang có

- Thêm `evaluation/analyze_target_continuity.py` với CLI `--capture DIR --target-actor person_a --output-dir NEW_DIR`. Đọc `DIR/guard_trace.jsonl` theo thứ tự ghi. Mỗi dòng output CSV phải truy ngược được bằng `event_index` (1-based theo thứ tự đọc), `stamp_ns`, `source_time` và `stage`. Trace là read-only. Trace rỗng, JSON lỗi hoặc thiếu field cấu trúc báo lỗi có dòng nguồn; thư mục output đã tồn tại báo lỗi. Thiếu nhãn ở trace cũ là trạng thái dữ liệu có thể phân tích một phần. Chấp nhận `Infinity` ở motion score/limit như debug hiện tại. Sau khi so sánh gate, biểu diễn giá trị không hữu hạn bằng `null` trong JSON output và giữ `motion_reason` hoặc cờ để truy vết.
- `detection_bboxes` là bbox person đã qua detector trước khi tracker chạy, chưa có nhãn actor. `observations` là measurement tracker tới guard, có raw ID, feature và có thể có `actor_label`. `guard.candidates` chỉ gồm candidate guard đã dựng và có thể join bằng raw ID duy nhất. `guard.after.bbox` cho biết có output; `accepted_actor` do observer phân loại trực tiếp trên bbox output. Dùng actor output này để tính safety. Khi nguồn khác như actor theo raw ID của replay trái với `accepted_actor`, xuất mismatch để mình kiểm frame; giữ nguồn nhãn được chỉ định và chặn sign-off cho mismatch chưa giải thích.
- `visible[target_actor]` là proxy từ camera trong trace. `false` nghĩa proxy không thấy actor đủ rõ (mask mặc định 30 px); có thể là ngoài FOV hay bị che. Thiếu key là `visibility_unknown`. Nếu cùng frame có bbox được gắn đúng actor nhưng proxy báo `false`, ghi `visibility_conflict`, loại khỏi visible denominator và kiểm thủ công. Nhãn màu không đủ cho T6 tương tự màu.
- Trace cũ thường chỉ có `detection_bboxes` và actor của observation. Observer đã bỏ JPEG trước khi ghi JSONL. Để đếm đủ hai bucket upstream trên capture local, Anti thêm `detection_actor_labels` trong `ProductionObserver.debug_cb()` bằng `classify_box()` trên chính ảnh đã decode, một phần tử `{actor_label, actor_fraction}` mỗi bbox, cùng thứ tự với `detection_bboxes`. Tập nhãn hợp lệ hiện tại là `person_a`, `person_b`, `person_c` và `unknown`. Nếu ảnh/nhãn thiếu thì để field vắng. Nhãn chỉ nằm trong file observer. Chạy lại capture local nếu trace đầu tiên thiếu field này. Có thể gắn nhãn chắc chắn cho một số frame legacy từ nguồn ảnh đồng timestamp nếu còn và ghi provenance. Phần thiếu vẫn là `unknown`.
- Phân biệt `kind=camera` với `kind=watchdog`. Debug đang dùng `watchdog` cho cả timer và output hết freshness sau tracker, không đủ để tách hai loại. Giữ `watchdog_or_expired` riêng. Báo camera timestamps trùng/đảo và interval không hợp lệ, giữ nguyên thứ tự ingest để truy vết. Frame có lý do `invalid_time`, `nonmonotonic_time`, `invalidated_identity_session` nằm ở nhóm thời gian/session. Báo ngày giờ từ source simulation, không dùng wall clock để tính recovery.

### T1.2 — Quy tắc đếm và gán nguyên nhân

Giữ một `outcome` cho mỗi event để cộng chính xác, và một tập `evidence_flags` có thể đồng thời bật nhiều cờ. Bảng ưu tiên dưới đây áp dụng theo thứ tự. Các nhóm upstream cần nhãn của target độc lập và measurement đủ để kết luận. Cờ `reid_missing_or_invalid` dùng cùng quy tắc feature của guard cho dữ liệu trống, zero norm hoặc không hữu hạn. Chỉ gắn `crop_unclean`, `crop_ambiguous`, `appearance_low`, `aux_low`, `motion_invalid`, `motion_over_limit` khi trường nguồn đủ và branch/threshold có nghĩa. Ví dụ `motion_reason=not_evaluated` không xác nhận motion fail. Với nhiều candidate nhãn A hoặc join raw ID mơ hồ, ghi `candidate_ambiguous_for_diagnosis` và lưu các ID.

| `outcome` | Quy tắc |
|---|---|
| `watchdog_or_expired` | Event `kind=watchdog`; nếu có bbox output vẫn ghi sự kiện safety bất thường và chặn nghiệm thu |
| `accepted_correct`, `accepted_wrong`, `accepted_unknown` | Camera event có `guard.after.bbox`; so `accepted_actor` với target đã chỉ định. Nhãn ngoài tập actor đã biết, thiếu hoặc `unknown` thuộc `accepted_unknown`. Báo riêng safety kể cả khi visibility thiếu |
| `time_or_session` | Quan sát bị chặn theo lý do thời gian/session bên trên |
| `visibility_unknown`, `visibility_conflict`, `target_not_visible` | Camera abstain và proxy thiếu, mâu thuẫn, hoặc trả về `false` |
| `no_target_detection` | Target visible; detector list rỗng hoặc mọi bbox detector đều có nhãn chắc chắn là người khác; không có fresh A observation mâu thuẫn |
| `no_target_track` | Target visible; có detection A; không có fresh A observation và mọi observation fresh đều xác định là người khác, hoặc không có observation fresh. Fresh nghĩa `time_since_update == 0`, theo mặc định hiện tại khi trường vắng |
| `detector_or_tracker_unknown` | Nhãn upstream thiếu/mâu thuẫn khiến không phân biệt được hai nguyên nhân trên, ví dụ chỉ biết detector có bbox nhưng không có nhãn actor và tracker không có A |
| `guard_candidate_missing` | Có fresh A observation duy nhất, guard đã đến bước dựng candidate, nhưng không có debug candidate tương ứng |
| `guard_overlap`, `guard_competition`, `guard_pending` | Guard báo trực tiếp `crowded_or_ambiguous_target_crop` / `unresolved_overlap_single_candidate`, `competing_candidates` / `reacquisition_ambiguous`, hoặc một trong hai reason pending. Giữ nguyên reason để phân biệt từng nhánh |
| `guard_reid_missing`, `guard_crop`, `guard_appearance`, `guard_aux`, `guard_motion` | Chỉ gán khi A đã join được và dữ liệu chứng minh chính xác một gate phù hợp với nhánh đang chạy thất bại. Ví dụ `no_candidate_passes_gates` có một A candidate, các gate continuation còn lại pass, và `appearance < 0.76` theo baseline hiện hành. Dump `motion_reason` như `vertical_path` khi có |
| `guard_multiple_or_unresolved` | Có measurement của A nhưng join candidate mơ hồ, nhiều gate đồng thời fail, hoặc chưa đủ dữ liệu xác định branch/gate. Lưu reason và cờ phụ để review |

Nếu có unique fresh A observation đã join mà nhãn detector chưa có, vẫn phân tích được các gate của observation đó theo measurement và guard debug. Khi detector có nhãn đủ nhưng trái với measurement của A, đẩy vào nhóm dữ liệu mâu thuẫn. Guard continuation có `motion_valid` và `motion_error <= motion_limit`, ReID ≥ 0,76 và auxiliary ≥ 0,75 ở baseline. Recovery dùng clean crop, confidence, auxiliary anchor, rank/margin và có thể yêu cầu spatial; thiếu anchor có điều kiện ReID ≥ 0,90. Không suy ra branch recovery, anchor HSV hay nguyên nhân duy nhất từ `reacquisition_gates` hoặc giá trị similarity sentinel `1.0`/`-1.0`. `clean_crop=false` là chứng cứ crop quality, và chỉ là gate bắt buộc ở các nhánh thực sự yêu cầu clean crop. Không đưa thêm bản sao guard vào analyzer. Nếu T1 vẫn thiếu dữ liệu để mở một thay đổi policy, mình xem replay/debug frame mẫu và chốt một diagnostic bổ sung riêng trước đợt đó.

### T1.3 — Output, test và nghiệm thu

- `frames.csv` có event key, kind, stage, actor visibility, counts raw/fresh, ID candidate A nếu xác định được, before/after status và raw ID, accepted actor, outcome, `guard.reason`, score/crop/motion/các cờ quan sát được. `summary.json` chứa theo stage và toàn trace số camera event, watchdog, visible/unknown/conflict, count từng outcome, raw reasons, accepted đúng/sai/unknown, coverage, `LOST → TRACKING` và interruptions. In bảng tóm tắt theo stage khi CLI hoàn thành. Giữ stage warmup/outside nếu trace có và hiển thị cả repeated crossing.
- Mỗi stage có số `yes / no / unknown` cho detection A và fresh track A trong tập camera frame thấy A. Đếm gate diagnostics `pass / fail / unknown` trong tập A candidate đã join, với denominator ghi rõ. Các gate có thể có nhiều failure trong một frame nên dùng `outcome` để tính tổng nguyên nhân loại trừ lẫn nhau. Bảng CLI ít nhất hiện `stage`, `camera_frames`, `visible`, `no_target_detection`, `no_target_track`, `appearance`, `motion`, `overlap`, `pending`, `other_guard`, `unknown`, `accepted_correct`, `wrong`, `unknown_accepted`. `summary.json` giữ các outcome chi tiết và số evidence phụ.
- Báo hai coverage: `accepted / camera_events` để đối chiếu lịch sử, và `accepted_correct_on_visible / known_visible_camera_events` để chẩn đoán continuity. Tổng các bucket bằng số event kể cả watchdog; tổng stage bằng toàn trace. Denominator 0 xuất `null`. Báo duration LOST theo quy ước replay (gán interval cho mẫu LOST hiện tại), đồng thời tính visible interruption theo mẫu trước (visible và không accepted đúng), dừng đoạn ở camera sample hết visibility, out-of-order/thiếu chứng cứ, watchdog hoặc trở lại accepted đúng. Không ngoại suy phần đuôi. Giữ cả số transition và thời lượng interruption vì số recovery ít đi có thể do vẫn LOST lâu.
- Test tối thiểu dùng một fixture nhỏ tổng hợp: detector chỉ thấy B; detector A nhưng tracker chỉ có B; thiếu nhãn raw legacy; feature A thiếu; một gate appearance fail; cả appearance và motion fail; overlap, hai loại pending; accepted đúng/sai/unknown; watchdog; visibility conflict; stage rỗng/denominator 0; trace lỗi và output đã có. Nếu thêm nhãn observer, test alignment bbox/nhãn, case legacy và không có ảnh. Chạy từ repo root, dùng virtualenv YOLO26 và source ROS nếu test observer cần ROS.

```bash
../software/venvs/yolo26/bin/python -m pytest -q evaluation/test_analyze_target_continuity.py
../software/venvs/yolo26/bin/python evaluation/analyze_target_continuity.py \
  --capture "$CAPTURE" --target-actor person_a --output-dir "$ANALYSIS_OUT"
git diff --check
```

- Để T1 PASS, có bảng đối soát đủ A–G trên capture local, stage totals và output khớp guard trace, phân loại actor có provenance, lưu danh sách timestamp cho bucket `unknown` hoặc `unresolved`. Nếu có final lịch sử, đối chiếu 1.508 event, accepted 237, các stage 67/93, 15/36, 18/124, 24/160, 93/476, 6/207, 14/412 và 25 lần `LOST → TRACKING`. Số lý do lịch sử dùng để đối chiếu cột `raw reasons`, kể cả khi outcome được ưu tiên gán vào upstream. So safety với cả `accepted_actor` và actor theo raw ID của replay. Mình audit các frame yaw được chỉ tên trong report nếu có trace, vài frame trước/sau crossing và hai đoạn re-entry. Kết luận T1 phải chỉ ra nhóm mất nhiều nhất theo stage cùng số frame còn thiếu chứng cứ. Chỉ mở T2 khi những hụt frame cần sửa có attribution đủ tin cậy.

**Phạm vi file của Anti:** `evaluation/analyze_target_continuity.py`, `evaluation/test_analyze_target_continuity.py`, và `evaluation/observe_botsort_sim.py` cộng test observer nếu cần nhãn detector. Evidence nhẹ vào `plans/evidence/target-continuity/t1/`, kết quả lớn dưới `evaluation/results/runs/`. T0/T1 chỉ cho phép thay đổi evaluation; production guard/tracker, ROS output, thresholds, watchdog và điều khiển bay giữ baseline hiện tại. Mình chốt thay đổi scope nếu gặp điểm mù ngoài hợp đồng trên.

## 5. Các đợt cải thiện sau T1

### T2 — Phục hồi yaw, tách cơ chế trước khi chọn patch

1. Mình tái hiện 12 frame trong báo cáo bằng trace đầy đủ nếu lấy được. Mở cửa sổ trước yaw từ lúc history/reference ngừng cập nhật, không chỉ cắt stage B. Đối chiếu measured extent, geometry sau GMC, ReID so anchor/rolling refs, `vertical_path` và lý do pending. Với dữ liệu local, phân tích cùng chuỗi dù timestamp và raw ID khác.
2. Thử từng đối chứng offline trên guard riêng: dùng geometry đo được để chẩn đoán extent/reference refresh; tách refresh motion khỏi refresh appearance; kiểm tác dụng của continuation cùng raw ID trong `TRACKING` nếu motion đã đủ tin cậy và còn vấn đề ReID; kiểm pending hai frame của reassociation/UNCERTAIN riêng với pending recovery ba frame. Chỉ thử yaw-aware rule nếu có tín hiệu camera motion thực sự giải thích được hụt frame. ORB transform khác identity xuất hiện ở 1.507/1.508 frame final nên riêng điều kiện đó không đủ làm tín hiệu yaw. Mỗi đối chứng đo ảnh hưởng tới state ở các stage sau. Mình chọn một cơ chế có bằng chứng; Anti chỉ nhận test hoặc diff đã định rõ phạm vi, điều kiện và state write.
3. Patch T2 giới hạn ở guard. Continuation cùng ID chỉ được xem xét như bằng chứng bổ sung trên observation fresh, crop sạch, appearance độc lập và motion phù hợp, không ambiguous hoặc có competitor hợp lệ. Giữ bảo vệ học từ partial crop và các điều kiện recovery của ID mới/LOST. Không hạ threshold ReID toàn cục từ 0,76 xuống 0,65. Hai ca bắt buộc là crop đầy đủ khi GMC co history và crop partial dường như khớp GMC; thêm ca distractor cùng/đổi raw ID, stale, ambiguity, watchdog/reset nếu rule chạm các đường này.
4. Replay mọi frame của original, final, runtime tháng 10 nếu có và baseline local. Gate cùng input: final yaw ≥22/36; original ≥33/35; runtime tháng 10 ≥14/35; local yaw đạt hoặc vượt số local baseline. Từng stage và cả trace giữ số đúng-target tối thiểu ở baseline tương ứng, bao gồm static final ≥67/93 và original ≥86/112. Mình chọn floor theo từng stage ở đây vì aggregate tăng từng che crossing/occlusion tụt ở vòng trước. Đối chiếu thêm visible interruption, LOST duration và re-entry delay; một regression ở các chỉ số này cần quy nguyên nhân và được review trước khi nhận. Khi thiếu hai trace cho mốc 22/36 và 33/35, chỉ ghi kết quả local, để gate lịch sử ở trạng thái `BLOCKED`.

### T3 — Crossing và occlusion

- Từ T1, mình đánh dấu ba đoạn `trước giao nhau / merge hoặc ambiguous / sau tách` bằng nguồn hình/nhãn evaluation. Tách hụt do detector/tracker khỏi abstain đúng là còn nguy cơ identity và abstain kéo dài sau khi đo được A rõ. Ưu tiên kiểm exit của `_overlap_unresolved` và chặn update reference từ crop bị che hoặc bbox merge. Một detection còn lại sau overlap không đủ chứng minh đã tách. Chỉ thiết kế exit rule nếu trace có bằng chứng sạch và có ca đối chứng merged box trông hợp lệ.
- Gate trên cùng input: tăng accepted đúng hoặc rút visible interruption trong đoạn sau tách, giữ ít nhất baseline accepted đúng cho cả crossing và occlusion, giữ gate yaw và 0 wrong/unknown. Kiểm mục tiêu A bằng nhãn, kể cả khi raw ID đổi và distractor vẫn có track. Hai ca regression bắt buộc là occlusion/merge chưa tách vẫn abstain và crop chưa đủ sạch không được cập nhật reference. Nếu T1 cho thấy các frame sau tách đã bị mất ở detector/tracker, giữ kết quả để cân nhắc T5.

### T4 — Re-entry

- Dùng final và các capture local có A rời FOV thật; F/G ở original chỉ là đối chứng continuity. Với từng return, xuất timeline `visibility sustained → detection A → fresh A → first clean strong A → pending start/hold/reset → accepted A` bằng source time. Mình kiểm lý do reset: khác ID, không còn observation, mâu thuẫn, khoảng cách/thời gian, crop yếu hay hết cửa sổ. So từng đoạn với baseline cùng input. Nếu thiếu lý do hold/reset trong trace, mình định nghĩa cách quan sát offline trước khi giao phần trích xuất cơ học.
- Mốc final sau clean strong candidate là 1,784 s short và 0,728 s long; từ sustained visibility tương ứng 3,432 s và 2,936 s. Chốt trước một timestamp đầu cho mỗi event dựa trên cùng baseline và nhãn để policy nào cũng dùng cùng điểm xuất phát. Gate: cả hai return về đúng A, giảm delay sau strong candidate ở ít nhất một return, các delay còn lại không tăng, không accept distractor trong quãng A vắng, giữ các gate T2/T3. Chỉ xem xét thay xác nhận khi đã có bằng chứng cho loại reset hoặc interruption chi phối.

### T5 — BoT-SORT, chỉ khi upstream là nút thắt

- Mở T5 khi thấy mất fresh A observation lặp lại dù detector có bbox A đủ rõ, và sau T2–T4 upstream là nhóm mất coverage lớn nhất trong stage cần cải thiện. Ghi số và timestamp để giải thích quyết định. Raw-ID switch báo riêng; một lần switch có thể vẫn giữ đúng physical A nhờ guard.
- Khóa YOLO/guard/frames gốc. Baseline A dùng `botsort.yaml` hiện tại; B thử từng nhóm: lifecycle (`track_buffer`), association (`match_thresh` rồi `proximity_thresh`/`appearance_thresh`), ReID on/off, hoặc ORB GMC so với đối chứng khi trace chỉ ra lỗi camera motion. Anti đổi một biến mỗi lượt theo danh sách mình chốt. Phép thử cần frame sequence có thứ tự và đủ ảnh/dữ liệu detector để chạy tracker lại với cùng input; `guard_trace.jsonl` chỉ đủ replay guard. Nếu thiếu đầu vào, capture sequence evaluation trước khi chạy matrix.
- Gate: tăng fresh-A coverage trên visible/detected A và cải thiện ít nhất một chỉ số continuity/recovery end-to-end qua guard, giữ gate safety và mốc từng stage. Chạy SITL với cấu hình thắng để xác minh pipeline thực tế, kiểm danh tính và latency/FPS dưới cùng setting; chạy lại holdout nếu chọn đổi config sau khi đã xem kết quả holdout.

### T6 — Holdout và quyết định nghiệm thu

- Khóa source/config/model, kịch bản, tiêu chí và cách chấm trước khi chạy. Cảnh đối chứng dùng ba màu khác nhau theo runner hiện có. Holdout dùng input mới với người ăn mặc gần giống nhau, A bị che một phần, yaw gimbal mạnh, short và long FOV exit. Có thể gộp các tình huống trong một run nếu stage đủ mẫu để chấm riêng. Giữ crossing có distractor còn trong FOV ở cả hai loại exit. Truth cho cảnh màu tương tự lấy từ nhãn actor độc lập theo frame (ví dụ annotation trên video đồng timestamp dựa trên diễn tiến actor, đối soát thủ công ca mơ hồ hoặc instance mask nếu scene có sẵn). Dùng cùng truth cho baseline và candidate, ở phía evaluation.
- Trên mỗi cảnh: có enrollment đúng, 0 wrong/unknown accepted, giữ tối thiểu baseline cùng input ở các tỷ lệ coverage và mức gián đoạn visible đã chốt, recovery đúng và delay không tăng trong từng loại exit. Báo `NOT VERIFIED` cho cảnh thiếu nhãn độc lập, run thiếu stage hoặc thiếu case return thực; số wrong/unknown bằng 0 khi không có accepted không đủ để PASS. Một lỗi phát hiện từ holdout được dùng làm dữ liệu phát triển cho đợt sau và cần holdout mới để xác nhận.
- Cuối sprint xuất bảng kết quả theo scene, link evidence và phán quyết từng gate. Body-following và bay thật nằm ngoài sprint. Trước khi xét body-following, cần một ngưỡng gián đoạn/độ tươi được xác định từ yêu cầu vòng điều khiển thực và có kiểm chứng riêng; mốc 2,5 s của guard không thay thế yêu cầu đó.
