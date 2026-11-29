# Biên bản nghiệm thu Phase 5 — Kiểm bản đồ định vị được

Ngày chạy: 29/11/2026. Máy: máy phát triển (VMware, 4 nhân, 5,7 GB RAM, Ubuntu 24.04.5, ROS 2 Jazzy, gz-sim 8.15.0 bản vendor của ROS, slam_toolbox 2.8.5).

Trạng thái: **đã nghiệm thu** (29/11/2026).
- Đạt 5/6 tiêu chí.
- Tiêu chí "Xe thay đổi" đạt phần bám vị trí. Phần hội tụ đạt 11/12: lần trượt nằm ở vùng đổi xe, đã ghi vùng và nguyên nhân (mục 3.5) đúng như ROADMAP cho phép. Người phụ trách đã chọn **phương án A** (29/11/2026): chấp nhận, ghi vào giới hạn bàn giao (mục 5, 6).

Báo cáo cho người đọc ngoài: `../REPORT.md` mục 6.

## 1. Đã làm

Định vị bằng slam_toolbox chế độ localization, nạp posegraph `maps/b2_garage` của Phase 4 (D7). Quỹ đạo định vị được so thẳng với `/ground_truth/odom` ở khung world, không căn chỉnh thêm.

Các bước:

1. **Đọc mã nguồn slam_toolbox 2.8.5** (bản tải về thư mục tạm của phiên, chỉ đọc) để biết localization chạy thế nào (mục 3.1).
2. **Dựng cách thử.**
   - Thử trên bag của Phase 3, đặt vị trí lệch bằng `/initialpose` giữa chừng.
   - Cách đặt vị trí bằng tham số sau `--start-offset` lúc đầu cho độ lệch thật sai tới 1,07 m, nên đã bỏ (mục 3.6).
3. **Chỉnh tham số localization.**
   - Tham số y hệt mapping chỉ đạt 2/12 lần thử hội tụ.
   - Thử 9 bộ, chốt bộ đạt 12/12 và chạy cả lộ trình không lỗi (mục 3.2).
4. **Bám vị trí** trên 3 bag `survey_1..3`, cả lộ trình 420 m, rate 1 (mục 3.3).
5. **Hội tụ:** 12 lần thử trên `survey_1` (bag dùng để chọn tham số) và 12 lần trên `survey_2` (kiểm độc lập) (mục 3.4).
6. **Xe thay đổi.**
   - Đổi 10/28 vị trí xe lúc mô phỏng chạy, ghi bag mới `survey_cars`.
   - Chạy bám vị trí và 12 lần thử hội tụ trên bag đó (mục 3.5).
7. **Chạy trực tiếp** `localization.launch.py` cùng mô phỏng, có `/initialpose`, view_frames, Ctrl-C (mục 3.7).

File mới hoặc sửa trong `slam/src/m12_slam/`:

| File | Nội dung |
|---|---|
| `config/slam_localization.yaml` | (mới) chỉ phần khác chế độ mapping, nạp **sau** `slam_mapping.yaml`, nên smear 0,02 và các tham số khớp khác giống hệt lúc lập bản đồ (bài học 25). 5 dòng `[ĐỔI]` có lý do (mục 3.2) |
| `launch/slam_toolbox.launch.py` | thêm `slam_mode:=localization` (node `localization_slam_toolbox_node`), tham số `localization_params_file`, `map`, `initial_pose`. Kiểm có đủ `.posegraph` và `.data`. Hai chế độ mapping giữ nguyên |
| `launch/localization.launch.py` | (mới) một lệnh: mở hầm, thả robot, định vị, rviz. Vị trí ban đầu mặc định là vị trí thả robot; `route:=` để tự lái thử |
| `launch/localization_bag.launch.py` | (mới) định vị trên bag, không cần Gazebo; `start`, `duration`, `reinit_at` (phát `/initialpose` lệch giữa chừng). Khi `start > 0` thì phát lại TF tĩnh bằng `static_transform_publisher`. Chỉ phát bag khi slam_toolbox đã active |
| `scripts/initial_pose.py` | (mới) phát một lần `/initialpose` (như "2D Pose Estimate"), chờ subscriber và `/clock`, có `at_time` |
| `scripts/change_cars.py` | (mới) gỡ và thêm xe theo kịch bản qua `/world/parking/remove` và `/create`, kiểm lại danh sách model (bài học 16) |
| `config/car_changes.yaml` | (mới) kịch bản đổi 10/28 vị trí xe (mục 3.5) |
| `launch/record_route.launch.py` | thêm `car_changes:=` (mặc định rỗng, hành vi cũ giữ nguyên): đổi xe xong mới ghi bag và lái |
| `scripts/trajectory_logger.py` | thêm `pose_output`: ghi `/pose` của slam_toolbox (một dòng mỗi scan được xử lý, kèm phương sai) |
| `scripts/evaluate.py` | thêm `--loc` (bám vị trí) và `--converge` (hội tụ, cửa sổ 20 m). Chấm từ tin `/pose` đầu tiên, hoặc từ lúc phát `/initialpose` |
| `rviz/localization.rviz` | (mới) như `slam.rviz`, thêm công cụ "2D Pose Estimate" |
| `CMakeLists.txt`, `package.xml` | cài `initial_pose.py`, `change_cars.py`; thêm phụ thuộc `tf2_msgs` |

Tài liệu đã cập nhật:
- `docs/ROADMAP.md`: bảng trạng thái, mục "Đã làm" của Phase 5, bài học 30–35, mục 8, lịch sử;
- `slam/README.md`: mục "Định vị trên bản đồ có sẵn";
- `docs/REPORT.md`: mục 6.

Không sửa file nào của môi trường vật lý. Không ghi đè `maps/`.

## 2. Bảng tiêu chí

| Tiêu chí | Cách kiểm | Ngưỡng | Số đo thực tế | Kết quả |
|---|---|---|---|---|
| Bám vị trí | chỉ số 1–3: TF `map → base_footprint` tại mỗi scan so với ground truth, cả lộ trình 420 m, khởi tạo (42; 3; 0) | ATE ≤ 0,10 m, max ≤ 0,25 m, yaw ≤ 2° | `survey_1` 1,28 / 7,47 cm / 0,030°; `survey_2` 1,34 / 9,01 cm / 0,029°; `survey_3` 1,21 / 6,49 cm / 0,028° | Đạt |
| Hội tụ | 3 điểm × 4 hướng lệch 0,5 m và 15°, đặt bằng `/initialpose`; quãng đường tới khi sai số ≤ 0,10 m và giữ tới hết cửa sổ 20 m | ≤ 5 m ở 12/12 | `survey_1` 12/12 (xa nhất 0,30 m); `survey_2` 12/12 (xa nhất 0,60 m) | Đạt |
| Sau hội tụ | sai số lớn nhất từ lúc hội tụ tới hết cửa sổ | ≤ 0,10 m và ≤ 2° | `survey_1` ≤ 7,0 cm, ≤ 0,87°; `survey_2` ≤ 9,4 cm, ≤ 0,54° | Đạt |
| Xe thay đổi: bám vị trí | như trên, bag `survey_cars` (10/28 vị trí xe đổi) | như trên | ATE 1,56 cm, max 16,71 cm, yaw 0,049° | Đạt |
| Xe thay đổi: hội tụ | như trên | 12/12; nếu không đạt thì ghi vùng và nguyên nhân | 11/12. Trượt: giữa L2, lệch (−0,4; +0,3; −15°), hội tụ sau 7,85 m (mục 3.5) | **Không đạt 1/12**, đã ghi vùng và nguyên nhân |
| Khung D6 cho posegraph | quỹ đạo định vị so thẳng ground truth, không căn chỉnh | (Phase 3: ≤ 2 cm, 0,5°) | lệch trung bình (−0,7…−0,8; +0,2…+0,3) cm; lần khớp đầu ở home lệch 1,4 cm, 0,02° | Đạt |
| File gốc nguyên vẹn | ROADMAP mục 6 | đạt | `git diff --stat` rỗng; chưa track chỉ có `CLAUDE.md`, `slam/` | Đạt |

Đo thêm (không phải tiêu chí): chạy trực tiếp cùng mô phỏng, vòng `loop` 126 m.
- Bám vị trí: ATE 1,53 cm, max 5,58 cm.
- Đặt lại vị trí lệch 1,41 m và 15° bằng `/initialpose`: hội tụ ngay ở scan đầu (lệch 0,8 cm).
- Ctrl-C: launch mã 0, tắt sau 1,3 s, 0 `[ERROR]`.

`survey_3` là bag đã dựng bản đồ, nên phần bám vị trí trên bag này không độc lập. `survey_1`, `survey_2`, `survey_cars` là các bag ghi độc lập (nhiễu lidar khác, bài học 9).

## 3. Số đo chi tiết, sự cố và cách xử lý

### 3.1. slam_toolbox localization chạy thế nào (đọc mã nguồn 2.8.5)

- **Nạp bản đồ.** `map_file_name` (posegraph không đuôi) và `map_start_pose` [x, y, yaw] phải có cả hai; thiếu `map_start_pose` thì không nạp gì.
  - Nạp trong `configure`, nên `active` nghĩa là đã nạp xong. Posegraph 35 MB nạp trong khoảng 0,3 s.
  - Sau khi nạp, slam_toolbox áp lại tham số ROS lên Mapper đọc từ file (`SMapper::configure`), nên tham số trong yaml thắng tham số lưu trong posegraph.
- **Đặt vị trí.** `/initialpose` (`PoseWithCovarianceStamped`) chỉ dùng x, y, yaw, bỏ qua hiệp phương sai và `frame_id`. Sau đó slam_toolbox:
  - xoá các scan định vị cũ;
  - khớp scan kế tiếp với đỉnh bản đồ gần nhất trong cửa sổ `correlation_search_space_dimension`, ±20°;
  - nối scan đó với các chuỗi scan bản đồ trong 1,5 m;
  - thử khép vòng trong 8 m.
- **Các scan sau.** Mỗi scan được khớp với `scan_buffer_size` scan định vị gần nhất và với các chuỗi scan bản đồ ở gần. Vị trí là trung bình có trọng số của các lần khớp. Đồ thị chỉ giữ `scan_buffer_size` scan định vị; bản đồ đã nạp không bị ghi lại.
- **Trước scan đầu tiên được xử lý,** slam_toolbox vẫn phát `map → odom` đơn vị. Với D6 (odom trùng world lúc thả), giá trị này trông như đúng, nên `evaluate.py` chỉ chấm từ tin `/pose` đầu tiên (bài học 30).
- **Nhịp xử lý.**
  - Bộ lọc trước chỉ xét quãng đường ≥ 0,8 × 0,5 m, rồi Karto lại đòi 0,5 m. Thực tế slam_toolbox xử lý mỗi ~0,9 m (`/pose` 460–463 tin trên 420 m) và không xử lý khi quay tại chỗ (bài học 32).
  - Giữa hai lần xử lý, TF `map → base_footprint` đi theo odometry.

### 3.2. Chỉnh tham số localization

Bộ thử: 12 lần thử hội tụ trên `survey_1` (mục 3.4), 4 lần chạy song song, rate 1. Mỗi bộ cộng dồn vào bộ trước.

| Bộ | Thay đổi so với `slam_mapping.yaml` | Đạt |
|---|---|---|
| base | không đổi (chỉ `mode: localization`) | 2/12 |
| v1 | `loop_match_minimum_chain_size` 10 → 3 | 6/12 |
| v2 | + `scan_buffer_size` 40 → 3 | 7/12 |
| v3 | + `correlation_search_space_dimension` 0,5 → 1,0 | 10/12 |
| v5 | v3 + `check_min_dist_and_heading_precisely: true` | 11/12 |
| v6 | v5 + `minimum_travel_distance`, `minimum_travel_heading` 0,25 | 9/12 |
| v7 | v5 + `coarse_angle_resolution` 0,0349 → 0,01745 (1°) | 12/12, **nhưng nhảy về (0; 0) khi chạy cả lộ trình** |
| **v7d (chốt)** | v3 + `coarse_angle_resolution` 1° (tức v7 bỏ `check_min_dist_and_heading_precisely`) | **12/12, chạy cả lộ trình 3/3 bag không lỗi** |

Lý do từng thay đổi (ghi cạnh từng dòng trong `config/slam_localization.yaml`):

- **`loop_match_minimum_chain_size` 3** (file mẫu localization của gói cũng dùng 3). Tham số này cũng là độ dài tối thiểu của chuỗi scan bản đồ để nối vào scan định vị (`LinkNearChains`).
  - Đỉnh bản đồ cách nhau ~0,9 m, nên trong bán kính 1,5 m mỗi lượt quét chỉ có 3–4 đỉnh.
  - Với 10, scan định vị gần như không bao giờ được nối vào bản đồ. Nó chỉ khớp với chính các scan định vị trước (đã lệch) và giữ nguyên độ lệch: bộ base có lần thử giữ 13 cm và 1° suốt 20 m.
- **`scan_buffer_size` 3.** Ít scan định vị cũ thì lần khớp với chúng (mang độ lệch cũ) nặng ký ít hơn so với lần khớp với bản đồ.
- **`correlation_search_space_dimension` 1,0 (±0,5 m).** Độ lệch thử 0,3–0,4 m mỗi trục nằm ngoài cửa sổ ±0,25 m. Ở v1/v2, lần khớp đầu giữa lối đi thường gần như không sửa được gì (còn lệch 42–52 cm). Ở home thì khác: robot đứng yên và bản đồ dày đỉnh, có khép vòng ngay.
- **`coarse_angle_resolution` 1°.** Lệch 15° rơi giữa hai mắt lưới 2°, lần khớp tinh (±1°) hay dừng ở ~0,8° lệch rồi giữ lâu. Lần thử cuối còn trượt ở v5 là trường hợp này.
- **Không dùng `check_min_dist_and_heading_precisely: true`** dù nó giúp hội tụ (cho xử lý mỗi 0,5 m và khi quay tại chỗ). Lý do là lỗi ở mục 3.6, sự cố 3.

Không chỉnh `link_scan_maximum_distance`, `loop_search_*`, các hệ số phạt: 12/12 đã đạt mà không cần.

### 3.3. Bám vị trí

`localization_bag.launch.py bag:=bags/survey_<k> initial_pose:=42.0,3.0,0.0`, rate 1, 3 bag song song (domain 201–203). Chạy với `loc_v7d.yaml`, giống hệt `config/slam_localization.yaml` bản chốt về tham số (đã so; chỉ khác chú thích).

| Bag | Dòng | ATE | Max (tại) | RMSE yaw / max | Lệch TB (x; y) | > 5 cm | Log |
|---|---|---|---|---|---|---|---|
| `survey_1` | 12 016 | 1,28 cm | 7,47 cm (42,56; 16,97) | 0,030° / 0,131° | (−0,76; +0,22) cm | 0,89% dòng | 0 `[ERROR]`, 0 `[WARN]` |
| `survey_2` | 12 015 | 1,34 cm | 9,01 cm (42,55; 17,82) | 0,029° / 0,142° | (−0,74; +0,34) cm | 0,91% | như trên |
| `survey_3` | 12 016 | 1,21 cm | 6,49 cm (42,55; 17,14) | 0,028° / 0,105° | (−0,77; +0,15) cm | 0,42% | như trên |

- Phân vị 95 của sai số: 1,7–1,8 cm.
- Mọi dòng > 5 cm đều ở vùng rẽ đông, x = 42,6, y 13–19, khi robot đi về nam. Đoạn này ít vật cản chặn theo y: tường đông cách 3 m, các xe dãy B, C ở xa.
- Lệch trung bình −0,8 cm theo x là phần xoay ≤ 0,05° còn lại của bản đồ (Phase 4, mục 3.2).

### 3.4. Hội tụ

**Cách thử** (`localization_bag.launch.py start:=T−10 reinit_at:=T duration:=100 init_dx/dy/dyaw`):
- bag phát từ 10 s trước điểm thử, slam_toolbox định vị với vị trí đúng;
- tới giây T, `initial_pose.py` phát `/initialpose` = vị trí thật tại scan kế tiếp + độ lệch;
- chấm từ lúc phát;
- hội tụ = quãng đường (theo ground truth) tới khi sai số ≤ 0,10 m và giữ tới hết cửa sổ 20 m.

Điểm thử:
- **home:** T = 3 s, robot đứng yên ở (42; 3; 0°), rồi quay 84° và đi lên bắc;
- **giữa L2:** T = 977,4 s, robot đi về tây ở vòng 2 (lối đi trơn);
- **giữa L1:** T = 1102,7 s, robot đi về đông ở vòng 2.

4 hướng lệch như project B1. "Lệch thực tế" là vị trí khai so với vị trí thật lúc scan đầu dùng vị trí mới. Khi slam_toolbox đang bận, scan đó có tem sớm hơn `/initialpose` một hai chu kỳ, robot đang chạy 0,5 m/s, nên độ lệch thật khác 50 cm (36–72 cm, bài học 34).

**`survey_1`** (bag dùng để chọn tham số): 12/12.

| Điểm | Lệch đặt | Lệch thực tế | Hội tụ sau | Sau hội tụ: max vị trí / yaw | Kết quả |
|---|---|---|---|---|---|
| Home (42; 3; 0°) | (+0,3; +0,4; +15°) | 50,0 cm, 15,0° | 0,00 m | 2,2 cm / 0,06° | Đạt |
| Home (42; 3; 0°) | (−0,3; −0,4; −15°) | 50,0 cm, 15,0° | 0,00 m | 2,2 cm / 0,06° | Đạt |
| Home (42; 3; 0°) | (+0,4; −0,3; +15°) | 50,0 cm, 15,0° | 0,00 m | 2,3 cm / 0,05° | Đạt |
| Home (42; 3; 0°) | (−0,4; +0,3; −15°) | 50,0 cm, 15,0° | 0,00 m | 2,2 cm / 0,03° | Đạt |
| Giữa L2 (22,8; 9; 180°) | (+0,3; +0,4; +15°) | 50,0 cm, 15,0° | 0,30 m | 7,0 cm / 0,87° | Đạt |
| Giữa L2 (22,8; 9; 180°) | (−0,3; −0,4; −15°) | 50,0 cm, 15,0° | 0,10 m | 3,0 cm / 0,22° | Đạt |
| Giữa L2 (22,8; 9; 180°) | (+0,4; −0,3; +15°) | 46,1 cm, 15,0° | 0,00 m | 1,5 cm / 0,05° | Đạt |
| Giữa L2 (22,8; 9; 180°) | (−0,4; +0,3; −15°) | 50,0 cm, 15,0° | 0,00 m | 2,3 cm / 0,07° | Đạt |
| Giữa L1 (22,8; 26,6; 0°) | (+0,3; +0,4; +15°) | 50,0 cm, 15,0° | 0,00 m | 1,4 cm / 0,06° | Đạt |
| Giữa L1 (22,8; 26,6; 0°) | (−0,3; −0,4; −15°) | 50,0 cm, 15,0° | 0,00 m | 1,0 cm / 0,07° | Đạt |
| Giữa L1 (22,8; 26,6; 0°) | (+0,4; −0,3; +15°) | 50,0 cm, 15,0° | 0,00 m | 1,6 cm / 0,06° | Đạt |
| Giữa L1 (22,8; 26,6; 0°) | (−0,4; +0,3; −15°) | 50,0 cm, 15,0° | 0,00 m | 1,1 cm / 0,05° | Đạt |

**`survey_2`** (kiểm độc lập, không dùng để chọn tham số): 12/12.

| Điểm | Lệch đặt | Lệch thực tế | Hội tụ sau | Sau hội tụ: max vị trí / yaw | Kết quả |
|---|---|---|---|---|---|
| Home (42; 3; 0°) | (+0,3; +0,4; +15°) | 50,0 cm, 15,0° | 0,00 m | 2,1 cm / 0,04° | Đạt |
| Home (42; 3; 0°) | (−0,3; −0,4; −15°) | 50,0 cm, 15,0° | 0,00 m | 2,3 cm / 0,05° | Đạt |
| Home (42; 3; 0°) | (+0,4; −0,3; +15°) | 50,0 cm, 15,0° | 0,00 m | 2,0 cm / 0,06° | Đạt |
| Home (42; 3; 0°) | (−0,4; +0,3; −15°) | 50,0 cm, 15,0° | 0,00 m | 2,1 cm / 0,05° | Đạt |
| Giữa L2 (22,8; 9; 180°) | (+0,3; +0,4; +15°) | 56,6 cm, 15,0° | 0,00 m | 1,4 cm / 0,07° | Đạt |
| Giữa L2 (22,8; 9; 180°) | (−0,3; −0,4; −15°) | 53,1 cm, 15,0° | 0,00 m | 1,4 cm / 0,07° | Đạt |
| Giữa L2 (22,8; 9; 180°) | (+0,4; −0,3; +15°) | 50,0 cm, 15,0° | 0,60 m | 9,4 cm / 0,54° | Đạt |
| Giữa L2 (22,8; 9; 180°) | (−0,4; +0,3; −15°) | 54,1 cm, 15,0° | 0,00 m | 1,2 cm / 0,06° | Đạt |
| Giữa L1 (22,8; 26,6; 0°) | (+0,3; +0,4; +15°) | 68,0 cm, 15,0° | 0,00 m | 1,5 cm / 0,07° | Đạt |
| Giữa L1 (22,8; 26,6; 0°) | (−0,3; −0,4; −15°) | 47,2 cm, 15,0° | 0,00 m | 1,6 cm / 0,07° | Đạt |
| Giữa L1 (22,8; 26,6; 0°) | (+0,4; −0,3; +15°) | 71,6 cm, 15,0° | 0,00 m | 1,4 cm / 0,07° | Đạt |
| Giữa L1 (22,8; 26,6; 0°) | (−0,4; +0,3; −15°) | 50,0 cm, 15,0° | 0,00 m | 1,7 cm / 0,06° | Đạt |

"Hội tụ sau 0,00 m" nghĩa là ngay lần khớp đầu sau `/initialpose`, sai số đã ≤ 10 cm và giữ suốt 20 m. Ở home, robot còn đứng yên khi được đặt lại vị trí.

### 3.5. Xe thay đổi

**Kịch bản** `config/car_changes.yaml`: 10/28 vị trí xe (36%), dồn quanh giữa hầm (x 18–28), nơi có hai điểm thử giữa lối đi.

| Việc | Xe |
|---|---|
| Dời sang ô bên cạnh | B04 → B03, C04 → C05, D06 → D07 (cùng mẫu xe) |
| Ra về | A06, B07 |
| Mới vào | A08 (`b_black`), D11 (`mpv_white`) |

- Xe thêm có cùng y, cùng hướng với xe cùng mẫu ở cùng dãy trong world gốc.
- Khoảng hở lộ trình `survey` với hộp va chạm (`p5_tools/check_route_cars.py`): 0,998 m khi chạy thẳng, 0,671 m khi quay tại chỗ, như world gốc.

**Ghi bag** (`p5_tools/record_cars.sh` → `record_route.launch.py car_changes:=default`):
- `change_cars.py`: gỡ 5 "ok", thêm 5 "ok", "28 → 28 xe; đổi 10 vị trí";
- lộ trình 420,1 m, RTF 0,997;
- launch mã 0, 0 `[ERROR]`, 0 `[Err]`, không còn tiến trình sót;
- bag `slam/bags/survey_cars` (ngoài git).

**Lidar thấy đúng xe đã đổi** (`p5_tools/cars_seen.py`: điểm scan chiếu theo ground truth, mỗi scan thứ 5, rơi trong hộp va chạm nở 10 cm):

| Xe | Việc | `survey_1` | `survey_cars` |
|---|---|---|---|
| car_A06 | gỡ | 12 080 | 216 |
| car_B04 | gỡ | 25 216 | 1 163 |
| car_B07 | gỡ | 22 537 | 725 |
| car_C04 | gỡ | 25 178 | 1 169 |
| car_D06 | gỡ | 15 175 | 289 |
| car_A08 | thêm | 0 | 10 575 |
| car_B03 | thêm | 0 | 26 533 |
| car_C05 | thêm | 0 | 27 260 |
| car_D07 | thêm | 281 | 14 611 |
| car_D11 | thêm | 0 | 9 450 |

Điểm còn lại ở chỗ xe bị gỡ là mép xe bên cạnh rơi vào phần nở 10 cm.

**Bám vị trí** (rate 1, chạy cùng lúc với lượt thử hội tụ đầu):
- ATE 1,56 cm, max 16,71 cm tại (42,56; 16,25) t = 884 s, RMSE yaw 0,049° (max 0,239°): **đạt**.
- Sai số lớn nhất vẫn ở vùng rẽ đông như mục 3.3. Ở đây nó tăng từ 6,5–9,0 lên 16,7 cm, vì xe `car_B07` (38,15; 20,4), một trong ít vật cản phía tây đoạn này, đã bị gỡ.

**Hội tụ:** chạy 2 lượt.

- Lượt 1: cùng lúc với bám vị trí, 5 hệ song song: 10/12.
- Lượt 2: 4 hệ song song như `survey_1`: **11/12**. Bảng dưới là lượt 2.

| Điểm | Lệch đặt | Lệch thực tế | Hội tụ sau | Sau hội tụ: max vị trí / yaw | Kết quả |
|---|---|---|---|---|---|
| Home (42; 3; 0°) | (+0,3; +0,4; +15°) | 50,0 cm, 15,0° | 0,00 m | 2,0 cm / 0,06° | Đạt |
| Home (42; 3; 0°) | (−0,3; −0,4; −15°) | 50,0 cm, 15,0° | 0,00 m | 1,9 cm / 0,05° | Đạt |
| Home (42; 3; 0°) | (+0,4; −0,3; +15°) | 50,0 cm, 15,0° | 0,00 m | 2,0 cm / 0,06° | Đạt |
| Home (42; 3; 0°) | (−0,4; +0,3; −15°) | 50,0 cm, 15,0° | 0,00 m | 2,0 cm / 0,04° | Đạt |
| Giữa L2 (22,8; 9; 180°) | (+0,3; +0,4; +15°) | 47,2 cm, 15,0° | 0,55 m | 2,2 cm / 0,10° | Đạt |
| Giữa L2 (22,8; 9; 180°) | (−0,3; −0,4; −15°) | 68,0 cm, 15,0° | 0,30 m | 4,0 cm / 0,10° | Đạt |
| Giữa L2 (22,8; 9; 180°) | (+0,4; −0,3; +15°) | 36,0 cm, 15,0° | 0,00 m | 4,1 cm / 0,25° | Đạt |
| Giữa L2 (22,8; 9; 180°) | (−0,4; +0,3; −15°) | 71,6 cm, 15,0° | **7,85 m** | 7,9 cm / 0,64° | **Không đạt** |
| Giữa L1 (22,8; 26,6; 0°) | (+0,3; +0,4; +15°) | 53,2 cm, 15,0° | 0,00 m | 2,3 cm / 0,21° | Đạt |
| Giữa L1 (22,8; 26,6; 0°) | (−0,3; −0,4; −15°) | 60,2 cm, 15,0° | 0,65 m | 9,2 cm / 1,32° | Đạt |
| Giữa L1 (22,8; 26,6; 0°) | (+0,4; −0,3; +15°) | 39,1 cm, 15,0° | 0,00 m | 1,9 cm / 0,25° | Đạt |
| Giữa L1 (22,8; 26,6; 0°) | (−0,4; +0,3; −15°) | 46,1 cm, 15,0° | 0,00 m | 2,1 cm / 0,15° | Đạt |

**Lần trượt: giữa L2, lệch (−0,4; +0,3; −15°).** Trượt ở cả hai lượt (7,15 m và 7,85 m). Diễn biến sai số (robot đi về tây dọc y = 9):

| Quãng đường | x thật | Lượt 2 | Lượt 1 |
|---|---|---|---|
| 0 m (lần khớp đầu) | 22,7 | 5,9 cm | 0,9 cm |
| 0,7–1,5 m | 22,0–21,2 | 19–20 cm, yaw 1,9° | 7–23 cm |
| 1,5–7 m | 21,2–15,9 | giữ 18–20 cm | giữ 23–24 cm |
| 7,5–8,2 m | 15,2–14,5 | về 0,8 cm | về 1,1 cm |

- **Vùng:** L2 từ x ≈ 22 tới x ≈ 15.
- **Nguyên nhân:** lần khớp đầu đúng. Ngay sau đó, robot đi vào đoạn bản đồ còn xe C04 (21,85) và D06 (21,4) mà thực tế đã gỡ, và có xe mới ở C05 (26,65), D07 (24,2) mà bản đồ không có. Khớp với bản đồ kéo vị trí lệch khoảng 20 cm. Vị trí giữ lệch vì scan định vị sau khớp với scan định vị trước (đã lệch). Qua khỏi vùng đổi xe (x < 15) thì bắt lại ngay.
- Ở các lần thử khác cùng chỗ, độ lệch vào vùng này không làm hỏng (2,2–4,1 cm). Lần trượt phụ thuộc hướng lệch ban đầu.
- Khi bám vị trí liên tục (không đặt lại vị trí) qua vùng đổi xe thì không bị: L2 x 14–27 sai số lớn nhất 1,7 cm, cả vùng giữa hầm x 18–28 lớn nhất 3,3 cm (lượt bám vị trí ở trên).

### 3.6. Sự cố trong phase

1. **Đặt vị trí ban đầu sau `--start-offset` không xác định được độ lệch thật.**
   - Scan được xử lý đầu tiên không cố định: có lần trễ 1,4 s, robot đã đi thêm 0,7 m, nên độ lệch thật lên 1,07 m thay vì 0,5 m.
   - Tách bạch khỏi kết quả: đổi sang phát `/initialpose` giữa chừng (`reinit_at`). Chấm từ lúc phát, vì tin `/pose` của scan đầu dùng vị trí mới có thể mang tem sớm hơn `/initialpose` tới 0,3 s (bài học 34).
   - Mọi kết quả ở mục 3.2–3.5 dùng cách mới; các lượt dùng cách cũ đã xoá.
2. **`/tf_static` phát bằng `ros2 bag play` riêng mất ngay.** Tiến trình đó thoát sau khi phát, tin latched mất theo; `trajectory_logger` khởi động sau không có TF tĩnh (0 dòng quỹ đạo). Thay bằng `static_transform_publisher` đọc từ bag, sống suốt lần chạy (bài học 34).
3. **Định vị nhảy về (0; 0) (lỗi của slam_toolbox 2.8.5, bài học 33).**
   - Với v7 (có `check_min_dist_and_heading_precisely: true`), cả 3 bag chạy cả lộ trình đều nhảy, lúc robot quay đầu trong ô gạch chéo:
     - `survey_1`: t = 671 s, ô B (21,35; 20,94);
     - `survey_2`: t = 316 s, ô C (14,65; 14,66);
     - `survey_3`: t = 112 s, ô C (33,85; 14,65).
   - Vị trí về đúng (0,00; 0,00), hướng vẫn đúng, rồi giữ ở đó; ATE 24–34 m. Không có dòng log nào.
   - Chạy lại 400 s đầu của `survey_3`:
     - v7 lần này không nhảy (thời điểm không lặp lại);
     - buffer 10 thì nhảy ở t = 329 s;
     - buffer 40 không nhảy (chạy cả bag: ATE 2,73 cm).
   - Mọi lần nhảy đều xảy ra khi có xử lý scan lúc quay tại chỗ.
   - Đã đọc phần xoá scan định vị và bộ giải Ceres nhưng chưa tìm ra chỗ lỗi. Nghi lỗi bộ nhớ khi xoá scan cũ khỏi đồ thị.
   - Xử lý: bỏ `check_min_dist_and_heading_precisely: true` (v7d). Không xử lý scan khi quay tại chỗ: 0 lần nhảy trên 3 bag × 420 m, cộng bag `survey_cars`, cộng lượt trực tiếp 126 m.
4. **Thử trực tiếp lần 1 treo ở bước dừng script ghi quỹ đạo** (lỗi bộ thử, không phải lỗi launch).
   - Tiến trình nền trong shell không tương tác bị đặt SIGINT = bỏ qua (bài học 17). Chạy lại thì dùng `env --default-signal=INT`.
   - `trajectory_logger.py` chạy qua `ros2 run` trong bộ thử vẫn không thoát sau SIGINT; AI dừng bằng SIGTERM. Trong các launch bàn giao, node này chạy qua `gz_guard.py` và tắt bình thường.
   - `initial_pose.py` phát trước khi có `/clock` nên tem bằng 0; đã sửa: chờ `/clock` khi `use_sim_time`.
5. **AI tự dừng nhầm lệnh của mình hai lần** do `kill`/`pgrep` theo mẫu khớp luôn shell đang chạy lệnh (bài học 35). Không ảnh hưởng dữ liệu.

### 3.7. Chạy trực tiếp cùng mô phỏng

`p5_tools/live_test.sh` chạy `localization.launch.py gui:=false rviz:=false route:=loop server_cpu_render:=true` trong pseudo-terminal, domain và partition riêng.

| Việc | Kết quả |
|---|---|
| Nạp bản đồ, TF | `map → odom` có ở t = 2,0 s mô phỏng; `/map` 914 × 699 ô (dựng từ posegraph) |
| Cây TF (view_frames) | `map → odom → wheel_odom → base_footprint → base_link → lidar_link, imu_link, bánh`; mỗi frame một cha |
| Lái vòng `loop` | 126,0 m, RTF 0,938 |
| `/initialpose` lệch giữa chừng (t = 57,2 s, robot giữa L2 đi về tây) | Khai lệch (+0,3; +0,4; +15°) so với vị trí đọc lúc trước. Bộ thử đọc ground truth ~2,7 s trước khi phát, nên lệch thật 1,41 m và 15°. Lần khớp đầu sau đó lệch 0,8 cm: hội tụ ngay |
| Bám vị trí từ lúc đặt lại tới hết vòng | 105,9 m: ATE 1,53 cm, max 5,58 cm, RMSE yaw 0,024° |
| Ctrl-C | launch mã 0, tắt sau 1,3 s, 0 `[ERROR]`, 0 `[WARN]`; không còn tiến trình nào của launch |

Độ lệch 1,41 m nằm ngoài cửa sổ ±0,5 m của lần khớp đầu. Lần này bắt lại được nhờ khép vòng (tìm trong 8 m), nhưng không đảm bảo: ngoài ±0,5 m thì nên đặt lại vị trí chính xác hơn (mục 5).

## 4. Bằng chứng: cách làm lại

Script thử nằm ngoài git ở `slam/results/p5_tools/` (xem README trong đó). Kết quả ở `slam/results/p5/`.

```bash
cd slam && source /opt/ros/jazzy/setup.bash && source install/setup.bash
# Bám vị trí cả bag (mỗi lần chạy song song một ROS_DOMAIN_ID riêng, bài học 23)
ROS_DOMAIN_ID=201 ros2 launch m12_slam localization_bag.launch.py bag:=$PWD/bags/survey_1 initial_pose:=42.0,3.0,0.0 out:=$PWD/results/p5/track2/v7d_s1
ros2 run m12_slam evaluate.py --loc results/p5/track2/v7d_s1 --bag bags/survey_1
# 12 lần thử hội tụ (4 song song), bảng tóm tắt
results/p5_tools/run_trials.sh $PWD/bags/survey_2 $PWD/results/p5/conv_s2 4 161 home:3 L2:977.4 L1:1102.7
python3 results/p5_tools/summarize.py results/p5/conv_s2
# Ghi bag xe đổi; thử trực tiếp
results/p5_tools/record_cars.sh survey_cars
results/p5_tools/live_test.sh
```

### Kiểm file gốc

```text
$ git diff --stat
(rỗng)
$ git status --porcelain
?? CLAUDE.md
?? slam/
```

## 5. Việc tồn đọng và cần người phụ trách quyết

| Việc | Đề xuất |
|---|---|
| **Xe thay đổi, hội tụ 11/12** (mục 3.5): một lần thử giữa L2 hội tụ sau 7,85 m (ngưỡng 5 m), trong vùng đổi xe | (A) Chấp nhận, ghi vào giới hạn của bàn giao: khi xe đổi nhiều quanh chỗ đặt lại vị trí, slam_toolbox có thể giữ lệch ~20 cm cho tới khi ra khỏi vùng đổi. Bám vị trí liên tục vẫn đạt. (B) Thử thêm tham số, ví dụ `scan_buffer_size` 1–2 hoặc nâng `link_match_minimum_response_fine`. Ước tính thêm 30–60 phút và có thể làm xấu phần bám vị trí. AI nghiêng về (A), vì ROADMAP cho phép "ghi rõ vùng và nguyên nhân". **Đã quyết: A** (29/11/2026). Giới hạn đã có trong ROADMAP mục 8 (chuyển vào `HANDOVER.md` ở Phase 6) và `REPORT.md` mục 6.3 |
| **Lỗi nhảy về (0; 0)** của slam_toolbox khi xử lý scan lúc quay tại chỗ (mục 3.6, sự cố 3) | Đã né bằng tham số. Ghi vào bàn giao: không bật `check_min_dist_and_heading_precisely`. Nếu Nav cần định vị khi quay tại chỗ thì nên cân nhắc AMCL (D7) |
| Nhịp cập nhật ~0,9 m, không cập nhật khi quay tại chỗ (bài học 32) | Ghi vào bàn giao. Với odometry tốt thì không ảnh hưởng (bám vị trí 1,2–1,6 cm); robot thật trượt bánh khi quay thì sai số sau mỗi lần quay sẽ lớn hơn |
| Đặt lại vị trí lệch > 0,5 m | Cửa sổ khớp đầu chỉ ±0,5 m, ±20°. Lệch 1,41 m bắt lại được nhờ khép vòng (mục 3.7), nhưng không đảm bảo. Ghi vào bàn giao |
| Tham số localization chọn trên mô phỏng (nhiễu σ 1 cm, odom lý tưởng) | Robot thật phải thử lại, như smear của Phase 4 |
| Chưa xem định vị trên desktop (rviz) | Không bắt buộc. Người phụ trách chạy `ros2 launch m12_slam localization.launch.py gui_engine:=ogre server_cpu_render:=true` (có `DISPLAY`) để xem và thử nút "2D Pose Estimate" |

## 6. Xác nhận của người phụ trách SLAM

- Cấu hình localization (`config/slam_localization.yaml`, bộ v7d): **đồng ý** (29/11/2026)
- Xe thay đổi, hội tụ 11/12 (mục 5): **phương án A**, chấp nhận và ghi vào giới hạn bàn giao (29/11/2026)
- Nghiệm thu Phase 5: **đồng ý kết thúc Phase 5** (29/11/2026)
