# Báo cáo chất lượng bản đồ SLAM — hầm B2

Mục 1–5 là Phase 4 (đánh giá định lượng, chốt bản đồ), mục 6 là Phase 5 (định vị trên bản đồ). Chi tiết lệnh và số liệu thô nằm trong biên bản `acceptance/phase4.md`, `acceptance/phase5.md`.

## 1. Bản đồ bàn giao

| File | Nội dung |
|---|---|
| `slam/maps/b2_garage.pgm`, `.yaml` | Bản đồ SLAM có 28 xe, 0,05 m/ô, 914 × 699 ô, chuẩn `nav2_map_server` (trinary, `free_thresh: 0.196`) |
| `slam/maps/b2_garage.posegraph`, `.data` | Posegraph slam_toolbox của cùng lần quét, dùng cho slam_toolbox localization (Phase 5) |
| `slam/maps/b2_structure.pgm`, `.yaml` | Bản chỉ có kết cấu (tường, cột, tủ robot), sinh từ SDF, không quét. Để tham khảo (D5) |

- **Khung toạ độ:** khung `map` trùng khung world của Gazebo (D6), áp dụng cho cả ảnh lẫn posegraph. Toạ độ đọc trên bản đồ là toạ độ trong `worlds/parking.sdf`. Ví dụ tâm cột B2-B3 đo được ở (22,792; 17,798), SDF ghi (22,8; 17,8).
- **Nguồn:** slam_toolbox chế độ sync, chạy trên bag `survey_3` (lộ trình `survey`, 420 m, 2 vòng), tham số `src/m12_slam/config/slam_mapping.yaml` bản Phase 4.
- **Cách chọn:** đánh giá cả 3 bag và chỉ giữ bản đạt mọi tiêu chí. Cả 3 đều đạt; chọn bản có ATE đồ thị nhỏ nhất (`export_map.py`).

![Bản đồ bàn giao chồng lên hình học SDF](acceptance/img/phase4_map_b2_garage.png)

Chú thích ảnh: trắng là ô trống, đen là vật cản, tím xám là ô chưa biết. Viền đỏ là hộp kết cấu cắt ở 0,60 m, viền cam là lát cắt mesh xe ở 0,60 m. Đường xanh dương là quỹ đạo, đoạn xanh lá là các cạnh khép vòng của posegraph.

## 2. Chỉ số (3 bag)

Ground truth gồm `/ground_truth/odom` trong bag và hình học SDF cắt ở độ cao lidar 0,60 m. So trực tiếp trong khung world, không căn chỉnh thêm.

| Tiêu chí | Ngưỡng | `survey_1` | `survey_2` | **`survey_3` (bàn giao)** |
|---|---|---|---|---|
| 1. ATE — quỹ đạo trực tuyến / đồ thị | ≤ 10 cm | 2,15 / 1,92 cm | 2,15 / 1,82 cm | **1,35 / 1,12 cm** |
| 2. Sai số lớn nhất — trực tuyến / đồ thị | ≤ 25 cm | 4,60 / 5,01 cm | 4,55 / 4,28 cm | **2,99 / 2,65 cm** |
| 3. RMSE yaw — trực tuyến / đồ thị | ≤ 2° | 0,046 / 0,054° | 0,045 / 0,054° | **0,036 / 0,033°** |
| 4. Ô vật cản cách vật cản thật ≤ 10 cm | ≥ 90% | 100% | 100% | **100%** (≤ 5 cm: 100%) |
| 5. Liên thông (nở 0,4 m) từ home tới 14 ô gạch chéo, 2 lối đi, 2 vùng rẽ | có | 34/34 | 34/34 | **34/34** |
| Vị trí 15 cột: trung bình / lớn nhất | ≤ 5 / ≤ 10 cm | 1,48 / 3,66 cm | 1,61 / 3,10 cm | **0,82 / 1,87 cm** |
| Kích thước hầm (45,6 × 34,6 m) | sai ≤ 10 cm | 45,600 × 34,607 | 45,600 × 34,605 | **45,601 × 34,597** |
| Khung: tâm cột B2-B3 so với (22,8; 17,8) | ≤ 10 cm | 1,08 cm | 1,40 cm | **0,83 cm** |
| Xe: thấy thân xe ở đầu quay ra lối đi | 28/28 | 28/28 | 28/28 | **28/28** (thấp nhất 98% bề ngang) |
| Khung `map` ở scan đầu so với ground truth | ≤ 2 cm, 0,5° | 0,001 cm, 0,002° | như bên trái | như bên trái |
| Chênh vị trí cột giữa 3 bag | (Phase 3: ≤ 5 cm) | 24 trục đo ở cả 3 bag: lớn nhất 2,3 cm, trung bình 1,0 cm | | |

Giải thích các tiêu chí:

- **Quỹ đạo trực tuyến** là TF `map → base_footprint` tại mỗi scan, tức điều SLAM biết ngay lúc chạy. **Quỹ đạo đồ thị** là tư thế đã tối ưu cuối cùng của 460 đỉnh posegraph; bản đồ được dựng từ các tư thế này.
- **Vật cản thật:** tường, cột, tủ robot là hộp SDF. Xe là lát cắt mesh hiển thị ở 0,60 m (gpu_lidar quét theo mesh hiển thị), tô kín bằng bao lồi.
- **Cột và tường** được đo trên **điểm scan thô** chiếu theo tư thế posegraph, không đo trên lưới 5 cm. Cột giữa đo tâm (x, y). Cột sát tường chỉ lộ 0,6 × 0,3 m và mặt bên thường bị xe đỗ sát che, nên đo y theo mặt trước; x chỉ đo khi thấy mặt bên (4–6 trong 10 cột sát tường, tuỳ bag). Cột B2-A3, B2-C4 nằm trong khe sâu 4 m giữa hai xe, chỉ có 17 điểm, nhưng vẫn đủ đo y.
- **Phủ:** tỉ lệ ô chưa biết trong lối đi L1, L2 và vùng rẽ đông là 0%, vùng rẽ tây 2,0%, 14 ô gạch chéo 0,23%. Riêng 3 m trước lối vào là 27% (giới hạn, mục 5).

Vị trí cột trên bản đồ so với SDF (cm, dx / dy; "–" là trục không đủ điểm):

| Cột | SDF | `survey_1` | `survey_2` | `survey_3` | Chênh x | Chênh y |
|---|---|---|---|---|---|---|
| B2-A1 | (6,3; 34,6) | −2,3 / −2,9 | −2,4 / −2,0 | −1,4 / −1,3 | 1,0 | 1,6 |
| B2-A2 | (14,55; 34,6) | −2,0 / −1,5 | −2,1 / −1,6 | −1,6 / −0,7 | 0,4 | 0,9 |
| B2-A3 | (22,8; 34,6) | – / −1,0 | – / −1,1 | – / −0,4 | – | 0,7 |
| B2-A4 | (31,05; 34,6) | – / −0,1 | – / −0,3 | – / −0,1 | – | 0,3 |
| B2-A5 | (39,3; 34,6) | – / +0,4 | −2,3 / +0,6 | – / +0,7 | – | 0,4 |
| B2-B1 | (6,3; 17,8) | −0,7 / −2,8 | −0,9 / −2,2 | −1,0 / −1,1 | 0,2 | 1,7 |
| B2-B2 | (14,55; 17,8) | −0,5 / −1,9 | −0,8 / −1,7 | +0,0 / +0,0 | 0,8 | 1,9 |
| B2-B3 | (22,8; 17,8) | −0,5 / −1,0 | −0,9 / −1,1 | −0,8 / −0,2 | 0,4 | 0,9 |
| B2-B4 | (31,05; 17,8) | −0,7 / −0,3 | −1,1 / −0,2 | −0,7 / +0,1 | 0,4 | 0,5 |
| B2-B5 | (39,3; 17,8) | −0,6 / −0,2 | −1,1 / +0,1 | −0,7 / +0,7 | 0,5 | 0,9 |
| B2-C1 | (6,3; 0) | – / −2,8 | +0,7 / −2,7 | – / −0,9 | – | 1,9 |
| B2-C2 | (14,55; 0) | +1,4 / −1,9 | +0,8 / −1,6 | −0,9 / −0,4 | 2,3 | 1,5 |
| B2-C3 | (22,8; 0) | – / −1,2 | – / −1,4 | – / −0,1 | – | 1,4 |
| B2-C4 | (31,05; 0) | – / −0,8 | – / −0,8 | – / +0,5 | – | 1,4 |
| B2-C5 | (39,3; 0) | +0,0 / −0,0 | +0,0 / +0,0 | −0,4 / +0,8 | 0,4 | 0,8 |

Mặt trong 4 tường của bản bàn giao (đo bằng khớp đường thẳng trên điểm thô):

| Tường | Lệch so với SDF | Góc xoay |
|---|---|---|
| Tây (x = 0) | −0,8 cm | +0,008° |
| Đông (x = 45,6) | −0,7 cm | +0,001° |
| Nam (y = 0) | +0,1 cm | +0,024° |
| Bắc (y = 34,6) | −0,2 cm | +0,024° |

## 3. Bản chỉ có kết cấu

`b2_structure` do `gt_map_from_sdf.py --no-cars` sinh từ `worlds/parking.sdf` và `models/` (không sửa file nào), lát cắt ở 0,60 m, cùng khung world, 0,05 m/ô.

- Ô vật cản là ô có ít nhất 1 cm² bị chiếm, nên vật cản hơi phình ra (tối đa nửa ô).
- Ô trống là sàn hầm cộng sân 5 × 4 m ngoài lối vào. Còn lại là chưa biết.

Kết quả chồng lên bản SLAM:

- Ô vật cản của bản SLAM không nằm sát xe: 100% cách kết cấu thật ≤ 10 cm.
- Ô biên kết cấu giáp sàn nằm trong vùng SLAM đã quan sát: 96,7% có ô vật cản SLAM trong 10 cm (97,9% nếu bỏ đoạn sát xe). Phần còn lại đều là mặt bị che, không phải lệch: mặt cột khuất sau xe, mặt sau tủ robot cách tường đông 15 cm, khe giữa cột sát tường và xe.

`nav2_map_server` nạp cả hai file không lỗi. `/map` nhận được khớp file từng ô, `origin` khớp yaml, frame `map`.

## 4. Đã cải thiện gì so với Phase 3

| | Phase 3 (3 bag) | Phase 4 (3 bag) |
|---|---|---|
| Sai số lớn nhất của quỹ đạo trực tuyến (trôi vòng 1) | 8,5–16,5 cm | 3,0–4,6 cm |
| ATE đồ thị | 2,2–4,6 cm | 1,1–1,9 cm |
| Cột: trung bình / lớn nhất | 1,2–3,6 / tới 7,3 cm | 0,8–1,6 / tới 3,7 cm |
| Xoay của bản đồ (tường) | tới +0,12° | ≤ +0,05° |
| Chênh cột giữa 3 bag | tới 5,9 cm | tới 2,3 cm |

Chỉ đổi một tham số: `correlation_search_space_smear_deviation` 0,1 → 0,02 m (độ nhoè của lưới tương quan khi khớp scan liên tiếp). Lộ trình và bag giữ nguyên.

Nguyên nhân lệch −x có hệ thống của Phase 3:

- **Không do cảm biến.** Chiếu 1201 scan bằng ground truth lên tường và cột SDF (125 000 điểm) thì lidar không lệch vị trí (< 0,1 mm), không lệch góc (0,0003°), không lệch thời gian. Sai số RMS 0,88 cm, đúng bằng nhiễu mô phỏng σ = 1 cm.
- **Do khớp scan.** Bản đồ Phase 3 của bag 1 và 3 bị **xoay** khoảng +0,08° quanh home: sai số tăng theo khoảng cách tới home, cả 4 tường cùng xoay một chiều. Ở đầu tây, xoay này thành (−3; −4) cm. Khép vòng không gỡ được vì vòng đã nhất quán sẵn. Phần −x là thành phần của phép xoay đó.
- **Phần còn lại** sau khi chỉnh là xoay ≤ +0,05° (≤ 1,5 cm ở đầu tây), vẫn luôn cùng chiều dương ở mọi lượt thử. Chưa rõ nguồn gốc; có thể do lượng tử góc trong Karto. Không ảnh hưởng tiêu chí.

## 5. Giới hạn đã biết (đã chuyển vào `HANDOVER.md` mục 11)

- **Lối vào:** tia lidar đi ra sân không tường nên trả `inf`. Nêm khoảng 1,5 m trước khe lối vào và bản thân khe là ô chưa biết (27% vùng 3 m sát lối vào). Phase 3 đã chấp nhận theo phương án A.
- **Xe** trong bản đồ là trạng thái lúc quét. Ở 0,60 m, lát cắt mesh xe dáng SUV hở ở đầu xe (vòm bánh cao hơn mặt quét), nên tia lọt vào trong và trong thân xe có ô trống lẻ. Bao xe vẫn đúng: 28/28 xe thấy ≥ 98% bề ngang đầu xe.
- **Lidar 2D chỉ thấy vật ở độ cao 0,60 m.**
- **Topic `/map` trực tiếp** của slam_toolbox lệch nửa ô (2,5 cm). File yaml đã sửa (bài học 24).
- **Tham số chỉnh trên mô phỏng:**
  - odometry và IMU mô phỏng lý tưởng;
  - nhiễu lidar σ = 1 cm, và smear 0,02 m chọn theo nhiễu này (nên ≥ 2 lần nhiễu); robot thật nhiễu lớn hơn thì phải tăng;
  - không có tham số nào dựa vào việc tin odometry hơn. `distance_variance_penalty`, `angle_variance_penalty` giữ như Phase 3.
- **Độ lặp lại:** SLAM sync trên bag chỉ cho đồ thị giống hệt nhau khi xử lý cùng chuỗi scan. Nếu lần phát bag bỏ mất vài scan đầu (máy quá tải), đồ thị khác đi, ATE dao động khoảng ±0,7 cm (bài học 26).

## 6. Định vị trên bản đồ (Phase 5)

slam_toolbox chế độ localization nạp `maps/b2_garage.posegraph` (D7) và phát TF `map → odom`. Tham số: `config/slam_mapping.yaml` rồi `config/slam_localization.yaml`. Quỹ đạo định vị (TF `map → base_footprint` tại mỗi scan) được so thẳng với ground truth ở khung world, không căn chỉnh.

### 6.1. Kết quả

| Tiêu chí | Ngưỡng | Kết quả |
|---|---|---|
| Bám vị trí cả lộ trình 420 m, khởi tạo ở home: ATE / max / RMSE yaw | ≤ 10 cm / ≤ 25 cm / ≤ 2° | `survey_1` 1,28 / 7,47 cm / 0,030°; `survey_2` 1,34 / 9,01 cm / 0,029°; `survey_3` 1,21 / 6,49 cm / 0,028° |
| Hội tụ: 3 điểm (home, giữa L1, giữa L2) × 4 hướng lệch 0,5 m và 15°, đặt bằng `/initialpose` | ≤ 5 m ở 12/12 | `survey_1` 12/12 (xa nhất 0,30 m), `survey_2` 12/12 (xa nhất 0,60 m); 21/24 lần hội tụ ngay ở scan đầu |
| Sau hội tụ (20 m) | ≤ 10 cm, ≤ 2° | ≤ 9,4 cm, ≤ 0,87° |
| Xe thay đổi (10/28 vị trí xe đổi): bám vị trí | như trên | ATE 1,56 cm, max 16,7 cm, RMSE yaw 0,049° |
| Xe thay đổi: hội tụ | 12/12 | **11/12**; lần trượt hội tụ sau 7,85 m (mục 6.3) |
| Chạy trực tiếp cùng mô phỏng, vòng 126 m, đặt lại vị trí lệch 1,4 m và 15° | — | hội tụ ngay; ATE 1,53 cm, max 5,6 cm |

`survey_3` là bag đã dựng bản đồ, nên dòng `survey_3` không độc lập. Tham số được chọn trên `survey_1`; `survey_2` và `survey_cars` là kiểm độc lập.

Sai số > 5 cm khi bám vị trí chỉ có ở 0,4–0,9% số dòng, đều ở vùng rẽ đông (x = 42,6; y 13–19) khi robot đi về nam. Đoạn này ít vật cản chặn theo y.

### 6.2. Tham số localization khác mapping

Với tham số y hệt lúc lập bản đồ, chỉ 2/12 lần thử hội tụ đạt. Bộ chốt đổi 4 tham số:

| Tham số | Mapping | Localization | Vì sao |
|---|---|---|---|
| `loop_match_minimum_chain_size` | 10 | 3 | Cũng là độ dài chuỗi scan bản đồ tối thiểu để nối vào scan định vị. Đỉnh bản đồ cách nhau ~0,9 m, nên với 10 thì gần như không bao giờ nối được |
| `scan_buffer_size` | 40 | 3 | Bớt sức nặng của các scan định vị cũ (mang độ lệch cũ) so với bản đồ |
| `correlation_search_space_dimension` | 0,5 (±0,25 m) | 1,0 (±0,5 m) | Lần khớp đầu sau khi đặt vị trí chỉ tìm trong cửa sổ này |
| `coarse_angle_resolution` | 2° | 1° | Lệch 15° với lưới 2° để lại ~0,8° lệch |

Smear 0,02 và mọi tham số khớp khác giữ như mapping.

### 6.3. Xe thay đổi

- Kịch bản `config/car_changes.yaml` đổi 10/28 vị trí xe lúc mô phỏng chạy, dồn quanh giữa hầm (x 18–28):
  - 3 xe dời sang ô bên cạnh;
  - 2 xe ra về;
  - 2 xe mới vào.
- Lidar thấy đúng các thay đổi: điểm scan ở chỗ xe bị gỡ còn 1–5% so với bag cũ, chỗ xe mới từ 0 lên 9 000–27 000 điểm.
- **Bám vị trí liên tục vẫn tốt.** Qua vùng đổi xe sai số không vượt 3,3 cm. Sai số lớn nhất (16,7 cm) ở vùng rẽ đông, cạnh chỗ xe `car_B07` bị gỡ.
- **Đặt lại vị trí ngay trong vùng đổi xe có thể giữ lệch lâu.** Lần trượt (giữa L2, lệch (−0,4; +0,3; −15°)):
  - lần khớp đầu đúng;
  - đi vào đoạn bản đồ còn xe đã gỡ (C04, D06) và thiếu xe mới (C05, D07) thì vị trí bị kéo lệch ~20 cm;
  - giữ lệch tới khi ra khỏi vùng đổi xe (7,85 m), rồi về 1 cm.

### 6.4. Giới hạn của định vị

- slam_toolbox chỉ cập nhật vị trí mỗi ~0,9 m đường đi và **không cập nhật khi quay tại chỗ**. Giữa hai lần cập nhật, TF đi theo odometry. Odometry mô phỏng lý tưởng nên không thấy ảnh hưởng; robot thật trượt bánh khi quay thì sai số sau mỗi lần quay sẽ lớn hơn.
- **Không bật `check_min_dist_and_heading_precisely`** (cho cập nhật cả khi quay tại chỗ). Với tham số này, slam_toolbox 2.8.5 thỉnh thoảng nhảy vị trí về đúng (0; 0) lúc robot quay tại chỗ: 3/3 bag chạy cả lộ trình, thời điểm không lặp lại.
- Đặt lại vị trí: cửa sổ khớp đầu ±0,5 m, ±20°. Lệch hơn thì có thể vẫn bắt lại nhờ khép vòng (đã thấy với 1,4 m), nhưng không đảm bảo.
- `/initialpose` chỉ dùng x, y, yaw. slam_toolbox bỏ qua hiệp phương sai và `frame_id`, luôn hiểu là khung `map`.
- Tham số chọn trên mô phỏng (nhiễu lidar σ 1 cm, odometry lý tưởng). Robot thật phải thử lại.
