# Biên bản nghiệm thu Phase 4 — Đánh giá định lượng và chốt bản đồ

Ngày chạy: 29/11/2026. Máy: máy phát triển (VMware, 4 nhân, 5,7 GB RAM, Ubuntu 24.04.5, ROS 2 Jazzy, gz-sim 8.15.0 bản vendor của ROS, slam_toolbox 2.8.5).

Trạng thái: **đã nghiệm thu** (29/11/2026). 11/11 tiêu chí đạt trên cả 3 bag. Posegraph 35 MB trong `slam/maps/`: phương án A, để ở diện được commit (mục 6).

Báo cáo chất lượng cho người đọc ngoài: `../REPORT.md`.

## 1. Đã làm

Theo thứ tự ROADMAP Phase 4 ("Chuyển từ Phase 3"):

1. **Dựng công cụ đo trước.**
   - Bản đồ chuẩn từ SDF có cắt mesh xe.
   - `evaluate.py` đo cột và tường trên điểm scan thô chiếu theo tư thế posegraph.
   - Công cụ C++ đọc posegraph.
   - Tự kiểm công cụ bằng ground truth (mục 3.1).
2. **Chỉnh tham số khớp scan** trên 3 bag sẵn có, 7 bộ × 3 bag (mục 3.3). Chỉ đổi một tham số: `correlation_search_space_smear_deviation` 0,1 → 0,02.
3. **Không cần đổi lộ trình.** Trôi vòng 1 giảm từ 16,5 cm xuống ≤ 4,6 cm sau khi chỉnh. Không ghi lại bag, không đính chính Phase 3.
4. **Đã tìm ra nguyên nhân lệch −x:** không do lidar/URDF (hiệu chỉnh lidar bằng ground truth, mục 3.2), mà do bản đồ bị xoay quanh home vì khớp scan.
5. **Chốt bản đồ:** chạy chính thức rate 1 trên 3 bag, `export_map.py` chọn `survey_3`.

File mới hoặc sửa trong `slam/src/m12_slam/`:

| File | Nội dung |
|---|---|
| `src/posegraph_dump.cpp` | (mới, C++) đọc `<prefix>.posegraph/.data` bằng thư viện Karto của slam_toolbox. Ghi `<out>.scans.csv`: tư thế đã tối ưu, tư thế odom, tư thế lidar và scan thô của mọi đỉnh. Ghi `<out>.edges.csv`: cạnh đồ thị |
| `scripts/b2_geometry.py` | (mới) đọc SDF của repo (chỉ đọc), cắt mọi `<visual>` (hộp, trụ, mesh `.obj`/`.dae`) ở z = 0,60 m. Tô kín lát cắt trên lưới 1 cm: kết cấu theo viền, xe theo bao lồi. Có các vùng quy ước (lối đi, vùng rẽ, ô gạch chéo, home) |
| `scripts/gt_map_from_sdf.py` | (mới) bản đồ chuẩn 0,05 m: `--no-cars` ra bản chỉ có kết cấu |
| `scripts/evaluate.py` | (mới) chỉ số 1–5, cột, tường, kích thước hầm, khung, xe, phủ, khép vòng (đếm từ cạnh posegraph, không suy từ marker như Phase 3), ảnh chồng |
| `scripts/export_map.py` | (mới) đánh giá các kết quả, chỉ giữ bản đạt mọi tiêu chí, chọn ATE đồ thị nhỏ nhất. Ghi `.pgm/.yaml` (có chú thích nguồn) và chép posegraph, rồi kiểm lại file đã ghi |
| `config/slam_mapping.yaml` | `correlation_search_space_smear_deviation` 0,1 → 0,02, dòng `[ĐỔI]` có lý do |
| `CMakeLists.txt`, `package.xml` | Thêm C++ (`posegraph_dump`) và các script mới; thêm phụ thuộc build (slam_toolbox, rclcpp_lifecycle, Eigen, Boost serialization, TBB) và chạy (python3-numpy, python3-scipy, python3-pil) |

File ra:

- `slam/maps/b2_garage.{pgm,yaml,posegraph,data}`: bản đồ bàn giao.
- `slam/maps/b2_structure.{pgm,yaml}`: bản chỉ có kết cấu.
- `slam/docs/REPORT.md`.
- Ảnh `img/phase4_map_b2_garage.png` (bag 3) và `img/phase4_map_survey_{1,2}.png`.

Tài liệu: `docs/ROADMAP.md` (bảng trạng thái, mục "Đã làm", bài học 25–29, lịch sử), `slam/README.md` (mục Đánh giá và bản đồ bàn giao), `acceptance/phase3.md` (một dòng ghi chú ở mục 4, không đổi kết quả nghiệm thu).

Không sửa file nào của môi trường vật lý.

## 2. Bảng tiêu chí

Số đo của bản đồ bàn giao (`survey_3`), kèm khoảng của cả 3 bag. Cả 3 bag đều đạt mọi tiêu chí.

| Tiêu chí | Cách kiểm | Ngưỡng | Số đo thực tế | Kết quả |
|---|---|---|---|---|
| Chỉ số 1: ATE | RMSE vị trí so với `/ground_truth/odom`; quỹ đạo trực tuyến (`trajectory.csv`) và quỹ đạo đồ thị (đỉnh posegraph đã tối ưu) | ≤ 0,10 m | 1,35 / 1,12 cm (3 bag: 1,35–2,15 / 1,12–1,92 cm) | Đạt |
| Chỉ số 2: sai số lớn nhất | max vị trí, hai quỹ đạo | ≤ 0,25 m | 2,99 / 2,65 cm (3 bag: tới 4,60 / 5,01 cm) | Đạt |
| Chỉ số 3: sai số hướng | RMSE yaw, hai quỹ đạo | ≤ 2° | 0,036 / 0,033° (3 bag: tới 0,054°) | Đạt |
| Chỉ số 4: độ chính xác bản đồ | tỉ lệ ô vật cản có tâm cách vật cản thật (lát cắt SDF 0,60 m, lưới 1 cm) ≤ 0,10 m | ≥ 90% | 100% (9425 ô; ≤ 5 cm: 100%). 3 bag: 100% | Đạt |
| Chỉ số 5: liên thông | nở vật cản 0,4 m; đi qua ô trống 8 hướng từ home (42; 3) tới 34 điểm: tâm 14 ô gạch chéo, 5 điểm mỗi lối đi, 5 điểm mỗi vùng rẽ | có | 34/34, cả 3 bag. Điểm dừng lối vào (3; 33) cũng tới được | Đạt |
| Vị trí 15 cột | khớp mô hình cột vào điểm scan thô theo tư thế posegraph (mục 3.1) | TB ≤ 0,05 m, max ≤ 0,10 m | 15 cột, 24 trục: TB 0,82 cm, max 1,87 cm (3 bag: TB 0,82–1,61, max tới 3,66 cm) | Đạt |
| Kích thước hầm | mặt trong 4 tường từ điểm thô, khớp đường thẳng | 45,6 × 34,6 m ± 0,10 m | 45,601 × 34,597 m (3 bag: sai ≤ 0,7 cm) | Đạt |
| Khung toạ độ | tâm cột B2-B3 trên bản đồ | (22,8; 17,8) ± 0,10 m | (22,792; 17,798), lệch 0,83 cm (3 bag: ≤ 1,40 cm) | Đạt |
| Xe | mỗi xe: mép lát cắt mesh ở đầu quay ra lối đi, chia bin 5 cm theo bề ngang; bin có ô vật cản SLAM trong 0,10 m | 28/28 đúng chỗ, thấy thân xe (≥ 50% bề ngang) | 28/28, thấp nhất 98% bề ngang (3 bag như nhau) | Đạt |
| Dùng được với Nav2 | `nav2_map_server` nạp `b2_garage.yaml` (lifecycle configure → activate), nhận `/map`, so từng ô với file | nạp không lỗi, `free_thresh: 0.196`, hiển thị đúng | nạp thành công, 0 dòng ERROR/WARN; `/map` 914 × 699, khớp file từng ô, `origin` khớp yaml, frame `map`; tắt mã 0 | Đạt |
| Bản kết cấu | nạp `b2_structure.yaml` song song (topic `/structure_map`), chồng lên bản SLAM | nạp không lỗi; tường và cột trùng bản SLAM | nạp không lỗi, khớp file từng ô. Ô vật cản SLAM không sát xe: 100% cách kết cấu ≤ 10 cm. Biên kết cấu giáp sàn trong vùng đã quan sát: 96,7% có ô SLAM trong 10 cm; phần còn lại là mặt bị che (mục 3.4) | Đạt |
| File gốc nguyên vẹn | ROADMAP mục 6 | đạt | `git diff --stat` rỗng; chưa track chỉ có `CLAUDE.md`, `slam/` | Đạt |

Đo thêm (tiêu chí của Phase 3, đo lại bằng cách mới):

- Chênh vị trí cột giữa 3 bag: 24 trục đo được ở cả 3 bag, lớn nhất **2,3 cm**, trung bình 1,0 cm. Phase 3 là 5,5 cm theo cách đo lưới, 5,9 cm theo cách đo mới.
- Khung `map` ở scan đầu lệch 0,001 cm, 0,002°.
- Khép vòng: 22–23 cạnh, lần đầu ở t ≈ 896 s.
- Phủ: lối đi và vùng rẽ đông 0%, vùng rẽ tây 2,0%, ô gạch chéo 0,23%, 3 m trước lối vào 27%.

## 3. Số đo chi tiết, sự cố và cách xử lý

### 3.1. Công cụ đo và tự kiểm

- **Bản đồ chuẩn.** Đọc `worlds/parking.sdf`: 29 `<include>` gồm khung hầm và 28 xe.
  - Mỗi `<visual>` được biến đổi về world theo thứ tự scale mesh → pose visual → pose link → pose model, rồi cắt ở z = 0,60 m thành đoạn thẳng.
  - Mesh OBJ (hatchback, Hybrid, suv) và Collada (pickup, đơn vị inch, nhân `<unit meter>` như gz-common) đều có bộ đọc tự viết, không cài thêm gói.
  - Lát cắt cả 28 xe nằm trong hộp va chạm của xe. Pickup dài 5,66 m, khớp hộp va chạm.
  - 15 cột đọc từ visual `pillar_*`. Biển số cột (0,66–0,94 m) không nằm trên mặt cắt.
- **Lát cắt xe dáng SUV** (`suv.obj`: suv, cuv, vf8, vf9) ở 0,60 m bị hở: vòm bánh cao hơn mặt cắt, khoang máy không có mặt trong, nên tô chẵn-lẻ để trống đầu xe (vùng tô chỉ còn 57–70% hộp bao).
  - Vật cản thật là cả thân xe, nên xe được tô bằng **bao lồi** của lát cắt.
  - Ảnh kiểm (thư mục tạm của phiên): mọi xe kín.
  - Tia lidar thật vẫn lọt vào những chỗ hở này, nên trong thân xe trên bản đồ SLAM có ô trống lẻ (Phase 3 đã thấy). Xem bài học 28.
- **posegraph_dump.** Nạp `Mapper` và `Dataset` như slam_toolbox khi deserialize.
  - Phải đăng ký lidar của `Dataset` vào `SensorManager` trước khi gọi `GetLaserRangeFinder()`, nếu không sẽ ném `karto::Exception` (bài học 27).
  - Kết quả: 460 đỉnh, 564–566 cạnh. Đỉnh đầu (42,0000; 3,0000; 0,00007 rad) trùng home.
- **Tự kiểm evaluate.py:**

  | Thử | Kết quả |
  |---|---|
  | Chấm chính bản đồ chuẩn có xe | chỉ số 4 = 100%, liên thông 34/34, xe 28/28 |
  | Chấm bản chỉ có kết cấu | xe 0/28 (phép kiểm xe phân biệt được) |
  | Scan thô của bag 2 chiếu bằng **ground truth** | 15 cột lệch 0,00 cm; tường lệch ≤ 0,04 cm, xoay ≤ 0,0005°; kích thước 45,5997 × 34,5994 m |
  | Cùng điểm, dời +3 cm theo x và xoay 0,1° quanh home | tường tây +0,51 cm (kỳ vọng +0,50), nam −3,35 cm (−3,35), mọi tường xoay 0,100–0,101°; cột B2-B1 (+0,46; −6,21) cm (kỳ vọng (+0,42; −6,23)) |

- **Cột.** Lấy điểm trong cửa sổ quanh cột (cột sát tường: bỏ dải 8 cm sát tường), bỏ điểm trong hộp bao xe nở 5 cm.
  - Khớp (dx, dy) của mô hình cột: 4 mặt cho cột giữa, 3 mặt (2 bên + mặt trước) cho cột sát tường. Tìm thô bước 1 cm trong ±15 cm, rồi bình phương nhỏ nhất (soft-L1, thang 2 cm).
  - Một trục chỉ tính khi có ≥ 10 điểm inlier (< 4 cm) trên mặt vuông góc với trục đó.
  - Ngưỡng ban đầu là 20. Sau lần chấm đầu thấy cột B2-A3, B2-C4 (khe sâu 4 m giữa hai xe) chỉ có 17 điểm, nên hạ xuống 10: với nhiễu σ 1 cm, trung bình 10 điểm sai khoảng 0,3 cm. Đổi ngưỡng không đổi bản được chọn.
  - RMS inlier 0,8–1,3 cm, tức bằng nhiễu lidar.
- **Tường.** Điểm trong ±15 cm quanh mặt trong; bỏ lối vào, tủ robot, đoạn ±0,6 m quanh cột, hộp bao xe nở 10 cm. Khớp đường thẳng (soft-L1), báo vị trí tại giữa đoạn và góc xoay.

### 3.2. Lệch −x có hệ thống: nguyên nhân

**Thử 1: hiệu chỉnh lidar bằng ground truth (bag `survey_2`).**

- Dữ liệu: 1201 scan (1/10), chiếu bằng `/ground_truth/odom` nội suy đúng tem, chỉ giữ 125 420 điểm cách hộp kết cấu < 15 cm và xa xe.
- Khớp bình phương nhỏ nhất các tham số: vị trí lidar (dx, dy), góc dθ, lệch thời gian dt, hệ số tầm.

| Tham số | Kết quả |
|---|---|
| dx, dy | −0,01 / +0,00 cm |
| dθ | +0,0003° |
| dt | 0,0 ms |
| hệ số tầm | 0 |
| RMS dư | 0,879 cm (= nhiễu σ 1 cm) |

Kết luận: URDF, sensor Gazebo, tem thời gian và `scan_decimator` đều đúng.

**Thử 2: sai số đỉnh đồ thị theo thời gian (bản Phase 3, bag 1).**

- Sai số bằng 0 ở home, tăng dần theo khoảng cách tới home, tới (−4; −5) cm ở đầu tây. Yaw lệch +0,03…+0,10° từ đầu L2 của vòng 1.
- Khớp với phép xoay +0,086° quanh (42; 3):
  - tại (3; 30): (−4,0; −5,8) cm;
  - tại (42,5; 20,7): (−2,7; 0) cm.
- 4 tường cùng xoay +0,06…+0,12° (bag 1, 3). Bag 2 gần như không xoay.
- Kết luận: phần −x là thành phần của phép xoay. Yaw trôi sớm trong vòng 1, cả vòng vẫn nhất quán, nên khép vòng không gỡ được.

**Sau khi chỉnh:** xoay còn +0,001…+0,052°. Mọi lượt thử đều xoay cùng chiều dương, nguồn chưa rõ (ghi ở mục 5).

### 3.3. Chỉnh tham số

Cách chạy:

- `mapping_from_bag.launch.py` trên 3 bag song song, mỗi bag một `ROS_DOMAIN_ID`, rate 4, 2 bộ tham số cùng lúc. Mỗi lượt khoảng 5,5 phút.
- Rate 4 hợp lệ vì sync xử lý đủ mọi scan: thử bag 2 với tham số Phase 3 ở rate 4 (chạy riêng) cho 460 đỉnh trùng bản rate 1 tới từng chữ số (lệch x, y, yaw = 0).

Chọn tham số để thử:

- Lưới tương quan của Karto có ô 1 cm, nhoè Gauss σ = `correlation_search_space_smear_deviation`, rồi lượng tử về byte.
- Với σ = 0,1 m, dời 1 cm chỉ đổi đáp ứng khoảng 0,5% (≈ 1 mức byte), nên rất nhiều tư thế hoà điểm.
- Vì vậy thử σ nhỏ dần.

Kết quả chấm bằng `evaluate.py` hiện tại:

| smear (m) | ATE đồ thị TB / max (cm) | Max đồ thị (cm) | Max trực tuyến (cm) | Cột TB / max (cm) | Xoay tường TB, bag 1 / 2 / 3 (°) | Chênh cột giữa bag max / TB (cm) |
|---|---|---|---|---|---|---|
| 0,1 (Phase 3) | 3,76 / 4,62 | 8,38 | 16,53 | 3,13 / 7,30 | +0,068 / −0,003 / +0,089 | 5,92 / 2,76 |
| 0,05 | 4,20 / 4,81 | 8,19 | 10,24 | 3,45 / 7,47 | +0,092 / +0,073 / +0,103 | 2,83 / 1,36 |
| 0,03 | 2,36 / 3,95 | 7,76 | 7,15 | 2,00 / 6,71 | +0,095 / +0,030 / +0,031 | 3,53 / 1,66 |
| 0,03 + `fine_search_angle_offset` 0,02° | 2,77 / 3,77 | 7,32 | 7,92 | 2,37 / 6,21 | +0,038 / +0,070 / +0,054 | 2,74 / 1,31 |
| 0,025 | 1,45 / 1,71 | 4,16 | 4,84 | 1,18 / 3,01 | +0,035 / +0,019 / +0,020 | 1,58 / 0,90 |
| **0,02** | 1,45 / 2,04 | 4,21 | 4,11 | 1,08 / 3,49 | +0,039 / +0,022 / +0,029 | 2,04 / 0,90 |
| 0,015 | 1,87 / 2,39 | 5,29 | 5,20 | 1,62 / 4,33 | +0,038 / +0,046 / +0,000 | 4,25 / 2,21 |
| 0,02, rate 1, chính thức | 1,62 / 1,92 | 5,01 | 4,60 | 1,31 / 3,66 | +0,039 / +0,044 / +0,014 | 2,26 / 0,96 |

**Chọn 0,02.** Nằm giữa dải tốt 0,015–0,025, còn 0,03 thì bag 1 vẫn xoay 0,095°. Smear nên ≥ 2 lần nhiễu lidar (σ 1 cm trong mô phỏng).

Không chỉnh các tham số sau, lý do:

| Tham số | Lý do không chỉnh |
|---|---|
| `angle_variance_penalty`, `distance_variance_penalty` | Trong Karto hệ số phạt là 1 − 0,2·Δ²/variance. Với variance 1,0 và 0,1, phạt ở mức Δ vài cm hoặc vài phần trăm độ là không đáng kể. Muốn có tác dụng phải tin odom rất mạnh: chỉ hợp với odom lý tưởng của mô phỏng, ROADMAP không muốn. Sai số đã đạt mà không cần |
| `loop_search_maximum_distance`, `loop_match_minimum_response_fine` | Lần khép vòng đầu ở t ≈ 896 s do lộ trình quyết định: vòng 1 không quay lại chỗ cũ trước khi về vùng rẽ đông. Cả 7 bộ tham số đều khép vòng lần đầu đúng lúc đó. Trôi trước lần khép vòng đã ≤ 4,6 cm |
| Bước góc tinh 0,02° | Không cải thiện, bag 2 còn xấu đi. Giữ 0,05° của Phase 3 |

**Độ lặp lại.** Hàng "0,02" (rate 4, 6 lần chạy song song) và hàng "chính thức" (rate 1) dùng **cùng tham số** nhưng đồ thị khác nhau (bag 2: ATE 1,07 so với 1,82 cm).

- Nguyên nhân: lúc máy quá tải, lần phát bag ở rate 4 mất khoảng 2 s đầu. Scan được xử lý đầu tiên ở t = 1,9 s thay vì 0,7 s, quỹ đạo 11 939 dòng thay vì 12 016. Chuỗi scan khoá lệch đi nên đồ thị khác.
- Hệ quả: khác biệt giữa smear 0,015 / 0,02 / 0,025 nằm trong mức dao động này. Kết luận "0,1 → 0,02 giảm sai số khoảng một nửa và bỏ xoay" vẫn chắc: cả 7 lượt nhỏ hơn 0,03 đều tốt hơn 0,1 ở cả 3 bag.
- Khung map không bị ảnh hưởng (D6 theo odom, không theo scan đầu). Bài học 26.

### 3.4. Chạy chính thức, chọn bản đồ

Chạy `mapping_from_bag.launch.py` với tham số mặc định đã cài, rate 1, 3 bag song song (domain 171–173):

| Bag | Kết quả chạy | Thời gian | Quỹ đạo |
|---|---|---|---|
| `survey_1` | mã 0, 0 `[ERROR]`, 0 `[WARN]` | 1225 s | 12 017 dòng |
| `survey_2` | như trên | 1226 s | 12 016 dòng |
| `survey_3` | như trên | 1226 s | 12 010 dòng |

`export_map.py --results results/survey_{1,2,3}_p4 --out maps/b2_garage`:

- Cả 3 đạt mọi tiêu chí. Chọn `survey_3` (ATE đồ thị 1,12 cm).
- Ghi 4 file. Đọc lại `b2_garage.yaml` ra chỉ số 4 = 100%, liên thông có, xe 28/28.
- `posegraph_dump maps/b2_garage` đọc lại được 460 đỉnh.

`b2_structure` sinh từ SDF: 945 × 800 ô, origin (−0,825; −0,875), tâm ô ở bội số 0,05 m, 23 981 ô vật cản.

**Nav2** (`check_map_server.py`, domain riêng):

- `nav2_map_server` cho `b2_garage.yaml` (topic `/map`) và cho `b2_structure.yaml` (topic `/structure_map`).
- Configure và activate bằng service `change_state`, đều thành công.
- Cả hai `/map` khớp file từng ô (100 = vật cản, 0 = trống, −1 = chưa biết), `origin` khớp yaml.
- 0 dòng ERROR/WARN; SIGINT xong thoát mã 0.

Ô biên kết cấu không có ô SLAM trong 10 cm (3,3%) đều là mặt bị che:

- mặt đông cột B2-B1 và mặt tây B2-B5 (y 17,6–17,95), khuất sau xe C01, B07;
- mặt đông tủ robot (x = 45,45), cách tường đông 15 cm;
- các khe 3 cm giữa cột sát tường và xe.

### 3.5. Quét trực tiếp với tham số mới

Đổi tham số áp dụng cho cả `mapping.launch.py` (async). Lệnh thử như Phase 3 mục 3.6:

```bash
mapping.launch.py gui:=false rviz:=false route:=loop server_cpu_render:=true
```

| Việc | Kết quả |
|---|---|
| Lái vòng `loop` | 126,0 m, RTF 0,997 |
| `save_map.sh` | mã 0 sau 6,3 s, đủ 4 file, `free_thresh: 0.196` |
| Ctrl-C | launch mã 0, tắt sau 0,7 s, 0 `[ERROR]`, 0 `[WARN]`, 0 tiến trình còn sống |
| Chấm bản đồ trực tiếp (`evaluate.py --map`) | chỉ số 4 = 100%, 34/34 điểm đích, xe 28/28. Lối vào không tới được vì vòng `loop` không ghé |

### 3.6. Sự cố trong phase

1. **Lát cắt xe SUV hở** (mục 3.1). Tô xe bằng bao lồi. Bài học 28.
2. **`posegraph_dump` ném `karto::Exception`** khi gọi `GetLaserRangeFinder()`: phải đăng ký lidar từ `Dataset`. Bài học 27.
3. **Lượt thử song song mất scan đầu** (mục 3.3). Bài học 26.
4. **Bộ thử của AI treo khi kiểm Nav2.**
   - `ros2 lifecycle set` chạy từ script ở một `ROS_DOMAIN_ID` mới treo hơn 2 phút. Đổi sang gọi service `/<node>/change_state` bằng rclpy.
   - AI còn tự dừng nhầm phiên thử của mình: `pkill -f check_map_server.py` khớp luôn dòng lệnh của shell đang chạy nó (như bài học 14, 21).
   - Không ảnh hưởng dữ liệu. Bài học 29.

## 4. Bằng chứng: cách làm lại

Script thử của Phase 4 nằm ngoài git ở `slam/results/p4_tools/` (xem README trong đó). Kết quả thử: `slam/results/p4/<bộ tham số>/survey_<k>/`. Kết quả chính thức: `slam/results/survey_<k>_p4/` (có `eval.json`, `eval.txt`, `overlay.png`).

```bash
source /opt/ros/jazzy/setup.bash && source slam/install/setup.bash
# SLAM trên bag (mỗi lần chạy song song một ROS_DOMAIN_ID riêng, bài học 23)
ROS_DOMAIN_ID=171 ros2 launch m12_slam mapping_from_bag.launch.py bag:=$M12_GARAGE_ROOT/slam/bags/survey_1 out:=$M12_GARAGE_ROOT/slam/results/survey_1_p4
# Đánh giá một kết quả (in bảng, ghi eval.json, ảnh chồng)
ros2 run m12_slam evaluate.py --result slam/results/survey_1_p4 --bag slam/bags/survey_1 --png /tmp/overlay.png
# Chọn và ghi bản đồ bàn giao
ros2 run m12_slam export_map.py --results slam/results/survey_{1,2,3}_p4 --out slam/maps/b2_garage
# Bản chỉ có kết cấu
ros2 run m12_slam gt_map_from_sdf.py --out slam/maps/b2_structure --no-cars
# Chấm riêng một file bản đồ
ros2 run m12_slam evaluate.py --map slam/maps/b2_garage.yaml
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
| **`slam/maps/b2_garage.posegraph` (29 MB) và `.data` (6,4 MB)** (đã quyết: A, mục 6) sẽ vào git khi commit `slam/` (ROADMAP mục 5 đặt bản đồ bàn giao trong `slam/maps/`). File nhị phân lớn làm repo nặng mãi, kể cả khi sau này thay | (A) Commit như hiện tại: đơn giản, Nav clone là có. (B) Dùng Git LFS cho `*.posegraph`, `*.data`. (C) Không commit posegraph, ghi chỗ lấy trong `HANDOVER.md`; Nav chỉ cần `.pgm/.yaml` nếu dùng AMCL. AI nghiêng về (A) nếu repo không bị giới hạn dung lượng, vì Phase 5 và Nav (D7) đều cần posegraph |
| Bản đồ còn xoay +0,01…+0,05° quanh home (≤ 1,5 cm ở đầu tây), luôn cùng chiều dương ở mọi lượt thử; nguồn chưa rõ | Chấp nhận: thấp hơn ngưỡng nhiều lần. Ghi vào giới hạn trong `REPORT.md` |
| Cột sát tường: chỉ đo được x của 4–6/10 cột (mặt bên bị xe che) | Chấp nhận: hạn chế của dữ liệu, không phải của bản đồ. y của cả 10 cột và cả hai trục của 5 cột giữa đều đo được |
| Tham số smear chọn theo nhiễu mô phỏng σ 1 cm | Ghi vào bàn giao: robot thật phải chỉnh lại theo nhiễu lidar thật |
| Chưa xem bản đồ trên desktop (rviz) | Không bắt buộc. Người phụ trách xem ảnh `img/phase4_map_b2_garage.png` hoặc chạy `ros2 run nav2_map_server map_server --ros-args -p yaml_filename:=slam/maps/b2_garage.yaml` rồi configure/activate và mở rviz |

## 6. Xác nhận của người phụ trách SLAM

- Bản đồ bàn giao `b2_garage` (bag `survey_3`) và bản kết cấu `b2_structure`: **đồng ý** (29/11/2026)
- Posegraph 35 MB (mục 5): **phương án A**. `slam/maps/*` (kể cả `.posegraph`, `.data`) để ở diện được commit: không thêm vào `.gitignore`, đã kiểm `git check-ignore` không bỏ qua file nào. Chưa commit, chưa đẩy lên GitHub; việc commit do người phụ trách làm
- Nghiệm thu Phase 4: **đồng ý kết thúc Phase 4** (29/11/2026)
