# Biên bản nghiệm thu Phase 3 — Chạy SLAM tạo bản đồ

Ngày chạy: 28–29/11/2026. Máy: máy phát triển (VMware, GPU ảo SVGA3D, Mesa 25.2.8, 4 nhân, 5,7 GB RAM, Ubuntu 24.04.5, ROS 2 Jazzy, gz-sim 8.15.0 bản vendor của ROS, slam_toolbox 2.8.5).

Trạng thái: **đã nghiệm thu** (29/11/2026). 6/7 tiêu chí đạt. Tiêu chí "Ổn định giữa các bag" vượt ngưỡng 0,5 cm ở 2/22 trục đo (mục 3.4), người phụ trách chấp nhận cho bản đồ nháp, chỉnh ở Phase 4. Nêm chưa biết trước lối vào (mục 3.3) được chấp nhận, ghi vào bàn giao (mục 7).

Cấu hình dev (D9) cho mọi lần ghi bag: sensor ogre2 render CPU, không GUI.

```bash
ros2 launch m12_slam record_route.launch.py server_cpu_render:=true bag:=$M12_GARAGE_ROOT/slam/bags/survey_<k>
ros2 launch m12_slam mapping_from_bag.launch.py bag:=$M12_GARAGE_ROOT/slam/bags/survey_<k>      # sync, rate 1
```

## 1. Đã làm

Package mới `slam/src/m12_slam/`:

| File | Nội dung |
|---|---|
| `config/slam_mapping.yaml` | slam_toolbox mapping, 0,05 m/ô, bật khép vòng, frame `map`/`odom`/`base_footprint`. Xuất phát từ tham số project B1; dòng `[ĐỔI]` ghi lý do. Mới ở Phase 3: `fine_search_angle_offset` 0,2° → 0,05° (mục 3.5 ý 1) |
| `config/route.yaml` | lộ trình `survey` (2 vòng, 427 m, vòng 1 ghé 14 ô gạch chéo và lối vào) và `loop` (1 vòng trơn, 127 m) |
| `config/bag_qos.yaml` | `/tf_static`, `/robot_description` transient_local khi phát lại (bài học 8) |
| `launch/slam_toolbox.launch.py` | node slam_toolbox lifecycle (configure → activate), chạy qua `gz_guard.py`; dùng chung |
| `launch/mapping.launch.py` | một lệnh quét trực tiếp: hầm + robot + slam_toolbox async + rviz; `route:=` để tự lái |
| `launch/record_route.launch.py` | hầm (không GUI) + robot + `drive_route.py` + `ros2 bag record`; không chạy SLAM; tự tắt khi lái xong |
| `launch/mapping_from_bag.launch.py` | phát lại bag (không phát ground truth) + slam_toolbox sync + `trajectory_logger.py`; tự lưu bản đồ, posegraph, quỹ đạo rồi tắt |
| `scripts/drive_route.py` | lái theo lộ trình bằng ground truth (D10); in RTF trung bình khi xong |
| `scripts/trajectory_logger.py` | ghi TF `map → base_footprint` tại mỗi scan; khi bag hết lưu `map.pgm/.yaml/.posegraph/.data` |
| `scripts/save_map.sh` | lưu bản đồ đang lập (`map_saver_cli` + `serialize_map`) |
| `rviz/slam.rviz` | khung `map`: bản đồ, robot, TF, `/scan`, posegraph (tắt sẵn) |

Thay đổi ngoài `m12_slam`:

- `m12_description/launch/garage.launch.py`, `robot.launch.py`: `on_exit` chỉ phát `Shutdown` khi hệ chưa tắt (mục 3.5 ý 2). Hành vi khác giữ nguyên.
- `slam/.gitignore` thêm `results/`; `slam/README.md` thêm mục SLAM; `docs/ROADMAP.md`: mục "Đã làm" Phase 3, bài học 19–24, bảng trạng thái, lịch sử.

Không sửa file nào của môi trường vật lý.

### Lộ trình `survey`

Theo chiều mũi tên trên sàn: home (42,0; 3,0) → L2 đi tây (ghé 7 ô gạch chéo dãy C: vào tới tâm ô, quay đầu, ra lại) → vùng rẽ tây đi bắc → lối vào (3,0; 33,0) → L1 đi đông (ghé 7 ô dãy B) → vùng rẽ đông → home; vòng 2 đi trơn. 0,5 m/s, quay ≤ 0,5 rad/s. Kiểm với hộp va chạm trong SDF: hở ít nhất 1,0 m khi chạy thẳng, 0,67 m khi quay tại chỗ.

Toạ độ ô gạch chéo lấy từ ảnh sàn `floor_row_B.png`, `floor_row_C.png` (100 px/m): dãy B x tâm 6,95 / 11,75 / … / 35,75, y 18,1–23,6; dãy C x tâm 9,85 / 14,65 / … / 38,65, y 12,0–17,5; mỗi ô rộng 1,9 m.

## 2. Bảng tiêu chí

Số đo của 3 bag `survey_1`, `survey_2`, `survey_3`, SLAM sync trên bag ở rate 1.

| Tiêu chí | Cách kiểm | Ngưỡng | Số đo thực tế | Kết quả |
|---|---|---|---|---|
| Khung `map` trùng world | TF `map → base_footprint` ở scan đầu tiên so với `/ground_truth/odom` cùng tem | ≤ 0,02 m và ≤ 0,5° | cả 3 bag: 0,0009 cm, 0,0019° | Đạt |
| Chạy trọn lộ trình | log slam_toolbox; khoảng cách tem giữa các dòng quỹ đạo | không mất TF, không bỏ scan kéo dài | 0 `[ERROR]`, 0 `[WARN]` TF ở cả 3 bag. Bỏ 1–3 scan đầu (trước khi có `map → odom`). Khoảng tem lớn nhất 0,10 s = chu kỳ scan; 12 000–12 017 scan có toạ độ / bag | Đạt |
| Khép vòng | đếm cạnh ngoài chuỗi trong posegraph (mục 3.2) | ít nhất 1 lần mỗi vòng | vòng 1: 1 lần ở cả 3 bag (t ≈ 900 s, lúc về lại vùng rẽ đông); vòng 2: 22 / 21 / 21 lần | Đạt |
| Không có "bóng ma" | ảnh bản đồ chồng SDF; đếm ô vật cản cách mọi vật cản SDF > 10 cm | không có tường, cột nhân đôi hay lệch | 0/9470, 0/9320, 0/9731 ô; xa nhất 8,1 / 6,7 / 8,8 cm. Ảnh `img/phase3_map_survey_{1,2,3}.png` | Đạt |
| Phủ kín | tỉ lệ ô chưa biết trong lối đi, vùng rẽ, lối vào (bỏ ô cách vật cản < 10 cm) | ≤ 2% | tổng 1,04 / 0,95 / 1,03%. L1, L2, vùng rẽ đông: 0,00%; vùng rẽ tây 1,9–2,1%; ô gạch chéo 0,23%. **Vùng 3 m trước lối vào: 26–28%** (nêm sát khe, mục 3.3) | Đạt tính chung; lối vào cần quyết (mục 4) |
| Ổn định giữa các bag | vị trí cột trên bản đồ của 3 bag (mục 3.4) | lệch ≤ 5 cm | 22 trục đo được ở cả 3 bag: chênh lớn nhất **5,5 cm** (2 trục), trung bình 3,3 cm; 20/22 trục ≤ 5 cm | **Chưa đạt** (vượt 0,5 cm), cần quyết (mục 4) |
| Hiệu năng | RTF trung bình khi ghi bag (`drive_route.py`: Δgiờ mô phỏng / Δgiờ thực cả lộ trình) | ≥ 0,5 | 0,999 / 0,998 / 0,992 (bag 3 ghi trong lúc máy chạy song song một lần phát lại ở domain khác) | Đạt |
| File gốc nguyên vẹn | ROADMAP mục 6 | đạt | `git diff --stat` rỗng; chưa track chỉ có `CLAUDE.md`, `slam/` | Đạt |

Thêm (không phải tiêu chí Phase 3, ghi để tham khảo cho Phase 4): quỹ đạo ước lượng trực tuyến so với ground truth, ATE 6,1 / 3,0 / 4,8 cm, max 16,5 / 8,5 / 9,1 cm (lớn nhất ngay trước lần khép vòng đầu), yaw RMSE 0,13 / 0,08 / 0,09°.

## 3. Số đo chi tiết, sự cố và cách xử lý

### 3.1. Bag

| Bag | Lái | Giờ mô phỏng / thực | RTF | Lỗi | Dung lượng |
|---|---|---|---|---|---|
| `survey_1` | 420,1 m, 55/55 điểm, lệch mỗi điểm ≤ 0,10 m | 1196,6 / 1198,3 s | 0,999 | 0 `[ERROR]`, 0 `[Err]`, tắt mã 0, 0 mồ côi | 194 MB |
| `survey_2` | như trên | 1196,4 / 1199,3 s | 0,998 | như trên | 194 MB |
| `survey_3` | như trên | 1196,4 / 1206,5 s | 0,992 | như trên | 194 MB |

Mỗi bag 1202 s: `/scan` 10 Hz, `/odom`, `/ground_truth/odom` 50 Hz, `/imu` 100 Hz, `/tf`, `/tf_static`, `/clock`, `/robot_description`. Nằm ở `slam/bags/` (ngoài git). Bag `survey_2` đầu tiên bị nhiễm (mục 3.5 ý 4), đã ghi lại; bản hỏng đã xoá theo đồng ý của người phụ trách.

Odom trong bag khớp ground truth tới 1,1 mm và 0,002° (bag thử `loop`): mọi sai số trong bảng dưới là của SLAM.

### 3.2. SLAM trên bag

| | `survey_1` | `survey_2` | `survey_3` |
|---|---|---|---|
| Thời gian chạy (rate 1) | 1225 s | 1225 s | 1226 s |
| Đỉnh posegraph | 460 | 460 | 460 |
| Khép vòng (cạnh nối 2 đỉnh cách > 40 chỉ số) | 23 | 22 | 22 |
| Liên kết gần (cách 2–40) | 83 | 83 | 85 |
| Bản đồ | 914 × 699 ô | 914 × 699 | 915 × 699 |
| Kết quả | `slam/results/survey_1_sync/` | `…/survey_2_sync/` | `…/survey_3_sync/` |

Mỗi thư mục kết quả có `map.pgm/.yaml` (bản đồ nháp, `free_thresh: 0.196`, origin đã trừ nửa ô, mục 3.5 ý 5), `map.posegraph/.data`, `trajectory.csv`, `run.yaml`, `launch.log`, `graph.jsonl` (posegraph theo thời gian), `eval.json` (số đo).

Khép vòng: slam_toolbox không ghi log khi khép vòng, kể cả bật `debug_logging`. Đếm bằng topic `/slam_toolbox/graph_visualization`: cạnh nối hai đỉnh không liên tiếp, cách nhau hơn 40 đỉnh (= `scan_buffer_size`) là khép vòng. Lần đầu ở cả 3 bag: đỉnh 8 (42,1; 8,9) ↔ đỉnh 312 (42,6; 9,9), lúc robot về lại vùng rẽ đông cuối vòng 1. Vòng 2 khép đều dọc L2, vùng rẽ tây, L1, vùng rẽ đông (chấm xanh lá trên ảnh).

### 3.3. Phủ

Đếm trên ô cách mọi vật cản SDF ≥ 10 cm (bỏ ô sát tường, cột, xe).

| Vùng | Toạ độ (m) | `survey_1` | `survey_2` | `survey_3` |
|---|---|---|---|---|
| L1 | x 6–39,6; y 23,6–29,6 | 0,00% | 0,00% | 0,00% |
| L2 | x 6–39,6; y 6–12 | 0,00% | 0,00% | 0,00% |
| Vùng rẽ tây | x 0–6; y 0–34,6 | 2,12% | 1,91% | 2,08% |
| Vùng rẽ đông | x 39,6–45,6; y 0–34,6 | 0,00% | 0,00% | 0,00% |
| Lối vào (3 m trong hầm) | x 0,5–5,5; y 31,6–34,6 | 28,4% | 25,9% | 28,1% |
| **Tổng các vùng trên** | | **1,04%** | **0,95%** | **1,03%** |
| 14 ô gạch chéo | | 0,23% (ô tệ nhất 2,1%) | 0,24% | 0,23% |
| Khe tường lối vào (không tính) | x 0,5–5,5; y 34,6–34,9 | 94% | 93% | 95% |

Ô chưa biết của vùng rẽ tây đều là phần nêm lối vào (vùng lối vào nằm trong vùng rẽ tây). Ảnh `img/phase3_entrance_survey_1.png` (góc tây bắc, x 0–9, y 26–34,6): nêm chưa biết đỉnh cách tường bắc khoảng 1,5 m.

| y (m) | 31,6–32,6 | 32,6–33,1 | 33,1–33,6 | 33,6–34,1 | 34,1–34,6 |
|---|---|---|---|---|---|
| Ô chưa biết (survey_1) | 0% | 3% | 29% | 58% | 80% |

Nguyên nhân: tia lidar đi qua khe lối vào ra sân 5 × 4 m không tường, không chạm gì trong 20 m nên trả `inf`. slam_toolbox bỏ tia `inf`, không dùng nó để xoá ô trống, nên ô nằm trên đường các tia này giữ "chưa biết". Ô gần khe chỉ được tia đi gần như song song với tường bắc quét tới, mà lidar ở tâm robot không thể sát tường như vậy. Đây là giới hạn của dữ liệu, không phải lỗi SLAM. Cách xử lý: mục 4.

### 3.4. Vị trí cột giữa các bag

Khớp mẫu hình vuông 0,6 m (5 cột giữa) hoặc chữ U 0,6 × 0,3 m (10 cột sát tường) vào ô vật cản quanh vị trí SDF, bỏ ô nằm trong hộp va chạm xe; tìm độ lệch tâm (dx, dy) trong ±15 cm, bước 0,5 cm. Một trục chỉ tính khi có ít nhất 4 ô vật cản nằm trên mặt vuông góc với trục đó. Cột sát tường thường không đo được x vì mặt bên bị xe che (xe đỗ cách mặt cột 3 cm).

Độ lệch tâm so với SDF (cm, x / y; "–" = trục không đo được):

| Cột | `survey_1` | `survey_2` | `survey_3` | Chênh x | Chênh y |
|---|---|---|---|---|---|
| (6,3; 0) | – / −4,5 | −3,0 / +1,0 | – / −4,0 | – | **5,5** |
| (14,55; 0) | – / −4,5 | −1,5 / +1,0 | – / −4,0 | – | **5,5** |
| (22,8; 0) | – / −3,0 | – / 0,0 | – / −3,5 | – | 3,5 |
| (31,05; 0) | – / −3,0 | – / +1,0 | – / −2,5 | – | 4,0 |
| (39,3; 0) | −2,0 / −1,0 | −1,5 / +1,0 | +1,0 / −0,5 | 3,0 | 2,0 |
| (6,3; 17,8) | −3,0 / −4,5 | −1,5 / 0,0 | −3,5 / −4,5 | 2,0 | 4,5 |
| (14,55; 17,8) | −3,5 / −3,0 | −2,0 / +1,0 | −3,5 / −2,5 | 1,5 | 4,0 |
| (22,8; 17,8) | −3,0 / −3,5 | −1,5 / +1,0 | −3,5 / −3,5 | 2,0 | 4,5 |
| (31,05; 17,8) | −3,0 / −3,0 | −1,0 / −0,5 | −3,5 / −1,0 | 2,5 | 2,5 |
| (39,3; 17,8) | −3,0 / −0,5 | −1,5 / +1,0 | −4,0 / +1,5 | 2,5 | 2,0 |
| (6,3; 34,6) | −4,0 / −3,5 | −1,5 / +2,0 | −4,0 / −3,0 | 2,5 | **5,5** |
| (14,55; 34,6) | – / −3,5 | −1,5 / +1,0 | −9,0 / −3,5 | – | 4,5 |
| (22,8; 34,6) | – / −4,5 | – / 0,0 | – / −4,5 | – | 4,5 |
| (31,05; 34,6) | – / −2,5 | – / +1,0 | – / −0,5 | – | 3,5 |
| (39,3; 34,6) | – / +1,0 | – / +1,0 | – / +1,5 | – | 0,5 |

22 trục đo được ở cả 3 bag: chênh lớn nhất 5,5 cm, trung bình 3,3 cm; 20/22 trục ≤ 5 cm. (Bảng ghi 3 trục 5,5 cm vì cột (6,3; 0) có x không đo được ở bag 1 và 3 nên không tính trong 22 trục; 2 trục trong 22 vượt 5 cm.)

Phần chênh đến từ bag 2: mọi cột của bag 2 nằm cao hơn khoảng 3–4 cm theo y so với bag 1 và 3. So các đỉnh posegraph cuối với ground truth dọc lối đi: bag 1 và 3 lệch khoảng −2 tới −3 cm theo cả x và y, bag 2 khoảng −2 cm theo x và 0 theo y. Tức là **bag 2 mới là bản gần đúng nhất**, còn bag 1 và 3 lệch chung một hướng. Lệch tích lũy trong vòng 1 (bag 1 tới −13,7 cm theo y ở t ≈ 840 s, yaw −0,25°), lần khép vòng đầu kéo về, còn dư khoảng −3 cm. Lệch giữa các bag cũng xấp xỉ một ô lưới (5 cm), nên phép đo trên lưới 0,05 m không phân giải tốt hơn khoảng ±2,5 cm mỗi trục.

So hai bản đồ ô với ô (cùng khung): trung vị khoảng cách từ ô vật cản bản đồ A tới ô vật cản gần nhất của bản đồ B là 0 cm, p95 5–7 cm (p95 15 cm cho 3→2, ở các ô trong thân xe mà tia lọt qua kính).

### 3.5. Sự cố gặp trong phase và cách xử lý

1. **Yaw lượng tử 0,2°.** Bag thử (`loop`, 1 vòng): odom khớp ground truth tới 1 mm, nhưng SLAM nhảy đúng +0,2° lúc quay tại chỗ ở home rồi giữ suốt; lệch ngang 12 cm sau 40 m lối đi, ATE 9,3 cm. 0,2° = 0,00349 rad = `fine_search_angle_offset`: trong Karto đây là bước góc của lần khớp tinh, không phải tầm tìm. **Sửa:** 0,000873 rad (0,05°). Cùng bag: ATE 9,3 → 2,3 cm, max 15,7 → 4,2 cm, yaw RMSE 0,20 → 0,06°. Bài học 19.
2. **`ros2 launch` thoát mã 1 khi tắt: `Cannot shutdown a ROS adapter that is not running`.** Khi launch có `LifecycleNode` (slam_toolbox), mọi `on_exit=Shutdown` chạy lúc hệ đã đang tắt làm launch_ros báo lỗi. Gặp ở `mapping_from_bag` (do `on_exit` của slam_toolbox) và khi Ctrl-C `mapping.launch.py` (do `on_exit` của server, bridge trong `m12_description`; Phase 1–2 không lộ ra vì chưa có lifecycle node). Tiến trình vẫn tắt sạch, chỉ mã thoát và log sai. **Sửa:** chỉ phát `Shutdown` khi `context.is_shutdown` là false, ở cả `m12_slam` và `m12_description`. Kiểm lại: mục 3.6. Bài học 20.
3. **Bộ thử của AI chờ sai.** `setsid` không `--wait` trả về ngay mã 0 trong khi launch vẫn chạy nền; vòng chờ `pgrep -f 'ros2 launch m12_slam record_route'` khớp chính dòng lệnh shell của nó nên không bao giờ dừng (như bài học 14). Không ảnh hưởng dữ liệu. Bài học 21.
4. **Phát lại bag cùng lúc với ghi bag trên cùng ROS domain.** AI chạy SLAM trên bag 1 trong lúc đang ghi bag 2, cả hai ở `ROS_DOMAIN_ID` mặc định: hai nguồn `/clock`, `/tf`, `/scan` trộn vào nhau. SLAM báo `Detected jump back in time`, mất TF, dừng giữa chừng; bag 2 ghi lẫn dữ liệu phát lại (28 983 lần `/clock` nhảy lùi, bag 1 sạch: 0 lần). **Xử lý:** bỏ cả hai kết quả, ghi lại bag 2; từ đó mỗi lần chạy một `ROS_DOMAIN_ID` riêng (ghi bag 11–13, phát lại 51–53, thử quét trực tiếp 61–62). Kiểm: 3 bag chính đều 0 lần `/clock` nhảy lùi; 3 lần phát lại chính đều 0 `[WARN]`, 0 `[ERROR]`. README ghi cảnh báo. Bài học 23.
5. **Ảnh bản đồ dời +nửa ô.** So các đỉnh posegraph với vị trí tường trên ảnh thấy ảnh lệch khoảng +2,5 cm theo x và y so với đỉnh ở cả 3 bag. Thí nghiệm: chỉ phát 15 s đầu của mỗi bag (robot ở home, tư thế đúng tới 0,001 cm), so điểm cuối tia (tính từ ground truth) với ô vật cản: 93 / 99 / 96% ô khớp quy ước "làm tròn về tâm ô", chỉ 71 / 84 / 76% khớp quy ước chuẩn ROS ("origin là góc ô"); khoảng cách trung vị điểm tia → tâm ô gần nhất 4,4 / 2,4 / 2,6 cm theo cách thứ nhất so với 5,8 / 3,3 / 4,2 cm theo cách thứ hai. **Sửa:** `trajectory_logger.py` và `save_map.sh` trừ nửa ô vào `origin` khi ghi yaml; 3 bản đồ đã có được sửa yaml (bản gốc giữ ở `map.raw_origin.yaml`). Ảnh không đổi, khung không dời (D6 giữ nguyên). Topic `/map` trực tiếp của slam_toolbox vẫn lệch nửa ô. Bài học 24.
6. **Script ghi bag của AI thoát mã 2.** AI sửa file script lúc nó đang chạy; bash đọc file dần nên đọc phải mảnh lệnh sau vòng lặp. Bag 3 không bị ảnh hưởng (launch mã 0, 0 lỗi); đã khôi phục file và dùng script riêng cho lần ghi lại bag 2.

### 3.6. Quét trực tiếp và tắt

`mapping.launch.py gui:=false rviz:=false route:=loop server_cpu_render:=true` (async, `ROS_DOMAIN_ID` riêng, Ctrl-C qua pseudo-terminal như Phase 2):

| Việc | Kết quả |
|---|---|
| Có TF `map → odom` | sau 1,3 s mô phỏng; `drive_route.py` chờ rồi mới chạy |
| Lái vòng `loop` | 126,0 m, 285,5 s mô phỏng, RTF 0,982 |
| `ros2 run m12_slam save_map.sh <prefix>` | mã 0 sau 5,1 s; đủ `.pgm` (640 KB), `.yaml` (`free_thresh: 0.196`), `.posegraph` (24 MB), `.data` (2 MB); `serialize_map` result=0 |
| Ctrl-C, trước khi sửa mục 3.5 ý 2 | tắt sau 1,1 s, 0 tiến trình còn sống, nhưng mã 1 và 3 `[ERROR]` |
| Ctrl-C, sau khi sửa (3 lượt, có `/map`) | mã 0 cả 3, tắt sau 1,04–1,25 s, 0 `[ERROR]`, 0 tiến trình còn sống của launch |
| Server Gazebo tự thoát (như đóng cửa sổ), sau khi sửa | cả hệ tắt theo sau 1,3 s, mã 0, 0 `[ERROR]` |

`record_route.launch.py` (5 lượt: bag thử `loop`, 3 bag chính, bag 2 hỏng bị Ctrl-C giữa chừng) và `mapping_from_bag.launch.py` (5 lượt sau khi sửa: 2 lượt trên bag thử, 3 bag chính): mã 0, 0 `[ERROR]`, 0 tiến trình còn sống.

## 4. Việc tồn đọng và cần người phụ trách quyết

| Việc | Đề xuất |
|---|---|
| **Ổn định giữa các bag: 5,5 cm ở 2/22 trục (ngưỡng 5 cm).** Nguồn chênh là lệch tích lũy vòng 1 còn dư sau khép vòng (bag 1, 3 lệch −3 cm; bag 2 gần đúng) cộng sai số lưới ±2,5 cm | Chấp nhận cho Phase 3 (bản đồ nháp) và chỉnh ở Phase 4, nơi có bản đồ chuẩn để so: thử siết khớp scan (`angle_variance_penalty`, `correlation_search_space_smear_deviation`), đo lại cả 3 bag. Hoặc yêu cầu chỉnh ngay trong Phase 3 (mỗi lượt thử khoảng 20 phút cho 3 bag) |
| **Nêm chưa biết trước lối vào** (26–28% vùng 3 m sát lối vào; khe tường 93–95%). Do tia `inf` ra sân không tường | (A, AI đề xuất) Chấp nhận, ghi vào bàn giao: robot sạc không cần đi qua lối vào; người làm Nav tự chọn cách coi ô chưa biết ở đó. (B) Coi tia `inf` là "trống tới 19,9 m" chỉ cho đầu vào SLAM: xoá được nêm, nhưng vẽ ra một quạt ô trống dài tới 20 m ngoài hầm, nơi không có sàn. (C) Thêm điểm dừng sát hai góc tường bắc: nêm chỉ thu nhỏ, phải ghi lại 3 bag |
| Topic `/map` trực tiếp lệch nửa ô (2,5 cm) | File bản đồ đã sửa. Ghi vào bàn giao: dùng file yaml, không dùng ảnh chụp từ `/map` trực tiếp nếu cần chính xác dưới 3 cm |
| Lệch hệ thống −1 tới −4 cm theo x ở quỹ đạo cả 3 bag | Tìm nguyên nhân ở Phase 4 (chỉ số 1–3) |
| Chưa kiểm trên desktop (rviz cảnh quét trực tiếp) | Người phụ trách xem nếu muốn: `ros2 launch m12_slam mapping.launch.py gui_engine:=ogre server_cpu_render:=true route:=survey` |
| `slam/bags/survey_2_bad` (194 MB, bag hỏng) và `slam/results/survey_1_sync_bad` | Đã xoá (29/11/2026, người phụ trách đồng ý) |
| ROADMAP ghi "chạy online async"; bản đồ đánh giá dùng sync trên bag | Hai chế độ dùng cùng tham số; sync xử lý đủ mọi scan, kết quả lặp lại được. Async dùng khi quét trực tiếp (mục 3.6) |

Ghi chú sau Phase 4 (29/11/2026, không đổi kết quả nghiệm thu ở trên):

- Đo lại trên điểm scan thô thì chênh cột giữa 3 bản đồ nháp là 5,9 cm.
- Nguyên nhân là bản đồ bị xoay quanh home do tham số `correlation_search_space_smear_deviation`, không phải do lidar.
- Phase 4 đổi tham số này, chạy lại trên cùng 3 bag: chênh còn ≤ 2,3 cm. Lộ trình và bag không đổi.
- Chi tiết: `phase4.md` mục 3.2–3.3.

## 5. Kiểm trên desktop

Chưa làm. Toàn bộ phase chạy không GUI (cấu hình dev D9) để giữ RTF khi ghi bag. Lệnh xem ở mục 4.

## 6. Bằng chứng: cách làm lại

Script đo nằm ngoài repo (thư mục tạm của phiên làm việc). Phần cốt lõi ghi dưới đây.

Chạy riêng mỗi lượt (bài học 23):

```bash
export ROS_DOMAIN_ID=<riêng> GZ_PARTITION=<riêng>
export DISPLAY=:0 XAUTHORITY=$(ls /run/user/1000/.mutter-Xwaylandauth.* | head -1)   # cục bộ máy này
source /opt/ros/jazzy/setup.bash && source slam/install/setup.bash
env --default-signal=INT setsid --wait ros2 launch m12_slam record_route.launch.py server_cpu_render:=true bag:=...
env --default-signal=INT setsid --wait ros2 launch m12_slam mapping_from_bag.launch.py bag:=... out:=...
```

Đo (`eval_p3.py`, đọc bag bằng `rosbag2_py`, hình học SDF đọc thẳng từ `models/`, `worlds/`):

- Khung `map`: dòng đầu `trajectory.csv` so với `/ground_truth/odom` nội suy đúng tem.
- Quỹ đạo: mọi dòng `trajectory.csv` so với ground truth nội suy; khoảng tem lớn nhất giữa hai dòng.
- Phủ: đọc `map.pgm/.yaml` (205 = chưa biết); đếm ô chưa biết trong từng vùng, bỏ ô có tâm cách hộp va chạm (tường, cột, tủ, xe, cắt ở z = 0,6 m) < 10 cm.
- Bóng ma: khoảng cách từ tâm mỗi ô vật cản tới hộp SDF gần nhất (tường, cột, tủ, hộp va chạm xe).
- Cột: mục 3.4.
- Khép vòng: node đăng ký `/slam_toolbox/graph_visualization` cùng domain với lần phát lại, ghi mọi MarkerArray; đỉnh = marker `slam_toolbox` (SPHERE, id theo thứ tự), cạnh = cặp điểm trong LINE_LIST `slam_toolbox_edges`, gán về đỉnh gần nhất; cạnh nối hai đỉnh cách > 40 chỉ số là khép vòng, thời điểm = bản tin đầu tiên có cạnh đó.
- Nửa ô: `slam_toolbox.launch.py slam_mode:=sync` + `ros2 bag play --playback-duration 15`, lấy `/slam_toolbox/dynamic_map`; điểm cuối mọi tia `/scan` trong 16 s đầu tính từ ground truth; chỉ số ô theo `floor((p − origin)/res)` (chuẩn ROS) và `floor((p − origin)/res + 0,5)` (làm tròn); đếm ô vật cản khớp mỗi cách.
- Lộ trình: footprint 0,8 × 0,6 m quét dọc từng đoạn (bước 5 cm, chu vi bước 2 cm) và đĩa bán kính 0,63 m ở mỗi điểm quay, so với hộp va chạm ở z = 0,3 m.
- Ảnh: bản đồ + hộp SDF (đỏ: khung hầm; cam: xe) + quỹ đạo (xanh) + cạnh khép vòng (xanh lá).

### Kiểm file gốc

```text
$ git diff --stat
(rỗng)
$ git status --porcelain
?? CLAUDE.md
?? slam/
```

## 7. Xác nhận của người phụ trách SLAM

- Tiêu chí "Ổn định giữa các bag" (5,5 cm ở 2/22 trục): **chấp nhận** cho bản đồ nháp; chỉnh tham số khớp scan và đo lại ở Phase 4 (29/11/2026)
- Nêm chưa biết ở lối vào: **phương án A** — chấp nhận, ghi vào tài liệu bàn giao (`HANDOVER.md`, Phase 6) như một giới hạn đã biết
- Xoá bag hỏng `survey_2_bad` và kết quả `survey_1_sync_bad`: đồng ý, đã xoá
- Nghiệm thu Phase 3: **đồng ý kết thúc Phase 3** (29/11/2026)
