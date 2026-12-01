# Báo cáo Navigation · Điều hướng A* trong hầm đỗ xe B2

**Project 3 · Topic 1: SLAM & Navigation cho AMR mang UR5e trong hầm đỗ xe**
Phần việc: Navigation (global planner A*). Thời gian thực hiện: 30/11 – 01/12/2026.

---

## 1. Mục tiêu

Cho đế AMR tự di chuyển trong hầm B2 tới vị trí chờ cạnh một xe đã biết toạ độ, rồi quay về điểm xuất phát. Đường đi toàn cục được lập bằng thuật toán **A\***. Giai đoạn này chưa làm nhận dạng xe, docking sạc và điều khiển tay máy.

Yêu cầu cụ thể:
1. Ghép Nav2 với môi trường, robot và bản đồ mà nhóm SLAM đã bàn giao (`m12_garage/slam`), không sửa phần của nhóm SLAM.
2. Dùng planner A\* để lập đường; kiểm chứng trên các tuyến thực tế trong hầm.
3. Chạy một lộ trình nhiều điểm: start → car_C06 → car_C01 → start → car_A01 → start, giới hạn 15 phút.

## 2. Môi trường và đầu vào

| Hạng mục | Giá trị |
|---|---|
| Máy | Windows 11, WSL 2 Ubuntu 24.04, i7-9750H (12 luồng), RAM 32 GB, GTX 1660 Ti |
| Phần mềm | ROS 2 Jazzy, Gazebo Harmonic (gz-sim 8, bản vendor của ROS), Nav2 1.3.13 |
| Hầm | `worlds/parking.sdf`: 45,6 × 34,6 m, 28 xe, 4 dãy đỗ A–D, làn robot (ô gạch chéo) cạnh dãy B và C |
| Robot | `m12_robot` của nhóm SLAM: vi sai, thân 0,8 × 0,5 m, footprint 0,8 × 0,6 m (đầu nhô 0,25 m, đuôi 0,55 m), lidar 2D 360° ở cao 0,6 m, v ≤ 1 m/s |
| Bản đồ | `slam/maps/b2_garage.yaml`: 0,05 m/ô, có 28 xe. Khung `map` trùng khung world của Gazebo |
| Frame | `map → odom → wheel_odom → base_footprint → base_link → lidar_link` |

Trước khi làm Navigation, đã chạy `smoke_test.py` của nhóm SLAM trên máy này: **PASS 23/23**. Robot định vị ở home lệch 1,0 cm, lidar khớp tường (RMS 0,9 cm), lái bằng `/cmd_vel` đúng.

## 3. Thuật toán và cấu hình

### 3.1. Kiến trúc

```
Gazebo (hầm + m12_robot) ──/scan, /odom, /tf──► AMCL + map_server (b2_garage.yaml) ──map→odom──┐
                                                                                                 ▼
              /cmd_vel ◄── collision_monitor ◄── velocity_smoother ◄── controller MPPI ◄── planner A* (NavFn)
                                                                                    ▲              ▲
                                                                     local costmap ─┘   global costmap
```

- **Global planner:** `nav2_navfn_planner::NavfnPlanner` với `use_astar: true`. A\* tìm đường trên global costmap 0,05 m/ô theo chi phí ô cộng heuristic khoảng cách tới đích. `allow_unknown: false` để không lập đường qua ô chưa biết; `tolerance: 0.5`.
- **Controller:** MPPI (`time_steps 56`, `batch_size 2000`, `vx_max 0,5 m/s`, `wz_max 1,9 rad/s`, 20 Hz).
- **Costmap:** footprint chữ nhật `[[0.25, 0.30], [0.25, -0.30], [-0.55, -0.30], [-0.55, 0.30]]`, `inflation_radius 0,7 m`, `cost_scaling_factor 3,0`. Global costmap có các lớp static + obstacle + inflation; local costmap 3 × 3 m có các lớp voxel + inflation.
- **Goal checker:** `xy_goal_tolerance 0,25 m`, `yaw_goal_tolerance 0,25 rad` (khoảng 14°).
- **Định vị:** AMCL (500–2000 hạt, mô hình vi sai) trên bản đồ `b2_garage.yaml`, tự khởi tạo ở home (42; 3; 0°).

### 3.2. File của phần Navigation

Các file nằm trong `~/project3/m12_garage/navigation/`:

| File | Vai trò |
|---|---|
| `config/nav2_b2.yaml` | Toàn bộ tham số Nav2 (planner A\*, MPPI, costmap, AMCL, …) |
| `rviz/nav_b2.rviz` | RViz cho Nav2: bản đồ, costmap, đường A\* `/plan` màu xanh lá, `/local_plan`, footprint, nút 2D Goal Pose; 15 FPS |
| `scripts/nav_goal_test.py` | Gửi lần lượt các đích `NavigateToPose`, ghi kết quả, thời gian, chiều dài đường A\*, recovery và sai số cuối so với `/ground_truth/odom` |
| `config/slam_localization_nav.yaml` | Thử nghiệm định vị bằng slam_toolbox (mục 5); cấu hình cuối không dùng |

Thay đổi so với bản `nav2_b2.yaml` trước buổi này (có bản sao lưu `nav2_b2.yaml.bak.20261130-172302`):
- thêm `transform_tolerance: 0.5` cho cả hai costmap;
- thêm vị trí ban đầu của AMCL: `set_initial_pose: true`, `initial_pose: {x: 42.0, y: 3.0, yaw: 0.0}`.

### 3.3. Cách chạy

Mỗi terminal chạy trước `cd ~/project3/m12_garage/slam && source /opt/ros/jazzy/setup.bash && source install/setup.bash`.

```bash
# 1. Hầm + robot (bỏ gui:=false nếu muốn xem Gazebo)
ros2 launch m12_description sim.launch.py gui:=false
# 2. Bản đồ + AMCL
ros2 launch nav2_bringup localization_launch.py use_sim_time:=true \
  map:=$HOME/project3/m12_garage/slam/maps/b2_garage.yaml \
  params_file:=$HOME/project3/m12_garage/navigation/config/nav2_b2.yaml
# 3. Nav2 (planner A*, controller MPPI)
ros2 launch nav2_bringup navigation_launch.py use_sim_time:=true \
  params_file:=$HOME/project3/m12_garage/navigation/config/nav2_b2.yaml
# 4. RViz
rviz2 -d $HOME/project3/m12_garage/navigation/rviz/nav_b2.rviz --ros-args -p use_sim_time:=true
```

Kiểm tra A\* đang bật: `ros2 param get /planner_server GridBased.use_astar` phải trả về `True`.

Muốn mở cửa sổ Gazebo khi mô phỏng đang chạy không có giao diện, dùng terminal mới:
```bash
cd ~/project3/m12_garage && export GZ_PARTITION=m12_garage GZ_SIM_RESOURCE_PATH=$PWD/models:$PWD/worlds
gz sim -g --render-engine-gui ogre2 --gui-config config/gui.config
```

## 4. Phương pháp đánh giá

- Mỗi đích gửi qua action `NavigateToPose` bằng `nav_goal_test.py`. Một đích chỉ được gửi khi đích trước đã thành công.
- **Thời gian** là thời gian mô phỏng từ lúc Nav2 nhận đích tới khi có kết quả.
- **Chiều dài đường A\*** là tổng khoảng cách giữa các điểm của bản tin `/plan` đầu tiên của mỗi đích.
- **Sai số cuối** là khoảng cách và độ lệch hướng giữa vị trí thật của robot (`/ground_truth/odom`, chỉ dùng để chấm điểm, Nav2 không dùng) và đích. Chỉ số này phản ánh cả sai số dừng của controller lẫn sai số định vị của AMCL.
- Toạ độ đích lấy từ `worlds/parking.sdf` và `slam/src/m12_slam/config/route.yaml`. Điểm dừng cạnh xe được chọn trên global costmap sao cho nằm trong vùng trống.

Điểm dừng cạnh xe:

| Xe | Vị trí xe (SDF) | Điểm dừng (x; y; hướng) | Cách chọn |
|---|---|---|---|
| car_C06 | (31,45; 15,47) | (29,05; 15,5; 90°) | Làn robot phía tây xe, cách hông xe khoảng 0,9 m |
| car_C01 | (7,45; 15,18) | (9,85; 15,0; 90°) | Làn robot phía đông xe |
| car_A01 | (7,40; 32,47) | (7,4; 28,8; 90°) | Dãy A không có làn robot, khe giữa A01 và A02 chỉ khoảng 0,9 m, nên robot dừng ở lối đi L1, quay mặt về đầu xe, cách khoảng 1,4 m |

## 5. Quá trình thực hiện và sự cố

| Bước | Hiện tượng | Nguyên nhân | Xử lý |
|---|---|---|---|
| 1 | Dùng slam_toolbox localization (cách (A) trong HANDOVER): A\* lập đường được nhưng controller dừng giữa đường, **mã 102**: `Lookup would require extrapolation into the future ... from frame [map] to frame [odom]` | TF `map→odom` đến controller trễ hơn thời điểm của đường đi | — |
| 2 | Load average lên tới 38; `/scan` trễ 0,1–0,24 s | GUI Gazebo và hai cửa sổ RViz mỗi cái ăn 1,5–2 nhân CPU | Tắt GUI Gazebo và RViz của SLAM, chỉ giữ một RViz Nav2 ở 15 FPS |
| 3 | Vẫn lỗi 102 sau khi tăng `transform_tolerance` costmap lên 0,5 s | — | Không đủ |
| 4 | Tăng `transform_timeout` của slam_toolbox lên 0,5 rồi 1,0 s (file riêng, không sửa file của SLAM): chạy được 2 tuyến, vẫn lỗi ở tuyến về home | Đo được: slam_toolbox có lúc **ngừng phát `map→odom` khoảng 1 s**, vì mỗi lần khớp scan tốn nhiều CPU trên máy đang tải nặng | — |
| 5 | **Chuyển sang AMCL + map_server** (cách (B) trong HANDOVER) | AMCL nhẹ, tự đóng dấu thời gian trước 1,0 s (`transform_tolerance`) | Không còn lỗi TF ở mọi lượt chạy sau |
| 6 | Script báo "goal bị từ chối" ngay khi vừa mở RViz | Máy tải cao (load average 18), Nav2 nhận đích chậm hơn 10 s mà script chờ | Tăng thời gian chờ nhận đích lên 30 s |

Robot đi chậm ở lượt đầu (khoảng 2 phút cho 3 m) là do phải quay đầu 180° ở gần home với footprint lệch về phía sau. Trên đoạn thẳng, robot đạt khoảng 0,48 m/s, sát `vx_max` 0,5 m/s.

## 6. Kết quả

### 6.1. Ba tuyến cơ bản (home → làn L2 → làn robot dãy C → home)

| Tuyến | Đường A\* | Lượt 1 (30/11) | Lượt 2 (01/12) | Lượt 3 (01/12, mở Gazebo) |
|---|---:|---|---|---|
| Home → L2 (29,05; 9,0; 180°) | 14,8 m | ✅ 34,1 s · 17,7 cm · 14,9° | ✅ khoảng 40 s* · 22,2 cm | ✅ 34,8 s · 21,9 cm · 15,1° |
| → Làn C (29,05; 14,75; 90°) | 5,8 m | ✅ 14,0 s · 19,7 cm · 1,4° | ✅ 13,5 s · 25,3 cm · 0,5° | ✅ 13,7 s · 20,8 cm · 1,3° |
| → Home (42; 3; 0°) | 17,7 m | ✅ 40,8 s · 45,4 cm · 9,8° | ✅ 41,4 s · 53,4 cm · 8,6° | ✅ 40,8 s · 53,6 cm · 7,7° |

Định dạng mỗi ô: thời gian mô phỏng · sai số vị trí · sai số hướng.
\* Lượt 2 tuyến 1: robot đã đi nhưng script không ghi được số liệu (sự cố 6 ở mục 5). Thời gian lấy theo log Nav2 (thời gian thực), vị trí cuối đọc từ ground truth.

**9/9 lượt thành công, 0 recovery.**

### 6.2. Lộ trình start → car_C06 → car_C01 → start → car_A01 → start

| # | Chặng | Lần 1: thời gian · đường A\* · sai số | Lần 2: thời gian · đường A\* · sai số |
|---|---|---|---|
| 1 | start → car_C06 | 40,8 s · 18,47 m · 32,6 cm, 17,0° | 41,2 s · 18,49 m · 20,0 cm, 16,8° |
| 2 | car_C06 → car_C01 | 45,6 s · 21,12 m · 13,3 cm, 13,5° | 46,0 s · 21,14 m · 10,4 cm, 11,7° |
| 3 | car_C01 → start | 75,3 s · 35,17 m · 44,0 cm, 8,1° | 75,4 s · 35,12 m · 39,0 cm, 11,7° |
| 4 | start → car_A01 | 97,1 s · 45,64 m · 11,9 cm, 11,3° | 97,0 s · 47,57 m · 13,4 cm, 11,6° |
| 5 | car_A01 → start | 97,0 s · 45,58 m · 40,6 cm, 11,6° | 96,8 s · 45,52 m · 41,3 cm, 9,2° |
| | **Tổng** | **355,8 s mô phỏng (khoảng 5,9 phút) · 166 m · 10 phút 48 giây thực** | **356,4 s mô phỏng · 168 m · 10 phút 54 giây thực** |

**10/10 chặng thành công, 0 recovery, không lỗi.** Cả hai lần đều xong dưới giới hạn 15 phút.

## 7. Phân tích

1. **A\* hoạt động đúng và ổn định.** Đường lập đi theo lối đi và làn robot, tránh xe và cột, không cắt qua vùng inflation. Giữa hai lần chạy, đường cùng chặng chênh dưới 2 m và thời gian chênh dưới 0,5 s. Lần 2 chặng 4 dài hơn 1,9 m vì robot xuất phát từ vị trí hơi khác (lần trước dừng lệch ở start).
2. **Tốc độ trung bình khoảng 0,45–0,47 m/s** trên các chặng dài, gần `vx_max` 0,5 m/s. Thời gian tăng gần tuyến tính theo chiều dài đường.
3. **Sai số cuối phụ thuộc vị trí:**
   - Cạnh car_C01 và car_A01 lệch 10–13 cm, cạnh car_C06 lệch 20–33 cm, ở làn L2 và làn C lệch 18–25 cm.
   - **Về start luôn lệch 39–54 cm**, cùng một chiều: robot dừng ở khoảng (42,4–42,5; 3,2). Lệch có hệ thống như vậy cho thấy đây là sai số **định vị của AMCL** ở vùng rẽ đông, không phải lỗi controller. Nav2 vẫn báo SUCCEEDED vì nó so với vị trí AMCL ước lượng. HANDOVER của nhóm SLAM cũng ghi đây là vùng ít đặc trưng theo trục y, định vị kém nhất.
   - Sai số hướng 8–17° xấp xỉ dung sai hướng 14° cộng sai số AMCL.
4. **Tài nguyên:** khi mở cùng lúc Gazebo có cửa sổ và RViz, mô phỏng chạy khoảng 0,55 lần thời gian thực và load average tới 33. Không mở GUI thì nhẹ hơn nhiều.

## 8. Đánh giá phần bàn giao của SLAM (liên quan tới Navigation)

| Hạng mục | Đánh giá |
|---|---|
| Bản đồ `b2_garage` | Đạt, dùng tốt cho Nav2: ATE 1,1 cm, cột lệch trung bình 0,8 cm, kích thước hầm đúng tới vài mm, đủ 28/28 xe. Khung `map` trùng world nên lấy toạ độ từ SDF dùng thẳng làm đích |
| Môi trường và robot | Chạy đúng; khung cảnh lúc mở (hầm, robot ở home, scan khớp tường) là đúng, smoke test đạt 23/23 trên máy này |
| Định vị bằng slam_toolbox | Đạt khi chạy riêng, **chưa ổn khi chạy cùng Nav2 trên máy WSL** (ngừng phát `map→odom` khoảng 1 s); không cập nhật khi quay tại chỗ |
| Mô hình robot | Hợp lý để thử nghiệm, nhưng **chưa phải AMR mang UR5e** của đề tài. Đổi robot thì phải quét lại bản đồ |
| Mức độ lý tưởng | Odometry và IMU hoàn hảo, nhiễu lidar 1 cm; các con số chỉ đúng trong mô phỏng |

## 9. Kết luận

- Đã chạy được **Nav2 với global planner A\*** trong hầm B2, dùng đúng môi trường, robot và bản đồ do nhóm SLAM bàn giao, không sửa file của nhóm SLAM.
- **19/19 lượt điều hướng thành công, 0 recovery**: 9 lượt trên 3 tuyến cơ bản và 10 chặng trên lộ trình nhiều xe. Lộ trình start → C06 → C01 → start → A01 → start dài khoảng 166 m, mất khoảng 6 phút mô phỏng.
- Điểm yếu chính là **định vị AMCL ở vùng start**: lệch 40–54 cm có hệ thống, vượt dung sai 25 cm. Cần khắc phục trước khi làm docking.

## 10. Hướng tiếp theo

1. **Chỉnh AMCL cho hầm B2:** các tham số `alpha1–5`, `laser_likelihood_max_dist`, `max_beams`, `update_min_d/a`, `sigma_hit`. Đo lại sai số ở vùng start bằng `/ground_truth/odom`.
2. **Siết dung sai đích** (`xy_goal_tolerance`, `yaw_goal_tolerance`) cho điểm chờ cạnh xe, phù hợp với tầm với của UR5e.
3. **So sánh planner:** A\* với Dijkstra (`use_astar: false`) và Smac Hybrid/Lattice trên cùng lộ trình, nhiều lượt. Đo tỷ lệ thành công, thời gian, chiều dài đường, sai số; thời gian tính toán planner cần đo riêng.
4. **Gom 4 terminal vào một launch file** `navigation/launch/nav_b2.launch.py`.
5. **Thống nhất với nhóm SLAM:** chọn AMCL hay slam_toolbox để định vị khi chạy cùng Nav2, và xác nhận mô hình robot cuối cùng (footprint, vị trí lidar).
6. **Docking** tại khu trạm robot sau khi định vị đã đủ chính xác.

---

**Ghi chú:** các file của phần Navigation chỉ nằm trên máy (`~/project3/m12_garage/navigation/`), chưa commit và không push lên GitHub.
