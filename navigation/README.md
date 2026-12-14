# Navigation hầm B2 – Nav2 với global planner A*

Phần Navigation của Project 3. Dùng hầm, robot `m12_robot` và bản đồ `slam/maps/b2_garage.yaml` do nhóm SLAM bàn giao. **Không sửa file nào trong `slam/`.**

- Định vị: **AMCL + map_server**, cách (B) trong `slam/docs/HANDOVER.md`. Cách (A) slam_toolbox bị lỗi TF 102 khi chạy chung Nav2 trên WSL, chi tiết trong báo cáo.
- Global planner: `nav2_navfn_planner::NavfnPlanner` với `use_astar: true`.
- Controller: MPPI.
- Khung `map` trùng toạ độ world của Gazebo. Home (điểm thả robot) là (42,0; 3,0; 0°).

## Cấu trúc

| Đường dẫn | Nội dung |
|---|---|
| `launch/nav_b2.launch.py` | Một lệnh bật map_server + AMCL, Nav2 và RViz |
| `config/nav2_b2.yaml` | Tham số Nav2 + AMCL (xem phần dưới) |
| `config/slam_localization_nav.yaml` | Chỉ dùng nếu định vị bằng slam_toolbox, tức cách (A). Bản sao `slam_localization.yaml` với `transform_timeout: 1.0`. Cách đang dùng không cần file này |
| `rviz/nav_b2.rviz` | RViz: bản đồ, costmap, đường A* `/plan` (xanh lá), `/local_plan`, footprint, nút 2D Goal Pose |
| `scripts/nav_goal_test.py` | Gửi lần lượt các đích `NavigateToPose`, in kết quả, thời gian, chiều dài đường A*, recovery, sai số cuối |
| `scripts/rec_route.py` | Ghi `/plan`, `/ground_truth/odom` ra `route_data.json`; chụp ảnh GUI Gazebo khi mỗi đích thành công |
| `scripts/plot_route.py` | Vẽ đường A* và quỹ đạo thật lên bản đồ từ `route_data.json` |
| `scripts/amcl_err.py` | Đo sai số định vị AMCL: so vị trí AMCL ước lượng (TF `map → base_footprint`) với vị trí thật mỗi khi một đích thành công |
| `docs/Project3-Navigation-B2-BaoCao.md` | Báo cáo kết quả |

## Chạy

Mỗi terminal chạy trước:
```bash
source /opt/ros/jazzy/setup.bash
source ~/project3/m12_garage/slam/install/setup.bash
```

**Terminal 1 · Hầm + robot.** Thêm `gui:=false` nếu không cần xem Gazebo, máy sẽ nhẹ hơn nhiều.
```bash
ros2 launch m12_description sim.launch.py gui:=false
```

**Terminal 2 · Định vị + Nav2 + RViz.** Chạy khi `/scan` đã có dữ liệu, khoảng 20 s sau terminal 1.
```bash
ros2 launch ~/project3/m12_garage/navigation/launch/nav_b2.launch.py
```

Các tham số tuỳ chọn:

| Tham số | Mặc định | Ý nghĩa |
|---|---|---|
| `rviz:=false` | `true` | Không mở RViz |
| `map:=<yaml>` | `slam/maps/b2_garage.yaml` | Bản đồ |
| `params_file:=<yaml>` | `navigation/config/nav2_b2.yaml` | Tham số Nav2 |
| `nav_delay:=<giây>` | 5 | Thời gian chờ AMCL active rồi mới bật Nav2 |

Khi thấy hai dòng `Managed nodes are active` (localization và navigation) là sẵn sàng. AMCL tự đặt vị trí ban đầu ở home, không cần dùng 2D Pose Estimate.

Kiểm tra planner đang dùng A*:
```bash
ros2 param get /planner_server GridBased.use_astar   # Boolean value is: True
```

### Gửi đích

Có hai cách:
- Dùng nút **2D Goal Pose** trong RViz.
- Chạy script, với định dạng `goals` là `x,y,yaw_độ;...`. Script dừng ngay khi một đích không thành công.

```bash
cd ~/project3/m12_garage
python3 navigation/scripts/nav_goal_test.py --ros-args -p use_sim_time:=true \
  -p goals:="29.05,15.5,90;9.85,15.0,90;42.0,3.0,0;7.4,28.8,90;42.0,3.0,0" -p timeout:=300.0
```

Ví dụ trên là lộ trình start → car_C06 → car_C01 → start → car_A01 → start.

### Ghi dữ liệu và vẽ bản đồ lộ trình (tuỳ chọn)

Chạy `rec_route.py` **trước** khi gửi đích. Bấm Ctrl+C sau khi chặng cuối xong để lưu `route_data.json`. Muốn chụp ảnh Gazebo thì terminal 1 phải mở GUI (bỏ `gui:=false`). Không cần ảnh thì thêm `--no-shot`.
```bash
python3 navigation/scripts/rec_route.py ~/anh_navigation \
  01_den_car_C06,02_den_car_C01,03_ve_start,04_den_car_A01,05_ve_start_END
```

Sau đó vẽ bản đồ. Lệnh này cần matplotlib, PyYAML và Pillow, không cần ROS đang chạy.
```bash
python3 navigation/scripts/plot_route.py --data ~/anh_navigation/route_data.json --out ~/anh_navigation
```
- Mặc định `plot_route.py` vẽ đúng lộ trình ở ví dụ trên.
- Với lộ trình khác, truyền `--stops "tên,x,y,yaw;..."`, trong đó điểm đầu là nơi xuất phát. Truyền thêm `--labels "tên,x,y;..."` cho nhãn xe.

### Đo sai số định vị AMCL (tuỳ chọn)

Chạy `amcl_err.py` **trước** khi gửi đích. Mỗi khi một đích thành công, script in vị trí AMCL ước lượng, vị trí thật và độ lệch giữa hai vị trí. Bấm Ctrl+C để lưu ra file JSON.
```bash
python3 navigation/scripts/amcl_err.py ~/anh_navigation/amcl.json
```
Sai số cuối mà `nav_goal_test.py` in ra là vị trí thật so với đích. Con số đó gồm cả sai số AMCL đo ở đây lẫn khoảng robot dừng lệch trong dung sai đích.

### Tắt

- Bấm Ctrl+C ở terminal 2, rồi đến terminal 1.
- Kiểm tra không còn tiến trình sót bằng `pgrep -af '^gz sim'`.
- **Không dùng `pkill -f <mẫu>`**, vì lệnh này khớp luôn cả shell đang chạy nó. Hãy tắt bằng PID.

## Tham số đã đổi so với mặc định của Nav2

Trong `config/nav2_b2.yaml`:

| Khối | Tham số |
|---|---|
| `planner_server` | `GridBased.plugin: nav2_navfn_planner::NavfnPlanner`, `use_astar: true`, `allow_unknown: false`, `tolerance: 0.5` |
| `amcl` | `set_initial_pose: true`, `initial_pose` = home (42,0; 3,0; 0), `laser_max_range: 20.0` (tầm lidar) |
| `local_costmap`, `global_costmap` | `robot_base_frame: base_footprint`, `transform_tolerance: 0.5`, footprint `[[0.25,0.3],[0.25,-0.3],[-0.55,-0.3],[-0.55,0.3]]` (theo HANDOVER), `inflation_radius: 0.7` |
| `controller_server` | MPPI, `vx_max: 0.5`, `wz_max: 1.5`, `ax_max: 1.0`, `az_max: 2.0`, dung sai đích 0,25 m / 0,25 rad |
| `velocity_smoother` | `max_velocity: [0.5, 0.0, 1.5]`, `min_velocity: [-0.35, 0.0, -1.5]`, `max_accel: [1.0, 0.0, 2.0]`, `max_decel: [-1.0, 0.0, -2.0]` |
| `behavior_server` | `rotational_acc_lim: 2.0` |

Các giới hạn vận tốc và gia tốc lấy theo DiffDrive của `m12_robot` (HANDOVER mục 5): v ≤ 1,0 m/s, ω ≤ 1,5 rad/s, a ≤ 1,0 m/s², α ≤ 2,0 rad/s². Đã sửa ngày 13/12/2026. Trước đó cấu hình dùng giá trị mặc định của Nav2 (`wz_max` 1,9, gia tốc tới 3,0 m/s²), cao hơn khả năng của robot.

`/cmd_vel` giữ kiểu `geometry_msgs/Twist`, theo mặc định của Nav2 Jazzy và bridge của phần SLAM (D8 trong HANDOVER).

Các khối `docking_server`, `route_server` và `loopback_simulator` lấy nguyên từ file mẫu của Nav2. Cần giữ lại vì `navigation_launch.py` của Jazzy vẫn khởi động một số node này.

## Toạ độ tham khảo (khung map)

Theo `slam/src/m12_slam/config/route.yaml` và `worlds/parking.sdf`:

- **Làn và vùng rẽ:**
  - Làn L1: y = 26,6. Làn L2: y = 9,0.
  - Vùng rẽ tây: x = 3,0. Vùng rẽ đông: x = 42,6.
- **Làn robot dãy B** (y tâm 20,85): x = 6,95 / 11,75 / 16,55 / 21,35 / 26,15 / 30,95 / 35,75.
- **Làn robot dãy C** (y tâm 14,75): x = 9,85 / 14,65 / 19,45 / 24,25 / 29,05 / 33,85 / 38,65.
- **Vị trí xe:** car_A01 (7,4; 32,47), car_C01 (7,45; 15,175), car_C06 (31,45; 15,465).
- **Điểm đích đã dùng:** car_C06 (29,05; 15,5; 90°), car_C01 (9,85; 15,0; 90°), car_A01 (7,4; 28,8; 90°).

## Hạn chế đã biết

Số đo ngày 13/12/2026, với cấu hình hiện tại, chạy không mở GUI. Gồm 19/19 lượt thành công và 0 recovery.

- **Vùng home/start lệch nhiều nhất.**
  - Sai số cuối so với đích là 36–53 cm, lần nào cũng cùng một chiều.
  - Đo bằng `amcl_err.py` thấy AMCL lệch 21–34 cm theo trục x so với vị trí thật, tức khoảng 2/3 sai số. Phần còn lại là khoảng robot dừng lệch trong dung sai đích 25 cm.
  - Nav2 vẫn báo đến đích vì nó so với vị trí AMCL ước lượng.
  - AMCL chưa được chỉnh cho hầm này.
- **Ngoài home, AMCL lệch 3–30 cm.** Có 5 lượt vượt dung sai 25 cm một chút (27–30 cm): L2, làn C và car_C06.
- **Sai số hướng 1,5–18°.** AMCL chỉ lệch tối đa 5°, nên phần lớn đến từ dung sai hướng 0,25 rad (khoảng 14°).
- **Sai số định vị 1–2 cm** trong tài liệu SLAM là của slam_toolbox, không áp dụng cho AMCL.
- **Mới chạy thật tới 2/14 làn robot** (dãy C, x = 29,05 và 9,85), cùng L1, L2 và vùng rẽ đông.
- **A\* chỉ đi theo costmap, không theo luật làn.** Đường đi có thể cắt chéo qua ô đỗ trống và làn robot, và không theo mũi tên một chiều. Muốn đi đúng làn thì cần keepout filter hoặc route server.
