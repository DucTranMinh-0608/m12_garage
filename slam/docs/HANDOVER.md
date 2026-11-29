# Bàn giao SLAM → Navigation — hầm B2

Tài liệu cho người làm Navigation. Đọc xong là chạy được mô phỏng, robot, bản đồ, định vị, và biết mọi frame, topic, giới hạn để nối Nav2 vào. Phần SLAM dừng ở đây: AI và người phụ trách SLAM không làm Nav2 (planner, controller, costmap, AMCL).

Tài liệu liên quan:
- `slam/README.md`: tham số chi tiết của từng launch.
- `slam/docs/REPORT.md`: số đo chất lượng bản đồ và định vị.
- `slam/docs/ROADMAP.md`: quyết định D1–D10, bài học 1–38.

## 1. Có gì

| Thứ | Ở đâu |
|---|---|
| Hầm B2 (Gazebo Harmonic, 28 xe), đọc thẳng `worlds/`, `models/` của repo, không sửa | `worlds/parking.sdf`; launch `m12_description/garage.launch.py` |
| Robot `m12_robot`: vi sai, lidar 2D, IMU; URDF/xacro, thả vào world đang chạy, bridge ROS ↔ Gazebo | `slam/src/m12_description/` |
| Bản đồ SLAM có 28 xe (ảnh cho Nav2 + posegraph cho slam_toolbox), bản chỉ có kết cấu | `slam/maps/` |
| Định vị bằng slam_toolbox localization, phát TF `map → odom` | `m12_slam/localization.launch.py` |
| Smoke test một lệnh | `ros2 run m12_slam smoke_test.py` |
| Image Docker cho cả phần trên (tuỳ chọn) | `slam/docker/` |

**Khung `map` trùng khung world của Gazebo** (D6), cho cả ảnh bản đồ lẫn posegraph. Toạ độ trong `worlds/parking.sdf` dùng thẳng làm toạ độ đích cho Nav, không phải trừ gì. Ví dụ ô sạc B03 ở (18,95; 20,425), home ở (42; 3).

## 2. Chạy nhanh

Chọn **native** (mục 2.1) hoặc **Docker** (mục 2.2). Cả hai dùng chung mã nguồn và bản đồ trong repo.

### 2.1. Native: Ubuntu 24.04 + ROS 2 Jazzy

Cài gói (một lần):

```bash
sudo apt install -y ros-jazzy-ros-base ros-jazzy-ros-gz ros-jazzy-xacro ros-jazzy-robot-state-publisher \
  ros-jazzy-tf2-ros ros-jazzy-tf2-tools ros-jazzy-rviz2 ros-jazzy-slam-toolbox ros-jazzy-nav2-map-server \
  ros-jazzy-rosbag2-storage-mcap ros-jazzy-teleop-twist-keyboard python3-colcon-common-extensions \
  python3-numpy python3-scipy python3-pil python3-yaml libeigen3-dev libboost-serialization-dev libtbb-dev
```

Nguồn apt của ROS 2 phải có sẵn (hướng dẫn cài ROS 2 Jazzy chính thức). Gazebo Harmonic đi kèm `ros-jazzy-ros-gz` (bản vendor của ROS), không cần cài `gz-harmonic` riêng.

Build và kiểm:

```bash
cd m12_garage/slam
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash                    # đặt M12_GARAGE_ROOT; mỗi terminal mới đều phải source
ros2 run m12_slam smoke_test.py              # khoảng 1–2 phút, cuối cùng in "KẾT QUẢ: PASS (23/23 mục đạt)"
```

Mở hầm, thả robot, định vị trên bản đồ bàn giao, rviz:

```bash
ros2 launch m12_slam localization.launch.py
```

Trong rviz thấy: bản đồ, robot ở home (42; 3), scan đỏ khớp tường, cây TF. Lái thử ở terminal khác:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard     # i tiến, j/l quay, k dừng
```

### 2.2. Docker

Cần Docker Engine + Compose v2 (cài như `README.md` gốc của repo, mục 1). Không cần ROS trên máy.

```bash
cd m12_garage
slam/docker/run.sh build                     # lần đầu: tải khoảng 1,2 GB, 10–20 phút; image m12-slam:jazzy (5,3 GB trên đĩa)
slam/docker/run.sh ros2 run m12_slam smoke_test.py
slam/docker/run.sh ros2 launch m12_slam localization.launch.py
slam/docker/run.sh                           # bash trong container, đã source ROS và workspace
```

- `run.sh` đặt UID/GID, nhóm GPU, `DISPLAY`, `XAUTHORITY`, chạy `xhost +SI:localuser:<tên>` rồi gọi `docker compose -f slam/docker/compose.yaml run --rm slam <lệnh>`.
- Lần chạy đầu, container build workspace vào `slam/build_docker/`, `slam/install_docker/` (khoảng 1 phút), tách khỏi `build/`, `install/` của bản native. Các lần sau chỉ kiểm lại.
- Container dùng mạng, IPC và PID của máy (`network_mode`, `ipc`, `pid: host`): node native trên máy (ví dụ Nav2) thấy topic trong container và ngược lại, khi cùng `ROS_DOMAIN_ID`. `ROS_DOMAIN_ID`, `GZ_PARTITION` của terminal được chuyển vào container.
- Ctrl-C ở terminal tắt hệ trong container như bản native. Từ script (không có terminal) thì gửi SIGINT cho tiến trình `run.sh`; script chuyển tín hiệu vào container. Đừng `kill` thẳng tiến trình `docker compose`: CLI thoát nhưng container vẫn chạy (bài học 38). Container sót thì dừng bằng `docker kill --signal INT <tên>` (`docker ps` để xem tên).
- Lần đầu sau khi cài Docker phải đăng nhập lại để quyền nhóm `docker` có hiệu lực.
- Image cài bản mới nhất của các gói ROS lúc build. Đã kiểm với các phiên bản ở mục 10.

### 2.3. Máy ảo, GPU ảo (máy của người phụ trách SLAM)

Trên máy ảo VMware (GPU ảo SVGA3D), lidar render bằng GPU đo sai và GUI ogre2 nháy hình (ROADMAP bài học 1, D9). Thêm hai tham số lúc chạy, không đổi file nào:

```bash
ros2 launch m12_slam localization.launch.py gui_engine:=ogre server_cpu_render:=true
ros2 run m12_slam smoke_test.py --cpu-render                       # sensor ogre2 + CPU
ros2 run m12_slam smoke_test.py --engine ogre --cpu-render         # sensor ogre + CPU
```

`server_cpu_render:=true` cần `DISPLAY` kể cả khi không mở GUI. Từ terminal không có màn hình (SSH, shell của VSCode) thì đặt trước `export DISPLAY=:0 XAUTHORITY=$(ls /run/user/$(id -u)/.mutter-Xwaylandauth.* | head -1)`. Đây là cấu hình riêng của từng máy, không ghi vào repo. Máy có GPU thật thì không cần các tham số này.

## 3. Mỗi việc một lệnh

Mọi lệnh dưới đây chạy sau `source slam/install/setup.bash` (native) hoặc trong `slam/docker/run.sh ...` (Docker).

| Việc | Lệnh |
|---|---|
| Mở hầm (server + GUI + bridge `/clock`) | `ros2 launch m12_description garage.launch.py` |
| Thả robot + bridge vào hầm đang mở | `ros2 launch m12_description robot.launch.py` (vị trí: `x:= y:= yaw:=`, mặc định home) |
| Mở hầm + thả robot | `ros2 launch m12_description sim.launch.py` (`rviz:=true` để xem) |
| Quét SLAM (lập bản đồ mới), lái tay | `ros2 launch m12_slam mapping.launch.py`, rồi `ros2 run m12_slam save_map.sh <thư mục>/<tên>` |
| Phát bản đồ có sẵn từ file yaml (nav2_map_server) | `ros2 launch m12_slam map_server.launch.py` (`map:=<yaml>`, `topic:=`) |
| Định vị trên bản đồ có sẵn (mở hầm + robot + slam_toolbox localization + rviz) | `ros2 launch m12_slam localization.launch.py` |
| Đặt lại vị trí robot | rviz: nút "2D Pose Estimate"; hoặc `ros2 run m12_slam initial_pose.py --ros-args -p use_sim_time:=true -p pose:="x,y,yaw"` |
| Lái tay | `ros2 run teleop_twist_keyboard teleop_twist_keyboard` |
| Smoke test | `ros2 run m12_slam smoke_test.py` (`--engine ogre`, `--cpu-render`, `--gui-engine ogre2`) |
| Xem cây TF | `ros2 run tf2_tools view_frames` |

Tham số chung của mọi launch mở hầm: `gui:=false` (không GUI), `gui_engine:=ogre|ogre2`, `sensor_engine:=ogre|ogre2`, `server_cpu_render:=true|false`, `gz_partition:=<tên>`. Mặc định là của repo: ogre2, render GPU. Bảng đầy đủ ở `slam/README.md`.

**Tắt:** Ctrl-C ở terminal chạy launch, hoặc đóng cửa sổ Gazebo. Mọi tiến trình thoát trong vài giây. Hai lỗi thư viện đã biết, launch đã xử lý và chỉ in một dòng `[WARN]`: engine `ogre` luôn segfault khi tắt; slam_toolbox thỉnh thoảng abort khi tắt (bài học 37).

**Thả robot ở chỗ khác home:** `localization.launch.py x:=21.0 y:=26.6 yaw:=0.0` thả robot ở đó và lấy luôn vị trí này làm vị trí ban đầu cho định vị.

## 4. Bản đồ

| File | Nội dung | Dùng cho |
|---|---|---|
| `slam/maps/b2_garage.pgm`, `.yaml` | Bản đồ SLAM có 28 xe. 914 × 699 ô, 0,05 m/ô, trinary, `free_thresh: 0.196`, `origin` (−0,071; −0,070) | `nav2_map_server`, static layer của costmap |
| `slam/maps/b2_garage.posegraph`, `.data` | Posegraph slam_toolbox của cùng lần quét (35 MB) | slam_toolbox localization (`localization.launch.py`) |
| `slam/maps/b2_structure.pgm`, `.yaml` | Chỉ có tường, cột, tủ robot; sinh từ SDF, không quét. 945 × 800 ô, 0,05 m/ô | Tham khảo: vùng nào là kết cấu cố định, vùng nào là xe |

- Frame của bản đồ là `map`, trùng world Gazebo (D6). Hai bản cùng khung toạ độ, chồng lên nhau được.
- Chất lượng: ATE 1,1 cm; 15 cột lệch trung bình 0,8 cm, lớn nhất 1,9 cm; kích thước hầm 45,601 × 34,597 m (thật 45,6 × 34,6). Xem `REPORT.md` mục 2.
- **Hai nguồn `/map`, không chạy cùng lúc trên một topic:**
  - slam_toolbox localization phát `/map` dựng từ posegraph. Ảnh này lệch +nửa ô (+2,5 cm theo x và y) so với khung `map` thật (bài học 24). TF và vị trí không bị lệch;
  - `map_server.launch.py` phát đúng file yaml, đúng tới từng ô.
  
  Nếu chạy cả hai (ví dụ định vị bằng slam_toolbox, static layer đọc file) thì đổi topic của một bên, ví dụ `map_server.launch.py topic:=/map_file`.

## 5. Robot `m12_robot`

| Thông số | Giá trị |
|---|---|
| Dẫn động | Vi sai 2 bánh + 1 bánh tự lựa phía sau |
| Thân | Hộp 0,8 × 0,5 × 0,2 m, 25 kg |
| Footprint (khung `base_footprint`) | Chữ nhật 0,8 × 0,6 m tính cả bánh, x từ −0,55 tới +0,25, y từ −0,3 tới +0,3. Dạng Nav2: `[[0.25, 0.3], [0.25, -0.3], [-0.55, -0.3], [-0.55, 0.3]]` |
| Tâm quay | `base_footprint`, ngay dưới tâm trục bánh. Đầu xe chỉ nhô 0,25 m, đuôi 0,55 m |
| Bánh | Bán kính 0,1 m, cách nhau 0,55 m |
| Giới hạn (DiffDrive) | v ≤ 1,0 m/s, ω ≤ 1,5 rad/s, a ≤ 1,0 m/s², α ≤ 2,0 rad/s² |
| Lidar | 2D 360°, 10 Hz, `/scan` 360 tia (1°), tầm 0,12–20 m, nhiễu σ 1 cm; mặt quét cao 0,60 m, ngay trên `base_footprint` (x = y = 0) |
| IMU | 100 Hz, cao 0,16 m |
| Home | (42,0; 3,0), yaw 0 (nhìn về đông), vùng rẽ đông, cạnh tủ robot |
| Ô gạch chéo (làn robot) giữa ô sạc dãy B, C | rộng khoảng 1,8 m |

`/cmd_vel` là `geometry_msgs/Twist` (D8): khớp mặc định của Nav2 Jazzy (`enable_stamped_cmd_vel: false`). DiffDrive giữ lệnh cuối cùng cho tới khi có lệnh mới, nên controller phải gửi lệnh 0 khi dừng. **Chờ người làm Nav xác nhận** (mục 9).

## 6. Frame và TF

```
map ──► odom ──► wheel_odom ──► base_footprint ──► base_link ──► lidar_link
                                                            ├──► imu_link
                                                            └──► left_wheel_link, right_wheel_link, caster_link
```

| Cạnh | Ai phát | Ghi chú |
|---|---|---|
| `map → odom` | slam_toolbox: chế độ mapping khi quét, localization khi chạy Nav (`localization.launch.py`) | Theo REP-105. Nếu Nav dùng AMCL thì AMCL phát cạnh này, giữ tên frame mặc định, không chạy slam_toolbox |
| `odom → wheel_odom` | `static_transform_publisher` trong `robot.launch.py`, bằng đúng vị trí thả robot | Nhờ cạnh này, gốc `odom` trùng world lúc thả |
| `wheel_odom → base_footprint` | Plugin DiffDrive của Gazebo (qua bridge, `/tf`) | Cùng nội dung với `/odom` |
| `base_footprint → base_link → lidar_link, imu_link`, bánh | `robot_state_publisher` (URDF), `/joint_states` | |

- Frame cho Nav2: `global_frame: map`, `odom_frame: odom`, `robot_base_frame: base_footprint`, topic odom `/odom`, topic scan `/scan`.
- `/odom` có `header.frame_id: wheel_odom`, không phải `odom`, vì DiffDrive phát trong khung riêng (D6). Node nào đọc thẳng `/odom` để lấy vận tốc thì không bị ảnh hưởng. Node nào cần vị trí ở khung `odom` thì tra TF `odom → base_footprint`, đừng lấy `pose` trong `/odom`.
- Gốc `odom` trùng world lúc thả robot, rồi trôi theo odometry. Chỉ `map` là khung đáng tin để lấy toạ độ.
- **Mọi node phải đặt `use_sim_time: true`.** Giờ lấy từ `/clock` của Gazebo.

## 7. Topic

| Topic | Kiểu | Tần số (giờ mô phỏng) | Ghi chú |
|---|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | | Lệnh vào robot (D8) |
| `/scan` | `sensor_msgs/LaserScan` | 10 Hz | 360 tia, frame `lidar_link`. Dùng topic này cho costmap và định vị |
| `/scan_full` | `sensor_msgs/LaserScan` | 10 Hz | 2880 tia Gazebo render; `/scan` lấy mỗi tia thứ 8 (bài học 2). Không cần dùng |
| `/odom` | `nav_msgs/Odometry` | 50 Hz | `wheel_odom → base_footprint`; hiệp phương sai bằng 0 |
| `/imu` | `sensor_msgs/Imu` | 100 Hz | frame `imu_link`; hiệp phương sai bằng 0 |
| `/joint_states` | `sensor_msgs/JointState` | 50 Hz | hai bánh |
| `/tf`, `/tf_static` | `tf2_msgs/TFMessage` | | mục 6 |
| `/robot_description` | `std_msgs/String` | latched | URDF |
| `/clock` | `rosgraph_msgs/Clock` | | giờ mô phỏng |
| `/map` | `nav_msgs/OccupancyGrid` | latched | slam_toolbox hoặc `map_server.launch.py` (mục 4) |
| `/initialpose` | `geometry_msgs/PoseWithCovarianceStamped` | | đặt lại vị trí cho slam_toolbox; AMCL cũng đọc topic này |
| `/pose` | `geometry_msgs/PoseWithCovarianceStamped` | ~1 tin / 0,9 m | vị trí slam_toolbox tính ở mỗi scan được xử lý. Muốn vị trí liên tục thì tra TF `map → base_footprint` |
| `/ground_truth/odom` | `nav_msgs/Odometry` | 50 Hz | Vị trí thật ở khung world. **Chỉ có trong mô phỏng, chỉ để chấm điểm**: Nav không được dùng để điều khiển |

## 8. Nối Nav2 vào (chỉ là điểm nối, phần Nav do người làm Nav quyết)

Hai cách định vị, cả hai giữ nguyên tên frame:

| | (A) slam_toolbox localization (đã kiểm ở Phase 5) | (B) AMCL của Nav2 (chưa kiểm) |
|---|---|---|
| Chạy | `localization.launch.py` + phần điều hướng của Nav2, không bật AMCL, không bật map_server trên `/map` | `sim.launch.py` + `map_server.launch.py` (hoặc map_server của Nav2) + AMCL, không chạy slam_toolbox |
| Bản đồ | posegraph `b2_garage`; `/map` lệch nửa ô | `b2_garage.yaml`, đúng từng ô |
| Đặt lại vị trí | `/initialpose` | `/initialpose` |
| Ưu | bám vị trí ATE 1,2–1,6 cm, hội tụ từ lệch 0,5 m và 15° | cập nhật cả khi quay tại chỗ |
| Nhược | cập nhật mỗi ~0,9 m, không cập nhật khi quay tại chỗ (mục 11) | chưa đo trên hầm này |

Robot luôn được thả qua `robot.launch.py` (hoặc `sim.launch.py`, `localization.launch.py`). Đừng thả robot bằng cách khác: cạnh `odom → wheel_odom` phải bằng đúng vị trí thả.

## 9. Việc chờ người làm Nav xác nhận

| # | Việc | Hiện tại | Nếu đổi |
|---|---|---|---|
| D8 | Kiểu `/cmd_vel` | `geometry_msgs/Twist` | Muốn `TwistStamped` (`enable_stamped_cmd_vel: true`): chỉ sửa mục `/cmd_vel` trong `slam/src/m12_description/config/robot_bridge.yaml` (`ros_type_name: "geometry_msgs/msg/TwistStamped"`), build lại. DiffDrive phía Gazebo không đổi |

## 10. Môi trường đã kiểm

| | Native (máy phát triển) | Docker (`m12-slam:jazzy`) |
|---|---|---|
| Hệ điều hành | Ubuntu 24.04.5, máy ảo VMware, GPU ảo SVGA3D | `ros:jazzy-ros-base` (Ubuntu 24.04) |
| ROS 2 | Jazzy | Jazzy |
| Gazebo | gz-sim 8.15.0, gz-rendering 8.2.3 (bản vendor của ROS, `ros-jazzy-gz-sim-vendor` 0.0.13) | như native |
| slam_toolbox | 2.8.5 | 2.8.5 |
| ros_gz | 1.0.24 | 1.0.25 |
| nav2_map_server, rviz2 | 1.3.14, 14.1.24 | như native |
| Engine đã kiểm | sensor ogre2 và ogre, render CPU (D9); GUI ogre | như native |

- Image gốc của repo (`Dockerfile` ở gốc) dùng gói `gz-harmonic` của OSRF (ngày 29/11/2026: `libgz-sim8` 8.15.0, `libgz-rendering8` 8.3.0), không có ROS. Phần SLAM không dùng image đó; nó tự mở hầm bằng Gazebo bản vendor của ROS, cùng gz-sim 8.15.0, chỉ khác bản gz-rendering (8.2.3). Chưa thử thả robot vào hầm do image gốc mở.
- Máy có GPU thật (Intel/AMD) chưa được kiểm với phần SLAM. Ở đó dùng mặc định (ogre2, render GPU); nếu lidar ra toàn `inf` hoặc toàn 0,12 m thì thêm `server_cpu_render:=true` (bài học 1). `smoke_test.py` phát hiện trường hợp này (mục "Lidar đo đúng").
- Máy NVIDIA: chưa kiểm.

## 11. Giới hạn đã biết

**Bản đồ**
- Lối vào: tia lidar đi ra sân không tường trả `inf`. Nêm khoảng 1,5 m trước khe lối vào và bản thân khe là ô chưa biết (27% vùng 3 m sát lối vào; bài học 22). Costmap nên coi ô chưa biết ở đây là không đi được, hoặc dùng `b2_structure` để biết hình dạng lối vào.
- Xe trong bản đồ là trạng thái lúc quét. Xe ra vào thì bản đồ không tự cập nhật.
- Trong thân xe SUV có ô trống lẻ: ở 0,60 m, lát cắt mesh xe hở ở đầu xe (bài học 28). Bao ngoài xe vẫn đúng.
- Lidar 2D chỉ thấy vật ở độ cao 0,60 m. Vật thấp hơn hoặc cao hơn mặt quét không có trên bản đồ, không có trong `/scan`.
- `/map` của slam_toolbox lệch nửa ô (2,5 cm); file yaml đã sửa (bài học 24, mục 4).

**Định vị (slam_toolbox localization)**
- Chỉ cập nhật vị trí mỗi ~0,9 m đường đi, **không cập nhật khi quay tại chỗ**. Giữa hai lần cập nhật, TF đi theo odometry (bài học 32). Odom mô phỏng lý tưởng nên không thấy ảnh hưởng; robot thật trượt bánh khi quay thì sai số sau mỗi lần quay sẽ lớn hơn.
- **Không bật `check_min_dist_and_heading_precisely`.** Với tham số này, slam_toolbox 2.8.5 thỉnh thoảng nhảy vị trí về đúng (0; 0) khi robot quay tại chỗ, không có log (bài học 33). Nếu Nav cần định vị trong lúc quay tại chỗ thì nên cân nhắc AMCL (mục 8).
- `/initialpose`: slam_toolbox chỉ dùng x, y, yaw, bỏ qua hiệp phương sai và `frame_id` (luôn hiểu là khung `map`). Cửa sổ khớp đầu ±0,5 m, ±20°. Lệch hơn thì có thể vẫn bắt lại nhờ khép vòng (đã thấy với 1,4 m), nhưng không đảm bảo.
- Đặt lại vị trí ngay trong vùng nhiều xe đã đổi chỗ so với bản đồ có thể giữ lệch ~20 cm trong vài mét, tới khi ra khỏi vùng đó (Phase 5: 1/12 lần thử, hội tụ sau 7,85 m). Bám vị trí liên tục qua vùng đổi xe vẫn tốt (≤ 3,3 cm).
- Sai số bám vị trí lớn nhất ở vùng rẽ đông (x ≈ 42,6; y 13–19) khi đi về nam: 6,5–9 cm, tới 16,7 cm khi xe `car_B07` vắng. Đoạn này ít vật cản theo hướng y.

**Mô phỏng**
- Odom và IMU lý tưởng; hiệp phương sai trong `/odom`, `/imu` bằng 0. Bộ lọc (ví dụ robot_localization) cần tự đặt hiệp phương sai.
- Tham số khớp scan (`correlation_search_space_smear_deviation` 0,02 m) và tham số localization chọn theo nhiễu lidar mô phỏng σ 1 cm, odom lý tưởng. Robot thật phải chỉnh lại (bài học 25).
- `/ground_truth/odom` chỉ để chấm điểm, không dùng cho Nav.
- Bước mô phỏng 5 ms (của world, không đổi). RTF trên máy phát triển khoảng 0,94–1,0.

**Chạy song song, tắt máy**
- Hai hệ chạy cùng lúc trên một máy phải khác `ROS_DOMAIN_ID` (ROS) **và** khác `gz_partition` (Gazebo). Không phát lại rosbag cùng lúc với mô phỏng trên cùng domain: hai nguồn `/clock`, `/tf` trộn vào nhau (bài học 23).
- Launch từ chối chạy nếu đã có `gz sim` trong cùng partition, kể cả container hầm gốc (`docker compose up` ở gốc repo, cũng dùng partition `m12_garage`).
- Kiểm còn `gz sim` sót: `pgrep -af '^gz sim'`. Không dùng `pgrep -x gz` (`gz` là script Ruby) hay `pkill -f <mẫu>` (khớp luôn shell đang chạy lệnh; bài học 14, 35).

**Render engine** (ROADMAP mục 1, D9)
- Mặc định của repo là ogre2 cho cả GUI và sensor. Đổi lúc chạy bằng `gui_engine:=ogre`, `sensor_engine:=ogre`; không sửa `config/gui.config` hay `worlds/parking.sdf`.
- Trên GPU ảo (máy ảo), lidar render bằng GPU đo sai: ogre2 cho phần lớn tia `inf`, ogre cho mọi tia bằng `range_min`. Phải render server bằng CPU (`server_cpu_render:=true`, cần `DISPLAY`; EGL headless không dùng được).

## 12. Dữ liệu ngoài git

| Thứ | Ở đâu (máy phát triển) | Ghi chú |
|---|---|---|
| Rosbag 4 lần quét: `survey_1`, `survey_2`, `survey_3` (bản đồ bàn giao dựng từ `survey_3`), `survey_cars` (10/28 xe đổi chỗ) | `slam/bags/`, tổng 773 MB, mcap | Lộ trình `survey` 420 m. Topic: `/scan /odom /tf /tf_static /clock /imu /ground_truth/odom /robot_description` |
| Kết quả chạy SLAM và định vị trên bag, script thử | `slam/results/` | Không cần cho Nav |

Hai thư mục này nằm trong `slam/.gitignore`, không có trong bản clone. Cần thì xin người phụ trách SLAM chép sang. Ghi bag mới: `ros2 launch m12_slam record_route.launch.py` (`slam/README.md`).

## 13. Sự cố thường gặp

| Hiện tượng | Nguyên nhân, cách xử lý |
|---|---|
| `Chưa có M12_GARAGE_ROOT` | Chưa `source slam/install/setup.bash` ở terminal này |
| `Đang có gz sim trong partition ...` | Còn hệ cũ chưa tắt, hoặc đang mở hầm gốc bằng Docker. Tắt nó, hoặc thêm `gz_partition:=<tên khác>` |
| rviz không có bản đồ, không có TF `map` | slam_toolbox chưa nạp xong (vài giây), hoặc thiếu `slam/maps/b2_garage.posegraph`, `.data` |
| `/scan` toàn `inf` hoặc toàn 0,12 m | GPU ảo: thêm `server_cpu_render:=true` (mục 2.3) |
| GUI Gazebo nháy hình | `gui_engine:=ogre` |
| Robot không chạy khi gửi `/cmd_vel` | Sai kiểu tin (phải `Twist`, mục 9), hoặc khác `ROS_DOMAIN_ID` |
| Node khác không thấy topic | Khác `ROS_DOMAIN_ID`; hoặc quên `use_sim_time: true` nên TF bị coi là quá cũ |
| Docker: `could not connect to display` | Chạy từ terminal của desktop, hoặc đặt `DISPLAY`, `XAUTHORITY` như mục 2.3 rồi chạy lại `run.sh` |
| rviz in `[ERROR] ... indexed_8bit_image ... active samplers with a different type refer to the same texture image unit` | Thông báo của rviz trên driver Mesa, bản đồ vẫn hiện đúng. Bỏ qua |
| Docker: lỗi `/dev/dri` | Máy không có GPU dùng được trong container: xoá khối `devices`, `group_add` trong `slam/docker/compose.yaml` |
