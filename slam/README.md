# SLAM cho hầm B2

Workspace ROS 2 (colcon) của phần SLAM: mở hầm, robot mô phỏng, quét SLAM, đánh giá bản đồ, định vị, smoke test, image Docker. Kế hoạch và trạng thái: `docs/ROADMAP.md`. **Người làm Navigation đọc `docs/HANDOVER.md` trước**; tài liệu này là tham chiếu chi tiết của từng launch.

Môi trường vật lý (`models/`, `worlds/`, `config/` ở gốc repo) được đọc thẳng, không chép, không sửa.

## Yêu cầu

- Ubuntu 24.04, ROS 2 Jazzy. Hoặc chỉ cần Docker: xem mục "Docker" ở cuối.
- Gói apt (một lệnh):

  ```bash
  sudo apt install -y ros-jazzy-ros-base ros-jazzy-ros-gz ros-jazzy-xacro ros-jazzy-robot-state-publisher \
    ros-jazzy-tf2-ros ros-jazzy-tf2-tools ros-jazzy-rviz2 ros-jazzy-slam-toolbox ros-jazzy-nav2-map-server \
    ros-jazzy-rosbag2-storage-mcap ros-jazzy-teleop-twist-keyboard python3-colcon-common-extensions \
    python3-numpy python3-scipy python3-pil python3-yaml libeigen3-dev libboost-serialization-dev libtbb-dev
  ```

  `ros-jazzy-ros-gz` gồm `ros_gz_sim`, `ros_gz_bridge` và Gazebo Harmonic bản vendor của ROS. `libeigen3-dev`, `libboost-serialization-dev`, `libtbb-dev` để build `posegraph_dump` (C++). `python3-numpy/scipy/pil` cho script đánh giá.

## Build

```bash
cd m12_garage/slam
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash        # đặt M12_GARAGE_ROOT = thư mục gốc repo
```

Đường dẫn gốc repo được ghi lúc build. Dời hoặc đổi tên thư mục repo thì build lại.

## Mở hầm

```bash
ros2 launch m12_description garage.launch.py                     # mặc định repo: GUI và sensor ogre2, render GPU
ros2 launch m12_description garage.launch.py gui:=false          # không GUI
```

Launch chạy server và GUI `gz sim` thành hai tiến trình riêng, kèm bridge `/clock` (ROS `rosgraph_msgs/Clock`). Mô phỏng chạy ngay (`run:=false` để mở ở trạng thái tạm dừng).

| Tham số | Mặc định | Ý nghĩa |
|---|---|---|
| `gui` | `true` | `false`: chỉ chạy server |
| `gui_engine` | `ogre2` | engine của GUI: `ogre2` hoặc `ogre` |
| `sensor_engine` | `ogre2` | engine của sensor (lidar) trên server: `ogre2` hoặc `ogre` |
| `server_cpu_render` | `false` | `true`: server render bằng CPU (`LIBGL_ALWAYS_SOFTWARE=1`, chỉ cho server). Cần trên máy ảo có GPU ảo, nơi lidar đo sai khi render bằng GPU. Vẫn cần `DISPLAY` |
| `gz_partition` | biến `GZ_PARTITION`, không có thì `m12_garage` | partition của gz-transport |
| `run` | `true` | `false`: mở ở trạng thái tạm dừng |
| `verbose` | `3` | mức log của gz (0–4) |
| `world`, `gui_config` | `worlds/parking.sdf`, `config/gui.config` của repo | đổi file world hoặc cấu hình GUI |

Engine được đổi bằng cờ `--render-engine-gui` / `--render-engine-server` lúc chạy. Cờ thắng giá trị `ogre2` ghim trong `config/gui.config` và `worlds/parking.sdf`, nên các file đó giữ nguyên.

Lệnh `gz` ở terminal khác phải cùng partition, ví dụ:

```bash
GZ_PARTITION=m12_garage gz model --list | grep -c car_          # 28
```

Launch từ chối chạy nếu đã có `gz sim` khác trong cùng partition (tránh trộn với server cũ chưa tắt).

## Robot

```bash
ros2 launch m12_description sim.launch.py                        # mở hầm + thả robot ở home (một lệnh)
ros2 launch m12_description sim.launch.py rviz:=true             # kèm rviz
ros2 launch m12_description robot.launch.py                      # chỉ thả robot, khi hầm đã mở bằng garage.launch.py
```

`sim.launch.py` nhận mọi tham số của `garage.launch.py` ở trên và của `robot.launch.py`:

| Tham số | Mặc định | Ý nghĩa |
|---|---|---|
| `x`, `y`, `yaw` | `42.0`, `3.0`, `0.0` | vị trí thả ở khung world (m, m, rad). Mặc định là home: vùng rẽ đông, gần tủ robot |
| `rviz` | `false` | `true`: mở rviz2 (`rviz/robot.rviz`) |

Robot `m12_robot` (`urdf/m12_robot.urdf.xacro`): vi sai 2 bánh + bánh tự lựa, footprint 0,8 × 0,6 m (x từ −0,55 tới +0,25 m quanh trục bánh), bánh bán kính 0,1 m cách nhau 0,55 m, v ≤ 1 m/s, ω ≤ 1,5 rad/s. Lidar 2D 360° ở độ cao 0,60 m, tầm 0,12–20 m. IMU 100 Hz.

| Topic | Kiểu | Ghi chú |
|---|---|---|
| `/cmd_vel` | `geometry_msgs/Twist` | lệnh vào robot; robot giữ lệnh cuối tới khi có lệnh mới |
| `/scan` | `sensor_msgs/LaserScan` | 10 Hz, 360 tia (1°), frame `lidar_link` |
| `/scan_full` | `sensor_msgs/LaserScan` | 2880 tia Gazebo render; `/scan` lấy mỗi tia thứ 8 |
| `/odom` | `nav_msgs/Odometry` | 50 Hz, `wheel_odom → base_footprint` |
| `/imu` | `sensor_msgs/Imu` | 100 Hz, frame `imu_link` |
| `/joint_states` | `sensor_msgs/JointState` | 50 Hz, hai bánh |
| `/tf`, `/tf_static`, `/robot_description`, `/clock` | | |
| `/ground_truth/odom` | `nav_msgs/Odometry` | vị trí thật ở khung world, 50 Hz. **Chỉ để chấm điểm**, node SLAM hay Nav không được đọc |

Cây TF: `odom → wheel_odom` (TF tĩnh bằng đúng vị trí thả, nên khung `odom` trùng khung world của Gazebo) → `base_footprint` (DiffDrive) → `base_link` → `lidar_link`, `imu_link`, bánh. `map → odom` do SLAM phát (từ Phase 3). Mọi node đặt `use_sim_time: true`.

Lái tay (terminal khác):

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard             # i tiến, j/l quay, k dừng, z giảm tốc
```

Thả robot khi world đã có `m12_robot` thì launch báo lỗi và tắt. `robot.launch.py` tắt thì robot vẫn ở lại trong world; muốn thả lại thì gỡ trước:

```bash
GZ_PARTITION=m12_garage gz service -s /world/parking/remove --reqtype gz.msgs.Entity \
  --reptype gz.msgs.Boolean --timeout 5000 --req 'name: "m12_robot" type: MODEL'
```

Giới hạn của mô phỏng: odom và IMU lý tưởng (odom gần như không trôi, IMU không nhiễu), hiệp phương sai trong `/odom` và `/imu` đều bằng 0. Mỗi lần thả, sdformat in 2 dòng `Warning ... gz_frame_id ... not defined in SDF`: vô hại.

## SLAM (package `m12_slam`)

slam_toolbox 2D, độ phân giải 0,05 m, có khép vòng. Cấu hình: `src/m12_slam/config/slam_mapping.yaml` (dòng `[ĐỔI]` là chỗ khác bản gốc của gói, có ghi lý do). Khung `map` trùng khung world của Gazebo (D6 trong `docs/ROADMAP.md`): toạ độ trên bản đồ đọc thẳng như toạ độ trong `worlds/parking.sdf`, cả ảnh bản đồ lẫn posegraph.

### Quét trực tiếp

```bash
ros2 launch m12_slam mapping.launch.py                           # mở hầm + robot + slam_toolbox + rviz; lái tay
ros2 run teleop_twist_keyboard teleop_twist_keyboard             # terminal khác
ros2 run m12_slam save_map.sh ~/maps/b2_live                     # terminal khác: -> b2_live.pgm/.yaml/.posegraph/.data
```

`mapping.launch.py` nhận mọi tham số của `sim.launch.py` (engine, `server_cpu_render`, `gui`, `x`/`y`/`yaw`...), thêm:

| Tham số | Mặc định | Ý nghĩa |
|---|---|---|
| `route` | rỗng | rỗng: lái tay. `survey` hoặc `loop`: `drive_route.py` tự lái theo `config/route.yaml` (chờ có TF `map → odom` rồi mới chạy) |
| `rviz` | `true` | rviz2 với `rviz/slam.rviz` (khung `map`) |
| `slam_mode` | `async` | `async` hoặc `sync` |
| `slam_params_file` | `config/slam_mapping.yaml` | |

`save_map.sh` lưu ảnh bằng `map_saver_cli` (chờ tới 10 s, trinary, `free_thresh: 0.196`) và posegraph bằng service `/slam_toolbox/serialize_map`. Thư mục đích phải có sẵn.

Ảnh bản đồ slam_toolbox phát trên `/map` bị dời +nửa ô (+2,5 cm theo x và y) so với khung `map` thật (Karto làm tròn về tâm ô; `docs/ROADMAP.md` bài học 24). File yaml do `save_map.sh` và `mapping_from_bag.launch.py` ghi đã trừ nửa ô vào `origin`, nên khớp khung `map`. Lối vào: tia lidar đi ra sân không tường nên trả `inf`, vùng nêm khoảng 1,5 m trước khe lối vào và bản thân khe luôn là ô chưa biết.

### Ghi rosbag theo lộ trình cố định, lập bản đồ từ bag

Cách làm của Phase 3: ghi bag một lần, rồi chạy SLAM trên bag bao nhiêu lần cũng được (chỉnh tham số không phải lái lại).

```bash
ros2 launch m12_slam record_route.launch.py                      # -> slam/bags/survey_<giờ>/, tự tắt khi lái xong
ros2 launch m12_slam mapping_from_bag.launch.py bag:=<thư mục bag>   # -> slam/results/<tên bag>_sync/, tự tắt
```

- `record_route.launch.py`: mở hầm không GUI, thả robot ở home, `drive_route.py` lái lộ trình `survey` (tham số `route`), `ros2 bag record` (mcap, giờ mô phỏng) các topic `/scan /odom /tf /tf_static /clock /imu /ground_truth/odom /robot_description`. Không chạy SLAM. Tham số `bag` đổi thư mục ra (phải chưa tồn tại), `gui:=true` để xem; nhận mọi tham số của `sim.launch.py`.
- `mapping_from_bag.launch.py`: không cần Gazebo. Phát lại chỉ `/scan /odom /tf /tf_static` (không phát ground truth), slam_toolbox chế độ `sync` (xử lý đủ mọi scan). `trajectory_logger.py` ghi `trajectory.csv` (TF `map → base_footprint` tại mỗi scan), khi bag hết thì lưu `map.pgm/.yaml/.posegraph/.data` rồi tắt. Tham số: `out`, `slam_mode`, `rate` (tốc độ phát), `slam_params_file`, `rviz`.

Lộ trình `survey` (`config/route.yaml`, 427 m, khoảng 20 phút mô phỏng): 2 vòng home → lối đi L2 (đi tây) → vùng rẽ tây → L1 (đi đông) → vùng rẽ đông → home, theo chiều mũi tên trên sàn; vòng 1 ghé 14 ô gạch chéo dãy B, C và lối vào. Tốc độ ≤ 0,5 m/s, quay ≤ 0,5 rad/s. `drive_route.py` bám ground truth, chỉ để ghi dữ liệu: không dùng bản đồ, không tránh vật cản, không phải bộ điều hướng.

Không phát lại bag cùng lúc với một mô phỏng khác trên cùng ROS domain: hai nguồn `/clock`, `/tf` trộn vào nhau, bản đồ và bag đang ghi đều hỏng. Muốn chạy song song thì đặt `ROS_DOMAIN_ID` khác nhau cho từng terminal (`GZ_PARTITION` chỉ tách phía Gazebo).

Trên máy ảo (D9) thêm `server_cpu_render:=true` (và `gui_engine:=ogre` nếu có GUI) như ở trên. `bags/` và `results/` nằm ngoài git.

### Đánh giá và bản đồ bàn giao (Phase 4)

Bản đồ bàn giao nằm ở `maps/`, khung `map` trùng world Gazebo:

| File | Nội dung |
|---|---|
| `b2_garage.pgm/.yaml` | Bản đồ SLAM có 28 xe, 0,05 m/ô, dùng với `nav2_map_server` |
| `b2_garage.posegraph/.data` | Posegraph cho slam_toolbox localization |
| `b2_structure.pgm/.yaml` | Chỉ có tường, cột, tủ robot; sinh từ SDF, để tham khảo |

Chất lượng xem `docs/REPORT.md`.

```bash
ros2 run m12_slam evaluate.py --result results/<kết quả> --bag bags/<bag>     # chỉ số 1-5, cột, tường, xe; ghi eval.json
ros2 run m12_slam evaluate.py --map maps/b2_garage.yaml                       # chỉ phần bản đồ (chỉ số 4, 5, phủ, xe)
ros2 run m12_slam export_map.py --results results/survey_{1,2,3}_p4 --out maps/b2_garage   # chọn bản tốt nhất, ghi maps/
ros2 run m12_slam gt_map_from_sdf.py --out maps/b2_structure --no-cars         # bản đồ chuẩn từ SDF (bỏ --no-cars: có xe)
ros2 run m12_slam posegraph_dump maps/b2_garage /tmp/b2                        # posegraph -> /tmp/b2.scans.csv, /tmp/b2.edges.csv
```

- `evaluate.py` so với `/ground_truth/odom` trong bag và với hình học SDF cắt ở độ cao lidar 0,60 m (`scripts/b2_geometry.py` đọc thẳng `worlds/`, `models/`, không sửa).
- Cột và tường được đo trên điểm scan thô chiếu theo tư thế posegraph đã tối ưu (`posegraph_dump`), không đo trên lưới 5 cm.
- `--png` ghi ảnh bản đồ chồng hình học SDF.

### Định vị trên bản đồ có sẵn (Phase 5)

slam_toolbox chế độ localization nạp `maps/b2_garage.posegraph`, phát TF `map → odom` (REP-105) và `/map` dựng từ posegraph. Không lập bản đồ mới, không ghi đè `maps/`.

```bash
# Mở hầm + thả robot ở home + định vị + rviz (vị trí ban đầu mặc định = vị trí thả robot)
ros2 launch m12_slam localization.launch.py gui_engine:=ogre server_cpu_render:=true   # máy ảo (D9)
ros2 launch m12_slam localization.launch.py x:=21.0 y:=26.6 yaw:=0.0                    # thả và định vị giữa L1
# Đặt lại vị trí khi đang chạy: nút "2D Pose Estimate" trong rviz, hoặc
ros2 run m12_slam initial_pose.py --ros-args -p use_sim_time:=true -p pose:="21.0,26.6,0.0"
```

- Tham số: `config/slam_mapping.yaml` (chung với mapping) rồi `config/slam_localization.yaml` (chỉ phần khác, có lý do từng dòng).
- `map:=<posegraph>` để dùng bản đồ khác; `initial_pose:="x,y,yaw"` (khung `map` = world) nếu robot không ở vị trí thả; `route:=loop` để tự lái thử (D10).
- slam_toolbox chỉ cập nhật vị trí mỗi ~0,9 m đường đi, không cập nhật khi quay tại chỗ; giữa hai lần cập nhật TF đi theo odometry (`docs/ROADMAP.md` bài học 32–33).

Thử trên rosbag (không cần Gazebo) và chấm điểm:

```bash
# Bám vị trí cả bag, khởi tạo ở home
ros2 launch m12_slam localization_bag.launch.py bag:=$M12_GARAGE_ROOT/slam/bags/survey_1 initial_pose:=42.0,3.0,0.0 out:=/tmp/loc
ros2 run m12_slam evaluate.py --loc /tmp/loc --bag bags/survey_1
# Thử hội tụ: phát từ 967 s, tới 977 s phát /initialpose lệch (+0,3; +0,4; +15°), chấm 20 m sau đó
ros2 launch m12_slam localization_bag.launch.py bag:=... start:=967 reinit_at:=977 duration:=100 \
    init_dx:=0.3 init_dy:=0.4 init_dyaw:=15 out:=/tmp/conv
ros2 run m12_slam evaluate.py --loc /tmp/conv --bag bags/survey_1 --converge
```

Thử "xe thay đổi": `record_route.launch.py car_changes:=default` đổi 10/28 vị trí xe theo `config/car_changes.yaml` lúc mô phỏng chạy (service `/world/parking/remove`, `/create`; không sửa `worlds/`), rồi mới ghi bag. Kết quả: `docs/REPORT.md` mục 6.

### Phát bản đồ từ file yaml (Phase 6)

```bash
ros2 launch m12_slam map_server.launch.py                        # maps/b2_garage.yaml lên /map
ros2 launch m12_slam map_server.launch.py map:=$M12_GARAGE_ROOT/slam/maps/b2_structure.yaml topic:=/map_structure node_name:=map_server_structure
```

`nav2_map_server` (lifecycle), launch tự configure và activate bằng `nav2_util lifecycle_bringup`. Bản đồ transient_local, frame `map`, đúng tới từng ô (không lệch nửa ô như `/map` của slam_toolbox). Không chạy cùng `localization.launch.py` trên cùng topic `/map`: slam_toolbox localization cũng phát `/map`. Tham số: `map`, `topic`, `node_name`, `use_sim_time` (mặc định `true`).

## Smoke test (Phase 6)

Một lệnh kiểm cả hệ bàn giao chạy được trên máy này, khoảng 1–2 phút:

```bash
ros2 run m12_slam smoke_test.py                                  # mặc định repo: sensor ogre2, render GPU, không GUI
ros2 run m12_slam smoke_test.py --engine ogre --cpu-render       # máy ảo (D9)
ros2 run m12_slam smoke_test.py --cpu-render --gui-engine ogre   # kèm GUI Gazebo, kiểm cả engine của GUI
```

Các mục kiểm:
- file bản đồ; `nav2_map_server` nạp được `b2_garage.yaml`, `b2_structure.yaml`;
- chạy `localization.launch.py` (robot ở home, `ROS_DOMAIN_ID` và `GZ_PARTITION` riêng, không đụng hệ khác);
- engine đã nạp trong tiến trình server (và GUI);
- 28 xe + `m12_robot`; tần số `/scan`, `/scan_full`, `/odom`, `/imu`, `/joint_states`, `/ground_truth/odom` theo giờ mô phỏng;
- cây TF, mỗi frame đúng cha; `/map` của slam_toolbox, `/robot_description`;
- định vị so với ground truth; lidar đo đúng tường đông (3,6 m) và tường nam (3,0 m) ±3 cm;
- lái 1,5 m bằng `/cmd_vel`, odom và định vị bám theo;
- SIGINT: launch mã 0, không còn tiến trình sót, log 0 `[ERROR]`, 0 `[Err]`.

Kết quả in ra và ghi `<log-dir>/result.txt` (mặc định `/tmp/m12_smoke_<partition>/`), cùng `launch.log`. Mã thoát 0 khi mọi mục đạt. Trên GPU ảo, chạy mặc định (render GPU) thì mục "Lidar đo đúng" trượt: đúng như D9, phải thêm `--cpu-render`.

## Docker

Image riêng cho phần SLAM (`slam/docker/`, D1), không thay `Dockerfile`, `docker-compose.yml` gốc. Image chỉ chứa phụ thuộc (ROS 2 Jazzy, Gazebo Harmonic bản vendor của ROS, slam_toolbox...); cả repo được gắn vào `/m12_garage`, workspace được build lúc chạy vào `build_docker/`, `install_docker/` (tách khỏi bản native).

```bash
cd m12_garage
slam/docker/run.sh build                                         # build image m12-slam:jazzy (lần đầu cần mạng)
slam/docker/run.sh ros2 run m12_slam smoke_test.py               # mọi lệnh ros2 như bản native
slam/docker/run.sh ros2 launch m12_slam localization.launch.py
slam/docker/run.sh                                               # bash trong container
```

- `run.sh` đặt UID/GID, nhóm GPU (`video`, `render`), `DISPLAY`, `XAUTHORITY`, gọi `xhost +SI:localuser:<tên>`, rồi `docker compose -f slam/docker/compose.yaml run --rm slam ...`. `ROS_DOMAIN_ID`, `GZ_PARTITION` của terminal được chuyển vào.
- Container dùng mạng, IPC, PID của máy: node native và node trong container thấy nhau khi cùng `ROS_DOMAIN_ID`; launch thấy cả `gz sim` ngoài container khi kiểm trùng partition.
- Ctrl-C: có terminal thì đi qua pty vào container. Không có terminal (script) thì gửi SIGINT/SIGTERM cho `run.sh`, script chuyển vào container bằng `docker kill --signal` (bài học 38).
- `M12_SKIP_BUILD=1` để bỏ bước kiểm build lúc khởi động (vài giây).
- Máy không có `/dev/dri`: xoá khối `devices`, `group_add` trong `compose.yaml`.

## Máy ảo có GPU ảo (máy phát triển)

Trên máy ảo VMware (GPU ảo SVGA3D): GUI ogre2 nháy hình, lidar render bằng GPU ảo đo sai (`docs/acceptance/phase0.md`). Dùng:

```bash
ros2 launch m12_description sim.launch.py gui_engine:=ogre server_cpu_render:=true rviz:=true
```

Đây là tham số lúc chạy, không đổi mặc định của repo. Nếu chạy từ terminal không có màn hình (ví dụ shell của VSCode), đặt trước: `export DISPLAY=:0 XAUTHORITY=$(ls /run/user/$(id -u)/.mutter-Xwaylandauth.* | head -1)` (cấu hình riêng của máy, không ghi vào repo).

## Tắt

Ctrl-C ở terminal chạy launch, hoặc đóng cửa sổ Gazebo (cả hệ tắt theo). Mọi tiến trình thoát trong vài giây, không để lại `gz sim` mồ côi; kiểm bằng `pgrep -af '^gz sim'` (không ra gì là sạch). Không dùng `pgrep -x gz`: `gz` là script Ruby, tên tiến trình là `ruby`.

- Engine `ogre` luôn segfault khi tắt (lỗi thư viện). Launch biết điều này: GUI ogre bị dừng ngay bằng SIGKILL, server ogre segfault thì chỉ in một dòng `[WARN]` và vẫn tính là thoát bình thường.
- Mọi tiến trình chạy lâu (server, GUI, bridge, node của robot, slam_toolbox, rviz, `ros2 bag`) chạy qua `scripts/gz_guard.py`: chưa thoát sau 4 s thì bị SIGKILL; launch bị `kill -9` thì chúng cũng chết theo.
- slam_toolbox 2.8.5 thỉnh thoảng abort lúc tắt (`context cannot be slept with because it's invalid`, bài học 37). Guard coi đó là thoát bình thường và in một dòng `[WARN]`; abort lúc đang chạy vẫn là lỗi.

## File cục bộ

File cấu hình chỉ dùng trên một máy đặt tên `*.local.*`; `.gitignore` đã bỏ qua chúng, cùng với `build/`, `install/`, `log/`, `build_docker/`, `install_docker/`, `log_docker/`, rosbag (`bags/`) và kết quả chạy SLAM trên bag (`results/`).
