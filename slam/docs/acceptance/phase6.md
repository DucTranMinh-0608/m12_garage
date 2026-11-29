# Biên bản nghiệm thu Phase 6 — Đóng gói và bàn giao

Ngày chạy: 29/11/2026. Máy: máy phát triển (VMware, GPU ảo SVGA3D, 4 nhân, 5,7 GB RAM, Ubuntu 24.04.5, ROS 2 Jazzy, gz-sim 8.15.0 bản vendor của ROS, slam_toolbox 2.8.5). Docker 29.1.3, Compose 2.40.3 (cài ở phase này).

Trạng thái: **đã nghiệm thu** (29/11/2026), phía người phụ trách SLAM.
- AI đã kiểm đạt 4/4 tiêu chí trên máy phát triển.
- Còn hai việc phải do người làm Nav: chạy theo `HANDOVER.md` trên máy của họ, và xác nhận D8 (mục 5, 6).

## 1. Đã làm

Quyết định của người phụ trách SLAM lúc bắt đầu phase:
- **D1:** làm thêm image Docker riêng cho SLAM;
- **D8:** giữ `Twist`, ghi là chờ người làm Nav xác nhận.

| File | Nội dung |
|---|---|
| `docs/HANDOVER.md` | (mới) Tài liệu bàn giao cho Navigation. Gồm: chạy nhanh native/Docker/máy ảo; mỗi việc một lệnh; bản đồ; robot (footprint dạng Nav2); frame/TF; topic; điểm nối Nav2 (A: slam_toolbox, B: AMCL); D8; môi trường đã kiểm; giới hạn; dữ liệu ngoài git; sự cố thường gặp |
| `src/m12_slam/scripts/smoke_test.py` | (mới) Smoke test một lệnh (mục 2). Viết bằng Python thay cho `smoke_test.sh` như ROADMAP dự kiến, vì cần rclpy để đọc topic và TF |
| `src/m12_slam/launch/map_server.launch.py` | (mới) Phát bản đồ yaml bằng `nav2_map_server` một lệnh (ROADMAP mục 8, "nạp bản đồ có sẵn"). Lifecycle dùng `nav2_util lifecycle_bringup`, có sẵn cùng map_server |
| `docker/Dockerfile` | (mới) `FROM ros:jazzy-ros-base` + đúng các gói apt của README. Chỉ chứa phụ thuộc, không chép mã nguồn |
| `docker/entrypoint.sh` | (mới) Source ROS, build workspace đã gắn vào `/m12_garage/slam` vào `build_docker/`, `install_docker/`, `log_docker/` (có `flock`), rồi chạy lệnh |
| `docker/compose.yaml` | (mới) Service `slam`: mạng, IPC, PID của máy; UID/GID máy; `/dev/dri`; X11; repo gắn vào `/m12_garage` |
| `docker/run.sh` | (mới) Đặt UID/GID, nhóm GPU, `DISPLAY`, `XAUTHORITY`, `xhost`; `run.sh build`; chuyển SIGINT/SIGTERM vào container khi không có terminal (bài học 38) |
| `src/m12_description/scripts/gz_guard.py` | thêm `--tolerate-abort-on-stop` (bài học 37) |
| `src/m12_slam/launch/slam_toolbox.launch.py` | node slam_toolbox chạy guard với `--tolerate-abort-on-stop` |
| `src/m12_slam/scripts/initial_pose.py` | sửa docstring: cửa sổ khớp ±0,25 → ±0,5 m (theo `slam_localization.yaml` Phase 5) |
| `src/m12_slam/CMakeLists.txt` | cài `smoke_test.py` |
| `.gitignore` | thêm `build_docker/`, `install_docker/`, `log_docker/`, `.colcon_docker.lock` |

Tài liệu đã cập nhật:
- `README.md`: lệnh apt đầy đủ, các mục "Phát bản đồ từ file yaml", "Smoke test", "Docker", mục "Tắt";
- `docs/ROADMAP.md`: bảng trạng thái, D1, D8, bố cục file, bài học 36–38, mục "Đã làm" của Phase 6, mục 8, lịch sử;
- `docs/REPORT.md`: tiêu đề mục 5 ghi đã chuyển giới hạn vào `HANDOVER.md`.

Trên máy phát triển, AI đã cài `docker.io`, `docker-compose-v2` (gói của Ubuntu, rủi ro thấp) và thêm tài khoản vào nhóm `docker`. Đã tải các image `ros:jazzy-ros-base`, `ubuntu:24.04` và build `m12-slam:jazzy`.

Không sửa file nào của môi trường vật lý. Không ghi đè `maps/`.

## 2. Bảng tiêu chí

| Tiêu chí | Cách kiểm | Ngưỡng | Số đo thực tế | Kết quả |
|---|---|---|---|---|
| Chạy từ đầu | Clone sạch, làm theo `HANDOVER.md` | Thấy robot, bản đồ, TF trong rviz mà không phải hỏi | Bản clone sạch, `env -i` (mục 3.1): build 0 cảnh báo; smoke test đạt; `localization.launch.py` mở Gazebo (GUI ogre) và rviz. rviz có bản đồ, robot ở home, TF, Global Status: Ok (`img/phase6_rviz_clean_clone.png`). Docker từ bản clone: đạt, rviz trong container cũng hiện đúng (`img/phase6_rviz_docker.png`) | **Đạt phần AI kiểm**; còn chờ người làm Nav tự chạy |
| Smoke test | `smoke_test.py` | pass với ogre và ogre2 (trong giới hạn D9) | Native: ogre2 + GUI ogre2 24/24; ogre + GUI ogre 24/24. Docker: ogre2 23/23; ogre + GUI ogre 24/24 (mục 3.2). Mặc định repo (ogre2, render GPU) trên GPU ảo: 22/23, trượt mục lidar, đúng như D9 | Đạt |
| Môi trường gốc nguyên vẹn | `git diff` trên file môi trường vật lý | rỗng | rỗng; `git status`: chưa track chỉ có `CLAUDE.md`, `slam/` | Đạt |
| Tài liệu đủ | rà theo ROADMAP mục 8 | đủ mọi hạng mục | 9/9 hạng mục (mục 4) | Đạt |

## 3. Số đo chi tiết

### 3.1. Bản clone sạch

Dựng bản clone sạch:
- `git clone` repo (chỉ có commit gốc);
- chép đúng những file sẽ commit: `git ls-files --others --exclude-standard`, 77 file, 37 MB, gồm `CLAUDE.md`, `slam/` trừ phần ignore. Sau lượt thử này mới thêm `phase6.md` và `img/phase6_rviz_clean_clone.png` (chỉ là tài liệu, không phải mã), nên lúc commit là 79 file (mục 5).

Không có `bags/`, `results/`, `build/`, `install/`.

Mọi lệnh chạy trong `env -i HOME=<thư mục trống> PATH=/usr/bin:/bin TERM=xterm DISPLAY=:0 XAUTHORITY=<file của phiên>`, không có biến ROS nào từ trước:

```bash
cd m12_garage/slam && source /opt/ros/jazzy/setup.bash && colcon build --symlink-install   # 2 gói, stderr 0 byte
source install/setup.bash                                                                 # M12_GARAGE_ROOT = bản clone
ros2 run m12_slam smoke_test.py --engine ogre2 --cpu-render --gui-engine ogre2
ros2 run m12_slam smoke_test.py --engine ogre --cpu-render --gui-engine ogre
ros2 launch m12_slam localization.launch.py gui_engine:=ogre server_cpu_render:=true      # xem rviz, Ctrl-C
cd .. && slam/docker/run.sh build && slam/docker/run.sh ros2 run m12_slam smoke_test.py --engine ogre2 --cpu-render
slam/docker/run.sh ros2 run m12_slam smoke_test.py --engine ogre --cpu-render --gui-engine ogre
```

`localization.launch.py` từ bản clone:
- rviz và Gazebo GUI mở sau khoảng 40 s;
- SIGINT: tắt sau 1,4 s, không còn tiến trình nào của partition;
- log có 1 dòng `[ERROR]`: thông báo shader của rviz trên Mesa (mục 3.5, sự cố 5).

### 3.2. Smoke test

Lượt cuối, từ bản clone sạch, sau mọi sửa đổi (log ở `slam/results/p6/final/`, ngoài git):

| Mục | Native ogre2 + GUI ogre2 | Native ogre + GUI ogre | Docker ogre2 | Docker ogre + GUI ogre |
|---|---|---|---|---|
| File bản đồ; map_server nạp `b2_garage` (914 × 699), `b2_structure` (945 × 800) | Đạt | Đạt | Đạt | Đạt |
| Khởi động tới khi có `/clock`, `/map`, TF | Đạt | Đạt | Đạt | Đạt |
| Engine server / GUI đã nạp (`/proc/<pid>/maps`) | ogre2 / ogre2 | ogre / ogre | ogre2 / – | ogre / ogre |
| 28 xe + `m12_robot` | Đạt | Đạt | Đạt | Đạt |
| `/scan`, `/scan_full` 10 Hz; `/odom` 50; `/imu` 100; `/joint_states` 50; ground truth 50 | Đạt | Đạt | Đạt | Đạt |
| RTF (không có ngưỡng) | 0,77 | 1,00 | 0,99 | 1,00 |
| Cây TF, `/map` slam_toolbox 914 × 699, `/robot_description` | Đạt | Đạt | Đạt | Đạt |
| Định vị ở home so với ground truth (≤ 5 cm, ≤ 1°) | Đạt | Đạt | Đạt | Đạt |
| Lidar: tường đông 3,6 m, tường nam 3,0 m (TB và RMS ≤ 3 cm) | Đạt | Đạt | Đạt | Đạt |
| Lái 1,5 m bằng `/cmd_vel`; odom; định vị sau khi lái (≤ 10 cm) | Đạt | Đạt | Đạt | Đạt |
| SIGINT: mã 0, không sót tiến trình | 1,5 s | 1,8 s | 1,0 s | 3,2 s |
| Log: 0 `[ERROR]`, 0 `[Err]` | Đạt | Đạt | Đạt | Đạt |
| **Tổng** | **24/24** | **24/24** | **23/23** | **24/24** |

- RTF 0,77 ở lượt có GUI ogre2: GUI ogre2 trên GPU ảo chiếm CPU. Không có ngưỡng, chỉ ghi số.
- Số đo tiêu biểu (lượt native ogre2 không GUI):
  - định vị ở home lệch 1,0–1,4 cm, 0,01°;
  - lidar tường đông +0,1 cm (RMS 1,1 cm), tường nam +0,1 cm (RMS 1,0 cm);
  - lái 1,59 m, odom khớp ground truth tới 1 mm;
  - định vị sau khi lái lệch 0,8–1,0 cm, slam_toolbox xử lý 1 scan mới.

Các lượt khác trong lúc làm (máy phát triển, chưa phải bản cuối):

| Lượt | Kết quả |
|---|---|
| Native ogre2 + CPU, lần đầu | 22/23: mục engine trượt vì nhận nhầm tiến trình (sự cố 1), đã sửa |
| Native ogre + CPU; ogre2 + CPU | 23/23; 23/23 (RTF đo ra 1,14–1,16: sự cố 2, đã sửa) |
| Docker ogre2 + CPU; ogre + CPU | 23/23; 23/23 |
| Clone sạch lần 1: native ogre2 + GUI ogre2; ogre + GUI ogre | 24/24; 24/24 |
| Clone sạch lần 1: mặc định repo (ogre2, render GPU) | 22/23: lidar 37% tia hữu hạn (63% `inf`), đúng bài học 1 và D9 |
| Clone sạch lần 1: Docker ogre2 + CPU + GUI ogre | 23/24: slam_toolbox abort khi tắt (sự cố 3), đã sửa |

### 3.3. Docker

| Mục | Kết quả |
|---|---|
| Image | `m12-slam:jazzy`, 5,29 GB trên đĩa (tải về 1,15 GB). Build lần đầu khoảng 9,5 phút trên máy phát triển (tải và cài gói 6,6 phút, xuất image 2,5 phút) |
| Phiên bản trong image | gz-sim 8.15.0, `ros-jazzy-gz-sim-vendor` 0.0.13, `ros-jazzy-gz-rendering-vendor` 0.0.8, slam_toolbox 2.8.5, ros_gz 1.0.25, nav2_map_server 1.3.14, rviz2 14.1.24 |
| So với native | Như native, trừ ros_gz 1.0.25 (native 1.0.24) |
| So với image gốc của repo (gói OSRF `gz-harmonic`) | Kiểm bằng `apt-cache policy` trong container `ubuntu:24.04` có nguồn OSRF, không build image gốc. Kết quả: `gz-harmonic` 1.0.0, `libgz-sim8` 8.15.0, `libgz-rendering8` 8.3.0, `libgz-sensors8` 8.3.0. Cùng gz-sim 8.15.0; gz-rendering của vendor ROS là 8.2.3 |
| File container ghi ra | thuộc người dùng máy (UID 1000), không thuộc root |
| Node native thấy hệ trong container | Định vị chạy trong container (domain 160). Node rclpy native đọc được: TF `map → base_footprint` (42,0; 3,0), `/scan` 10,0 Hz, `/odom` 50,0 Hz, frame `wheel_odom → base_footprint` |
| rviz trong container | Mở được trên màn hình máy (X11), hiện bản đồ và robot |
| Tắt khi không có terminal | Trước khi sửa: SIGINT cho `docker compose run` làm CLI thoát ngay, container vẫn chạy (sự cố 4). Sau khi sửa: SIGINT cho `run.sh`, hệ tắt sau 1,3 s, `run.sh` mã 0, container đã xoá, không sót tiến trình |

### 3.4. Lệnh mới

`map_server.launch.py`:
- `/map` nhận được: 914 × 699 ô, 0,05 m/ô, `origin` (−0,071079; −0,070131), khớp yaml, frame `map`;
- `lifecycle_bringup` thoát mã 0 sau khi activate;
- SIGINT: map_server deactivate, cleanup, thoát sạch, 0 `[ERROR]`.

### 3.5. Sự cố trong phase

1. **Smoke test nhận nhầm tiến trình `gz sim`** (bài học 36).
   - `gz` (Ruby) ghi lại cmdline thành một chuỗi liền, nên cách xét từng cặp tham số chỉ khớp tiến trình `gz_guard.py`. Guard không nạp engine, nên mục engine báo "không engine nào".
   - Sửa: ghép cmdline rồi so mẫu `^gz sim`, bỏ guard.
2. **RTF đo ra 1,14–1,16** (world đặt `real_time_factor` 1).
   - Trong lúc smoke test chạy `gz model --list` (vài giây không spin), tin `/clock` dồn trong hàng đợi, nên mốc đầu bị cũ.
   - Sửa: xả hàng đợi 0,5 s trước khi lấy mốc. Sau đó đo được 0,99–1,00.
   - Tần số topic tính theo tem của tin nên không bị ảnh hưởng.
3. **slam_toolbox abort khi tắt** (bài học 37).
   - Log: `terminate called after throwing an instance of 'std::runtime_error' what(): context cannot be slept with because it's invalid`, mã 134. Launch in `[ERROR] process has died`.
   - Gặp 1 trong 9 lần tắt trước khi sửa, ở lượt Docker có GUI. Lỗi trong mã slam_toolbox 2.8.5, cùng bản ở native.
   - Sửa: `gz_guard.py --tolerate-abort-on-stop`, chỉ cho slam_toolbox. SIGABRT sau tín hiệu tắt thì tính là thoát bình thường, in `[WARN]`; SIGABRT lúc đang chạy vẫn là lỗi.
   - Kiểm bằng tiến trình giả:
     - abort sau SIGINT → mã 0, có `[WARN]`;
     - abort khi không có tín hiệu tắt → mã 134;
     - không có cờ → mã 134.
   - Sau khi sửa, 8 lần tắt thật chưa gặp lại lỗi, nên đường xử lý mới chưa chạy trong hệ thật.
4. **`docker compose run` không có terminal bỏ lại container khi nhận SIGINT** (bài học 38). Sửa trong `run.sh` (mục 3.3).
   - Container sót của lần thử đó đã được dừng bằng `docker kill --signal INT`: tắt sau 1,2 s, không sót tiến trình.
   - Lần thử thứ hai có một bước tìm PID trong bộ thử bị lỗi, nên tín hiệu chưa được gửi. Đó là lỗi của bộ thử, không phải của `run.sh`; lần thử thứ ba gửi tín hiệu đúng.
5. **rviz in `[ERROR] ... indexed_8bit_image ... active samplers with a different type refer to the same texture image unit`.**
   - Có ở cả native lẫn Docker, khi rviz hiện Map trên driver Mesa.
   - Bản đồ vẫn hiện đúng. Ghi vào `HANDOVER.md` mục 13; không sửa.
   - Smoke test không mở rviz nên không bị dòng này.
6. **Quyền nhóm `docker`.** Sau `usermod -aG docker`, phiên đang chạy chưa có nhóm. AI chạy mọi lệnh Docker qua `sg docker -c`. Người phụ trách phải đăng nhập lại mới dùng `docker` trực tiếp được.
7. Log server có `libEGL warning: Not allowed to force software rendering when API explicitly selects a hardware device`, ở cả native lẫn Docker. Lidar vẫn đo đúng (mục 3.2), nên vô hại.

## 4. Rà tài liệu theo ROADMAP mục 8

| Hạng mục mục 8 | Ở đâu | Có |
|---|---|---|
| Bản đồ (pgm/yaml, posegraph, bản kết cấu; khung `map` = world) | `HANDOVER.md` mục 4; `slam/maps/` | Có |
| Robot (URDF, launch thả robot và bridge, footprint, bánh, giới hạn, lidar, home) | `HANDOVER.md` mục 5; `slam/src/m12_description/` | Có, thêm footprint dạng Nav2 |
| Frame/TF (ai phát cạnh nào, AMCL thay thế được) | `HANDOVER.md` mục 6, 8 | Có, thêm lưu ý `/odom` có frame `wheel_odom` |
| Topic | `HANDOVER.md` mục 7 | Có, thêm `/initialpose`, `/pose` |
| Cách chạy (mở hầm; thả robot và bridge; quét SLAM; nạp bản đồ có sẵn; định vị) | `HANDOVER.md` mục 3 | Có, mỗi việc một lệnh (thêm `map_server.launch.py`) |
| Môi trường (apt, build, máy ảo, Docker) | `HANDOVER.md` mục 2, 10; `slam/README.md` | Có |
| Chất lượng | `HANDOVER.md` mục 4, 8; `REPORT.md` | Có |
| Dữ liệu (rosbag ngoài git, chỗ lưu) | `HANDOVER.md` mục 12 | Có |
| Giới hạn đã biết (đủ các mục ROADMAP liệt kê, kể cả giới hạn định vị Phase 5) | `HANDOVER.md` mục 11 | Có |

## 5. Việc tồn đọng và cần người phụ trách quyết

| Việc | Đề xuất |
|---|---|
| **D8: người làm Nav xác nhận kiểu `/cmd_vel`** | Gửi `HANDOVER.md` mục 9. Nếu cần `TwistStamped` thì chỉ sửa một dòng bridge, AI làm trong vài phút |
| **Người làm Nav tự chạy theo `HANDOVER.md`** (tiêu chí "Chạy từ đầu… mà không phải hỏi") | AI đã thử từ bản clone sạch trên máy phát triển. Người làm Nav chạy trên máy của họ; chỗ nào phải hỏi thì ghi lại để sửa tài liệu |
| Máy GPU thật (Intel/AMD), NVIDIA chưa kiểm | Smoke test trên máy đó sẽ cho biết có cần `server_cpu_render:=true` không (mục lidar) |
| Chưa thử thả robot vào hầm do container gốc (`docker compose up`) mở | Không cần cho Nav: launch SLAM tự mở hầm. Ghi trong `HANDOVER.md` mục 10 |
| Commit | AI không commit. File sẽ commit: `.gitignore` ở gốc, `slam/` (79 file, 37 MB, gồm posegraph 29 MB theo phương án A của Phase 4). `bags/`, `results/`, thư mục build bị ignore. `CLAUDE.md` bị `.gitignore` gốc bỏ qua (có thông tin riêng của máy), không commit |
| Docker đã cài trên máy phát triển | Đăng nhập lại để dùng `docker` không cần `sg`. Gỡ nếu không cần: `sudo apt remove docker.io docker-compose-v2`, xoá image bằng `docker rmi m12-slam:jazzy ros:jazzy-ros-base ubuntu:24.04` |
| Chưa xem trực tiếp rviz, Gazebo trên desktop | Không bắt buộc. Lệnh: `ros2 launch m12_slam localization.launch.py gui_engine:=ogre server_cpu_render:=true` hoặc `slam/docker/run.sh ros2 launch m12_slam localization.launch.py gui_engine:=ogre server_cpu_render:=true` |

## 6. Xác nhận

Checklist bàn giao:

| Mục | Người phụ trách SLAM | Người làm Nav |
|---|---|---|
| Đã nhận `HANDOVER.md`, bản đồ, mã nguồn (sau khi commit) | | |
| Chạy được smoke test trên máy của mình | (đạt trên máy phát triển) | |
| Thấy robot, bản đồ, TF trong rviz theo `HANDOVER.md` mà không phải hỏi | | |
| D8: kiểu `/cmd_vel` | `Twist` | |
| Đã đọc giới hạn đã biết (`HANDOVER.md` mục 11) | | |

- Người phụ trách SLAM, nghiệm thu Phase 6: **đồng ý kết thúc Phase 6** (29/11/2026)
- Người làm Navigation: (chờ)
