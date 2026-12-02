# Biên bản nghiệm thu Phase 2 — Robot mô phỏng và cảm biến

Ngày chạy: 28/11/2026. Máy: máy phát triển (VMware, GPU ảo SVGA3D, Mesa 25.2.8, 4 nhân, 5,7 GB RAM, Ubuntu 24.04.5, ROS 2 Jazzy, gz-sim 8.15.0 bản vendor của ROS).

Trạng thái: **đã nghiệm thu** (28/11/2026). Mọi tiêu chí đạt (mục 2). Số đo ở mục 2 và 3.1–3.2 là lần đo lại trên **code cuối** (sau mọi thay đổi ở mục 3.3), khớp với lần đo đầu. Kiểm trên desktop: người phụ trách quan sát Gazebo và rviz; phần lái tay người phụ trách giao cho AI tự kiểm (mục 5).

Cấu hình dev (D9), dùng cho mọi số đo trừ khi ghi khác: sensor ogre2 render CPU, GUI ogre (nếu có GUI).

```bash
ros2 launch m12_description sim.launch.py gui_engine:=ogre server_cpu_render:=true rviz:=true
```

## 1. Đã làm

| File (trong `slam/src/m12_description/`) | Nội dung |
|---|---|
| `urdf/m12_robot.urdf.xacro` | robot theo ROADMAP mục 4: vi sai 2 bánh + bánh tự lựa, thân 0,8 × 0,5 × 0,2 m, lidar 2D ở 0,60 m, IMU 100 Hz; plugin DiffDrive, JointStatePublisher (50 Hz), OdometryPublisher (ground truth) |
| `config/robot_bridge.yaml` | bridge `/cmd_vel`, `/odom`, `/tf`, `/scan_full`, `/imu`, `/joint_states`, `/ground_truth/odom` |
| `scripts/scan_decimator.py` | `/scan_full` 2880 tia → `/scan` 360 tia (mỗi tia thứ 8, bài học 2) |
| `scripts/spawn_robot.py` | chờ world sẵn sàng, từ chối thả nếu robot đã có, gọi `ros_gz_sim create`, kiểm robot đã vào world (mục 3.3) |
| `launch/robot.launch.py` | robot_state_publisher, TF tĩnh `odom → wheel_odom`, thả robot, bridge, decimator, rviz (tuỳ chọn) |
| `launch/sim.launch.py` | một lệnh: `garage.launch.py` + `robot.launch.py`, nhận mọi tham số của cả hai |
| `rviz/robot.rviz` | nhìn từ trên xuống, khung `odom`: RobotModel, TF, `/scan` |
| `CMakeLists.txt`, `package.xml` | cài thêm `urdf/`, `rviz/`, hai script mới; thêm phụ thuộc |

Không sửa file nào của môi trường vật lý. Trong `m12_description` của Phase 1 chỉ sửa đúng một chỗ: `garage.launch.py`, `gz_guard.py` giữ nguyên nội dung (mục 3.5).

### Robot và frame

| Mục | Giá trị |
|---|---|
| Vị trí home (chốt) | **(42,0; 3,0), yaw = 0**, vùng rẽ đông. Cách tường đông 3,6 m, tường nam 3,0 m, hông xe D12 (SUV) 2,7 m, tủ robot 2,0 m |
| Frame | `base_footprint` (trên sàn, dưới tâm trục bánh, gốc model trong Gazebo); `base_link` (+0,1 m); `lidar_link` (0; 0; 0,60) và `imu_link` (0; 0; 0,16) so với `base_footprint`; `left_wheel_link`, `right_wheel_link`, `caster_link` |
| Cây TF | `odom → wheel_odom` (TF tĩnh = vị trí thả), `wheel_odom → base_footprint` (DiffDrive), phần còn lại robot_state_publisher |
| Footprint | x từ −0,55 tới +0,25 m quanh trục bánh, y ±0,30 m |

### Tham số launch mới

| Tham số | Mặc định | Ở file |
|---|---|---|
| `x`, `y`, `yaw` | `42.0`, `3.0`, `0.0` (home) | `robot.launch.py`. Lệnh thả và TF tĩnh dùng cùng một chuỗi số |
| `rviz` | `false` | `robot.launch.py` |
| `gz_partition` | như Phase 1 | cả hai; `sim.launch.py` chốt một giá trị rồi truyền cho cả hai |

## 2. Bảng tiêu chí

| Tiêu chí | Cách kiểm | Ngưỡng | Số đo thực tế | Kết quả |
|---|---|---|---|---|
| Thả robot | `gz model --list`, log | có robot, đủ 28 xe, 0 `[Err]` | robot có sau 1–8 s; 28 xe; 0 `[Err]` ở mọi lượt (hơn 60 lượt). `[Wrn]` như Phase 1 (mesh xe); thêm 2 dòng `Warning [Utils.cc:132] ... gz_frame_id ... not defined in SDF` do sdformat in khi đổi URDF sang SDF (mục 4) | Đạt |
| Cây TF | `view_frames` (`img/phase2_frames.pdf`); đếm cặp cha–con trên `/tf`, `/tf_static`; `ros2 topic info -v` | đủ nhánh, mỗi frame một cha, một nguồn phát | 9 frame, mỗi frame đúng một cha. `/tf`: `wheel_odom→base_footprint` (chỉ `robot_bridge`, 50 Hz), `base_link→left/right_wheel_link` (chỉ `robot_state_publisher`). `/tf_static`: `odom→wheel_odom` (chỉ `odom_to_wheel_odom`), `base_footprint→base_link`, `base_link→caster/imu/lidar_link` (chỉ `robot_state_publisher`). Topic gz `/m12_robot/tf` chỉ chứa đúng cặp `wheel_odom→base_footprint` | Đạt |
| Khung `odom` trùng world | ngay sau khi thả, TF `odom→base_footprint` nội suy đúng tem của một mẫu `/ground_truth/odom` | ≤ 0,01 m và ≤ 0,5° | home: 0,0009 cm, 0,002°. Thả ở (3,0; 17,3; 90°): 0,0009 cm, 0,002° | Đạt |
| Ground truth ở khung world | `/ground_truth/odom` khi đứng ở home | home ± 0,01 m | (42,000032; 3,000000031) | Đạt |
| Tần số topic (giờ mô phỏng) | đếm tem header trong 15 s | `/scan` 10 Hz ±10%, `/odom` ≥ 20 Hz, `/imu` ≈ 100 Hz, `/joint_states` ≤ 50 Hz | `/scan` 10,00; `/scan_full` 10,00; `/odom` 50,00; `/imu` 100,00; `/joint_states` 50,00; `/ground_truth/odom` 50,00 Hz. Khoảng cách tem lớn nhất bằng nhỏ nhất (100/20/10 ms): không mất mẫu | Đạt |
| Lidar đo đúng | 5 vị trí × 10 scan `/scan`, so từng tia với hình học SDF (tường, cột, tủ robot); bỏ tia bị xe che | sai ≤ 3 cm | sai số trung bình −0,12 … +0,29 cm, RMS 1,14–1,34 cm (nhiễu cấu hình σ = 1 cm). Ngưỡng hiểu là trung bình và RMS, như Phase 0; từng tia chạm thẳng lệch tối đa 2,9–4,1 cm (≈ 4σ nhiễu), tia chạm xiên tới 6–7 cm. 0 tia lệch > 10 cm. Mọi tia hướng ra lối vào hoặc xa hơn 20 m đều ra `inf` (160–370 tia mỗi vị trí, 0 tia sai). Bảng 3.1 | Đạt |
| Lidar không chếch | so sai số theo khoảng cách, chỉ tia chạm mặt gần vuông góc (góc tới < 30°) | không chạm sàn; sai số không tăng theo khoảng cách | 0–5 m: RMS 0,96–1,00 cm; 15–20 m: RMS 0,96–1,15 cm, trung bình −0,04 … −0,13 cm. Không tia nào ngắn bất thường (chạm sàn). Bảng 3.1 | Đạt |
| Lidar thấy thân xe | robot đứng giữa hai xe, đếm tia hướng vào hông xe bị hông chặn (không lọt gầm); ảnh rviz | thấy hông xe, không chỉ 4 bánh | 12 xe (SUV, pickup, CUV, MPV, VF5–VF9): 91–100% tia bị hông chặn; khoảng trống dọc hông ≤ 0,14 m (0,42 m với D01 nhìn xiên từ xa). Bảng 3.2; `img/phase2_rviz_D07_suv_pickup.png` | Đạt |
| Odom | quay +90°, thẳng 5 m (0,5 m/s), quay 360° (0,5 rad/s); so TF `odom→base_footprint` với ground truth | ≤ 2% quãng đường, ≤ 3° | sau 5,020 m: lệch 0,015 cm (0,003%), 0,002°. Quay 360,96°: odom chênh 0,001°. (Bản đầu không đạt, đã sửa: mục 3.1) | Đạt |
| Engine | thư viện nạp trong tiến trình server, biến môi trường, `~/.gz/rendering/*.log` | đúng D9; `/scan` hợp lệ với ogre và ogre2 (trong giới hạn D9) | dev: server chỉ nạp `libgz-rendering8-ogre2.so`, `LIBGL_ALWAYS_SOFTWARE=1`, llvmpipe; GUI chỉ nạp `-ogre.so`. `sensor_engine:=ogre` + CPU: đo đúng (RMS 1,02–1,16 cm), server segfault khi tắt và guard xử lý như Phase 1. Mặc định repo (ogre2, GPU ảo): 6–7/10 scan toàn `inf`, các tia có số đo vẫn đúng, đúng giới hạn D9 đã biết. Bảng 3.1 | Đạt |
| Hiệu năng | RTF trung bình ≥ 10 s từ `/stats` | ≥ 0,8 khi không có GUI; ghi số khi có GUI | không GUI: 1,000 (dev, code cuối), 1,000 (sensor ogre), 1,000 (mặc định). GUI ogre + rviz: 0,67 (15 s), 0,65 (20 s); server 106% CPU, GUI 72%, gnome-shell 50%, rviz 17% | Đạt |
| Lái tay | `teleop_twist_keyboard` | robot chạy theo phím | đạt (mục 5) | Đạt |
| File gốc nguyên vẹn | ROADMAP mục 6 | đạt | `git diff --stat` rỗng; chưa track chỉ có `CLAUDE.md`, `slam/` | Đạt |

## 3. Số đo chi tiết, sự cố và cách xử lý

### 3.1. Lidar

`/scan` (360 tia), 10 scan mỗi vị trí. "So được" là tia mà theo hình học SDF chạm tường, cột hoặc tủ robot trước khi chạm hộp bao của xe nào.

| Vị trí (ground truth) | Tia so được | TB | RMS | max \|e\| | Tia kỳ vọng ngoài tầm → `inf` | Tia lệch > 10 cm |
|---|---|---|---|---|---|---|
| home (42,0; 3,0; 0°) | 2150 | +0,02 cm | 1,14 cm | 6,7 cm | 160/160 | 0 |
| vùng rẽ đông (42,6; 17,3; 0°) | 2210 | −0,06 | 1,24 | 7,1 | — | 0 |
| như trên, yaw 40,1° | 2220 | −0,12 | 1,23 | 6,2 | — | 0 |
| vùng rẽ tây (3,0; 17,3; 0°), nhìn ra lối vào | 1970 | −0,04 | 1,31 | 6,2 | 170/170 | 0 |
| lối đi L1 (20,0; 26,6; 90°) | 60 | +0,29 | 1,34 | 3,1 | 370/370 | 0 |

Tách theo khoảng cách, chỉ tia chạm mặt gần vuông góc (góc tới < 30°), cùng 10 scan:

| Vị trí | 0–5 m | 10–15 m | 15–20 m | góc tới ≥ 30° |
|---|---|---|---|---|
| vùng rẽ đông | 710 tia, TB −0,05, RMS 0,97 cm, max 2,9 | 20 tia, RMS 0,86 | 450 tia, TB −0,13, RMS 0,96, max 3,3 | 1030 tia, RMS 1,50 |
| như trên, yaw 40,1° | 720 tia, RMS 0,96, max 3,1 | 20 tia, RMS 1,08 | 460 tia, TB −0,04, RMS 1,11, max 4,1 | 1020 tia, RMS 1,44 |
| vùng rẽ tây | 710 tia, RMS 0,99, max 4,1 | 10 tia, RMS 1,19 | 220 tia, TB −0,05, RMS 1,15, max 4,4 | 1030 tia, RMS 1,52 |
| home | 1200 tia, RMS 1,00, max 4,0 | 20 tia, RMS 1,19 | — | 930 tia, RMS 1,30 |

`/scan_full` (2880 tia), 15–20 m, góc tới < 30°: RMS 0,99–1,03 cm trên 1960–3700 tia mỗi vị trí.

RMS ở tia chạm xiên cao hơn (1,3–1,5 cm, max 6–7 cm) vì mặt tường hay cột cắt tia ở góc nhọn. Lỗi góc rất nhỏ cũng thành sai số khoảng cách lớn, nhất là ở mép cột. Ở góc tới gần vuông góc, sai số xa bằng sai số gần, nên lidar không chếch. `/scan_full` (2880 tia) cho kết quả như nhau (RMS 1,22–1,44 cm); vài tia lệch > 10 cm đều nằm đúng ở mép cột hoặc tủ robot (điểm ảnh trộn tại chỗ nhảy độ sâu).

Theo engine (2 vị trí, `/scan`):

| Engine sensor | Render | Scan toàn `inf` | Tia so được: TB / RMS |
|---|---|---|---|
| ogre2 (dev) | CPU | 0/50 | như bảng trên |
| ogre | CPU | 0/20 | +0,01 / 1,02 cm (home); +0,07 / 1,16 cm (đông) |
| ogre2 (mặc định repo) | GPU ảo | 13/20 | +0,02 / 1,18 cm trên số tia còn lại |

### 3.2. Hông xe

Robot đứng trong ô trống giữa hai xe, đếm tia `/scan` (10 scan) hướng vào hông xe, bỏ 0,4 m mỗi đầu xe. Tia "bị chặn" nếu dừng trước đường giữa thân xe; tia lọt gầm thì đi xa hơn (bánh phía kia, xe khác, tường).

| Vị trí robot | Xe | Mẫu | Bị chặn | Khoảng trống lớn nhất dọc hông |
|---|---|---|---|---|
| ô D07 (24,2; 3,0) | D06 | SUV trắng | 95,4% | 0,14 m |
| | D08 | pickup xanh | 98,2% | 0,09 m |
| ô D03 (13,0; 3,0) | D02 | pickup trắng | 98,2% | 0,09 m |
| | D04 | MPV bạc | 100% | 0,08 m |
| ô D11 (35,4; 3,0) | D10 | CUV xám | 100% | 0,09 m |
| | D12 | SUV đen | 95,4% | 0,14 m |
| vùng rẽ tây (3,0; 3,0) | D01 | SUV đen (nhìn xiên, 3–5 m) | 91,3% | 0,42 m |
| ô B06 (33,35; 20,6) | B05 | VF9 xanh | 98,4% | 0,14 m |
| | B07 | VF7 bạc | 100% | 0,08 m |
| ô C02 (12,25; 15,2) | C01 | VF7 bạc | 100% | 0,08 m |
| | C03 | VF9 xám | 98,3% | 0,14 m |
| ô C05 (26,65; 15,2) | C04 | VF6 đỏ | 100% | 0,08 m |
| | C06 | VF5 trắng | 100% | 0,08 m |

Khớp với dự đoán từ mesh ở ROADMAP mục 4 (ở 0,60 m, SUV chặn ≥ 78%, các mẫu khác ≥ 84%). Ảnh `img/phase2_rviz_D07_suv_pickup.png`: hông SUV D06 (trái) và pickup D08 (phải) là hai vạch liền.

### 3.3. Sự cố gặp trong phase và cách xử lý

1. **Robot quay nhiều hơn odom khoảng 10%.** Bản đầu dùng collision hình trụ cho bánh, như `test_robot`. Kết quả: lệnh quay 90° thì robot thật quay 98,5°, lệnh quay 360° thì thật quay 395,6°. Sau đoạn thẳng 5 m, vị trí lệch 69,7 cm (13,9%) vì sai hướng. Tỉ lệ 395,6/360,5 = 1,097 ≈ 0,55/0,50: Gazebo (dartsim) đặt điểm tiếp xúc ở mép trong của bánh trụ (y = ±0,25 m), nên khoảng cách bánh hiệu dụng còn 0,50 m. **Sửa:** collision bánh là hình cầu bán kính 0,1 m (một điểm tiếp xúc ngay dưới tâm bánh), visual vẫn là hình trụ. Sau khi sửa: mục 2, dòng Odom. Đi thẳng không bị ảnh hưởng (5,01 m so với 5,0125 m ngay ở bản đầu).
2. **`scan_decimator.py` thoát lỗi khi tắt** (mã 1 hoặc −2, có traceback). Có ba nguyên nhân: (a) trình xử lý SIGINT của rclpy huỷ context giữa lúc spin, gây `ExternalShutdownException` hoặc `RCLError: failed to initialize wait set`; (b) ném ngoại lệ từ trình xử lý tín hiệu rơi đúng lúc pybind11 đang chuyển message, gây `RuntimeError: Unable to convert call argument`; (c) Python trả trình xử lý tín hiệu về mặc định lúc kết thúc, SIGINT thứ hai tới đúng lúc đó, gây mã −2 (giống lỗi của guard ở Phase 1). **Sửa:** tắt trình xử lý tín hiệu của rclpy; trình xử lý riêng chỉ bật cờ; vòng `spin_once(0,1 s)` tự thoát; chuyển sang SIG_IGN trước khi dọn dẹp.
3. **`ros_gz_sim create` trả mã 0 khi thả trùng tên.** Server từ chối và chỉ in `[Wrn] Entity named [m12_robot] already exists`, còn launch vẫn báo "đã thả" và phát thêm một TF tĩnh `odom → wheel_odom` thứ hai bằng vị trí sai. **Sửa:** `spawn_robot.py` hỏi danh sách model qua `/world/parking/scene/info` (gz-transport Python, có sẵn trong gói vendor của ROS) trước và sau khi gọi `create`. Robot đã có thì thoát mã 3, launch tắt và in lệnh gỡ robot. Đã kiểm: thả trùng thì báo lỗi đúng; gỡ bằng lệnh in ra rồi thả lại thì được; `robot.launch.py` chạy trước khi có server thì chờ, thả 5 s sau khi mở hầm.
4. **`pgrep -x gz` không bao giờ khớp `gz sim`.** `gz` là script Ruby, nên tên tiến trình (`/proc/<pid>/comm`) của server và GUI là `ruby`; chỉ dòng lệnh mới là `gz sim ...`. Cách kiểm tiến trình còn sống ghi ở Phase 1 (README, bài học 14) vì thế luôn ra rỗng dù còn server. Cách đúng: `pgrep -af '^gz sim'` (dấu `^` để không khớp dòng lệnh của shell đang chạy lệnh kiểm). Hệ quả cho Phase 1: con số "0 mồ côi" của Phase 1 không kiểm được `gz sim`. Tuy vậy, sau khi máy chạy hàng chục lượt Phase 0–1, lúc bắt đầu Phase 2 chỉ có đúng một `gz sim` (của lượt đang chạy), nên trên thực tế không có server mồ côi. Ở Phase 2 mọi lần kiểm dùng cách đúng. Đã sửa README và ROADMAP (bài học 14); ghi đính chính vào `phase1.md`.
5. **Bộ thử tắt máy của chính AI sai, sinh lỗi giả "exit code 255".** Bộ thử chạy `ros2 launch` nền (`&`) trong script bash. Shell không tương tác đặt SIGINT = bỏ qua cho lệnh nền, nên launch không bao giờ nhận "Ctrl-C" (log không có `user interrupted with ctrl-c`). Hệ chỉ tắt khi một tiến trình con tự thoát và kích hoạt `Shutdown`; lúc đó launch gửi SIGINT tới các tiến trình đang cùng lúc thoát. `Popen.send_signal()` của Python 3.12 gọi `poll()` trước khi gửi nên đọc mất trạng thái thoát, và asyncio báo `child process pid ... exit status already read: will report returncode 255`, rồi launch in `[ERROR] process has died ... exit code 255` dù tiến trình thoát mã 0. Lỗi giả này xuất hiện khoảng 1/10 lượt, lần lượt ở bridge, `robot_state_publisher`, `static_transform_publisher`. AI đã thử hai cách sai trước khi tìm ra gốc (một cờ cho guard để "nuốt" mã khác 0, và cho guard nán lại sau khi tắt); cả hai đã gỡ bỏ, `gz_guard.py` giữ đúng nội dung Phase 1. **Sửa bộ thử:** chạy launch trong pseudo-terminal (`script`) và gõ ký tự `^C` vào terminal đó, giống hệt người dùng bấm Ctrl-C (mục 6). Với Ctrl-C thật, launch nhận SIGINT và không tự gửi thêm tín hiệu cho tiến trình con, nên không có race này.
6. **Node ROS chạy qua `gz_guard.py`.** `robot_state_publisher`, `static_transform_publisher`, `scan_decimator`, `rviz2` chạy qua guard (`prefix` của `launch_ros`, `exec_name` để log giữ tên node), như server, GUI và bridge ở Phase 1. Được: chết theo launch kể cả khi launch bị `kill -9` (đã kiểm: mọi tiến trình mất sau 0,4 s), quá 4 s chưa thoát thì SIGKILL, chỉ nhận một tín hiệu tắt. Lệnh thả không qua guard để đọc đúng mã thoát.

### 3.4. Tắt sạch

Bộ thử pseudo-terminal (mục 6), mỗi lượt một `GZ_PARTITION` riêng, chờ robot vào world, đọc một `/scan`, chờ 5 s rồi gõ `^C`:

| Lượt | Cấu hình | Lần | `ros2 launch` thoát | Thời gian tắt | `[ERROR]` | Mồ côi |
|---|---|---|---|---|---|---|
| A | dev, không GUI | 15 | mã 0 cả 15 | 0,5–0,6 s; 1 lần 4,4 s (server treo sau SIGINT, guard SIGKILL sau 4 s, bài học 4) | 0 | 0 |
| B | dev, GUI ogre + rviz | 10 | mã 0 cả 10 | 0,7–1,0 s; 1 lần 4,8 s (như trên) | 0 | 0 |
| C | GUI tắt, sensor ogre + CPU | 3 | mã 0 cả 3 | 1,3–1,5 s (server segfault khi tắt, guard ghi `[WARN]`) | 0 | 0 |
| D | mặc định repo (ogre2, GPU, có GUI) | 3 | mã 0 cả 3 | 0,8–0,9 s | 0 | 0 |
| E | dev + GUI + rviz, `kill -9` tiến trình `ros2 launch` | 1 | — | mọi tiến trình mất sau 0,4 s | 0 | 0 |
| G | dev + GUI + rviz, GUI tự thoát (như bấm X) | 1 | — | cả hệ tắt sau 2,5 s | 0 | 0 |

"Mồ côi" đếm cả `gz sim` (khớp `^gz sim`), bridge, guard, robot_state_publisher, static_transform_publisher, decimator, rviz, lệnh thả, `ros2 launch`.

### 3.5. Thay đổi so với Phase 1

`garage.launch.py` và `gz_guard.py` giữ nguyên nội dung Phase 1 (trong phase có sửa thử rồi gỡ lại, mục 3.3 ý 5). `slam/README.md` và ROADMAP sửa cách kiểm tiến trình (mục 3.3 ý 4).

## 4. Việc tồn đọng và ghi chú cho các phase sau

| Việc | Cách xử lý |
|---|---|
| Mỗi lần thả, sdformat in 2 dòng `Warning [Utils.cc:132] ... gz_frame_id ... not defined in SDF` | Vô hại: phần tử `gz_frame_id` là của gz-sensors, sdformat chỉ báo không biết rồi chép nguyên. Đã kiểm `/scan` có `frame_id` = `lidar_link`, `/imu` có `imu_link`. Ghi vào bàn giao |
| Odom và IMU trong mô phỏng lý tưởng: odom gần như không trôi; hiệp phương sai `/odom`, `/imu` đều 0; IMU không nhiễu; `/scan` có `scan_time` = 0 | Không ảnh hưởng slam_toolbox (đọc TF). Nếu cần thử SLAM với odom sai lệch thì theo bài học 10. Ghi vào bàn giao để người làm Nav biết (ví dụ robot_localization cần hiệp phương sai khác 0) |
| RTF có GUI + rviz chỉ 0,65 trên máy ảo 4 nhân | Ghi bag Phase 3 chạy không GUI (RTF 1,0) |
| TF bánh xe (robot_state_publisher) khoảng 18,6 Hz | Mặc định `publish_frequency` 20 Hz của robot_state_publisher; chỉ để hiển thị |
| GUI ogre2 trên máy ảo ra ảnh xám (Phase 1), lidar ogre2 + GPU ảo sai (D9) | Giữ nguyên; trên máy này dùng cấu hình dev |
| Robot ở lại trong world khi chỉ tắt `robot.launch.py` | Thả lại phải gỡ robot trước (lệnh trong README); dùng `sim.launch.py` thì không gặp |

## 5. Kiểm trên desktop

AI mở cấu hình dev có GUI và rviz trên màn hình người phụ trách (`DISPLAY=:0`, partition mặc định `m12_garage`).

| # | Việc | Người phụ trách / AI | Kết quả |
|---|---|---|---|
| 1 | Cửa sổ Gazebo | người phụ trách: thấy robot ở góc đông nam, đủ xe, **không nháy hình** | Đạt |
| 2 | Cửa sổ rviz | người phụ trách: thấy robot, scan đỏ và trục TF | Đạt |
| 3 | Lái tay | người phụ trách bận, giao AI tự kiểm. AI chạy `teleop_twist_keyboard` thật trong pseudo-terminal, gõ phím, đối chiếu `/cmd_vel` và ground truth | Đạt (bảng dưới) |
| 4 | Ctrl-C | AI gửi SIGINT tới cả process group | launch thoát sau 0,8 s; 0 mồ côi; 0 `[ERROR]` | Đạt |

Lái bằng `teleop_twist_keyboard` (gõ `z` 4 lần để giảm tốc còn 0,33 m/s và 0,66 rad/s):

| Phím | `/cmd_vel` cuối | Ground truth |
|---|---|---|
| `j` (quay trái), giữ 3 s | (0; +0,656) | quay +60,3°, không dịch |
| `k` (dừng) | (0; 0) | trôi thêm +6,4° rồi dừng (giới hạn gia tốc góc 2 rad/s²) |
| `i` (tiến), 6 s | (+0,328; 0) | tiến 1,16 m theo hướng 66,7° |
| `k` | (0; 0) | trôi 0,06 m rồi dừng |
| `l` (quay phải), 3 s | (0; −0,656) | quay −53,3° |
| `,` (lùi), 3 s | (−0,328; 0) | lùi 0,56 m |

Ảnh rviz sau khi lái: `img/phase2_rviz_teleop.png`.

## 6. Bằng chứng: cách làm lại

Script đo nằm ngoài repo (thư mục tạm của phiên làm việc). Máy khởi động lại gần cuối phase làm mất bản đầu; AI viết lại theo đúng cách tính dưới đây và đo lại trên code cuối (các số ở mục 2, 3.1, 3.2). Phần cốt lõi của từng script ghi dưới đây để làm lại được.

`env.sh` (cấu hình cục bộ của máy này):

```bash
export DISPLAY=:0
export XAUTHORITY=$(ls /run/user/1000/.mutter-Xwaylandauth.* | head -1)
source /opt/ros/jazzy/setup.bash
source /home/minhduc/m12_garage/slam/install/setup.bash
```

`leftover.sh` (tiến trình còn sống):

```bash
{ pgrep -f '^gz sim'; pgrep -x parameter_bridg; pgrep -x robot_state_pub; pgrep -x static_transfor; pgrep -x rviz2; pgrep -x create
  pgrep -f '^python3 \S*gz_guard\.py'; pgrep -f '^(/usr/bin/)?python3 \S*(scan_decimator|spawn_robot)\.py'
  pgrep -f '^/usr/bin/python3 /opt/ros/jazzy/bin/ros2 launch m12_description'; } | sort -u
```

`ptyloop.sh <tag> <số lần> <giây chờ> [tham số launch]`: Ctrl-C thật qua pseudo-terminal. `env --default-signal=INT` gỡ trạng thái "bỏ qua SIGINT" mà shell không tương tác đặt cho lệnh nền:

```bash
export GZ_PARTITION=p2_${TAG}_${k}_$$; mkfifo $OUT/in
env --default-signal=INT setsid script -qfec "ros2 launch m12_description sim.launch.py $*" $OUT/launch.log < $OUT/in > /dev/null 2>&1 &
SPID=$!; exec 3> $OUT/in
for i in $(seq 1 40); do grep -q 'đã thả m12_robot' $OUT/launch.log && break; sleep 1; done; sleep 3
timeout 20 ros2 topic echo --once /scan --field header.frame_id
sleep $WAIT; printf '\003' >&3                     # Ctrl-C
while kill -0 $SPID 2>/dev/null; do sleep 0.1; done; wait $SPID; echo "mã $?"
sleep 1.5; leftover.sh | wc -l; grep -c '\[ERROR\]' $OUT/launch.log; grep -c 'user interrupted' $OUT/launch.log   # 0, 0, 1
```

Dời robot để đo lidar (odom không theo, chỉ dùng cho đo lidar):

```bash
gz service -s /world/parking/set_pose --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 5000 \
  --req 'name: "m12_robot" position: {x: 42.6 y: 17.3 z: 0.0} orientation: {z: 0 w: 1}'
```

`probe.py` (rclpy, `use_sim_time: true`), các lệnh:

- `tf`: đếm cặp cha–con trên `/tf` (5 s) và `/tf_static` (transient local), liệt kê nguồn phát bằng `get_publishers_info_by_topic`, báo frame nào có hơn một cha.
- `rates SEC`: đăng ký `/scan /scan_full /odom /imu /joint_states /ground_truth/odom` (QoS sensor data), tần số = (số mẫu − 1) / (tem cuối − tem đầu).
- `frame`: lấy một mẫu `/ground_truth/odom`, tra TF `odom → base_footprint` đúng tem đó, in độ lệch vị trí và yaw.
- `drive`: phát `/cmd_vel` theo giờ mô phỏng: quay 0,5 rad/s trong π s, thẳng 0,5 m/s trong 10 s, quay 0,5 rad/s trong 4π s; sau mỗi đoạn dừng 2 s rồi so TF với ground truth. Góc quay tổng cộng dồn từng bước `wrap(yaw_k − yaw_{k−1})` cho cả hai nguồn.
- `lidar TAG N`: lấy N scan và vị trí ground truth; với mỗi tia, góc = yaw + angle_min + i·increment; bắn tia 2D từ (x, y) vào các hộp va chạm của `models/parking_structure/model.sdf` cắt mặt z = 0,6 (tường, cột, tủ robot) và hộp bao của 28 xe (`worlds/parking.sdf` + `models/vehicles/*/model.sdf`). Bỏ tia mà hộp xe chặn trước (cách < 5 cm); kỳ vọng > 20,3 m thì phải ra `inf`; còn lại sai số = đo − kỳ vọng.
- Tách theo góc tới: góc giữa tia và pháp tuyến của mặt hộp tại điểm chạm.
- `carside TAG N XE...`: mặt hông gần robot của hộp bao xe là x = cx ± rộng/2. Với tia cắt mặt này trong đoạn [cy − dài/2 + 0,4; cy + dài/2 − 0,4], tia "bị chặn" nếu khoảng đo < d_mặt + (rộng/2)/|cos θ|.

Lái bằng teleop thật: `pty.openpty()`, chạy `ros2 run teleop_twist_keyboard teleop_twist_keyboard` với stdin/stdout là đầu slave, ghi phím vào đầu master, đọc `/cmd_vel` và `/ground_truth/odom`.

Engine của từng tiến trình:

```bash
for PID in $(pgrep -f '^gz sim'); do
  [ "$(tr '\0' '\n' < /proc/$PID/environ | grep '^GZ_PARTITION=')" = "GZ_PARTITION=$GZ_PARTITION" ] || continue
  tr '\0' ' ' < /proc/$PID/cmdline; echo
  grep -o 'libgz-rendering8[^ ]*\.so' /proc/$PID/maps | sort -u; tr '\0' '\n' < /proc/$PID/environ | grep '^LIBGL_ALWAYS_SOFTWARE='
done
grep -m1 GL_RENDERER ~/.gz/rendering/ogre2.log
```

RTF: `gz topic -e --json-output -t /stats -d 15`, RTF = Δsim_time / Δreal_time giữa mẫu đầu và cuối (như Phase 0).

Cây TF: `ros2 run tf2_tools view_frames` (→ `img/phase2_frames.pdf`); cặp cha–con đếm bằng node đăng ký `/tf` (5 s) và `/tf_static` (transient local); nguồn phát bằng `ros2 topic info -v /tf` và `/tf_static`.

Ảnh rviz: `xwd -id <cửa sổ rviz>` (lấy id bằng `xwininfo -root -tree`), đổi sang PNG bằng Python (XWD 24 bit/điểm, thứ tự BGR).

### Kiểm file gốc

```text
$ git diff --stat
(rỗng)
$ git status --porcelain
?? CLAUDE.md
?? slam/
```

## 7. Xác nhận của người phụ trách SLAM

- Kiểm trên desktop (mục 5): Gazebo và rviz **đạt** (người phụ trách quan sát, 28/11/2026); lái tay do AI kiểm theo yêu cầu của người phụ trách
- Tiêu chí "Lidar đo đúng: sai ≤ 3 cm" hiểu là sai số trung bình và RMS (như Phase 0); người phụ trách đã được báo cách hiểu này trước khi nghiệm thu
- Nghiệm thu Phase 2: **đồng ý kết thúc Phase 2** (28/11/2026)
