# Roadmap SLAM — hầm đỗ xe B2

Kế hoạch làm phần SLAM cho hầm B2 (Gazebo Harmonic, xem `README.md` ở gốc repo), chia theo phase. Mỗi phase có: mục tiêu, cách làm, triển khai, tiêu chí nghiệm thu, kết quả nghiệm thu, rủi ro. Cuối tài liệu là danh sách đầu ra bàn giao cho người làm Navigation.

Phạm vi: chỉ SLAM. Navigation (Nav2, lập kế hoạch đường đi, điều khiển bám đường) do người khác làm, không nằm trong roadmap này.

Roadmap chốt ngày 28/11/2026, sau khi rà soát với repo và máy phát triển (mục 9).

## Trạng thái

| Phase | Nội dung | Trạng thái | Biên bản nghiệm thu |
|---|---|---|---|
| 0 | Chốt yêu cầu, chạy hầm gốc trên máy, thử lidar | **Xong** (28/11/2026) | `acceptance/phase0.md` |
| 1 | Workspace ROS 2 và launch mô phỏng | **Xong** (28/11/2026) | `acceptance/phase1.md` |
| 2 | Robot mô phỏng và cảm biến | **Xong** (28/11/2026) | `acceptance/phase2.md` |
| 3 | Chạy SLAM tạo bản đồ | **Xong** (29/11/2026) | `acceptance/phase3.md` |
| 4 | Đánh giá định lượng, chốt bản đồ | **Xong** (29/11/2026) | `acceptance/phase4.md` |
| 5 | Kiểm bản đồ định vị được | **Xong** (29/11/2026) | `acceptance/phase5.md` |
| 6 | Đóng gói và bàn giao | **Xong** (29/11/2026); chờ người làm Nav chạy thử, xác nhận D8 | `acceptance/phase6.md` |

Quy tắc: hết một phase thì dừng, ghi biên bản, cập nhật bảng trên và chờ người phụ trách SLAM xác nhận trước khi sang phase sau.

## 1. Hiện trạng repo và máy phát triển

- **Repo chưa có robot.** World `parking` chỉ có khung hầm và 28 xe. Robot mô phỏng mang lidar là điều kiện để làm SLAM, nên thuộc phần SLAM (Phase 2) và được bàn giao cho Navigation dùng chung.
- **Không cần sửa world.** `worlds/parking.sdf` đã nạp sẵn hệ `Sensors` và `Imu`. Robot được thả vào world đang chạy qua service `/world/parking/create`; môi trường vật lý giữ nguyên.
- **Hầm phẳng, một tầng.** 45,6 × 34,6 m, gốc toạ độ ở góc tây nam (x hướng đông, y hướng bắc). 2 lối đi dọc rộng 6 m (L1 quanh y ≈ 26,6; L2 quanh y ≈ 9), 2 vùng rẽ tây/đông rộng 6 m, lối vào ở tây bắc, tủ robot ở góc đông nam (44,85; 0,55). 15 cột 0,6 × 0,6 m tại x = 6,3 / 14,55 / 22,8 / 31,05 / 39,3 và y = 0 / 17,8 / 34,6. SLAM 2D bằng lidar là đủ.
  - 10 cột ở y = 0 và y = 34,6 chìm một nửa trong tường, chỉ lộ ra 0,6 × 0,3 m. 5 cột ở y = 17,8 đứng tự do.
  - Lối vào rộng 5 m (x = 0,5–5,5) ở tường bắc. Bên ngoài là sân 5 × 4 m không có tường, tia lidar đi qua lối vào ra `inf`.
- **Bước mô phỏng 5 ms** (`max_step_size` 0,005, tức 200 Hz), project cũ dùng 1 ms. Không đổi được vì không sửa world.
- **gpu_lidar quét theo mesh hiển thị**, không theo hộp va chạm của xe. Độ cao mặt quét phải chọn theo mesh xe (mục 4).
- **Ô gạch chéo cho robot** giữa các ô sạc dãy B và C rộng khoảng 1,8 m (đo từ texture `floor_row_B.png`), nên robot rộng không quá 0,8 m.
- **Render engine.** Mặc định của repo là ogre2. Máy của người phụ trách SLAM bị nháy hình với ogre2, nên khi test trên máy đó thì dùng ogre bằng cách ghi đè lúc chạy, không đổi mặc định trong repo. Mọi thứ thêm mới phải chạy được với cả ogre và ogre2. Cờ ghi đè: `--render-engine-gui` cho GUI, `--render-engine-server` cho sensor. Engine được ghim ở hai chỗ: `<engine>ogre2</engine>` trong `config/gui.config` và `<render_engine>ogre2</render_engine>` trong `worlds/parking.sdf`. Phase 0 đã kiểm: cả hai cờ đều thắng giá trị trong file, không cần bản sao tạm.
- **Máy phát triển:** máy ảo VMware (GPU ảo SVGA II, Mesa 25.2), 4 nhân, 5,7 GB RAM, Ubuntu 24.04.5, desktop GNOME/Wayland (Xwayland ở `:0`).
  - Đã có: ROS 2 Jazzy; Gazebo Harmonic bản vendor của ROS (gz-sim 8.15, trong `/opt/ros/jazzy/opt/`), có cả engine ogre và ogre2; slam_toolbox 2.8.5, ros_gz, nav2_map_server, rviz2, teleop, xacro, tf2_tools, colcon.
  - Chưa có: Docker. `glxinfo` (gói `mesa-utils`) đã cài ở Phase 0.
  - Shell của VSCode và của AI không có `DISPLAY`. Lệnh cần màn hình phải đặt `DISPLAY=:0` và `XAUTHORITY=/run/user/1000/.mutter-Xwaylandauth.*` (tên file đổi sau mỗi lần đăng nhập), hoặc chạy từ terminal của desktop. Đây là cấu hình cục bộ của máy này, không ghi vào file của repo.
  - Trên Mesa 25, driver GPU ảo (`vmwgfx`) và driver CPU (`llvmpipe`) nằm chung một thư viện, nên `/proc/<pid>/maps` không phân biệt được đang render bằng GPU hay CPU. Phải kiểm bằng `glxinfo -B` hoặc log Ogre trong `~/.gz/rendering/`.

## 2. Kế thừa từ project SLAM trước (hầm B1)

Người phụ trách SLAM đã làm một project tương tự cho hầm B1 có ram và sân (`~/robot` trên máy phát triển, không nằm trong repo này), đã bàn giao tới bước định vị. Roadmap này dùng lại những gì đã kiểm chứng ở đó.

### 2.1. Dùng lại

| Thứ | Ở project cũ | Dùng ở đây |
|---|---|---|
| Robot `test_robot` | `src/garage_sim/models/test_robot/model.sdf` | Thông số thân, bánh, giới hạn tốc độ, lidar (mục 4). Viết lại bằng URDF/xacro, nâng lidar |
| `scan_decimator.py` | render 2880 tia, phát `/scan` 360 tia | Dùng lại (bài học 2) |
| `evaluate.py` | chỉ số 1–5: ATE, sai số max, sai số hướng, độ chính xác bản đồ, liên thông | Dùng lại cách tính và ngưỡng (Phase 4, 5) |
| `export_map.py` | chọn bản đồ tốt nhất, kiểm chỉ số, dịch `origin` của yaml để bản đồ ở frame world | Dùng lại phần chọn và kiểm (Phase 4). Bỏ bước dịch `origin` vì khung `map` đã trùng world từ lúc quét (D6) |
| `trajectory_logger.py` | ghi quỹ đạo ước lượng khi chạy trên bag | Dùng lại (Phase 3–5) |
| `drive_route.py` | lái theo lộ trình cố định bằng ground truth, chỉ để ghi dữ liệu | Dùng lại (D10), lộ trình mới cho hầm B2 |

### 2.2. Bài học kỹ thuật

1. **gpu_lidar trên GPU ảo SVGA cho dữ liệu sai:** với ogre mọi tia bằng `range_min`, với ogre2 mọi tia bằng `inf` (Phase 0 trên máy này: 2/3 scan toàn `inf`, 1/3 scan đúng; vẫn không dùng được). Chỉ đúng khi **server** render bằng CPU (`LIBGL_ALWAYS_SOFTWARE=1`) và có `DISPLAY`; EGL headless không dùng được. Sensor dùng ogre bị segfault khi tắt server, nên project cũ dùng ogre2 cho sensor. Server và GUI chạy hai tiến trình riêng để GUI vẫn dùng GPU. Phase 0 xác nhận lại trên hầm B2 và thấy thêm: **GUI ogre cũng segfault khi tắt** (mã 139, cùng hàm `OgreMeshFactory::ClearMaterialsCache` của thư viện), không để lại tiến trình mồ côi.
2. **gpu_lidar (ogre2) chếch xuống nửa texel cubemap:** 360 tia thì chếch 0,448°, 2880 tia thì 0,055°. Render 2880 tia rồi lấy mỗi tia thứ 8 ra `/scan` 360 tia. RTF headless khoảng 0,87–0,93.
3. `JointStatePublisher` mặc định phát mỗi bước mô phỏng (1000 Hz ở project cũ với bước 1 ms, 200 Hz ở world B2 với bước 5 ms); phải đặt `<update_rate>`.
4. Server `gz sim` thường không thoát sau SIGINT, thành tiến trình mồ côi. Sau mỗi lần chạy kiểm `pgrep -af 'gz sim'`; đặt `GZ_PARTITION` riêng cho mỗi lần chạy.
5. Từ Jazzy, slam_toolbox là lifecycle node: launch phải tự `configure` rồi `activate`.
6. Service `/slam_toolbox/save_map` có thời gian chờ 2 s, hay lỗi trên máy ảo đang tải. Lưu bằng `map_saver_cli` với `save_map_timeout:=10.0` và `map_subscribe_transient_local:=true`, hoặc lấy qua `/slam_toolbox/dynamic_map`.
7. File `.yaml` của bản đồ trinary phải ghi `free_thresh: 0.196`. Với 0,25 thì ô chưa biết bị đọc thành ô trống.
8. Ghi bag bằng `ros2 bag record --use-sim-time`, phát bằng `ros2 bag play --clock`. `/tf_static` cần QoS `transient_local` khi phát. `--start-offset` bỏ mất `/tf_static` ở đầu bag.
9. Nhiễu Gaussian của lidar khác nhau mỗi lần ghi bag; kết quả SLAM dao động giữa các bag. Đánh giá phải dùng nhiều bag ghi độc lập.
10. Muốn thử odometry sai lệch thì `wheel_radius` và `wheel_separation` phải lệch ngược chiều, nếu không sai số góc tự triệt tiêu.
11. AMCL (nếu dùng): đặt vị trí ban đầu qua `/initialpose` có hiệp phương sai, sau khi AMCL đã `active`.
12. RTF tức thời trên `/stats` dao động mạnh (từng có mẫu 0,38). Đo RTF bằng trung bình Δsim_time / Δreal_time trên cửa sổ ≥ 10 s.
13. slam_toolbox đặt gốc `map` tại vị trí của robot trong khung `odom` ở scan đầu tiên, và posegraph giữ khung đó. Dịch `origin` của yaml chỉ dời ảnh bản đồ, không dời posegraph. Project cũ không bị ảnh hưởng vì định vị bằng AMCL đọc yaml. Roadmap này định vị bằng slam_toolbox nạp posegraph, nên posegraph phải ở khung world ngay từ lúc quét (D6).
14. (Phase 1) Tắt cùng lúc server, GUI và `parameter_bridge` thì thỉnh thoảng (1/12 lượt) GUI ogre treo trong trình xử lý crash, còn bridge không thoát sau SIGINT rồi segfault khi nhận SIGTERM. Mọi tiến trình `gz sim` và bridge chạy qua `m12_description/scripts/gz_guard.py`:
    - chuyển tiếp một tín hiệu tắt, quá 4 s thì SIGKILL;
    - GUI ogre bị SIGKILL ngay khi tắt;
    - `PR_SET_PDEATHSIG` chống mồ côi kể cả khi `ros2 launch` bị `kill -9`.

    Bridge và các node của robot ở Phase 2 cũng chạy theo cách này. Muốn kiểm `gz sim` còn sống thì dùng `pgrep -af '^gz sim'`: `gz` là script Ruby nên tên tiến trình là `ruby`, `pgrep -x gz` không bao giờ khớp (Phase 2 phát hiện, đính chính trong `acceptance/phase1.md`); `pgrep -f 'gz sim'` không có `^` thì khớp cả dòng lệnh của shell đang chạy lệnh kiểm.
15. (Phase 2) Collision bánh hình trụ: Gazebo (dartsim) đặt điểm tiếp xúc ở mép trong của bánh, khoảng cách bánh hiệu dụng còn 0,50 m thay vì 0,55 m, robot quay nhiều hơn odom 10%. Dùng collision hình cầu cùng bán kính cho bánh.
16. (Phase 2) `ros_gz_sim create` trả mã 0 cả khi server từ chối thả vì trùng tên (chỉ có `[Wrn]` ở log server). `spawn_robot.py` kiểm danh sách model trước và sau khi thả.
17. (Phase 2) Thử "Ctrl-C" bằng script phải dùng pseudo-terminal. Lệnh nền (`&`) trong shell không tương tác bị đặt SIGINT = bỏ qua, nên `ros2 launch` không thấy Ctrl-C. Hệ tắt theo tiến trình con, rồi launch in lỗi giả `[ERROR] process has died ... exit code 255` (kèm `exit status already read`) do `Popen.send_signal()` đọc mất trạng thái thoát. Cách thử đúng: `script` + gõ `^C`, xem `acceptance/phase2.md` mục 6.
18. (Phase 2) Node rclpy tự viết: tắt trình xử lý tín hiệu của rclpy, trình xử lý riêng chỉ bật cờ, spin theo nhịp ngắn, chuyển sang SIG_IGN trước khi dọn dẹp. Nếu không, khi tắt sẽ thỉnh thoảng có traceback và mã 1 hoặc −2.
19. (Phase 3) Trong Karto (slam_toolbox), `fine_search_angle_offset` là **bước góc** của lần khớp scan tinh, không phải tầm tìm. Mặc định 0,00349 rad = 0,2° làm yaw bị lượng tử theo bước 0,2°: SLAM nhảy +0,2° lúc quay tại chỗ ở home rồi giữ suốt, lệch ngang 12 cm sau 40 m lối đi, dù odom khớp ground truth tới 1 mm. Đặt 0,000873 (0,05°).
20. (Phase 3) Launch có `LifecycleNode` (slam_toolbox): `on_exit=Shutdown` chạy khi hệ đã đang tắt làm launch_ros báo `Cannot shutdown a ROS adapter that is not running` và `ros2 launch` thoát mã 1. Chỉ phát `Shutdown` khi `context.is_shutdown` là false. Áp dụng cho cả `on_exit` của server, GUI, bridge trong `m12_description` (trước Phase 3 không lộ ra vì launch chưa có `LifecycleNode`).
21. (Phase 3) `setsid` không có `--wait` trả về ngay mã 0 khi tiến trình gọi là trưởng nhóm tiến trình, lệnh vẫn chạy nền. Chờ một tiến trình bằng `pgrep -f '<mẫu>'` trong vòng lặp shell thì mẫu khớp luôn dòng lệnh của chính shell đó (như bài học 14), vòng lặp không bao giờ dừng: neo mẫu bằng `^`.
22. (Phase 3) Ở lối vào, tia lidar đi ra sân không tường nên ra `inf`; slam_toolbox không đánh dấu ô trống theo tia `inf`. Khe tường lối vào (y 34,6–34,9) và sân ngoài luôn là ô chưa biết trên bản đồ.
23. (Phase 3) Phát lại bag (`ros2 bag play --clock`) cùng lúc với một mô phỏng khác trên **cùng ROS domain** làm hai nguồn `/clock`, `/tf`, `/scan` trộn vào nhau: SLAM báo `Detected jump back in time`, mất TF; bag đang ghi cũng ghi lẫn dữ liệu phát lại (bag `survey_2` đầu tiên có 28 983 lần `/clock` nhảy lùi, đã bỏ). Chạy song song thì mỗi hệ một `ROS_DOMAIN_ID`. `GZ_PARTITION` chỉ tách phía Gazebo, không tách ROS.
24. (Phase 3) Ảnh bản đồ của slam_toolbox bị dời **+nửa ô** (+2,5 cm ở 0,05 m/ô) theo x và y so với khung `map`: Karto làm tròn toạ độ về tâm ô, còn `origin` của `OccupancyGrid` là góc ô. Kiểm bằng bản đồ dựng từ 15 s đầu của bag (tư thế đúng tới 0,001 cm): 93–99% ô vật cản khớp quy ước làm tròn, 71–84% khớp quy ước chuẩn. Posegraph và TF không bị. `trajectory_logger.py` và `save_map.sh` trừ nửa ô vào `origin` khi ghi yaml. Topic `/map` trực tiếp vẫn lệch nửa ô.
25. (Phase 4) `correlation_search_space_smear_deviation` mặc định 0,1 m quá rộng so với nhiễu lidar mô phỏng (σ 1 cm). Lưới tương quan ô 1 cm được nhoè Gauss rồi lượng tử về byte, nên dời 1 cm chỉ đổi đáp ứng khoảng 1 mức và nhiều tư thế hoà điểm. Hậu quả: bản đồ xoay tới 0,12° quanh home (lệch 3–5 cm ở đầu tây), khép vòng không gỡ được vì vòng vẫn nhất quán. Đặt 0,02: ATE đồ thị 4,6 → 1,1–1,9 cm, trôi vòng 1 16,5 → ≤ 4,6 cm. Smear nên ≥ 2 lần nhiễu lidar; robot thật thì chỉnh lại.
26. (Phase 4) slam_toolbox sync trên bag chỉ cho đồ thị giống hệt nhau khi xử lý cùng chuỗi scan. Phát bag nhanh (rate 4) lúc máy quá tải thì mất vài giây đầu (scan đầu t = 1,9 thay vì 0,7 s), chuỗi scan khoá lệch đi, ATE đồ thị dao động khoảng ±0,7 cm. Chạy riêng một bag ở rate 4 thì vẫn trùng rate 1 tới từng chữ số. Khung map không bị ảnh hưởng (theo odom, D6). Kết quả chính thức chạy rate 1; so sánh tham số phải nhìn cả 3 bag, không dựa vào chênh < 1 cm.
27. (Phase 4) Đọc posegraph ngoài slam_toolbox (`posegraph_dump`): nạp `karto::Mapper` và `karto::Dataset`, rồi đăng ký lidar của `Dataset` vào `karto::SensorManager` trước khi gọi `GetLaserRangeFinder()`. Nếu không sẽ ném `karto::Exception`. Header Karto cần thêm include của Eigen và `rclcpp_lifecycle`.
28. (Phase 4) Ở 0,60 m, lát cắt mesh xe dáng SUV (`suv.obj`) hở: vòm bánh cao hơn mặt cắt, khoang máy không có mặt trong. Tia lidar lọt vào thân xe nên trên bản đồ có ô trống lẻ trong xe. Bản đồ chuẩn tô xe bằng bao lồi của lát cắt.
29. (Phase 4) Trong script tự động, `ros2 lifecycle set` ở một `ROS_DOMAIN_ID` mới có thể treo hơn 2 phút. Gọi service `/<node>/change_state` (`lifecycle_msgs/srv/ChangeState`) bằng rclpy thì ổn định. `pkill -f <tên script>` cũng giết luôn shell đang chạy lệnh đó, như bài học 14 và 21.
30. (Phase 5) slam_toolbox 2.8.5 chế độ localization:
    - chỉ nạp posegraph khi có `map_file_name` **và** `map_start_pose` (hoặc `map_start_at_dock`);
    - `/initialpose` chỉ dùng x, y, yaw; bỏ qua hiệp phương sai và `frame_id`;
    - nạp xong, slam_toolbox áp lại tham số ROS lên Mapper đọc từ file, nên tham số trong yaml thắng tham số lưu trong posegraph;
    - trước scan đầu tiên được xử lý, nó vẫn phát `map → odom` đơn vị. Với D6 (odom trùng world lúc thả), giá trị này trông như đúng, nên chấm điểm phải bắt đầu từ tin `/pose` đầu tiên.
31. (Phase 5) Tham số y hệt mapping chỉ đạt 2/12 lần thử hội tụ. Nguyên nhân:
    - `loop_match_minimum_chain_size` 10 cũng là độ dài tối thiểu của chuỗi scan bản đồ để nối vào scan định vị. Đỉnh bản đồ cách nhau ~0,9 m, nên trong bán kính 1,5 m không bao giờ đủ 10 đỉnh. Scan định vị chỉ khớp với chính các scan định vị trước (đã lệch) và giữ nguyên độ lệch;
    - cửa sổ khớp ±0,25 m (`correlation_search_space_dimension` 0,5) nhỏ hơn độ lệch thử 0,3–0,4 m mỗi trục;
    - lưới góc thô 2° để lại ~0,8° lệch sau lần khớp đầu.

    Đã đổi trong `config/slam_localization.yaml`: chuỗi ≥ 3, buffer 3, cửa sổ ±0,5 m, lưới góc thô 1°. Kết quả 12/12.
32. (Phase 5) Nhịp xử lý scan của slam_toolbox. Bộ lọc trước chỉ xét quãng đường ≥ 0,8 × `minimum_travel_distance`, rồi Karto lại đòi đủ 1 ×. Thực tế slam_toolbox xử lý mỗi ~0,9 m (posegraph Phase 4: 460 đỉnh / 420 m) và **không xử lý khi quay tại chỗ**. Karto có điều kiện thời gian (`MinimumTimeInterval`) nhưng mặc định 3600 s và không lấy từ tham số ROS. `check_min_dist_and_heading_precisely: true` cho xử lý mỗi 0,5 m hoặc 0,5 rad, nhưng xem bài học 33.
33. (Phase 5) Lỗi của slam_toolbox 2.8.5 chế độ localization:
    - khi có xử lý scan lúc quay tại chỗ (`check_min_dist_and_heading_precisely: true`), vị trí thỉnh thoảng nhảy về đúng (0; 0), hướng vẫn đúng, rồi giữ ở đó;
    - xảy ra lúc robot quay đầu trong ô gạch chéo, 3/3 bag chạy cả lộ trình; thời điểm không lặp lại giữa hai lần chạy cùng bag, cùng tham số; không có dòng log nào;
    - nghi lỗi bộ nhớ khi xoá scan định vị cũ khỏi đồ thị, chưa tìm ra chỗ.

    Để `false` (như mapping) thì 0 lần trên 3 bag × 420 m.
34. (Phase 5) Cách thử hội tụ trên bag:
    - phát bag bằng `--start-offset` rồi đặt vị trí ban đầu bằng tham số thì scan được xử lý đầu tiên không đoán trước được (đã thấy trễ 1,4 s, robot đi thêm 0,7 m), nên độ lệch thật khác độ lệch đặt;
    - phát `/tf_static` bằng một `ros2 bag play --topics /tf_static` riêng thì tiến trình đó thoát ngay sau khi phát, tin latched mất theo, node đến sau không có TF tĩnh. Dùng `static_transform_publisher` sống suốt lần chạy;
    - cách dùng: phát bag từ 10 s trước điểm thử với vị trí đúng, tới điểm thử thì phát `/initialpose` lệch (`localization_bag.launch.py reinit_at:=`);
    - tin `/pose` mang tem của scan. Khi slam_toolbox đang bận, scan đầu dùng vị trí mới có thể có tem **sớm hơn** `/initialpose` tới 0,3 s, nên chấm từ lúc phát `/initialpose`, không dò tin `/pose`.
35. (Phase 5) Lại bài học 14/21/29: lệnh `kill $(ps … | grep <mẫu>)` hay `pgrep -f '^/bin/bash .*<tên script>'` khớp luôn shell đang chạy chính lệnh đó, vì dòng lệnh của shell chứa mẫu. AI đã tự dừng nhầm hai lần. Lọc theo PID của launch đã ghi lại, hoặc theo `GZ_PARTITION`/`ROS_DOMAIN_ID` trong `/proc/<pid>/environ`.

36. (Phase 6) `gz` (script Ruby) tự ghi lại cmdline của nó thành **một chuỗi liền** `gz sim -s ...`, không có `\0` giữa các tham số. Tìm tiến trình `gz sim` bằng cách xét từng cặp tham số trong `/proc/<pid>/cmdline` thì chỉ khớp tiến trình `gz_guard.py` chạy nó (cmdline tách đúng), mà guard không nạp engine render. Ghép cmdline thành chuỗi rồi so mẫu `^gz sim`, bỏ tiến trình guard (`smoke_test.py`).
37. (Phase 6) slam_toolbox 2.8.5 thỉnh thoảng abort khi tắt: `terminate called after throwing an instance of 'std::runtime_error' what(): context cannot be slept with because it's invalid`, mã 134. Một luồng của nó gọi sleep sau khi context ROS đã đóng. Gặp 1 trong 8 lần tắt ở Phase 6 (lượt chạy trong Docker, có GUI); lỗi nằm trong mã slam_toolbox (cùng bản 2.8.5 ở native và Docker), nên không coi là lỗi riêng của Docker. `gz_guard.py --tolerate-abort-on-stop` (chỉ cho slam_toolbox): SIGABRT **sau** tín hiệu tắt thì tính là thoát bình thường kèm `[WARN]`; SIGABRT lúc đang chạy vẫn là lỗi.
38. (Phase 6) `docker compose run` không có terminal (script, chạy nền): SIGINT/SIGTERM gửi cho docker CLI chỉ làm CLI thoát, **container vẫn chạy** cùng cả hệ mô phỏng. `slam/docker/run.sh` đặt tên container, bắt tín hiệu rồi chuyển vào bằng `docker kill --signal`. Có terminal thì Ctrl-C đi qua pty của container, không cần làm gì. Ngoài ra, sau `usermod -aG docker` phải đăng nhập lại; trong phiên cũ dùng `sg docker -c '<lệnh>'`.

## 3. Quyết định

| # | Quyết định | Nội dung | Trạng thái |
|---|---|---|---|
| D1 | Chạy SLAM ở đâu | Native trên Ubuntu 24.04 + ROS 2 Jazzy (máy phát triển), **và** image Docker riêng `m12-slam:jazzy` (`slam/docker/`, `FROM ros:jazzy-ros-base`, không sửa `Dockerfile`/`docker-compose.yml` gốc). Image chỉ chứa phụ thuộc; repo gắn vào lúc chạy, workspace build vào `build_docker/`. Người phụ trách chọn làm Docker ở Phase 6 | **Đã chốt** (29/11/2026) |
| D2 | Robot | Theo `test_robot` của project cũ, nâng lidar lên 0,60 m (mục 4) | **Đã chốt** |
| D3 | Cảm biến | Lidar 2D 360° (mục 4) và IMU 100 Hz. Không dùng camera/depth | **Đã chốt** theo D2 |
| D4 | Thuật toán | slam_toolbox, chế độ online async. Đã có trên máy, đã kiểm chứng ở project cũ | **Đã chốt** |
| D5 | Bản đồ có xe hay không | Bản đồ bàn giao chính là bản SLAM quét nguyên world, có 28 xe: giống cách quét hầm thật, và xe là mốc giúp định vị dọc lối đi dài. Phase 5 thử định vị khi khoảng 1/3 số xe đổi chỗ, để chứng minh bản đồ vẫn dùng được khi xe ra vào. Kèm thêm bản đồ chỉ có kết cấu (tường, cột, tủ robot) do script bản đồ chuẩn của Phase 4 sinh từ SDF, không quét SLAM riêng; bản này chỉ để Nav tham khảo | **Đã chốt** (người phụ trách giao cho AI chọn) |
| D6 | Khung toạ độ | Khung `map` trùng khung world Gazebo, cho cả ảnh bản đồ (yaml) lẫn posegraph. Cách làm: DiffDrive phát `wheel_odom → base_footprint`; launch thả robot phát TF tĩnh `odom → wheel_odom` bằng đúng vị trí thả (cùng một tham số x, y, yaw với lệnh thả). Lúc bắt đầu quét, `odom` trùng world, nên `map` của slam_toolbox trùng world (bài học 13). Cạnh `map → odom` giữ chuẩn REP-105, nên slam_toolbox hay AMCL đều dùng tên frame mặc định. Không chọn: để gốc `map` tại home (Nav phải tự trừ (42; 3) khi dùng toạ độ trong SDF); dùng AMCL đọc yaml (AMCL thuộc Nav2, ngoài phạm vi SLAM) | **Đã chốt** (người phụ trách giao cho AI chọn) |
| D7 | Phase 5 | Có làm. Định vị bằng slam_toolbox localization nạp posegraph (khung world theo D6). AMCL thuộc Nav2, người làm Nav tự quyết; vì cạnh `map → odom` chuẩn nên thay bằng AMCL không phải đổi frame | **Đã chốt** |
| D8 | Kiểu `/cmd_vel` | `geometry_msgs/Twist`: khớp `gz.msgs.Twist` của DiffDrive và khớp mặc định của Nav2 bản Jazzy (`enable_stamped_cmd_vel: false`). Người làm Nav xác nhận ở Phase 6; nếu đổi sang `TwistStamped` thì chỉ sửa bridge (`HANDOVER.md` mục 9) | Tạm chốt, **chờ người làm Nav xác nhận** |
| D9 | Engine của sensor trên máy phát triển | Thử 4 tổ hợp ở Phase 0. Một tổ hợp "chạy được" khi lidar đo đúng (sai ≤ 3 cm) **và** server tắt sạch (mã thoát 0, không còn tiến trình mồ côi). Kết quả: không tổ hợp ogre nào chạy được (ogre + GPU đo sai; ogre + CPU đo đúng nhưng segfault khi tắt). **Chốt: sensor dùng ogre2 render bằng CPU** (`LIBGL_ALWAYS_SOFTWARE=1` chỉ cho tiến trình server, có `DISPLAY`); GUI tiến trình riêng, dùng ogre trên GPU. Mặc định của repo giữ ogre2/GPU. Số liệu: `acceptance/phase0.md` | **Đã chốt** (người phụ trách đồng ý 28/11/2026) |
| D10 | Lái robot khi quét | Như project cũ: `drive_route.py` lái theo lộ trình cố định. Đọc ground truth, quay tại chỗ về hướng điểm kế tiếp rồi chạy thẳng tới điểm. Không dùng bản đồ, không tránh vật cản, chỉ để ghi dữ liệu lặp lại được; không phải bộ điều hướng, không bàn giao cho Nav dùng | **Đã chốt** |

## 4. Robot (D2, D3)

| Thông số | Giá trị | Ghi chú |
|---|---|---|
| Dẫn động | Vi sai 2 bánh + 1 bánh tự lựa | như `test_robot` |
| Thân | Hộp 0,8 × 0,5 × 0,2 m, 25 kg | như `test_robot` |
| Footprint | 0,8 × 0,6 m (tính cả bánh) | vừa ô gạch chéo 1,8 m |
| Bánh | Bán kính 0,1 m, khoảng cách 0,55 m | như `test_robot` |
| Giới hạn | v ≤ 1 m/s, ω ≤ 1,5 rad/s, a ≤ 1 m/s², α ≤ 2 rad/s² | như `test_robot` |
| Lidar | 2D 360°, 10 Hz, render 2880 tia → `/scan` 360 tia, tầm 0,12–20 m, nhiễu σ = 0,01 m | như `test_robot` |
| Độ cao lidar | **0,60 m** (cột gắn trên thân) | `test_robot` đặt 0,32 m; đổi vì lý do dưới đây |
| IMU | 100 Hz | mới |
| Hình dạng | Chỉ khối cơ bản, không mesh | server Gazebo không cần tìm `package://` |

**Vì sao nâng lidar lên 0,60 m.** Cắt ngang mesh của cả 28 xe trong `worlds/parking.sdf` ở từng độ cao, đo phần chiều dài hông xe có bề mặt chặn tia ngang:

| Độ cao mặt quét | Xe bị tia lọt dưới gầm (hông chặn < 50% chiều dài) |
|---|---|
| 0,32 m (như `test_robot`) | 12/28 xe: 10 xe dáng SUV (`cuv_*`, `suv_*`, `vf8_*`, `vf9_*`) chỉ chặn 38–40%, 2 pickup 32% |
| 0,45 m | 6/28 xe: `cuv_*`, `suv_*` chặn 39–42% |
| 0,60 m | 0/28; thấp nhất `suv_*` 78%, còn lại ≥ 84% |

Ở 0,32 m, xe gầm cao chỉ hiện trên bản đồ như 4 cụm bánh; khoảng giữa hai trục trông như đường trống, trong khi thân xe thấp hơn chiều cao robot. Kết quả này tính từ hình học mesh; Phase 2 kiểm lại bằng scan thật. Biển số cột (mép dưới ở 0,66 m) nằm trên mặt quét 0,60 m.

## 5. Bố cục file

Mọi file mới nằm trong `slam/`. Không sửa `models/`, `worlds/`, `config/`, `Dockerfile`, `docker-compose.yml`, `.env.example`, `save_world.sh`; nếu buộc phải sửa thì nêu rõ lý do và chờ đồng ý trước.

```
slam/                       # workspace colcon (build/, install/, log/ bị bỏ qua qua slam/.gitignore)
├── src/m12_description/    # robot (URDF/xacro), launch mở hầm + thả robot + bridge
├── src/m12_slam/           # cấu hình và launch slam_toolbox, localization, script đánh giá
├── maps/                   # bản đồ bàn giao
├── docker/                 # image Docker riêng cho SLAM (Phase 6, D1)
└── docs/
    ├── ROADMAP.md          # tài liệu này
    ├── acceptance/         # biên bản nghiệm thu từng phase
    ├── REPORT.md           # báo cáo chất lượng bản đồ và định vị (Phase 4, 5)
    └── HANDOVER.md         # tài liệu bàn giao cho Navigation (Phase 6)
```

Launch đọc world và model thẳng từ `worlds/`, `models/`, `config/` của repo, không chép, không sửa. Engine của GUI và sensor là tham số launch, mặc định ogre2 như repo; trên máy phát triển truyền ogre lúc chạy. Render server bằng CPU cũng là tham số, mặc định tắt (máy có GPU thật không cần), bật trên máy phát triển. Rosbag lưu ngoài git.

Thứ chỉ dùng trên máy phát triển (`DISPLAY`, `XAUTHORITY`, engine ogre, render CPU) được truyền lúc chạy, không ghi vào file của repo. Nếu cần file cấu hình cục bộ thì đặt tên `*.local.*`, thêm vào `slam/.gitignore` và ghi rõ là file cục bộ. Bản sao tạm của file cấu hình gốc (nếu cờ ghi đè engine không có tác dụng, xem Phase 0) được sinh lúc chạy ở thư mục tạm, không nằm trong repo.

## 6. Biên bản nghiệm thu

Mỗi phase có một biên bản `slam/docs/acceptance/phaseN.md` gồm:

- bảng tiêu chí của phase, thêm cột **số đo thực tế** và **Đạt/Không đạt**;
- bằng chứng: lệnh đã chạy và log, ảnh chụp, file sinh ra;
- việc còn tồn đọng và cách xử lý;
- xác nhận của người phụ trách SLAM.

Phase chỉ được coi là xong khi mọi tiêu chí đạt, hoặc tiêu chí chưa đạt đã được người phụ trách chấp nhận và ghi lý do.

Tiêu chí "File gốc nguyên vẹn" ở mọi phase kiểm bằng `git diff --stat` (rỗng: không file đã track nào bị đổi) và `git status --porcelain` (file chưa track chỉ nằm trong `slam/`, cộng `.gitignore` ở gốc nếu chưa commit; `CLAUDE.md` bị `.gitignore` gốc bỏ qua từ 29/11/2026).

## 7. Các phase

### Phase 0 — Chốt yêu cầu, chạy hầm gốc trên máy, thử lidar

**Mục tiêu:** hầm chạy native trên máy phát triển với GUI dùng ogre; biết chắc cách cho gpu_lidar ra dữ liệu đúng trên GPU ảo; chốt D9 từ kết quả thử.

**Cách làm:** chưa viết code SLAM; trong repo chỉ ghi biên bản và cập nhật roadmap. Chạy world gốc bằng Gazebo native, server và GUI tách riêng (bài học 1). Thả một model lidar thử vào lúc chạy để thử từng tổ hợp engine × cách render. Model thử và script đo để ngoài repo; nội dung model và mọi lệnh đã chạy được chép vào biên bản để làm lại được.

**Triển khai:**
1. Chuẩn bị:
   - cài `mesa-utils` (gói chính thức của Ubuntu, rủi ro thấp) để có `glxinfo`;
   - đặt `DISPLAY` và `XAUTHORITY` (mục 1);
   - mỗi lần chạy dùng một `GZ_PARTITION` riêng; trước và sau mỗi lần chạy kiểm `pgrep -af 'gz sim'` (bài học 4).
2. Mở hầm:
   - server: `gz sim -s -r -v 3 worlds/parking.sdf` với `GZ_SIM_RESOURCE_PATH` trỏ vào `models/` và `worlds/` của repo;
   - GUI: `gz sim -g -v 3 --render-engine-gui ogre --gui-config config/gui.config`.
3. Kiểm engine của **cả GUI lẫn server** bằng thư viện đã nạp trong từng tiến trình (`/proc/<pid>/maps`: `libgz-rendering8-ogre.so` hay `libgz-rendering8-ogre2.so`). Server chỉ nạp engine khi đã có sensor, nên kiểm server sau khi thả lidar thử. Kiểm đang render bằng GPU hay CPU bằng `glxinfo -B` (cùng biến môi trường với server) và log Ogre (mục 1).
   - Nếu `--render-engine-gui` không thắng `<engine>ogre2</engine>` trong `config/gui.config`: dùng bản sao tạm của file đó ngoài repo, đổi engine trong bản sao.
   - Nếu `--render-engine-server` không thắng `<render_engine>ogre2</render_engine>` trong `worlds/parking.sdf`: dùng bản sao tạm của world ngoài repo (world dùng `model://` nên chạy được ở thư mục khác).
4. Lidar thử:
   - model tĩnh, một link, không có visual; sensor `gpu_lidar` đúng thông số mục 4 (2880 tia, 10 Hz, 0,12–20 m, nhiễu σ = 0,01 m);
   - đặt tại (42,6; 9,0; 0,60), yaw = 0, trong vùng rẽ đông; thả bằng `/world/parking/create`;
   - khoảng cách kỳ vọng: tia 0° tới tường đông 3,000 m, tia −90° tới tường nam 9,000 m; trong ±5° quanh hai hướng này không có xe, cột hay tủ robot;
   - đọc 10 scan bằng `gz topic -e`. Với mỗi tia trong ±5° quanh hai hướng trên, so số đo với d / cos θ, rồi tính sai số trung bình và RMS cho từng tường.
5. Thử 4 tổ hợp:

   | # | Engine sensor | Render server | Dự đoán theo bài học 1 |
   |---|---|---|---|
   | 1 | ogre2 | GPU (mặc định của repo) | mọi tia `inf` |
   | 2 | ogre | GPU | mọi tia bằng `range_min` |
   | 3 | ogre | CPU (`LIBGL_ALWAYS_SOFTWARE=1`) | đúng, segfault khi tắt |
   | 4 | ogre2 | CPU | đúng, tắt sạch |

   Với mỗi tổ hợp ghi: engine và driver thật sự dùng (bước 3), sai số lidar (bước 4), RTF, mã thoát của server sau SIGINT (139 là segfault), còn tiến trình mồ côi không.
6. Đo RTF bằng trung bình Δsim_time / Δreal_time trên cửa sổ ≥ 10 s từ `/stats` (bài học 12): một lần với hầm gốc có GUI ogre, chưa có lidar; một lần cho mỗi tổ hợp lidar.
7. Chốt D9 theo định nghĩa "chạy được" ở mục 3.

**Tiêu chí nghiệm thu:**

| Tiêu chí | Cách kiểm | Ngưỡng |
|---|---|---|
| Hầm đủ xe | `gz model --list \| grep -c car_` | 28 |
| Không lỗi | log server và GUI (`-v 3`) khi chạy hầm gốc | 0 `[Err]` |
| GUI dùng ogre | thư viện nạp trong tiến trình GUI; người phụ trách quan sát | có ogre, không có ogre2; không nháy hình |
| Engine của sensor | thư viện nạp trong tiến trình server; `glxinfo -B`, log Ogre | đúng engine và đúng GPU/CPU của tổ hợp đang thử |
| Lidar thử | bước 4, cả 4 tổ hợp | ghi kết quả cả 4; ít nhất một tổ hợp có sai số trung bình và RMS ≤ 3 cm ở cả hai tường |
| Tắt server | mã thoát sau SIGINT, `pgrep -af 'gz sim'` | ghi kết quả cả 4 tổ hợp |
| Hiệu năng nền | RTF trung bình ≥ 10 s, hầm gốc + GUI ogre, chưa có lidar | ≥ 0,9 |
| Hiệu năng có lidar | như trên, với từng tổ hợp | ghi số (ngưỡng ở Phase 2) |
| File gốc nguyên vẹn | mục 6 | đạt |
| Quyết định D9 | bảng mục 3 | đã chốt theo kết quả thử |

**Kết quả nghiệm thu:** `acceptance/phase0.md` với số đo thực tế, bảng kết quả 4 tổ hợp lidar, nội dung model lidar thử và lệnh đã chạy, ảnh GUI, bảng quyết định đã chốt.

**Rủi ro:**
- Theo project cũ, khả năng cao là ogre đo đúng khi render bằng CPU nhưng segfault khi tắt, tức không có tổ hợp ogre nào "chạy được" theo D9. Khi đó hỏi người phụ trách theo D9 trước khi đi tiếp.
- Cờ ghi đè engine không thắng file cấu hình của repo: dùng bản sao tạm ngoài repo (bước 3), không sửa file gốc.
- Render bằng CPU chậm, RTF có lidar thấp: thử giới hạn luồng llvmpipe (`LP_NUM_THREADS`) như project cũ, ghi số để cân nhắc ở Phase 2.

### Phase 1 — Workspace ROS 2 và launch mô phỏng

**Mục tiêu:** một lệnh mở hầm (server và GUI tách riêng) kèm bridge `/clock`, từ workspace `slam/`.

**Cách làm:**
- Workspace colcon ở `slam/`, build native.
- Launch đọc thẳng world và model của repo.
- Tham số launch:
  - engine của GUI và của sensor (mặc định ogre2); cách ghi đè theo kết quả Phase 0 (cờ, hoặc bản sao tạm sinh lúc chạy);
  - render server bằng CPU (mặc định tắt, bật trên máy phát triển);
  - `GZ_PARTITION`;
  - bật/tắt GUI.

**Triển khai:** package `m12_description` với `launch/garage.launch.py`; `slam/.gitignore` cho `build/ install/ log/` và `*.local.*`; hướng dẫn build ngắn.

Đã làm (28/11/2026):
- `slam/README.md` (build, mở hầm);
- `m12_description`: `launch/garage.launch.py`, `config/garage_bridge.yaml` (`/clock`), `scripts/gz_guard.py` (tắt sạch, bài học 14), hook đặt `M12_GARAGE_ROOT` lúc `source install/setup.bash`;
- tham số thêm: `run`, `verbose`, `world`, `gui_config`;
- `gz_partition` mặc định `m12_garage`, trùng image Docker gốc. Launch từ chối chạy nếu partition đã có `gz sim` khác.

**Tiêu chí nghiệm thu:**

| Tiêu chí | Cách kiểm | Ngưỡng |
|---|---|---|
| Build được | `colcon build --symlink-install` | không lỗi, không cảnh báo |
| Mở hầm bằng một lệnh | `ros2 launch m12_description garage.launch.py` với engine ogre | 28 xe, 0 `[Err]`, GUI ogre |
| Mặc định giữ ogre2 | chạy không truyền tham số engine | GUI và sensor dùng ogre2, render GPU |
| `/clock` | `ros2 topic hz /clock` | có dữ liệu liên tục |
| Tắt sạch | sau Ctrl-C, `pgrep -af 'gz sim'` | không còn server mồ côi |
| File gốc nguyên vẹn | mục 6 | đạt |

**Kết quả nghiệm thu:** `acceptance/phase1.md` với log các lệnh kiểm và ảnh GUI.

### Phase 2 — Robot mô phỏng và cảm biến

**Mục tiêu:** robot theo mục 4 có lidar, IMU, odom và cây TF chuẩn, lái tay được trong hầm.

**Cách làm:**
- **Mô hình:** URDF/xacro để robot_state_publisher và Nav2 dùng chung. Gắn plugin Gazebo:
  - `DiffDrive`: phát odom, nhận `/cmd_vel`, frame `wheel_odom → base_footprint` (D6);
  - `JointStatePublisher` có `<update_rate>`;
  - `OdometryPublisher`: phát vị trí thật ở khung world lên `/ground_truth/odom`, chỉ dùng để chấm điểm.
- **Thả robot:** `ros_gz_sim create` vào world `parking` đang chạy, không sửa `parking.sdf`. Cùng launch phát TF tĩnh `odom → wheel_odom` bằng vị trí thả; cả hai lấy từ một bộ tham số x, y, yaw nên không thể lệch nhau.
- **Cảm biến:** gpu_lidar render 2880 tia lên `/scan_full`, `scan_decimator.py` phát `/scan` 360 tia. IMU phát `/imu`. `gz_frame_id` trùng tên link trong URDF.
- **TF** theo REP-105: `odom → wheel_odom → base_footprint → base_link → lidar_link / imu_link`. `map → odom` do slam_toolbox phát từ Phase 3.
- **Điểm xuất phát:** vị trí "home" cố định, yaw = 0, ở vùng rẽ đông gần tủ robot. **Đã chốt (42,0; 3,0), yaw = 0.**

**Triển khai:** trong `m12_description`: `urdf/m12_robot.urdf.xacro`, `config/bridge.yaml`, `scripts/scan_decimator.py`, `launch/robot.launch.py` (robot_state_publisher + thả robot + TF tĩnh `odom → wheel_odom` + bridge), `rviz/robot.rviz`. Lái tay bằng `teleop_twist_keyboard`.

Đã làm (28/11/2026):
- `urdf/m12_robot.urdf.xacro` theo mục 4; collision bánh hình cầu (bài học 15);
- `config/robot_bridge.yaml` (tên khác `bridge.yaml` để phân biệt với `garage_bridge.yaml`);
- `scripts/scan_decimator.py`; `scripts/spawn_robot.py` (bài học 16);
- `launch/robot.launch.py` (tham số `x`, `y`, `yaw`, `gz_partition`, `rviz`; mọi tiến trình chạy lâu qua `gz_guard.py`);
- thêm `launch/sim.launch.py`: mở hầm và thả robot bằng một lệnh;
- `rviz/robot.rviz`; README có mục Robot.

**Tiêu chí nghiệm thu:**

| Tiêu chí | Cách kiểm | Ngưỡng |
|---|---|---|
| Thả robot | `gz model --list`, log | có robot, vẫn đủ 28 xe, 0 `[Err]` |
| Cây TF | `ros2 run tf2_tools view_frames` | đủ các nhánh, mỗi frame chỉ một cha và một nguồn phát |
| Khung `odom` trùng world | ngay sau khi thả, so TF `odom → base_footprint` với `/ground_truth/odom` | sai ≤ 0,01 m và ≤ 0,5° |
| Ground truth ở khung world | `/ground_truth/odom` khi robot đứng ở home | bằng toạ độ home ± 0,01 m |
| Tần số topic (giờ mô phỏng) | `ros2 topic hz` | `/scan` 10 Hz ±10%, `/odom` ≥ 20 Hz, `/imu` khoảng 100 Hz, `/joint_states` ≤ 50 Hz |
| Lidar đo đúng | đặt robot ở toạ độ biết trước, so khoảng cách tới tường/cột với hình học SDF | sai ≤ 3 cm |
| Lidar không chếch | so khoảng cách tới tường ở gần và ở xa 20 m | không thấy tia chạm sàn; sai số không tăng theo khoảng cách |
| Lidar thấy thân xe | xem scan trong rviz ở cạnh xe SUV và pickup | thấy hông xe, không chỉ 4 bánh |
| Odom | lái thẳng 5 m và quay 360°, so với ground truth | sai ≤ 2% quãng đường, ≤ 3° |
| Engine | thư viện nạp trong tiến trình server | đúng engine đã chốt ở D9; `/scan` hợp lệ với cả ogre và ogre2 (trong giới hạn D9) |
| Hiệu năng | RTF trung bình ≥ 10 s khi có robot và lidar | ≥ 0,8 khi không có GUI; ghi số khi có GUI |

**Kết quả nghiệm thu:** `acceptance/phase2.md` với `frames.pdf`, bảng tần số, bảng sai số lidar và odom, ảnh rviz cạnh xe SUV, log kiểm engine.

**Rủi ro:** bước mô phỏng 5 ms (mục 1) có thể làm bánh tự lựa (ma sát 0) rung hoặc trượt khác project cũ. Nếu odom không đạt thì chỉnh ma sát, khối lượng, quán tính trong URDF, không đổi world.

### Phase 3 — Chạy SLAM tạo bản đồ

**Mục tiêu:** quét toàn bộ hầm, có bản đồ nháp nhất quán từ nhiều lần ghi.

**Cách làm:**
- **Cấu hình:** slam_toolbox chế độ online async, `use_sim_time: true`, độ phân giải 0,05 m, bật loop closure, frame mặc định (`map`, `odom`, `base_footprint`). Lấy tham số đã chỉnh ở project cũ làm điểm xuất phát. Không cần đặt gốc bản đồ: `map` trùng world nhờ D6.
- **Lộ trình cố định:** home → lối đi L2 → vùng rẽ tây → lối đi L1 → vùng rẽ đông → về home. Đi 2 vòng khép kín, tốc độ ≤ 0,5 m/s, quay ≤ 0,5 rad/s, có ghé lối vào và các ô gạch chéo. Lái bằng `drive_route.py` theo `config/route.yaml` (D10).
- **Ghi rosbag:** ít nhất 3 bag ghi độc lập (`/scan /odom /tf /tf_static /clock /imu /ground_truth/odom`), theo bài học 8 và 9. Chỉnh tham số bằng cách phát lại bag, không phải lái lại.

**Triển khai:** package `m12_slam` gồm:
- cấu hình: `config/slam_mapping.yaml`, `config/bag_qos.yaml`, `config/route.yaml`;
- launch: `launch/mapping.launch.py`, `launch/mapping_from_bag.launch.py`, `launch/record_route.launch.py`;
- script: `scripts/drive_route.py`, `scripts/trajectory_logger.py`, `scripts/save_map.sh`;
- `rviz/slam.rviz`.

Đã làm (28/11/2026):
- package `m12_slam` đủ các file trên, thêm `launch/slam_toolbox.launch.py` (node slam_toolbox lifecycle, dùng chung cho hai launch mapping);
- `mapping.launch.py`: một lệnh mở hầm, thả robot, slam_toolbox async, rviz; `route:=` để tự lái;
- `record_route.launch.py` ghi bag không chạy SLAM; `mapping_from_bag.launch.py` chạy slam_toolbox `sync` trên bag (xử lý đủ mọi scan, lặp lại được);
- lộ trình `survey` 427 m (vòng 1 ghé 14 ô gạch chéo và lối vào), `loop` 127 m để thử nhanh; đã kiểm khoảng hở với hộp va chạm trong SDF;
- `slam_mapping.yaml`: tham số project B1, `base_frame: base_footprint`, `fine_search_angle_offset` 0,2° → 0,05° (bài học 19);
- ghi yaml bản đồ trừ nửa ô vào `origin` (bài học 24);
- 3 bag `survey_1..3` (`slam/bags/`, ngoài git), bản đồ nháp, posegraph, quỹ đạo ở `slam/results/survey_<k>_sync/`.
- `slam/.gitignore` thêm `results/`; README có mục SLAM.
- `m12_description`: `garage.launch.py`, `robot.launch.py` chỉ phát `Shutdown` khi hệ chưa tắt (bài học 20); hành vi khác giữ nguyên.

**Tiêu chí nghiệm thu:**

| Tiêu chí | Cách kiểm | Ngưỡng |
|---|---|---|
| Khung `map` trùng world | TF `map → base_footprint` ở scan đầu tiên, so với ground truth | sai ≤ 0,02 m và ≤ 0,5° |
| Chạy trọn lộ trình | log slam_toolbox, rviz | không mất TF, không bỏ scan kéo dài |
| Khép vòng | log loop closure | ít nhất 1 lần mỗi vòng |
| Không có "bóng ma" | xem bản đồ | không có tường hay cột bị nhân đôi, lệch |
| Phủ kín | tỉ lệ ô chưa biết trong lối đi, vùng rẽ, lối vào | ≤ 2% |
| Ổn định giữa các bag | so vị trí cột trên bản đồ của 3 bag | lệch ≤ 5 cm |
| Hiệu năng | RTF khi ghi bag | ≥ 0,5 |

**Kết quả nghiệm thu:** `acceptance/phase3.md` với bản đồ nháp và posegraph của từng bag, log loop closure, ảnh bản đồ, chỗ lưu rosbag.

**Rủi ro:** lối đi dài 33,6 m, cột lặp đều mỗi 8,25 m nên dễ khép vòng sai; xe đỗ không đều giúp phá đối xứng. Nếu gặp: siết ngưỡng loop closure, đi chậm hơn.

### Phase 4 — Đánh giá định lượng và chốt bản đồ

**Mục tiêu:** có bản đồ cuối cùng kèm số đo chất lượng, đúng khung toạ độ D6.

**Chuyển từ Phase 3** (người phụ trách chốt 29/11/2026: cải thiện trong Phase 4, không mở lại Phase 3):
- Vấn đề: vòng 1 trôi tới 13,7 cm (yaw 0,1–0,25°) rồi mới khép vòng lần đầu ở t ≈ 900 s (sau khoảng 300 m); bag 1, 3 còn lệch khoảng −3 cm sau khép vòng; chênh cột giữa các bag 5,5 cm ở 2/22 trục. Quỹ đạo cả 3 bag lệch −1 tới −4 cm theo x (có hệ thống, chưa rõ nguyên nhân). Odom mô phỏng khớp ground truth tới 1 mm, nên sai số là của khớp scan.
- Giả thuyết: các lần vào ô gạch chéo hẹp và quay đầu 180° làm trôi. Bag thử chỉ có vòng trơn (`loop`, khép vòng sau khoảng 280 s) có max 4,2 cm; vòng 1 của `survey` (14 lần ghé ô) trôi tới 13,7 cm.
- Thứ tự làm:
  1. Dựng công cụ đo trước: bản đồ chuẩn từ SDF, `evaluate.py`, đo cột từ điểm scan thô theo tư thế posegraph (không đo trên lưới 5 cm, vì ngưỡng 5 cm chỉ bằng một ô). Script đo của Phase 3 ở `slam/results/phase3_tools/` (ngoài git) làm điểm xuất phát.
  2. Chỉnh tham số khớp scan trên 3 bag sẵn có (3 bag song song, mỗi bag một `ROS_DOMAIN_ID`): `angle_variance_penalty`, `distance_variance_penalty`, `correlation_search_space_smear_deviation`, `loop_search_maximum_distance`, `loop_match_minimum_response_fine`. Odom mô phỏng lý tưởng: không tin odom tới mức không dùng được trên robot thật; ghi rõ tham số nào chỉ hợp với mô phỏng.
  3. Nếu chưa đủ: đổi lộ trình `survey` thành vòng trơn trước (khép vòng sớm) → vòng ghé 14 ô → vòng trơn; ghi lại 3 bag. Ghi trong biên bản Phase 4, thêm dòng đính chính vào `acceptance/phase3.md`, không nghiệm thu lại Phase 3.
  4. Tìm nguyên nhân lệch −x có hệ thống (ví dụ vị trí lidar URDF so với sensor Gazebo).
  5. Chọn và chốt bản đồ bàn giao.
- Không giảm độ phân giải xuống 0,025 m (bản đồ to gấp 4, Nav2 thường dùng 0,05 m, không giảm trôi).

Đã làm (29/11/2026):

- **Bước 1, công cụ.**
  - `scripts/b2_geometry.py`: cắt mọi visual của SDF, kể cả mesh `.obj`/`.dae`, ở 0,60 m.
  - `gt_map_from_sdf.py`, `evaluate.py`, `export_map.py`.
  - `src/posegraph_dump.cpp` (C++): đọc posegraph, xuất tư thế đã tối ưu và scan thô của mọi đỉnh, cùng cạnh đồ thị.
  - Cột và tường được đo trên điểm scan thô chiếu theo tư thế posegraph. Đếm khép vòng từ cạnh posegraph.
  - Tự kiểm: chiếu bằng ground truth thì cột và tường lệch 0,00 cm.
- **Bước 2, chỉnh tham số.** Thử 7 bộ × 3 bag. Chỉ đổi `correlation_search_space_smear_deviation` 0,1 → 0,02 (bài học 25). Các tham số khác giữ nguyên, lý do ở `acceptance/phase4.md` mục 3.3.
- **Bước 3, lộ trình.** Không cần đổi: trôi vòng 1 đã ≤ 4,6 cm. Không ghi lại bag.
- **Bước 4, nguyên nhân lệch −x.** Không do lidar: hiệu chỉnh bằng ground truth cho lệch < 0,1 mm, 0,0003°, 0 ms. Đó là thành phần của phép xoay bản đồ quanh home do khớp scan; xoay còn ≤ 0,05° sau khi chỉnh.
- **Bước 5, chốt bản đồ.** Chạy rate 1 trên 3 bag, cả 3 đạt mọi tiêu chí. `export_map.py` chọn `survey_3`:
  - ATE 1,1 cm;
  - cột trung bình 0,8 cm, lớn nhất 1,9 cm;
  - chênh cột giữa 3 bag ≤ 2,3 cm.

  Ghi `maps/b2_garage.*` và `maps/b2_structure.*`, báo cáo `docs/REPORT.md`.

**Cách làm:**
- **Bản đồ chuẩn:** script dựng lát cắt mọi vật cản ở độ cao lidar (0,60 m) từ `models/` và `worlds/parking.sdf`: tường, cột, tủ robot, xe (theo mesh). So với bản đồ SLAM.
- **Khung `map`:** đã trùng world từ lúc quét (D6), không dịch `origin`. Chỉ kiểm bằng vị trí cột và khung toạ độ.
- **Chỉ số** theo `evaluate.py` của project cũ, thêm vị trí cột và kích thước hầm.
- **Vị trí cột:** 5 cột giữa (y = 17,8) đo tâm. 10 cột sát tường chỉ lộ ra 0,6 × 0,3 m, nên đo tâm theo x và mặt trước theo y (y = 0,3 hoặc y = 34,3).
- **Chọn bản bàn giao:** lấy bản đồ tốt nhất trong các bag, báo cáo đủ mọi bag.
- **Bản đồ chỉ có kết cấu** (D5): `gt_map_from_sdf.py` xuất thêm một bản bỏ xe, cùng độ phân giải và khung toạ độ.

**Triển khai:**
- script: `scripts/gt_map_from_sdf.py`, `scripts/evaluate.py`, `scripts/export_map.py` (chọn bản tốt nhất, kiểm chỉ số, ghi yaml có `free_thresh: 0.196`, chép posegraph);
- bản đồ: `slam/maps/b2_garage.{pgm,yaml,posegraph,data}` (bản SLAM, bàn giao chính), `slam/maps/b2_structure.{pgm,yaml}` (chỉ kết cấu, sinh từ SDF);
- báo cáo: `slam/docs/REPORT.md`.

**Tiêu chí nghiệm thu:**

| Tiêu chí | Cách kiểm | Ngưỡng |
|---|---|---|
| Chỉ số 1: ATE | RMSE vị trí so với ground truth | ≤ 0,10 m |
| Chỉ số 2: sai số lớn nhất | max vị trí | ≤ 0,25 m |
| Chỉ số 3: sai số hướng | RMSE yaw | ≤ 2° |
| Chỉ số 4: độ chính xác bản đồ | tỉ lệ ô vật cản cách vật cản thật ≤ 0,10 m | ≥ 90% |
| Chỉ số 5: liên thông | nở vật cản 0,4 m, còn đường qua ô trống từ home tới mọi lối đi và ô gạch chéo | có |
| Vị trí 15 cột | so bản đồ SLAM với SDF, cách đo ở trên | trung bình ≤ 0,05 m, lớn nhất ≤ 0,10 m |
| Kích thước hầm | khoảng cách giữa hai tường đối diện | 45,6 × 34,6 m, sai ≤ 0,10 m mỗi chiều |
| Khung toạ độ | đọc toạ độ cột B2-B3 trên bản đồ | (22,8; 17,8) ± 0,10 m |
| Xe | đối chiếu 28 vị trí xe | đều có vật cản đúng ô, thấy thân xe |
| Dùng được với Nav2 | `nav2_map_server` nạp file yaml | nạp không lỗi, `free_thresh: 0.196`, hiển thị đúng |
| Bản kết cấu | `nav2_map_server` nạp `b2_structure.yaml`, chồng lên bản SLAM | nạp không lỗi; tường và cột trùng bản SLAM |

**Kết quả nghiệm thu:** `acceptance/phase4.md` và `REPORT.md` với bảng chỉ số của từng bag, hình chồng bản đồ SLAM lên bản đồ chuẩn.

### Phase 5 — Kiểm bản đồ định vị được

**Mục tiêu:** chứng minh bản đồ đủ tốt để định vị lại, để người làm Nav yên tâm dùng.

**Cách làm:**
- slam_toolbox chế độ localization, nạp posegraph của bản đồ bàn giao (D7). Vị trí ban đầu đặt qua `/initialpose`, toạ độ world.
- Quỹ đạo định vị so trực tiếp với ground truth ở khung world, không căn chỉnh thêm. Cách so này kiểm luôn D6 cho posegraph.
- **Bám vị trí:** chạy trên các bag của Phase 3, khởi tạo đúng vị trí.
- **Hội tụ:** 3 điểm thử (home, giữa lối đi L1, giữa lối đi L2) × 4 hướng lệch (±0,3–0,4 m, ±15°).
- **Xe thay đổi** (D5): gỡ và thêm khoảng 1/3 số xe lúc chạy bằng service `/world/parking/remove` và `/create` (không sửa file), ghi bag mới, định vị trên bản đồ cũ.
- Không làm Nav2 (planner, controller, costmap, AMCL).

**Triển khai:** `launch/localization.launch.py`, `launch/localization_bag.launch.py`, `config/slam_localization.yaml`, mở rộng `evaluate.py`.

Đã làm (29/11/2026):

- **File.**
  - `config/slam_localization.yaml`: chỉ phần khác mapping, nạp sau `slam_mapping.yaml`;
  - `launch/localization.launch.py`, `launch/localization_bag.launch.py`; `slam_toolbox.launch.py` thêm `slam_mode:=localization`;
  - `scripts/initial_pose.py`, `scripts/change_cars.py`, `config/car_changes.yaml`;
  - `record_route.launch.py` thêm `car_changes:=`; `trajectory_logger.py` ghi thêm `/pose`; `evaluate.py` thêm `--loc`, `--converge`;
  - `rviz/localization.rviz`.
- **Cách thử hội tụ.** Phát bag từ 10 s trước điểm thử với vị trí đúng, tới điểm thử thì phát `/initialpose` lệch. Đặt vị trí ban đầu sau `--start-offset` thì độ lệch thật không xác định được (bài học 34).
- **Chỉnh tham số.** Y hệt mapping chỉ 2/12. Chốt 4 thay đổi, đạt 12/12 (bài học 31):
  - `loop_match_minimum_chain_size` 3;
  - `scan_buffer_size` 3;
  - `correlation_search_space_dimension` 1,0;
  - `coarse_angle_resolution` 1°.

  Không bật `check_min_dist_and_heading_precisely`, vì bật thì vị trí nhảy về (0; 0) (bài học 33).
- **Kết quả.**
  - Bám vị trí 3 bag: ATE 1,2–1,3 cm, max ≤ 9,0 cm, yaw ≤ 0,03°.
  - Hội tụ: `survey_1` 12/12, `survey_2` 12/12.
  - Xe thay đổi (10/28 vị trí, bag `survey_cars`): bám vị trí đạt (ATE 1,56 cm, max 16,7 cm), hội tụ 11/12. Lần trượt ở giữa L2, trong vùng đổi xe, hội tụ sau 7,85 m; đã ghi vùng và nguyên nhân.
  - Chạy trực tiếp: đạt, Ctrl-C tắt sạch.
  - Số liệu: `acceptance/phase5.md`, `REPORT.md` mục 6.

**Tiêu chí nghiệm thu:**

| Tiêu chí | Cách kiểm | Ngưỡng |
|---|---|---|
| Bám vị trí | chỉ số 1–3 trên các bag | ATE ≤ 0,10 m, max ≤ 0,25 m, yaw ≤ 2° |
| Hội tụ | quãng đường đi tới khi sai số giữ ≤ 0,10 m | ≤ 5 m ở 12/12 lần thử |
| Sau hội tụ | sai số so với ground truth | ≤ 0,10 m và ≤ 2° |
| Xe thay đổi | chỉ số 1–3 và hội tụ trên bag mới | đạt như trên; nếu không đạt thì ghi rõ vùng và nguyên nhân |

**Kết quả nghiệm thu:** `acceptance/phase5.md` với bảng kết quả từng bag và từng lần thử; bổ sung vào `REPORT.md`.

### Phase 6 — Đóng gói và bàn giao

**Mục tiêu:** người làm Nav tự chạy được mà không phải hỏi lại.

**Cách làm:**
- Viết tài liệu bàn giao, mỗi việc chạy bằng một lệnh.
- Viết script tự kiểm (smoke test).
- Chạy thử từ bản clone sạch theo đúng tài liệu, trong môi trường sạch (`env -i`), với cả ogre và ogre2.
- Xem lại D1: nếu cần Docker thì thêm image riêng cho SLAM, không sửa Dockerfile/compose gốc. Đối chiếu phiên bản Gazebo: máy phát triển dùng gz-sim bản vendor của ROS, image gốc dùng gói `gz-harmonic` của OSRF.
- Xác nhận D8 với người làm Nav.

**Triển khai:** `slam/docs/HANDOVER.md`, `slam/README.md` (cài gói apt, build, chạy), `scripts/smoke_test.sh` (kiểm topic, tần số, TF, bản đồ nạp được).

Đã làm (29/11/2026):

- **D1, D8.** Người phụ trách chọn làm Docker (D1). D8 giữ `Twist`, chờ người làm Nav xác nhận.
- **Tài liệu.** `docs/HANDOVER.md` (đủ hạng mục mục 8, kèm điểm nối Nav2 và sự cố thường gặp); `README.md` thêm lệnh apt đầy đủ, mục phát bản đồ, smoke test, Docker.
- **Smoke test.** `m12_slam/scripts/smoke_test.py` (Python thay vì `.sh`: cần rclpy để đọc topic, TF). Kiểm bản đồ qua `nav2_map_server`; chạy `localization.launch.py` trong partition và domain riêng; engine đã nạp, 28 xe, tần số, cây TF, định vị, lidar đo tường, lái 1,5 m, tắt sạch, log.
- **Lệnh mới:** `m12_slam/launch/map_server.launch.py` (phát bản đồ yaml bằng một lệnh, mục 8 "nạp bản đồ có sẵn").
- **Docker:** `slam/docker/Dockerfile`, `entrypoint.sh`, `compose.yaml`, `run.sh`. Đã cài `docker.io`, `docker-compose-v2` (gói Ubuntu) trên máy phát triển.
- **Sửa:** `gz_guard.py` thêm `--tolerate-abort-on-stop`, `slam_toolbox.launch.py` dùng nó (bài học 37). Docstring `initial_pose.py` sửa cửa sổ khớp ±0,25 → ±0,5 m.
- **Thử:** bản clone sạch (`git clone` + đúng những file sẽ commit) trong `env -i`, native và Docker, sensor ogre và ogre2, có và không GUI. Kết quả `acceptance/phase6.md`.

**Tiêu chí nghiệm thu:**

| Tiêu chí | Cách kiểm | Ngưỡng |
|---|---|---|
| Chạy từ đầu | clone sạch, làm theo `HANDOVER.md` | thấy robot, bản đồ, TF trong rviz mà không phải hỏi |
| Smoke test | chạy `smoke_test.sh` | pass với ogre và ogre2 (trong giới hạn D9) |
| Môi trường gốc nguyên vẹn | `git diff` trên `models/ worlds/ config/ Dockerfile docker-compose.yml .env.example save_world.sh` | rỗng, hoặc chỉ những thay đổi đã được duyệt |
| Tài liệu đủ | rà theo mục 8 | đủ mọi hạng mục |

**Kết quả nghiệm thu:** `acceptance/phase6.md` với checklist bàn giao có xác nhận của người phụ trách SLAM và người làm Nav.

## 8. Đầu ra bàn giao cho Navigation

| Hạng mục | Nội dung | Vị trí |
|---|---|---|
| Bản đồ | `b2_garage.pgm/.yaml` (0,05 m/ô, chuẩn map_server của Nav2, khung `map` trùng world Gazebo); `.posegraph/.data` của slam_toolbox, cùng khung world; `b2_structure.pgm/.yaml` chỉ có kết cấu, sinh từ SDF, để tham khảo | `slam/maps/` |
| Robot | URDF/xacro, launch thả robot và bridge. Thông số ở mục 4: footprint, bánh, giới hạn tốc độ, vị trí/độ cao/tầm lidar, toạ độ home | `slam/src/m12_description/`, `HANDOVER.md` |
| Frame/TF | `map → odom`: slam_toolbox (chế độ mapping khi quét, localization khi chạy Nav: `localization.launch.py`, đặt lại vị trí bằng `/initialpose`); nếu Nav dùng AMCL thì AMCL phát cạnh này, giữ tên frame mặc định. `odom → wheel_odom`: TF tĩnh bằng vị trí thả robot. `wheel_odom → base_footprint`: DiffDrive. `base_footprint → base_link → lidar_link, imu_link`: robot_state_publisher. Khung `map` trùng world Gazebo (D6) | `HANDOVER.md` |
| Topic | `/scan` (LaserScan, 10 Hz, 360 tia), `/scan_full` (2880 tia, nguồn của `/scan`), `/odom` (frame `wheel_odom`), `/imu`, `/tf`, `/tf_static`, `/joint_states`, `/robot_description`, `/clock`, `/map`; `/cmd_vel` là lệnh vào robot (kiểu theo D8); `/ground_truth/odom` chỉ có trong mô phỏng, chỉ để chấm điểm | `HANDOVER.md` |
| Cách chạy | Mỗi việc một lệnh: mở hầm; thả robot và bridge; quét SLAM; nạp bản đồ có sẵn; định vị | `HANDOVER.md` |
| Môi trường | Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic, danh sách gói apt, cách build workspace `slam/`; cách chạy trên máy ảo (render CPU cho server, `DISPLAY`); image Docker `m12-slam:jazzy` (D1) | `slam/README.md`, `HANDOVER.md` mục 2, `slam/docker/` |
| Chất lượng | Chỉ số 1–5, vị trí cột, kích thước hầm, kết quả định vị | `slam/docs/REPORT.md` |
| Dữ liệu | rosbag các lần quét | ngoài git, ghi chỗ lưu trong `HANDOVER.md` |
| Giới hạn đã biết | Nêm khoảng 1,5 m trước khe lối vào và bản thân khe là ô chưa biết (tia ra sân không tường trả `inf`, bài học 22); `/map` trực tiếp của slam_toolbox lệch nửa ô, file yaml đã sửa (bài học 24); Mọi node phải đặt `use_sim_time:=true`; lidar 2D chỉ thấy vật ở độ cao 0,60 m; xe trong bản đồ là trạng thái lúc quét; không dùng ground truth cho Nav; gốc `odom` trùng world lúc thả robot rồi trôi theo odometry, chỉ `map` là khung đáng tin để lấy toạ độ; cách chuyển ogre/ogre2; bài học 1 về GPU ảo; odom và IMU mô phỏng lý tưởng, hiệp phương sai trong `/odom`, `/imu` bằng 0; tham số khớp scan (smear 0,02 m) chọn theo nhiễu lidar mô phỏng, robot thật phải chỉnh lại (bài học 25); trong thân xe SUV có ô trống lẻ (bài học 28); định vị slam_toolbox chỉ cập nhật mỗi ~0,9 m, không cập nhật khi quay tại chỗ (bài học 32); không bật `check_min_dist_and_heading_precisely` (nhảy về (0; 0), bài học 33); `/initialpose` bỏ qua hiệp phương sai và `frame_id`, cửa sổ khớp đầu ±0,5 m, ±20°; đặt lại vị trí ngay trong vùng xe đổi nhiều có thể giữ lệch ~20 cm vài mét (Phase 5 mục 3.5); tham số localization chọn trên mô phỏng | `HANDOVER.md` |

## 9. Lịch sử thay đổi

- **28/11/2026 — chốt roadmap trước Phase 0.** Rà soát với repo và máy phát triển, sửa:
  - Phase 0: kiểm engine của cả GUI lẫn sensor (theo CLAUDE.md), có phương án dự phòng nếu cờ ghi đè không tác dụng; thêm tổ hợp ogre2 + GPU; định nghĩa lidar thử và cách tính sai số; đo RTF trung bình ≥ 10 s; đặt `DISPLAY`/`XAUTHORITY`; cài `mesa-utils`.
  - D6: đổi cách làm để cả posegraph cũng ở khung world (bài học 13), thêm frame `wheel_odom`; bỏ bước dịch `origin` ở Phase 4; thêm tiêu chí kiểm khung ở Phase 2, 3, 5.
  - Chốt D4, D6, D7; tạm chốt D8; định nghĩa "chạy được" cho D9.
  - Mục 1: ghi bước mô phỏng 5 ms, cột sát tường, lối vào, phiên bản Gazebo, giới hạn của `/proc/maps` trên Mesa 25. Phase 4: cách đo cột sát tường.
  - Tiêu chí "File gốc nguyên vẹn" chuyển về mục 6, tính cả `CLAUDE.md` chưa commit.
- **28/11/2026 — làm Phase 0.** Chốt D9 (sensor ogre2 + render CPU, GUI ogre + GPU). Mục 1: cờ ghi đè engine thắng file cấu hình; đã cài `mesa-utils`. Bài học 1: ogre2 + GPU ảo cho 2/3 scan `inf` (không phải mọi scan); GUI ogre cũng segfault khi tắt. Hệ quả cho Phase 1: launch không coi mã thoát 139 của GUI ogre là lỗi, tiêu chí "Tắt sạch" kiểm bằng `pgrep`.
- **28/11/2026 — làm Phase 1.** Thêm workspace `slam/` và package `m12_description` (mục "Đã làm" của Phase 1). Thêm bài học 14 (treo khi tắt, `gz_guard.py`). Phase 2: bridge của robot chạy qua `gz_guard.py`. Ghi nhận: GUI ogre2 trên GPU ảo chụp ra ảnh xám.
- **28/11/2026 — làm Phase 2.** Thêm robot `m12_robot`, `robot.launch.py`, `sim.launch.py`, `spawn_robot.py` (mục "Đã làm" của Phase 2). Chốt home (42,0; 3,0; 0). Thêm bài học 15–18; sửa bài học 14 (`pgrep -x gz` không khớp `gz sim`). Mục 8: thêm `/scan_full`, giới hạn odom/IMU lý tưởng.
- **29/11/2026 — làm Phase 3.** Thêm package `m12_slam` (mục "Đã làm" của Phase 3), sửa tắt máy trong `m12_description` (bài học 20). Thêm bài học 19–24. Ghi 3 bag, lập bản đồ nháp; kết quả và tồn đọng ở `acceptance/phase3.md`.
- **29/11/2026 — làm Phase 4.** Phase 4 làm theo thứ tự đã ghi trong mục "Chuyển từ Phase 3" (mục "Đã làm" của Phase 4). Thêm bài học 25–29. Mục 8: thêm giới hạn về tham số khớp scan và ô trống trong thân xe. Người phụ trách nghiệm thu cùng ngày; posegraph trong `slam/maps/` để ở diện được commit (phương án A), chưa commit.
- **29/11/2026 — làm Phase 5.** Phase 5 làm theo mục "Cách làm"; chi tiết ở mục "Đã làm" của Phase 5. Thêm bài học 30–35. Mục 8: thêm cách đặt lại vị trí và giới hạn của định vị. Người phụ trách nghiệm thu cùng ngày: đồng ý cấu hình localization (bộ v7d); xe thay đổi hội tụ 11/12 theo phương án A (chấp nhận, ghi vào giới hạn bàn giao).
- **29/11/2026 — làm Phase 6.** Chốt D1 (native và Docker), D8 chờ người làm Nav. Thêm `HANDOVER.md`, `smoke_test.py`, `map_server.launch.py`, `slam/docker/`; `gz_guard.py` thêm `--tolerate-abort-on-stop`. Thêm bài học 36–38. Chi tiết ở mục "Đã làm" của Phase 6 và `acceptance/phase6.md`. Người phụ trách nghiệm thu cùng ngày. Còn chờ người làm Nav chạy theo `HANDOVER.md`, xác nhận D8 và ký mục 6 của `acceptance/phase6.md`.
