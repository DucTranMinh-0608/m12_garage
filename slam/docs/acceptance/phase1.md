# Biên bản nghiệm thu Phase 1 — Workspace ROS 2 và launch mô phỏng

Ngày chạy: 28/11/2026. Máy: máy phát triển (VMware, GPU ảo SVGA3D, Mesa 25.2.8, 4 nhân, 5,7 GB RAM, Ubuntu 24.04.5, ROS 2 Jazzy, gz-sim 8.15.0 bản vendor của ROS).

Trạng thái: **đã nghiệm thu** (28/11/2026). Mọi tiêu chí đạt; kiểm trên desktop cùng người phụ trách (mục 5) đạt.

## 1. Đã làm

| File | Nội dung |
|---|---|
| `slam/.gitignore` | bỏ qua `build/ install/ log/`, `*.local.*`, rosbag |
| `slam/README.md` | hướng dẫn build và mở hầm (bản ngắn, Phase 6 bổ sung) |
| `slam/src/m12_description/package.xml`, `CMakeLists.txt` | package ament_cmake. Lúc build ghi đường dẫn gốc repo vào hook môi trường, kiểm có `worlds/parking.sdf`, `config/gui.config`, `models/` |
| `.../hooks/m12_description.dsv.in` | `source install/setup.bash` đặt `M12_GARAGE_ROOT` = gốc repo |
| `.../launch/garage.launch.py` | mở server và GUI `gz sim` thành hai tiến trình riêng, kèm bridge `/clock` |
| `.../config/garage_bridge.yaml` | bridge `/clock` (gz → ROS, `rosgraph_msgs/msg/Clock`) |
| `.../scripts/gz_guard.py` | bọc từng tiến trình con để tắt sạch (mục 3) |

Tham số của launch, theo roadmap:

| Tham số | Mặc định | Ghi chú |
|---|---|---|
| `gui` | `true` | |
| `gui_engine`, `sensor_engine` | `ogre2` | đổi bằng cờ `--render-engine-gui/-server` lúc chạy (Phase 0 đã kiểm: cờ thắng file); không chép, không sửa file của repo |
| `server_cpu_render` | `false` | `LIBGL_ALWAYS_SOFTWARE=1` chỉ cho tiến trình server |
| `gz_partition` | biến `GZ_PARTITION`, không có thì `m12_garage` | trùng partition của image Docker gốc. Launch từ chối chạy nếu partition đã có `gz sim` khác (bài học 4) |
| `run`, `verbose`, `world`, `gui_config` | `true`, `3`, file của repo | thêm cho tiện |

Mọi thứ dành riêng cho máy phát triển (`DISPLAY`, `XAUTHORITY`, engine ogre, render CPU) được truyền lúc chạy. Không có file cục bộ nào trong repo.

## 2. Bảng tiêu chí

Lệnh nghiệm thu trên máy phát triển (D9): `ros2 launch m12_description garage.launch.py gui_engine:=ogre server_cpu_render:=true`, gọi tắt là **cấu hình dev**.

| Tiêu chí | Cách kiểm | Ngưỡng | Số đo thực tế | Kết quả |
|---|---|---|---|---|
| Build được | `colcon build --symlink-install` | không lỗi, không cảnh báo | mã 0; 0 dòng `warn`/`error` trong log build. Build sạch lại vào thư mục trống: `--symlink-install` và chép file thường đều mã 0, 0 cảnh báo; bản chép file chạy được | Đạt |
| Mở hầm bằng một lệnh | cấu hình dev | 28 xe, 0 `[Err]`, GUI ogre | 28 xe, server sẵn sàng sau ≈ 4 s; 0 `[Err]` (41 `[Wrn]`: 40 `OBJLoader` báo mesh xe có cả `d` và `Tr`, 1 cảnh báo QML, giống Phase 0); GUI chỉ nạp `libgz-rendering8-ogre.so`, render SVGA3D (GPU); server nạp `libgz-rendering8-ogre2.so`, có `LIBGL_ALWAYS_SOFTWARE=1`, `ogre2.log` báo `llvmpipe` | Đạt |
| Mặc định giữ ogre2 | chạy không truyền tham số engine | GUI và sensor dùng ogre2, render GPU | GUI và server đều chỉ nạp `libgz-rendering8-ogre2.so`; không tiến trình nào có `LIBGL_ALWAYS_SOFTWARE`; `ogre2.log` báo SVGA3D | Đạt |
| `/clock` | `ros2 topic hz /clock` | có dữ liệu liên tục | cấu hình dev: 200,0 Hz (`ros2 topic hz`: 200,003, cửa sổ 1605 mẫu); khoảng trống lớn nhất 10 ms; Δsim/Δreal 1,000; không lùi giờ. Mặc định: 199,7 Hz, khoảng trống lớn nhất 30 ms | Đạt |
| Tắt sạch | sau Ctrl-C, `pgrep` | không còn server mồ côi | 0 tiến trình mồ côi ở mọi lượt chạy bằng bản cuối (mục 3): `ros2 launch` thoát mã 0 trong 0,3–1,5 s, 0 `[ERROR]` | Đạt |
| File gốc nguyên vẹn | mục 6 roadmap | đạt | `git diff --stat` rỗng; chưa track chỉ có `CLAUDE.md`, `slam/` | Đạt |

Số đo thêm (không phải tiêu chí Phase 1):

| Mục | Cấu hình dev | Mặc định (ogre2, GPU) |
|---|---|---|
| RTF trung bình (12 s, `/stats`) | 1,000 | 1,000 |
| Lidar thử của Phase 0 (42,6; 9,0; 0,60), 10 scan | đúng 10/10 scan. Tường đông TB −0,06 cm, RMS 0,99 cm; tường nam TB +0,02 cm, RMS 1,01 cm | 6/10 scan toàn `inf` (mẫu `477, 2880, 2880, …`), đúng như tổ hợp 1 của Phase 0: giới hạn GPU ảo đã biết (D9), không phải lỗi của launch |
| Ảnh GUI | `img/phase1_gui_ogre_dev.png`: đủ hầm và xe | `img/phase1_gui_ogre2_default.png`: toàn màu xám. GUI ogre2 trên GPU ảo hiển thị lỗi, khớp chuyện nháy hình người phụ trách đã báo. Không ảnh hưởng tiêu chí (kiểm engine bằng thư viện đã nạp) |

## 3. Tắt sạch: sự cố gặp trong phase và cách xử lý

Bản launch đầu tiên chạy thẳng `gz sim` bằng `ExecuteProcess` và bridge bằng `launch_ros` `Node`. Kiểm lặp nhiều lần thì thấy:

1. **Thỉnh thoảng treo khi tắt** (1/12 lượt). GUI ogre segfault như mọi lần, in backtrace, rồi treo luôn trong trình xử lý crash. Cùng lúc `parameter_bridge` nhận SIGINT nhưng không thoát; 5 s sau launch gửi SIGTERM thì nó segfault (mã −11). Hai tiến trình này đều là client gz-transport của server vừa tắt, nên nhiều khả năng do thư viện. Không để lại mồ côi (launch leo thang tới SIGKILL), nhưng tắt mất ≈ 9 s và log có 3 `[ERROR]`.
2. **`ros2 launch` bị SIGKILL** thì `gz sim` thành mồ côi (bài học 4).

Cách xử lý: `scripts/gz_guard.py` bọc server, GUI và bridge.

- Tiến trình con chạy ở process group riêng. Guard chuyển tiếp đúng một tín hiệu tắt; quá 4 s chưa thoát thì SIGKILL. Mốc 4 s nhỏ hơn 5 s launch chờ trước khi leo thang, nên launch không phải leo thang và không in `[ERROR]`.
- `PR_SET_PDEATHSIG`: launch chết thì guard tự tắt tiến trình con; guard chết thì kernel giết tiến trình con.
- Engine ogre: GUI bị SIGKILL ngay khi tắt. Teardown của ogre luôn segfault (Phase 0) và đôi khi treo; GUI không giữ trạng thái gì. Server ogre segfault khi tắt thì in một dòng `[WARN]` và tính là thoát bình thường, đúng yêu cầu Phase 0 ("không coi mã thoát 139 của ogre là lỗi").
- Một lỗi của chính guard, đã sửa: khi chạy không có terminal, launch gửi thêm SIGINT thứ hai đúng lúc Python của guard đang thoát, guard chết với mã −2 (2/6 lượt). Sửa bằng cách bỏ qua tín hiệu rồi `os._exit` sau khi tiến trình con đã thoát.

Kết quả với bản cuối. Ctrl-C được giả lập bằng `kill -INT -- -<pgid>` (SIGINT tới cả process group, giống terminal làm):

| Lượt | Cấu hình | Lần | `ros2 launch` thoát | Thời gian tắt | `[ERROR]` | Mồ côi |
|---|---|---|---|---|---|---|
| A | dev, có lidar thử, đo `/clock` | 1 | mã 0 | 0,4 s | 0 | 0 |
| B | mặc định (ogre2, GPU), có lidar thử | 1 | mã 0 | 1,0 s | 0 | 0 |
| dev2 | dev, lidar thử, `ros2 topic hz /clock` chạy suốt lúc tắt | 8 | mã 0 cả 8 | 0,4–0,6 s | 0 | 0 |
| nogui | `gui:=false server_cpu_render:=true`, lidar thử, `hz` | 3 | mã 0 cả 3 | 0,3 s | 0 | 0 |
| sensogre | GUI ogre + sensor ogre + CPU, lidar thử | 3 | mã 0 cả 3 | 1,4–1,5 s (server segfault khi tắt, guard ghi `[WARN]`) | 0 | 0 |
| E | dev, `kill -9` tiến trình `ros2 launch` | 1 | — | mọi tiến trình con mất sau ≤ 1 s | — | 0 |
| G | dev, cho tiến trình GUI tự thoát (như đóng cửa sổ) | 1 | mã 0 | cả hệ tắt sau 2 s | 0 | 0 |
| H | `gui:=false run:=false` | 1 | mã 0 | — (`/stats` báo `paused: true`, `/clock` = 0) | 0 | 0 |

Kiểm riêng guard với tiến trình giả (đều đạt): con lờ SIGINT/SIGTERM → SIGKILL sau 4,1 s, mã 0; `--kill-after 0` → SIGKILL ngay; con segfault có `--tolerate-segv` → mã 0 kèm `[WARN]`, không có cờ → mã 139; con tự thoát mã 3 → guard trả 3; cha của guard bị `kill -9` → con tắt; guard bị `kill -9` → con bị kernel giết.

Launch từ chối chạy (mã 1, thông báo rõ) khi: partition đang có `gz sim` khác; `gui_engine:=vulkan`; `gui:=yes`; thiếu `M12_GARAGE_ROOT`; `world` không tồn tại. Không có `DISPLAY` mà bật `server_cpu_render` thì chỉ cảnh báo, vẫn chạy.

## 4. Việc tồn đọng

| Việc | Cách xử lý |
|---|---|
| GUI ogre2 trên máy ảo ra ảnh xám | Giới hạn của GPU ảo, cùng nguyên nhân với nháy hình. Trên máy này dùng `gui_engine:=ogre`. Ghi vào bàn giao (Phase 6) |
| Ô thời gian mô phỏng (World stats) không thấy trên cửa sổ GUI | Plugin `WorldStats` có trong `config/gui.config`; có thể bị panel bên phải che hoặc cửa sổ nhỏ. Không thuộc tiêu chí; thời gian mô phỏng kiểm bằng `/stats`. Không sửa `config/gui.config` |
| Bridge của robot (Phase 2) | Chạy qua `gz_guard.py` như bridge `/clock` (cùng lỗi treo khi tắt) |

## 5. Kiểm trên desktop cùng người phụ trách

AI mở launch trên màn hình người phụ trách (`DISPLAY=:0`, partition mặc định `m12_garage`):

```bash
ros2 launch m12_description garage.launch.py gui_engine:=ogre server_cpu_render:=true
```

Người phụ trách quan sát và trả lời; AI kiểm bằng lệnh.

| # | Việc | Người phụ trách quan sát | AI kiểm | Kết quả |
|---|---|---|---|---|
| 1 | Mở hầm | đủ hầm, **không nháy hình**; không thấy ô thời gian mô phỏng (mục 4) | 28 xe, 0 `[Err]`; `/stats` cho thời gian mô phỏng 7 → 10 → 61 s (đang chạy) | Đạt |
| 2 | Ctrl-C (AI gửi SIGINT tới cả process group của launch, như terminal làm) | cửa sổ biến mất | launch thoát sau 0,4 s; `pgrep -x gz` trống; 0 `[ERROR]` | Đạt |
| 3 | Đóng cửa sổ Gazebo bằng nút X (người phụ trách bấm) | cửa sổ đóng hẳn | launch tự tắt cả hệ; `pgrep -x gz` trống; 0 `[ERROR]`, 0 `[Err]`. GUI ogre segfault lúc đóng (guard ghi `[WARN]`); server không thoát sau SIGINT nên guard SIGKILL sau 4 s (đúng hiện tượng bài học 4, xử lý đúng thiết kế) | Đạt |

## 6. Bằng chứng: cách làm lại

Script thử nằm ngoài repo (thư mục tạm của phiên làm việc). Nội dung chép ở dưới; đặt vào một thư mục `$P1` bất kỳ ngoài repo. Model lidar thử: `$P1/models/lidar_probe/`, giống hệt `acceptance/phase0.md` mục 5.4. `analyze_scan.py` và `rtf.py`: cách tính như Phase 0 mục 5.5.

`$P1/env.sh` (cấu hình cục bộ của máy này):

```bash
export DISPLAY=:0
export XAUTHORITY=$(ls /run/user/1000/.mutter-Xwaylandauth.* | head -1)
source /opt/ros/jazzy/setup.bash
source /home/minhduc/m12_garage/slam/install/setup.bash
```

`$P1/leftover.sh` (tiến trình còn sống; khớp đúng tên tiến trình để không khớp nhầm dòng lệnh của shell):

```bash
#!/usr/bin/env bash
{ pgrep -x gz; pgrep -x parameter_bridg; pgrep -f '^python3 \S*gz_guard\.py'; pgrep -f '^/usr/bin/python3 /opt/ros/jazzy/bin/ros2 launch m12_description'; } | sort -u
```

`$P1/clock_rate.py` (đo `/clock` phía ROS theo giờ thật):

```python
#!/usr/bin/env python3
import sys, time, rclpy
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from rclpy.qos import QoSProfile, ReliabilityPolicy
dur = float(sys.argv[1]) if len(sys.argv) > 1 else 10
rclpy.init(); n = Node('clock_probe'); st = []
n.create_subscription(Clock, '/clock', lambda m: st.append((time.monotonic(), m.clock.sec + m.clock.nanosec*1e-9)),
                      QoSProfile(depth=100, reliability=ReliabilityPolicy.BEST_EFFORT))
t_end = time.monotonic() + dur
while time.monotonic() < t_end: rclpy.spin_once(n, timeout_sec=0.1)
gaps = [b[0]-a[0] for a, b in zip(st, st[1:])]
back = sum(1 for a, b in zip(st, st[1:]) if b[1] < a[1])
print(f"/clock: {len(st)} mau -> {(len(st)-1)/(st[-1][0]-st[0][0]):.1f} Hz; khoang trong lon nhat {max(gaps)*1000:.0f} ms; "
      f"dsim/dreal = {(st[-1][1]-st[0][1])/(st[-1][0]-st[0][0]):.3f}; lui gio: {back}")
```

Một lượt nghiệm thu (lượt A, B ở mục 3). `$P1/run_launch.sh <tag> <yes|no: thả lidar thử> <partition|-> [tham số launch]`, phần chính:

```bash
source $P1/env.sh; export GZ_SIM_RESOURCE_PATH=$P1/models; export GZ_PARTITION=$PART
setsid ros2 launch m12_description garage.launch.py "$@" gz_partition:=$PART > launch.log 2>&1 < /dev/null &
LPID=$!      # đúng khi chạy như một file script; dán thẳng vào shell thì setsid có thể fork, xem lượt E–H dưới đây
# chờ 28 xe
for i in $(seq 1 90); do [ "$(timeout 5 gz model --list | grep -c car_)" = 28 ] && break; sleep 1; done
# thả lidar thử (nếu có)
gz service -s /world/parking/create --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean --timeout 20000 \
  --req 'sdf_filename: "model://lidar_probe" name: "lidar_probe" pose: {position: {x: 42.6 y: 9.0 z: 0.60}}'
# engine: thư viện và biến môi trường của từng tiến trình gz
for P in $(pgrep -x gz); do tr '\0' ' ' < /proc/$P/cmdline; echo
  grep -o 'libgz-rendering8[^ ]*\.so' /proc/$P/maps | sort -u
  tr '\0' '\n' < /proc/$P/environ | grep -E '^(LIBGL_ALWAYS_SOFTWARE|GZ_PARTITION)='; done
grep -m1 GL_RENDERER ~/.gz/rendering/ogre.log ~/.gz/rendering/ogre2.log
# /clock, RTF, lidar
python3 $P1/clock_rate.py 10; timeout 12 ros2 topic hz /clock --window 2000
gz topic -e --json-output -t /stats -d 12 > stats.json; python3 -I $P1/rtf.py stats.json
timeout 60 gz topic -e --json-output -t /probe/scan -n 10 > scan.json; python3 -I $P1/analyze_scan.py scan.json
gz service -s /gui/screenshot --reqtype gz.msgs.StringMsg --reptype gz.msgs.Boolean --timeout 5000 --req "data: \"$PWD\""
# Ctrl-C: SIGINT tới cả process group như terminal
kill -INT -- -$(ps -o pgid= $LPID | tr -d ' '); wait $LPID; echo "mã $?"
sleep 2; $P1/leftover.sh                      # trống
grep -c '\[Err\]' launch.log; grep -c '\[ERROR\]' launch.log
```

Lượt lặp (dev2, nogui, sensogre): như trên nhưng chỉ chờ 28 xe, thả lidar thử, chạy `ros2 topic hz /clock` nền, chờ 10–15 s rồi Ctrl-C, mỗi lượt một `GZ_PARTITION` riêng:

```bash
PROBE=1 HZ=1 $P1/stop_test.sh dev2 8 12 gui_engine:=ogre server_cpu_render:=true
PROBE=1 HZ=1 $P1/stop_test.sh nogui 3 10 gui:=false server_cpu_render:=true
PROBE=1      $P1/stop_test.sh sensogre 3 10 gui_engine:=ogre sensor_engine:=ogre server_cpu_render:=true
```

`$P1/stop_test.sh`:

```bash
#!/usr/bin/env bash
# ./stop_test.sh <tag> <số lần> <giây chờ trước Ctrl-C> [tham số launch...]: chỉ kiểm việc tắt.
# PROBE=1: thả lidar thử; HZ=1: chạy ros2 topic hz /clock trong lúc chờ và lúc tắt.
SP=$(cd "$(dirname "$0")" && pwd); source "$SP/env.sh"; export GZ_SIM_RESOURCE_PATH=$SP/models
TAG=$1; N=$2; WAIT=$3; shift 3
for k in $(seq 1 $N); do
  export GZ_PARTITION=p1_${TAG}_${k}_$$; OUT=$SP/logs/stop_${TAG}_$k; rm -rf $OUT; mkdir -p $OUT
  setsid ros2 launch m12_description garage.launch.py "$@" > $OUT/launch.log 2>&1 < /dev/null & L=$!
  for i in $(seq 1 60); do [ "$(timeout 5 gz model --list 2>/dev/null | grep -c car_)" = 28 ] && break; sleep 1; done
  [ -n "${PROBE:-}" ] && gz service -s /world/parking/create --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean --timeout 20000 \
    --req 'sdf_filename: "model://lidar_probe" name: "lidar_probe" pose: {position: {x: 42.6 y: 9.0 z: 0.60}}' > /dev/null
  HP=""; [ -n "${HZ:-}" ] && { ros2 topic hz /clock > $OUT/hz.txt 2>&1 & HP=$!; }
  sleep $WAIT
  T1=$(date +%s.%N); kill -INT -- -$(ps -o pgid= $L | tr -d ' '); wait $L; RC=$?
  DT=$(echo "$(date +%s.%N) - $T1" | bc); sleep 1
  [ -n "$HP" ] && kill -INT $HP 2>/dev/null
  LEFT=$($SP/leftover.sh | wc -l)
  printf "%s #%d: mã %d, %.1f s, mồ côi %d, ERROR %d | " $TAG $k $RC $DT $LEFT $(grep -c '\[ERROR\]' $OUT/launch.log)
  grep -h -E 'process has|escalating|gz_guard' $OUT/launch.log | sed -E 's/.*\[(gz_server|gz_gui|garage_bridge)-[0-9]\].*(finished cleanly|exit code -?[0-9]+|SIGTERM|segfault khi tắt|chưa thoát|tắt ngay).*/\1:\2/' | sort | uniq -c | tr -s ' ' | tr '\n' ' '; echo
  if [ $LEFT -gt 0 ]; then kill -9 $($SP/leftover.sh); fi
done
```

Lượt E, G, H lấy PID chắc chắn bằng `exec`:

```bash
setsid bash -c 'echo $$ > "$0"; exec ros2 launch m12_description garage.launch.py "$@"' pid_file gui_engine:=ogre server_cpu_render:=true > E.log 2>&1 < /dev/null &
L=$(cat pid_file)
kill -9 $L                                         # E: launch bị SIGKILL; sau 1 s leftover.sh trống
kill -INT <pid của tiến trình "gz sim -g" cùng partition>   # G: GUI thoát, launch tự tắt cả hệ
```

### Kiểm file gốc

```text
$ git diff --stat
(rỗng)
$ git status --porcelain
?? CLAUDE.md
?? slam/
```

## Đính chính (Phase 2, 28/11/2026)

`pgrep -x gz` (dùng trong `leftover.sh` ở mục 6, README và ROADMAP bài học 14) **không bao giờ khớp `gz sim`**: `gz` là script Ruby nên tên tiến trình của server và GUI là `ruby`. Cột "Mồ côi" ở mục 3 vì vậy không kiểm được `gz sim` (bridge, guard, `ros2 launch` vẫn được kiểm đúng). Khi bắt đầu Phase 2, máy chỉ có đúng một `gz sim` (của lượt đang chạy), nên trên thực tế các lượt Phase 1 không để lại server mồ côi. Cách kiểm đúng: `pgrep -af '^gz sim'`. Ngoài ra, bộ thử chạy `ros2 launch` nền trong script bash, nơi SIGINT bị bỏ qua, nên launch không thấy "Ctrl-C" mà tắt theo tiến trình con. Chi tiết và bộ thử đã sửa: `phase2.md` mục 3.3 ý 4–5 và mục 6. Phase 2 kiểm lại việc tắt bằng cách đúng (cả `garage.launch.py` qua `sim.launch.py`): đạt.

## 7. Xác nhận của người phụ trách SLAM

- Kiểm trên desktop (mục 5): **đạt** (người phụ trách quan sát, 28/11/2026)
- Nghiệm thu Phase 1: **đồng ý kết thúc Phase 1** (28/11/2026)
