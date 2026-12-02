# Biên bản nghiệm thu Phase 0 — Chốt yêu cầu, chạy hầm gốc, thử lidar

Ngày chạy: 28/11/2026. Máy: máy phát triển (VMware, GPU ảo SVGA3D, Mesa 25.2.8, 4 nhân, 5,7 GB RAM, Ubuntu 24.04.5, gz-sim 8.15.0 bản vendor của ROS Jazzy).

Trạng thái: **đã nghiệm thu** (28/11/2026). Mọi tiêu chí đạt.

## 1. Bảng tiêu chí

| Tiêu chí | Cách kiểm | Ngưỡng | Số đo thực tế | Kết quả |
|---|---|---|---|---|
| Hầm đủ xe | `gz model --list \| grep -c car_` | 28 | 28 (cả lần chạy nền lẫn mọi tổ hợp) | Đạt |
| Không lỗi | log server và GUI (`-v 3`), hầm gốc | 0 `[Err]` | server 0, GUI 0 (GUI có 21 `[Wrn]`: `OBJLoader` báo mesh xe có cả `d` lẫn `Tr`, và 1 cảnh báo QML; không ảnh hưởng) | Đạt |
| GUI dùng ogre | thư viện nạp trong tiến trình GUI; quan sát | có ogre, không ogre2; không nháy | GUI chỉ nạp `libgz-rendering8-ogre.so`, render bằng `SVGA3D` (GPU ảo). Người phụ trách quan sát lại (mở bằng lệnh mục 5.2): không nháy | Đạt |
| Engine của sensor | thư viện nạp trong server; `glxinfo -B`; log Ogre | đúng engine và GPU/CPU của tổ hợp | cả 4 tổ hợp đúng (bảng mục 2) | Đạt |
| Lidar thử | bước 4 của roadmap, cả 4 tổ hợp | ghi cả 4; ≥ 1 tổ hợp TB và RMS ≤ 3 cm ở cả hai tường | tổ hợp 3 và 4 đạt (TB ≤ 0,08 cm, RMS ≤ 1,00 cm) | Đạt |
| Tắt server | mã thoát sau SIGINT; `pgrep -af 'gz sim'` | ghi cả 4 | đã ghi (bảng mục 2); không tổ hợp nào để lại tiến trình mồ côi | Đạt |
| Hiệu năng nền | RTF trung bình ≥ 10 s, hầm gốc + GUI ogre, chưa lidar | ≥ 0,9 | **0,997** (cửa sổ 14,0 s; RTF tức thời 0,39–3,34) | Đạt |
| Hiệu năng có lidar | như trên, từng tổ hợp | ghi số | 1,000 / 1,000 / 1,000 / 0,998 (không GUI); tổ hợp 4 + GUI ogre: 0,999 | Đạt (đã ghi) |
| File gốc nguyên vẹn | `git diff --stat`; `git status --porcelain` | rỗng; chỉ `slam/`, `CLAUDE.md` | `git diff --stat` rỗng; chưa track chỉ có `CLAUDE.md`, `slam/` | Đạt |
| Quyết định D9 | bảng mục 3 roadmap | đã chốt | ogre2 + render CPU cho sensor; GUI ogre trên GPU. Người phụ trách đồng ý ngày 28/11/2026 | Đạt |

## 2. Kết quả 4 tổ hợp lidar

Lidar thử tĩnh tại (42,6; 9,0; 0,60), yaw = 0. Tường đông kỳ vọng 3,000 m (tia 0°), tường nam 9,000 m (tia −90°). Mỗi tường: các tia trong ±5° (80 tia/scan × 10 scan = 800 tia), so với d / cos θ. Server chạy một mình (không GUI), có `DISPLAY=:0`.

| # | Engine sensor | Render | Thư viện nạp trong server | Renderer (`glxinfo -B` và log Ogre) | Scan | Tường đông: TB / RMS | Tường nam: TB / RMS | RTF | Mã thoát sau SIGINT | Mồ côi |
|---|---|---|---|---|---|---|---|---|---|---|
| 1 | ogre2 | GPU | `libgz-rendering8-ogre2.so` | SVGA3D | **2/3 scan toàn `inf`**, 1/3 scan đúng (lặp lại 2/2 lần) | 480/800 tia `inf`; 320 tia còn lại −0,02 / 1,06 cm | 480/800 tia `inf`; +0,01 / 0,96 cm | 1,000 | 0 | không |
| 2 | ogre | GPU | `libgz-rendering8-ogre.so` | SVGA3D | mọi tia = 0,12 m (`range_min`) | −288,38 / 288,38 cm | −889,14 / 889,15 cm | 1,000 | **139 (segfault)** | không |
| 3 | ogre | CPU | `libgz-rendering8-ogre.so` | llvmpipe (LLVM 20.1.2) | đúng, 10/10 scan | +0,02 / 0,99 cm | −0,04 / 1,00 cm | 1,000 | **139 (segfault)**, lặp lại 2/2 lần | không |
| 4 | ogre2 | CPU | `libgz-rendering8-ogre2.so` | llvmpipe (LLVM 20.1.2) | đúng, 10/10 scan | +0,08 / 0,98 cm | −0,04 / 0,99 cm | 0,998 | **0** | không |
| 4 + GUI | ogre2 (server), ogre (GUI) | CPU (server), GPU (GUI) | server: ogre2; GUI: ogre | — | đúng, 10/10 scan | −0,02 / 1,01 cm | −0,03 / 0,98 cm | 0,999 | server 0; GUI **139** | không |

RMS ≈ 1,0 cm đúng bằng σ nhiễu Gaussian đặt trong sensor, tức sai số hệ thống ≈ 0. Ở mọi scan đúng có 475–477 tia `inf`: đó là các hướng xa hơn tầm 20 m (về phía tây hầm), hợp lệ.

Lần lặp tổ hợp 3: TB −0,00 / +0,01 cm, RMS 0,98 / 0,96 cm, mã thoát 139. Lần lặp tổ hợp 1: lại đúng mẫu `[477, 2880, 2880, 477, …]`.

### Nhận xét

- **Khác dự đoán ở tổ hợp 1.** Bài học 1 nói ogre2 + GPU ảo cho mọi tia `inf`. Lần này cứ 3 scan thì 1 scan đúng, 2 scan toàn `inf`, ổn định qua 2 lần chạy. Vẫn không dùng được (SLAM sẽ nhận 2/3 scan rỗng).
- **Segfault của ogre (ogre1)** nằm trong thư viện: `SensorsPrivate::RenderThread → RenderUtil::Destroy → BaseScene::DestroyMaterials → OgreMaterial::Destroy → OgreMeshFactory::ClearMaterialsCache`, lúc huỷ scene khi tắt. Không sửa được bằng cấu hình. Dữ liệu lidar trước lúc tắt vẫn đúng.
- **GUI ogre cũng segfault khi tắt** (mã 139, cùng hàm `OgreMeshFactory::ClearMaterialsCache`, gọi từ `RenderThreadRhiOpenGL::ShutDown`). Không để lại tiến trình mồ côi; chỉ ảnh hưởng mã thoát của GUI. Launch ở Phase 1 cần biết điều này.
- **Cờ ghi đè engine có tác dụng:** `--render-engine-gui ogre` thắng `<engine>ogre2</engine>` trong `config/gui.config`; `--render-engine-server ogre` thắng `<render_engine>ogre2</render_engine>` trong `worlds/parking.sdf`. Không cần bản sao tạm của file cấu hình.
- **Render bằng CPU không làm chậm:** RTF ≥ 0,998 với lidar 2880 tia 10 Hz trên llvmpipe, nên không cần thử `LP_NUM_THREADS`.

## 3. Quyết định D9 (đã chốt)

Không tổ hợp ogre nào "chạy được" theo định nghĩa ở roadmap (tổ hợp 2 đo sai, tổ hợp 3 segfault khi tắt). Người phụ trách SLAM đồng ý ngày 28/11/2026:

- **Trên máy phát triển:** server (sensor) dùng **ogre2, render bằng CPU** (`LIBGL_ALWAYS_SOFTWARE=1` chỉ đặt cho tiến trình server, có `DISPLAY`). GUI chạy tiến trình riêng, dùng **ogre trên GPU**. Sensor không có cửa sổ nên không nháy.
- **Mặc định của repo giữ nguyên** ogre2 cho cả GUI và sensor, render GPU.
- Các thành phần viết thêm vẫn phải chạy được với cả ogre và ogre2. Riêng trên máy phát triển, sensor ogre chỉ đo đúng khi render CPU và luôn segfault khi tắt; đây là giới hạn của thư viện, ghi vào bàn giao.

## 4. Việc tồn đọng

| Việc | Cách xử lý |
|---|---|
| Quan sát nháy hình của GUI ogre | Đã xong: người phụ trách mở lại GUI bằng lệnh ở mục 5.2, không thấy nháy |
| GUI ogre thoát với mã 139 | Không chặn Phase 0. Phase 1: launch không coi mã thoát của GUI là lỗi; tiêu chí "Tắt sạch" vẫn kiểm bằng `pgrep` |
| Kết quả tổ hợp 1 khác bài học 1 | Đã cập nhật bài học 1 trong roadmap |

## 5. Bằng chứng: cách làm lại

Model thử và script đo nằm ngoài repo (thư mục tạm của phiên làm việc). Nội dung đầy đủ chép ở dưới để làm lại được: đặt các file vào một thư mục `$P0` bất kỳ ngoài repo.

### 5.1. Chuẩn bị

```bash
sudo apt-get install -y mesa-utils        # có glxinfo
glxinfo -B | grep renderer                 # SVGA3D; build: RELEASE;  LLVM;
LIBGL_ALWAYS_SOFTWARE=1 glxinfo -B | grep renderer   # llvmpipe (LLVM 20.1.2, 256 bits)
```

`$P0/env.sh` (cấu hình cục bộ của máy này, không đưa vào repo):

```bash
REPO=/home/minhduc/m12_garage
export DISPLAY=:0
export XAUTHORITY=$(ls /run/user/1000/.mutter-Xwaylandauth.* | head -1)   # tên file đổi sau mỗi lần đăng nhập
export GZ_SIM_RESOURCE_PATH=$REPO/models:$REPO/worlds:$P0/models
export GZ_IP=127.0.0.1
```

### 5.2. Hầm gốc + GUI ogre (chưa có lidar)

```bash
source $P0/env.sh; cd $REPO; export GZ_PARTITION=p0_base
pgrep -af '^gz sim'                                             # trống
gz sim -s -r -v 3 worlds/parking.sdf > base_server.log 2>&1 &
sleep 8
gz sim -g -v 3 --render-engine-gui ogre --gui-config config/gui.config > base_gui.log 2>&1 &
sleep 20
gz model --list | grep -c car_                                  # 28
for p in $(pgrep -f '^gz sim'); do grep -o 'libgz-rendering8[^ ]*\.so' /proc/$p/maps | sort -u; done
grep GL_RENDERER ~/.gz/rendering/ogre.log                       # SVGA3D (GUI trên GPU)
gz topic -e --json-output -t /stats -d 14 > base_stats.json; python3 -I $P0/rtf.py base_stats.json
grep -c '\[Err\]' base_server.log base_gui.log                  # 0, 0
gz service -s /gui/screenshot --reqtype gz.msgs.StringMsg --reptype gz.msgs.Boolean --timeout 5000 --req "data: \"$PWD\""
kill -INT $(pgrep -f '^gz sim -g'); sleep 3; kill -INT $(pgrep -f '^gz sim -s'); sleep 3
pgrep -af '^gz sim'                                             # trống
```

Kết quả: thư viện của server: chỉ `libgz-rendering8.so` (chưa có sensor nên chưa nạp engine); GUI: `libgz-rendering8-ogre.so` + `libgz-rendering8.so`. RTF 0,997. Ảnh: `img/phase0_gui_ogre_base.png`.

### 5.3. Một tổ hợp lidar

```bash
$P0/run_combo.sh 1 ogre2 gpu
$P0/run_combo.sh 2 ogre  gpu
$P0/run_combo.sh 3 ogre  cpu
$P0/run_combo.sh 4 ogre2 cpu
```

Tổ hợp 4 + GUI ogre chạy tay theo đúng các bước của `run_combo.sh`, thêm lệnh GUI ở mục 5.2 sau khi server lên. Ảnh: `img/phase0_gui_ogre_combo4.png`.

### 5.4. Model lidar thử

`$P0/models/lidar_probe/model.config`:

```xml
<?xml version="1.0"?>
<model>
  <name>lidar_probe</name>
  <version>1.0</version>
  <sdf version="1.9">model.sdf</sdf>
  <description>Lidar thử Phase 0 (ngoài repo)</description>
</model>
```

`$P0/models/lidar_probe/model.sdf`:

```xml
<?xml version="1.0"?>
<sdf version="1.9">
  <model name="lidar_probe">
    <static>true</static>
    <link name="lidar_link">
      <sensor name="lidar" type="gpu_lidar">
        <pose>0 0 0 0 0 0</pose>
        <topic>/probe/scan</topic>
        <gz_frame_id>lidar_link</gz_frame_id>
        <update_rate>10</update_rate>
        <always_on>true</always_on>
        <visualize>false</visualize>
        <lidar>
          <scan>
            <horizontal>
              <samples>2880</samples>
              <resolution>1</resolution>
              <min_angle>-3.141593</min_angle>
              <max_angle>3.139411</max_angle>
            </horizontal>
            <vertical>
              <samples>1</samples>
              <resolution>1</resolution>
              <min_angle>0</min_angle>
              <max_angle>0</max_angle>
            </vertical>
          </scan>
          <range>
            <min>0.12</min>
            <max>20</max>
            <resolution>0.01</resolution>
          </range>
          <noise>
            <type>gaussian</type>
            <mean>0</mean>
            <stddev>0.01</stddev>
          </noise>
        </lidar>
      </sensor>
    </link>
  </model>
</sdf>
```

Thả vào world đang chạy:

```bash
gz service -s /world/parking/create --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean --timeout 20000 \
  --req 'sdf_filename: "model://lidar_probe" name: "lidar_probe" pose: {position: {x: 42.6 y: 9.0 z: 0.60}}'
```

### 5.5. Script

`$P0/run_combo.sh`:

```bash
#!/usr/bin/env bash
# ./run_combo.sh <số> <ogre|ogre2> <gpu|cpu>
set -u
N=$1; ENG=$2; MODE=$3
SP=$(cd "$(dirname "$0")" && pwd)
source "$SP/env.sh"
export GZ_PARTITION=p0_c${N}_$$
OUT=$SP/logs/c${N}; rm -rf "$OUT"; mkdir -p "$OUT"
EXTRA=""
[ "$MODE" = cpu ] && EXTRA="LIBGL_ALWAYS_SOFTWARE=1"

echo "== Tổ hợp $N: engine=$ENG render=$MODE partition=$GZ_PARTITION"
echo "trước khi chạy: $(pgrep -af '^gz sim' || echo 'không có gz sim')"

cd "$REPO"
( env $EXTRA gz sim -s -r -v 3 --render-engine-server "$ENG" worlds/parking.sdf > "$OUT/server.log" 2>&1; echo $? > "$OUT/exit_code" ) &
sleep 10
PID=$(pgrep -f "^gz sim -s -r -v 3 --render-engine-server $ENG" | head -1)
echo "server pid: $PID"

gz service -s /world/parking/create --reqtype gz.msgs.EntityFactory --reptype gz.msgs.Boolean --timeout 20000 \
  --req 'sdf_filename: "model://lidar_probe" name: "lidar_probe" pose: {position: {x: 42.6 y: 9.0 z: 0.60}}'
sleep 10
echo "số xe: $(gz model --list 2>/dev/null | grep -c car_); có probe: $(gz model --list 2>/dev/null | grep -c lidar_probe)"

echo "thư viện render nạp trong server:"
grep -o 'libgz-rendering8[^ ]*\.so[^ ]*' /proc/$PID/maps | sort -u
echo "glxinfo cùng biến môi trường: $(env $EXTRA glxinfo -B 2>/dev/null | grep 'renderer string')"
LOGF=$HOME/.gz/rendering/ogre.log; [ "$ENG" = ogre2 ] && LOGF=$HOME/.gz/rendering/ogre2.log
cp "$LOGF" "$OUT/$(basename $LOGF)"
echo "log Ogre ($(basename $LOGF), sửa lúc $(date -r $LOGF +%T)): $(grep -m1 -E 'GL_RENDERER' $LOGF)"

timeout 90 gz topic -e --json-output -t /probe/scan -n 10 > "$OUT/scan.json" 2>/dev/null
python3 -I "$SP/analyze_scan.py" "$OUT/scan.json"

gz topic -e --json-output -t /stats -d 14 > "$OUT/stats.json" 2>/dev/null
python3 -I "$SP/rtf.py" "$OUT/stats.json"

echo "Err trong log server: $(grep -c '\[Err\]' $OUT/server.log)"

kill -INT "$PID"
for i in $(seq 1 30); do [ -f "$OUT/exit_code" ] && break; sleep 1; done
sleep 1
if [ -f "$OUT/exit_code" ]; then echo "mã thoát: $(cat $OUT/exit_code) (sau ${i}s)"; else echo "mã thoát: CHƯA THOÁT sau 30s"; fi
sleep 2
LEFT=$(pgrep -af '^gz sim')
if [ -n "$LEFT" ]; then echo "tiến trình mồ côi: $LEFT"; kill -9 $(pgrep -f '^gz sim'); else echo "tiến trình mồ côi: không"; fi
```

Hai script Python dưới đây là bản rút gọn (bỏ phần in phụ) của bản đã chạy, cùng cách tính.

`$P0/analyze_scan.py` (sai số lidar):

```python
#!/usr/bin/env python3
# Đầu vào: gz topic -e --json-output -t /probe/scan. Lidar tại (42.6; 9.0; 0.60), yaw = 0.
import json, math, sys

WALLS = {"dong (0 deg)": (0.0, 3.0), "nam (-90 deg)": (-math.pi / 2, 9.0)}
WIN = math.radians(5.0)

def ranges_of(msg):
    return [math.inf if isinstance(r, str) and "inf" in r.lower() else float(r) for r in msg.get("ranges", [])]

def main(path):
    scans = [json.loads(l) for l in open(path) if l.strip().startswith("{")]
    if not scans:
        print("KHONG CO SCAN"); return 2
    m0 = scans[0]
    a_min, a_step = float(m0["angleMin"]), float(m0["angleStep"])
    n = int(m0.get("count", len(ranges_of(m0)))); rmin = float(m0.get("rangeMin", 0.12))
    all_r = [r for m in scans for r in ranges_of(m)]
    n_inf = sum(math.isinf(r) for r in all_r)
    n_min = sum(1 for r in all_r if not math.isinf(r) and r <= rmin + 1e-6)
    print(f"toan bo tia: {len(all_r)}, inf: {n_inf}, <=range_min: {n_min}")
    per = [sum(math.isinf(r) for r in ranges_of(m)) for m in scans]
    print(f"so tia inf tung scan: {per}; scan toan inf: {sum(k == n for k in per)}/{len(scans)}")
    ok_all = True
    for name, (th0, d) in WALLS.items():
        errs, bad = [], 0
        for m in scans:
            for i, r in enumerate(ranges_of(m)):
                dth = math.atan2(math.sin(a_min + i * a_step - th0), math.cos(a_min + i * a_step - th0))
                if abs(dth) <= WIN:
                    if math.isinf(r) or math.isnan(r): bad += 1; continue
                    errs.append(r - d / math.cos(dth))
        mean = sum(errs) / len(errs) if errs else float("nan")
        rms = math.sqrt(sum(e * e for e in errs) / len(errs)) if errs else float("nan")
        ok = bool(errs) and abs(mean) <= 0.03 and rms <= 0.03 and bad == 0
        ok_all &= ok
        print(f"tuong {name}: so tia={len(errs)}, inf/nan={bad}, TB={mean*100:+.2f} cm, RMS={rms*100:.2f} cm -> {'DAT' if ok else 'KHONG DAT'}")
    print("KET LUAN LIDAR:", "DAT" if ok_all else "KHONG DAT")

if __name__ == "__main__":
    sys.exit(main(sys.argv[1]))
```

`$P0/rtf.py` (RTF trung bình, bài học 12):

```python
#!/usr/bin/env python3
# Đầu vào: gz topic -e --json-output -t /stats -d <giây>. RTF = Δsim_time / Δreal_time giữa mẫu đầu và cuối.
import json, sys

def t(x): return float(x.get("sec", 0)) + float(x.get("nsec", 0)) * 1e-9 if x else 0.0

rows = []
for line in open(sys.argv[1]):
    if line.strip().startswith("{"):
        m = json.loads(line)
        rows.append((t(m.get("simTime")), t(m.get("realTime")), float(m.get("realTimeFactor", 0) or 0)))
(s0, r0, _), (s1, r1, _) = rows[0], rows[-1]
inst = [r[2] for r in rows]
print(f"mau: {len(rows)}, cua so real: {r1-r0:.2f} s, sim: {s1-s0:.2f} s")
print(f"RTF trung binh = {(s1-s0)/(r1-r0):.3f}; RTF tuc thoi min/max = {min(inst):.3f}/{max(inst):.3f}")
```

### 5.6. Kiểm file gốc

```text
$ git diff --stat
(rỗng)
$ git status --porcelain
?? CLAUDE.md
?? slam/
```

## 6. Xác nhận của người phụ trách SLAM

- D9: **đồng ý** ogre2 + render CPU cho sensor trên máy phát triển (28/11/2026).
- Nháy hình GUI ogre: **không nháy** (người phụ trách quan sát, 28/11/2026).
- Nghiệm thu Phase 0: **đồng ý kết thúc Phase 0** (28/11/2026).
