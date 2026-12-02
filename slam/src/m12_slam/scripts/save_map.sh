#!/usr/bin/env bash
# Lưu bản đồ đang lập (slam_toolbox đang chạy, ví dụ mapping.launch.py) ra <prefix>.pgm/.yaml và
# posegraph <prefix>.posegraph/.data.
#
# Dùng: save_map.sh <prefix>          ví dụ: save_map.sh ~/maps/b2_live  (thư mục phải tồn tại)
#
# - Ảnh bản đồ: map_saver_cli đọc /map (transient_local), chờ tới 10 s (ROADMAP bài học 6: service
#   /slam_toolbox/save_map chỉ chờ 2 s, hay lỗi trên máy ảo đang tải). Trinary, free_thresh 0.196
#   (bài học 7: với 0.25 thì ô chưa biết bị đọc thành ô trống).
# - Posegraph: service /slam_toolbox/serialize_map, để nạp lại khi định vị (D7).
# Khung toạ độ: map trùng world Gazebo (D6), không cần dịch origin.
set -euo pipefail

if [ $# -ne 1 ] || [ -z "$1" ]; then
  echo "Dùng: $(basename "$0") <prefix>   (ví dụ ~/maps/b2_live -> b2_live.pgm/.yaml/.posegraph/.data)" >&2
  exit 2
fi
prefix=$(realpath -m -- "$1")
dir=$(dirname -- "$prefix")
if [ ! -d "$dir" ]; then
  echo "LỖI: thư mục $dir không tồn tại" >&2
  exit 2
fi

echo "[save_map] ảnh bản đồ -> $prefix.pgm/.yaml"
ros2 run nav2_map_server map_saver_cli -t /map -f "$prefix" --fmt pgm --ros-args \
  -p use_sim_time:=true -p save_map_timeout:=10.0 -p map_subscribe_transient_local:=true \
  -p free_thresh_default:=0.196 -p occupied_thresh_default:=0.65

# slam_toolbox (Karto) làm tròn toạ độ về tâm ô, còn origin của /map là góc ô: ảnh bị dời +nửa ô theo x
# và y (ROADMAP bài học 24). Trừ nửa ô vào origin để ảnh khớp khung map (= world, D6) và posegraph.
python3 - "$prefix.yaml" <<'EOF' || { echo "LỖI: không sửa được origin trong $prefix.yaml" >&2; exit 1; }
import re, sys
p = sys.argv[1]
s = open(p).read()
res = float(re.search(r'^resolution:\s*([-0-9.eE+]+)', s, re.M).group(1))
m = re.search(r'^origin:\s*\[\s*([-0-9.eE+]+)\s*,\s*([-0-9.eE+]+)\s*,\s*([-0-9.eE+]+)\s*\]', s, re.M)
x, y, yaw = (float(v) for v in m.groups())
s = s[:m.start()] + f'origin: [{x - res / 2:.6f}, {y - res / 2:.6f}, {yaw:.6f}]' + s[m.end():]
open(p, 'w').write(s)
print(f'[save_map] origin [{x:.6f}, {y:.6f}] -> [{x - res / 2:.6f}, {y - res / 2:.6f}] (trừ nửa ô)')
EOF

echo "[save_map] posegraph -> $prefix.posegraph/.data"
out=$(ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph \
  "{filename: '$prefix'}" 2>&1) || { echo "$out" >&2; echo "LỖI: gọi serialize_map thất bại" >&2; exit 1; }
echo "$out" | tail -n 1
if ! echo "$out" | grep -q 'result=0'; then
  echo "LỖI: serialize_map không trả result=0" >&2
  exit 1
fi
for ext in pgm yaml posegraph data; do
  [ -s "$prefix.$ext" ] || { echo "LỖI: thiếu $prefix.$ext" >&2; exit 1; }
done
grep -q '^free_thresh: 0.196' "$prefix.yaml" || echo "[save_map] CẢNH BÁO: free_thresh trong $prefix.yaml khác 0.196" >&2
echo "[save_map] xong"
