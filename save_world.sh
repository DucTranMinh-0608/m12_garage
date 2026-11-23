#!/usr/bin/env bash
# Lưu hầm đang mở vào worlds/parking.sdf, giữ thẻ <include>; chạy trên máy chủ khi Gazebo còn mở.
set -euo pipefail
cd "$(dirname "$0")"
CTR="${1:-m12-garage}"
OUT=worlds/parking.sdf
TMP=worlds/.parking.sdf.new
trap 'rm -f "$TMP"' EXIT

# Toàn bộ xử lý chạy trong container (có sẵn python3), máy chủ không cần cài gì thêm.
docker exec -i "$CTR" python3 - <<'PY'
import ast, re, subprocess, sys
r = subprocess.run(['gz', 'service', '-s', '/world/parking/generate_world_sdf',
                    '--reqtype', 'gz.msgs.SdfGeneratorConfig', '--reptype', 'gz.msgs.StringMsg', '--timeout', '10000',
                    '--req', 'global_entity_gen_config {expand_include_tags {data: false} save_fuel_version {data: false}}'],
                   capture_output=True, text=True)
s = r.stdout.strip()
if not s.startswith('data: "'):
    sys.exit('không có world đang chạy hoặc service lỗi: ' + (r.stderr.strip() or s[:200]))
sdf = ast.literal_eval('b"' + s[len('data: "'):-1] + '"').decode()
# Gazebo ghi đường dẫn tuyệt đối trong container; đổi về model:// để file mang đi chỗ khác vẫn mở được.
sdf = re.sub(r'file:///garage/models/', 'model://', sdf)
open('/garage/worlds/.parking.sdf.new', 'w').write(sdf)
PY

[ -s "$TMP" ] || { echo "LỖI: không nhận được world từ container $CTR" >&2; exit 1; }
NEW=$(grep -c '<include>' "$TMP" || true)
CUR=$(grep -c '<include>' "$OUT" || true)
# Mất hết <include> nghĩa là model đã bị bung ra, ghi đè sẽ hỏng file; dừng trước khi động vào bản cũ.
if [ "$NEW" -eq 0 ] && [ "$CUR" -gt 0 ]; then
  echo "LỖI: world xuất ra có 0 <include> (bản hiện tại có $CUR); không ghi đè. Đóng Gazebo, mở lại rồi chỉnh lại." >&2
  exit 1
fi
BAK="$OUT.$(date +%Y%m%d-%H%M%S).bak"
cp "$OUT" "$BAK"
mv "$TMP" "$OUT"
echo "đã lưu $OUT ($NEW <include>), bản cũ: $BAK"
