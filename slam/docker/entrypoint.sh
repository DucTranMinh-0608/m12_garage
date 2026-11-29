#!/usr/bin/env bash
# Entrypoint của image m12-slam: source ROS, build workspace slam/ (đã gắn vào /m12_garage/slam) vào
# build_docker/, install_docker/, log_docker/ rồi chạy lệnh được truyền vào.
#
# - Thư mục build riêng: build/, install/ của bản native ghi đường dẫn tuyệt đối của máy chủ (symlink
#   install), không dùng chung được.
# - Lần đầu build khoảng 1 phút (posegraph_dump là C++). Các lần sau colcon chỉ kiểm lại, vài giây.
#   M12_SKIP_BUILD=1 để bỏ qua bước build (khi chắc chắn đã build).
# - flock: hai container chạy cùng lúc không build chồng lên nhau.
set -eo pipefail

mkdir -p "$HOME"
# shellcheck disable=SC1091
source /opt/ros/jazzy/setup.bash

ws=/m12_garage/slam
if [ ! -f "$ws/src/m12_description/package.xml" ]; then
  echo "[m12-slam] LỖI: không thấy $ws/src. Gắn thư mục gốc repo vào /m12_garage (compose.yaml làm sẵn)." >&2
  exit 2
fi

if [ "${M12_SKIP_BUILD:-0}" != 1 ] || [ ! -f "$ws/install_docker/setup.bash" ]; then
  cd "$ws"
  log="/tmp/m12_colcon_build.log"
  echo "[m12-slam] colcon build (build_docker/, install_docker/) ..."
  if ! flock "$ws/.colcon_docker.lock" \
      colcon --log-base log_docker build --symlink-install \
        --build-base build_docker --install-base install_docker \
        --event-handlers console_cohesion- summary- status- > "$log" 2>&1; then
    cat "$log" >&2
    echo "[m12-slam] LỖI: colcon build thất bại" >&2
    exit 1
  fi
  grep -E '^Summary:' "$log" || true
  cd - > /dev/null
fi
# shellcheck disable=SC1091
source "$ws/install_docker/setup.bash"

exec "$@"
