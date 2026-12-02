#!/usr/bin/env bash
# Chạy phần SLAM hầm B2 trong Docker (image m12-slam:jazzy, slam/docker/compose.yaml).
#
# Dùng:
#   slam/docker/run.sh build                 build image (lần đầu cần mạng)
#   slam/docker/run.sh                       mở bash trong container (đã source ROS và workspace)
#   slam/docker/run.sh <lệnh> [tham số...]   chạy một lệnh, ví dụ:
#       slam/docker/run.sh ros2 launch m12_slam localization.launch.py
#       slam/docker/run.sh ros2 run m12_slam smoke_test.py --engine ogre2
#
# Script đặt UID/GID và nhóm GPU (video, render) của máy, DISPLAY, XAUTHORITY rồi gọi
# `docker compose run --rm slam ...`. Biến ROS_DOMAIN_ID, GZ_PARTITION của terminal được chuyển vào
# container. Cửa sổ (Gazebo, rviz) cần quyền X: script tự chạy `xhost +SI:localuser:<tên>` nếu có xhost.
set -euo pipefail

here=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
compose=(docker compose -f "$here/compose.yaml")

export HOST_UID HOST_GID VIDEO_GID RENDER_GID M12_XAUTH DISPLAY="${DISPLAY:-}"
HOST_UID=$(id -u)
HOST_GID=$(id -g)
VIDEO_GID=$(getent group video | cut -d: -f3 || true)
RENDER_GID=$(getent group render | cut -d: -f3 || true)
VIDEO_GID=${VIDEO_GID:-44}
RENDER_GID=${RENDER_GID:-990}
# XAUTHORITY của máy (Wayland/Xwayland đặt file riêng mỗi lần đăng nhập). Không có thì gắn /dev/null:
# X cho vào theo quy tắc xhost.
if [ -n "${XAUTHORITY:-}" ] && [ -f "$XAUTHORITY" ]; then
  M12_XAUTH=$XAUTHORITY
elif [ -f "$HOME/.Xauthority" ]; then
  M12_XAUTH=$HOME/.Xauthority
else
  M12_XAUTH=/dev/null
fi

if [ "${1:-}" = build ]; then
  shift
  exec "${compose[@]}" build "$@" slam
fi

if [ -n "$DISPLAY" ] && command -v xhost > /dev/null; then
  xhost "+SI:localuser:$(id -un)" > /dev/null 2>&1 || true
fi
if [ ! -e /dev/dri ]; then
  echo "[run.sh] CẢNH BÁO: máy không có /dev/dri; xoá khối devices/group_add trong compose.yaml" \
       "(Gazebo sẽ render bằng CPU)" >&2
fi

if [ $# -eq 0 ]; then
  set -- bash
fi

# Có terminal: Ctrl-C đi qua pty của container tới lệnh bên trong (ros2 launch tắt bình thường).
if [ -t 0 ]; then
  exec "${compose[@]}" run --rm slam "$@"
fi

# Không có terminal (script, chạy nền): SIGINT/SIGTERM gửi cho script này chỉ làm docker CLI thoát,
# container vẫn chạy. Nên chạy compose nền với tên container cố định, bắt tín hiệu rồi chuyển vào
# container bằng `docker kill --signal`, chờ container tự tắt.
name="m12-slam-$(id -un)-$$"
"${compose[@]}" run --rm --name "$name" slam "$@" &
cpid=$!
forward() {
  docker kill --signal "$1" "$name" > /dev/null 2>&1 || true
}
trap 'forward INT' INT
trap 'forward TERM' TERM
set +e
# wait bị trap cắt ngang thì trả về > 128 dù compose còn chạy: chờ tiếp tới khi compose thoát,
# rồi lấy mã thoát thật (bash giữ trạng thái của tiến trình nền đã kết thúc).
while kill -0 "$cpid" 2> /dev/null; do
  wait "$cpid"
done
wait "$cpid"
exit $?
