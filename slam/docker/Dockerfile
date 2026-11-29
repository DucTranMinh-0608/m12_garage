# Image riêng cho phần SLAM hầm B2 (ROADMAP D1). Không thay Dockerfile gốc của repo (image gốc chỉ có
# Gazebo, không có ROS).
#
# Image chỉ chứa phụ thuộc: ROS 2 Jazzy, Gazebo Harmonic bản vendor của ROS (qua ros-jazzy-ros-gz),
# slam_toolbox, nav2_map_server, rviz2... Mã nguồn không chép vào image: cả repo được gắn vào
# /m12_garage lúc chạy, entrypoint.sh build workspace slam/ vào build_docker/, install_docker/ (tách
# khỏi build/, install/ của bản native).
#
# Build và chạy: xem slam/docker/run.sh hoặc slam/docs/HANDOVER.md.
FROM ros:jazzy-ros-base

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update \
 && apt-get install -y --no-install-recommends \
      ros-jazzy-ros-gz \
      ros-jazzy-xacro \
      ros-jazzy-robot-state-publisher \
      ros-jazzy-tf2-ros \
      ros-jazzy-tf2-tools \
      ros-jazzy-rviz2 \
      ros-jazzy-slam-toolbox \
      ros-jazzy-nav2-map-server \
      ros-jazzy-rosbag2-storage-mcap \
      ros-jazzy-teleop-twist-keyboard \
      python3-colcon-common-extensions \
      python3-numpy python3-scipy python3-pil python3-yaml \
      libeigen3-dev libboost-serialization-dev libtbb-dev \
      mesa-utils libgl1-mesa-dri x11-utils \
      procps util-linux \
 && rm -rf /var/lib/apt/lists/*

COPY entrypoint.sh /usr/local/bin/m12-entrypoint
RUN chmod 755 /usr/local/bin/m12-entrypoint

# Chạy bằng UID của máy chủ (compose.yaml), nên HOME phải ghi được với mọi UID.
ENV HOME=/tmp/home \
    M12_GARAGE_ROOT=/m12_garage
WORKDIR /m12_garage/slam
ENTRYPOINT ["/usr/local/bin/m12-entrypoint"]
CMD ["bash"]
