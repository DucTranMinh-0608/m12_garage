# Chỉ Gazebo Harmonic trên Ubuntu 24.04, không ROS: đủ để mở hầm, nhẹ hơn image dev osrf/ros:jazzy-desktop.
FROM ubuntu:24.04

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update \
 && apt-get install -y --no-install-recommends ca-certificates curl gnupg lsb-release \
 && curl -fsSL https://packages.osrfoundation.org/gazebo.gpg -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg \
 && echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" \
      > /etc/apt/sources.list.d/gazebo-stable.list \
 && apt-get update \
 && apt-get install -y --no-install-recommends gz-harmonic libqt5svg5 mesa-utils libgl1-mesa-dri x11-utils \
 && rm -rf /var/lib/apt/lists/*

# Partition cố định để mọi lệnh gz trong container thấy nhau dù chạy bằng UID không có trong /etc/passwd.
ENV GZ_PARTITION=m12_garage \
    GZ_SIM_RESOURCE_PATH=/garage/models:/garage/worlds
WORKDIR /garage
