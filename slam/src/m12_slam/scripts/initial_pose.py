#!/usr/bin/env python3
"""Phát một lần vị trí ban đầu lên /initialpose (geometry_msgs/PoseWithCovarianceStamped), như nút
"2D Pose Estimate" của rviz (Phase 5).

slam_toolbox localization đọc x, y, yaw của tin này, xoá các scan định vị cũ rồi khớp scan kế tiếp với
bản đồ quanh vị trí đó (tìm trong ±0,5 m với config/slam_localization.yaml, ±20°, rồi khép vòng
trong 8 m). slam_toolbox bỏ qua hiệp phương sai và frame_id; hiệp phương sai vẫn được điền (σ khai
báo) để AMCL của Nav2 dùng được cùng script này.

Chờ có subscriber trên /initialpose (slam_toolbox chỉ đăng ký sau khi activate), chờ có /clock (nếu
use_sim_time) và giờ mô phỏng tới `at_time` (nếu > 0), phát, chờ thêm 1 s cho tin tới nơi rồi thoát.

Tham số ROS:
  pose          "x,y,yaw" (m, m, rad) của base_footprint ở khung map (= world, D6). Bắt buộc
  frame_id      mặc định map
  std_xy        m, độ lệch chuẩn khai báo theo x và y (mặc định 0,5 như rviz)
  std_yaw_deg   độ, độ lệch chuẩn khai báo của yaw (mặc định 15 như rviz)
  at_time       giây mô phỏng; > 0 thì chờ /clock tới mốc này mới phát (mặc định -1: phát ngay)
  timeout       giây thực chờ subscriber (mặc định 60)

Thoát 0 khi đã phát, 1 nếu tham số sai hoặc hết giờ chờ.

Ví dụ:
  ros2 run m12_slam initial_pose.py --ros-args -p use_sim_time:=true -p pose:="21.0,26.6,0.0"
"""
import math
import signal
import sys
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions

_stop = False


def _on_signal(_sig, _frame):
    global _stop
    _stop = True


def parse_pose(text):
    try:
        v = [float(t) for t in str(text).replace(' ', '').split(',')]
    except ValueError:
        v = []
    if len(v) != 3:
        raise ValueError(f'pose:={text}: phải là "x,y,yaw" (m, m, rad)')
    return v


def spin_until(node, cond, timeout):
    """Spin tới khi cond() đúng; False nếu hết `timeout` giây thực hoặc bị tắt."""
    end = time.monotonic() + timeout
    while not _stop and rclpy.ok() and time.monotonic() < end:
        if cond():
            return True
        rclpy.spin_once(node, timeout_sec=0.05)
    return cond()


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)     # ROADMAP bài học 18
    signal.signal(signal.SIGINT, _on_signal)
    signal.signal(signal.SIGTERM, _on_signal)
    node = Node('initial_pose')
    code = 1
    try:
        node.declare_parameter('pose', '')
        node.declare_parameter('frame_id', 'map')
        node.declare_parameter('std_xy', 0.5)
        node.declare_parameter('std_yaw_deg', 15.0)
        node.declare_parameter('at_time', -1.0)
        node.declare_parameter('timeout', 60.0)
        x, y, yaw = parse_pose(node.get_parameter('pose').value)
        frame = node.get_parameter('frame_id').value
        sxy = float(node.get_parameter('std_xy').value)
        syaw = math.radians(float(node.get_parameter('std_yaw_deg').value))
        at = float(node.get_parameter('at_time').value)
        timeout = float(node.get_parameter('timeout').value)

        pub = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 1)
        log = node.get_logger()
        if not spin_until(node, lambda: pub.get_subscription_count() > 0, timeout):
            raise RuntimeError(f'không có subscriber trên /initialpose sau {timeout:.0f} s')
        if node.get_parameter('use_sim_time').value and \
                not spin_until(node, lambda: node.get_clock().now().nanoseconds > 0, timeout):
            raise RuntimeError(f'use_sim_time nhưng chưa có /clock sau {timeout:.0f} s')
        if at > 0:
            log.info(f'Chờ giờ mô phỏng {at:.2f} s')
            if not spin_until(node, lambda: node.get_clock().now().nanoseconds * 1e-9 >= at, 1e9):
                raise RuntimeError('bị tắt trước mốc at_time')
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = frame
        msg.header.stamp = node.get_clock().now().to_msg()
        msg.pose.pose.position.x, msg.pose.pose.position.y = x, y
        msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        cov = [0.0] * 36
        cov[0] = cov[7] = sxy ** 2
        cov[35] = syaw ** 2
        msg.pose.covariance = cov
        pub.publish(msg)
        log.info(f'Đã phát /initialpose ({x:.3f}; {y:.3f}; {math.degrees(yaw):.2f}°) frame {frame} '
                 f'lúc t = {msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9:.2f} s')
        spin_until(node, lambda: False, 1.0)
        code = 0
    except (ValueError, RuntimeError) as e:
        node.get_logger().error(str(e))
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        node.destroy_node()
        rclpy.try_shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
