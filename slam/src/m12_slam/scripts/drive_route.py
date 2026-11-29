#!/usr/bin/env python3
"""Lái m12_robot theo lộ trình cố định trong config/route.yaml để ghi dữ liệu SLAM (ROADMAP D10).

Đọc vị trí thật /ground_truth/odom, phát /cmd_vel (Twist): quay tại chỗ về hướng điểm kế tiếp, rồi
chạy thẳng tới điểm với tốc độ `speed`, bám hướng tỉ lệ. Mọi lệnh tính trong callback ground truth
(giờ mô phỏng) nên các lần chạy cho quỹ đạo gần như trùng nhau.

Đây CHỈ là công cụ ghi dữ liệu: không dùng bản đồ, không tránh vật cản, không phải bộ điều hướng,
không bàn giao cho Navigation. Ground truth chỉ dùng ở đây và để chấm điểm, node SLAM không đọc.

Tham số ROS:
  route_file   mặc định share/m12_slam/config/route.yaml
  route        tên lộ trình trong route_file (mặc định survey)
  start_wait   giây mô phỏng đứng yên trước khi chạy (mặc định 5)
  end_wait     giây mô phỏng đứng yên sau điểm cuối (mặc định 3)
  timeout      giây mô phỏng tối đa (mặc định 3600)
  wait_tf      rỗng (mặc định) | "map": chờ có TF map -> odom (SLAM đã chạy) rồi mới đếm start_wait

Thoát 0 khi tới điểm cuối, 1 nếu hết giờ hoặc lỗi cấu hình, 0 nếu bị tắt giữa chừng (Ctrl-C).
Lúc kết thúc in quãng đường, thời gian mô phỏng, thời gian thực và RTF trung bình.

Ví dụ (mô phỏng đã chạy):
  ros2 run m12_slam drive_route.py --ros-args -p use_sim_time:=true -p route:=loop
"""
import math
import os
import signal
import sys
import time

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener

TURN_GAIN, HEADING_GAIN = 1.5, 2.0
TURN_DONE, TURN_START = 0.03, 0.5          # rad: hết quay tại chỗ / quay lại nếu lệch quá
SLOW_DIST = 0.3                            # m: gần điểm thì thôi bám hướng (hướng nhiễu khi dist ~ 0)


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))


def load_route(path, name):
    """Trả (cấu hình chung, danh sách điểm) của lộ trình `name`."""
    with open(path) as f:
        cfg = yaml.safe_load(f)
    routes, segments = cfg.get('routes', {}), cfg.get('segments', {})
    if name not in routes:
        raise ValueError(f'không có lộ trình "{name}" trong {path} (có: {", ".join(routes)})')
    points = []
    for seg in routes[name]:
        if seg not in segments:
            raise ValueError(f'lộ trình "{name}": không có đoạn "{seg}" trong {path}')
        for p in segments[seg]:
            if len(p) != 2:
                raise ValueError(f'đoạn "{seg}": điểm {p} phải có dạng [x, y]')
            points.append((float(p[0]), float(p[1])))
    if not points:
        raise ValueError(f'lộ trình "{name}" rỗng')
    return cfg, points


class RouteDriver(Node):
    def __init__(self):
        super().__init__('drive_route')
        default_file = os.path.join(get_package_share_directory('m12_slam'), 'config', 'route.yaml')
        self.declare_parameter('route_file', default_file)
        self.declare_parameter('route', 'survey')
        self.declare_parameter('start_wait', 5.0)
        self.declare_parameter('end_wait', 3.0)
        self.declare_parameter('timeout', 3600.0)
        self.declare_parameter('wait_tf', '')
        path = self.get_parameter('route_file').value
        name = self.get_parameter('route').value
        cfg, self.points = load_route(path, name)
        self.speed = float(cfg['speed'])
        self.max_w = float(cfg['max_angular'])
        self.tol = float(cfg['goal_tolerance'])
        self.start_wait = float(self.get_parameter('start_wait').value)
        self.end_wait = float(self.get_parameter('end_wait').value)
        self.timeout = float(self.get_parameter('timeout').value)
        self.wait_tf = self.get_parameter('wait_tf').value.strip()
        self.tf_buffer = None
        if self.wait_tf:
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)

        self.cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.create_subscription(Odometry, '/ground_truth/odom', self.on_gt, 10)
        self.state = 'wait_tf' if self.wait_tf else 'wait'
        self.i, self.t0, self.t_state = 0, None, None
        self.t_run, self.wall_run = None, None
        self.done, self.exit_code = False, 0
        self.distance, self.last_xy = 0.0, None
        length = sum(math.dist(a, b) for a, b in zip(self.points, self.points[1:]))
        self.get_logger().info(f'Lộ trình {name}: {len(self.points)} điểm, {length:.1f} m (chưa tính '
                               f'đoạn từ chỗ đứng tới điểm đầu), {self.speed} m/s, '
                               f'quay <= {self.max_w} rad/s')

    def send(self, v, w):
        t = Twist()
        t.linear.x, t.angular.z = float(v), float(w)
        self.cmd.publish(t)

    def finish(self, code, why):
        self.send(0.0, 0.0)
        self.exit_code, self.done = code, True
        (self.get_logger().info if code == 0 else self.get_logger().error)(why)

    def on_gt(self, msg):
        if self.done:
            return
        now = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        p = msg.pose.pose.position
        x, y, yaw = p.x, p.y, yaw_of(msg.pose.pose.orientation)
        if self.t0 is None:
            self.t0 = self.t_state = now
            self.get_logger().info(f'Ground truth đầu tiên: ({x:.3f}; {y:.3f}), '
                                   f'yaw {math.degrees(yaw):.2f}°')
        if now - self.t0 > self.timeout:
            self.finish(1, f'Hết giờ {self.timeout:.0f} s mô phỏng ở điểm {self.i + 1}')
            return
        if self.t_run is not None and self.last_xy is not None:
            self.distance += math.dist(self.last_xy, (x, y))
        self.last_xy = (x, y)

        if self.state == 'wait_tf':
            self.send(0.0, 0.0)
            if self.tf_buffer.can_transform(self.wait_tf, 'odom', Time()):
                self.get_logger().info(f't = {now:.1f} s: đã có TF {self.wait_tf} -> odom')
                self.state, self.t_state = 'wait', now
            return
        if self.state == 'wait':
            self.send(0.0, 0.0)
            if now - self.t_state >= self.start_wait:
                self.get_logger().info(f't = {now:.1f} s: bắt đầu chạy')
                self.state, self.t_state = 'turn', now
                self.t_run, self.wall_run = now, time.monotonic()
            return
        if self.state == 'end':
            self.send(0.0, 0.0)
            if now - self.t_state >= self.end_wait:
                sim = now - self.t_run
                wall = time.monotonic() - self.wall_run
                self.finish(0, f'Xong lộ trình: {self.distance:.1f} m, {sim:.1f} s mô phỏng, '
                               f'{wall:.1f} s thực, RTF trung bình {sim / wall:.3f}; dừng tại '
                               f'({x:.3f}; {y:.3f}), yaw {math.degrees(yaw):.1f}°')
            return

        gx, gy = self.points[self.i]
        dist = math.hypot(gx - x, gy - y)
        err = wrap(math.atan2(gy - y, gx - x) - yaw)
        if self.state == 'drive' and dist < self.tol:
            self.get_logger().info(f't = {now:.1f} s: tới điểm {self.i + 1}/{len(self.points)} '
                                   f'({gx}; {gy}), lệch {dist:.3f} m')
            self.i += 1
            if self.i == len(self.points):
                self.state, self.t_state = 'end', now
                self.send(0.0, 0.0)
                return
            self.state = 'turn'
            gx, gy = self.points[self.i]
            dist = math.hypot(gx - x, gy - y)
            err = wrap(math.atan2(gy - y, gx - x) - yaw)
        if self.state == 'turn':
            if abs(err) < TURN_DONE:
                self.state = 'drive'
            else:
                self.send(0.0, max(-self.max_w, min(self.max_w, TURN_GAIN * err)))
                return
        if abs(err) > TURN_START and dist > SLOW_DIST:
            self.state = 'turn'
            self.send(0.0, 0.0)
            return
        v = min(self.speed, max(0.05, 0.8 * dist))
        w = 0.0 if dist < SLOW_DIST else max(-self.max_w, min(self.max_w, HEADING_GAIN * err))
        self.send(v, w)


_stop_requested = False


def _stop(_sig, _frame):
    global _stop_requested
    _stop_requested = True


def main():
    # Tắt êm như scan_decimator.py (ROADMAP bài học 18): trình xử lý tín hiệu chỉ bật cờ.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, _stop)
    signal.signal(signal.SIGTERM, _stop)
    try:
        node = RouteDriver()
    except ValueError as e:
        print(f'[drive_route] LỖI: {e}', file=sys.stderr)
        rclpy.try_shutdown()
        sys.exit(1)
    try:
        while rclpy.ok() and not node.done and not _stop_requested:
            rclpy.spin_once(node, timeout_sec=0.1)
        if _stop_requested and not node.done:
            node.get_logger().info(f'Bị tắt ở điểm {node.i + 1}/{len(node.points)}')
        for _ in range(5):                     # gửi lệnh dừng chắc chắn tới bridge
            node.send(0.0, 0.0)
            time.sleep(0.02)
    except ExternalShutdownException:
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        code = node.exit_code
        node.destroy_node()
        rclpy.try_shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
