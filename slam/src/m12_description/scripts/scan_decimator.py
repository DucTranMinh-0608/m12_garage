#!/usr/bin/env python3
"""Phát /scan (360 tia) từ /scan_full (gpu_lidar render 2880 tia).

gpu_lidar một hàng tia chếch xuống nửa texel của cubemap render. Render nhiều tia hơn thì cubemap
lớn hơn và độ chếch nhỏ lại (360 tia: 0,448°; 2880 tia: 0,055°; slam/docs/ROADMAP.md bài học 2).
Node này lấy mỗi tia thứ k = len(ranges) / samples (tia thật, không nội suy): góc đầu giữ nguyên,
bước góc nhân k, cùng frame và tem thời gian.

Tham số: input (/scan_full), output (/scan), samples (360, số tia ra).
"""
import signal

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.signals import SignalHandlerOptions
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


class ScanDecimator(Node):
    def __init__(self):
        super().__init__('scan_decimator')
        self.declare_parameter('input', '/scan_full')
        self.declare_parameter('output', '/scan')
        self.declare_parameter('samples', 360)
        self.samples = int(self.get_parameter('samples').value)
        if self.samples <= 0:
            raise ValueError(f'samples phải > 0, đang là {self.samples}')
        self.pub = self.create_publisher(LaserScan, self.get_parameter('output').value, 10)
        self.create_subscription(LaserScan, self.get_parameter('input').value, self.on_scan,
                                 qos_profile_sensor_data)
        self.warned = False

    def on_scan(self, msg):
        n = len(msg.ranges)
        if n == 0 or n % self.samples:
            if not self.warned:
                self.get_logger().error(f'{n} tia không chia hết cho {self.samples}: bỏ qua scan')
                self.warned = True
            return
        k = n // self.samples
        out = LaserScan()
        out.header = msg.header
        out.angle_min = msg.angle_min
        out.angle_increment = msg.angle_increment * k
        out.angle_max = msg.angle_min + out.angle_increment * (self.samples - 1)
        out.time_increment = msg.time_increment * k
        out.scan_time = msg.scan_time
        out.range_min, out.range_max = msg.range_min, msg.range_max
        out.ranges = msg.ranges[::k]
        if len(msg.intensities) == n:
            out.intensities = msg.intensities[::k]
        self.pub.publish(out)


_stop_requested = False


def _stop(_sig, _frame):
    global _stop_requested
    _stop_requested = True


def main():
    # Tắt êm khi launch tắt (Phase 2). Trình xử lý tín hiệu chỉ bật cờ, vòng spin tự thoát:
    # - trình xử lý mặc định của rclpy huỷ context ngay giữa lúc spin -> RCLError, mã 1;
    # - ném KeyboardInterrupt từ trình xử lý tín hiệu có thể rơi vào giữa lúc pybind11 chuyển
    #   message -> RuntimeError, mã 1;
    # - Ctrl-C ở terminal gửi SIGINT cho cả nhóm tiến trình rồi launch gửi thêm một SIGINT: cờ
    #   bật nhiều lần cũng không sao.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, _stop)
    signal.signal(signal.SIGTERM, _stop)
    node = ScanDecimator()
    try:
        while rclpy.ok() and not _stop_requested:
            rclpy.spin_once(node, timeout_sec=0.1)
    except ExternalShutdownException:
        pass
    finally:
        # Lúc kết thúc, Python trả trình xử lý tín hiệu viết bằng Python về mặc định; SIGINT thứ
        # hai của launch tới đúng lúc đó sẽ giết tiến trình (mã -2). SIG_IGN thì được giữ nguyên.
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
