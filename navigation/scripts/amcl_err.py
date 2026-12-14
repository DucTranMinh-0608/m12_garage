#!/usr/bin/env python3
"""Đo sai số định vị AMCL mỗi khi một đích NavigateToPose báo SUCCEEDED.

So vị trí AMCL ước lượng (TF map -> base_footprint) với vị trí thật /ground_truth/odom
(chỉ có trong mô phỏng, chỉ dùng để chấm điểm, không đưa vào Nav2).
In một dòng cho mỗi đích và lưu tất cả ra file JSON khi dừng bằng Ctrl+C.

Chạy (trước khi gửi đích, ví dụ bằng nav_goal_test.py):
  python3 amcl_err.py <file_ra.json>

Mỗi dòng: amcl (x, y), gt (x, y), err_cm = khoảng cách AMCL–thật, err_yaw_deg = lệch hướng AMCL–thật.
Các đích đã kết thúc từ trước khi script chạy (còn trong action status) được bỏ qua.
"""
import json
import math
import signal
import sys

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener
from action_msgs.msg import GoalStatus, GoalStatusArray
from nav_msgs.msg import Odometry

TERMINAL = (GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_ABORTED, GoalStatus.STATUS_CANCELED)


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class AmclError(Node):
    def __init__(self):
        super().__init__('amcl_err', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.rows, self.done, self.gt = [], set(), None
        self.first_status = True
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(Odometry, '/ground_truth/odom', self.on_gt, 50)
        qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(GoalStatusArray, '/navigate_to_pose/_action/status', self.on_status, qos)

    def on_gt(self, msg):
        self.gt = msg.pose.pose

    def on_status(self, msg):
        for s in msg.status_list:
            gid = bytes(s.goal_info.goal_id.uuid).hex()
            if gid in self.done:
                continue
            if self.first_status and s.status in TERMINAL:
                self.done.add(gid)          # đích cũ, đã xong trước khi script chạy
            elif s.status == GoalStatus.STATUS_SUCCEEDED:
                self.done.add(gid)
                self.measure()
        self.first_status = False

    def measure(self):
        if self.gt is None:
            print('Chưa có /ground_truth/odom, bỏ qua đích này', flush=True)
            return
        try:
            tf = self.tf_buffer.lookup_transform('map', 'base_footprint', Time())
        except Exception as e:  # noqa: BLE001  (tf2 có nhiều loại lỗi)
            print('Không tra được TF map -> base_footprint:', e, flush=True)
            return
        a, g = tf.transform, self.gt
        ax, ay, ayaw = a.translation.x, a.translation.y, yaw_of(a.rotation)
        gx, gy, gyaw = g.position.x, g.position.y, yaw_of(g.orientation)
        dyaw = math.degrees(math.atan2(math.sin(ayaw - gyaw), math.cos(ayaw - gyaw)))
        row = dict(n=len(self.rows) + 1, amcl=(round(ax, 3), round(ay, 3)), gt=(round(gx, 3), round(gy, 3)),
                   err_cm=round(math.hypot(ax - gx, ay - gy) * 100, 1), err_yaw_deg=round(dyaw, 1))
        self.rows.append(row)
        print('AMCL', row, flush=True)


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(1)
    out = sys.argv[1]
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = AmclError()
    stop = {'v': False}
    signal.signal(signal.SIGINT, lambda *_: stop.update(v=True))
    signal.signal(signal.SIGTERM, lambda *_: stop.update(v=True))
    print('Đang đo, Ctrl+C để dừng và lưu.', flush=True)
    try:
        while not stop['v']:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        with open(out, 'w') as f:
            json.dump(node.rows, f, indent=1)
        print(f'Đã lưu {out}: {len(node.rows)} đích', flush=True)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
