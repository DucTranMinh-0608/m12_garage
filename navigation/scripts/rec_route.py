#!/usr/bin/env python3
"""Ghi dữ liệu một lộ trình Nav2 để vẽ bản đồ (plot_route.py) và chụp ảnh Gazebo.

Ghi:
  - /ground_truth/odom (5 Hz), gắn số thứ tự chặng (leg)       -> quỹ đạo thật, chỉ để chấm điểm
  - /plan đầu tiên của mỗi goal NavigateToPose                 -> đường A*
  - thời điểm bắt đầu / SUCCEEDED của mỗi goal
Chụp GUI Gazebo (dịch vụ /gui/screenshot) lúc bắt đầu và khi mỗi goal SUCCEEDED (cần GUI Gazebo đang mở).

Chạy (trước khi gửi goal, ví dụ bằng nav_goal_test.py); dừng bằng Ctrl+C để lưu route_data.json:
  python3 rec_route.py <thư_mục_ra> [tên_ảnh_1,tên_ảnh_2,...] [--no-shot]
"""
import json
import os
import shutil
import signal
import subprocess
import sys
import tempfile
import time

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from action_msgs.msg import GoalStatus, GoalStatusArray
from nav_msgs.msg import Odometry, Path

GZ_ENV = dict(os.environ, GZ_PARTITION=os.environ.get('GZ_PARTITION', 'm12_garage'))
ODOM_PERIOD = 0.2  # s


def gazebo_shot(out_dir, name):
    """Chụp GUI Gazebo vào <out_dir>/<name>.png. Trả về True nếu thành công."""
    tmp = tempfile.mkdtemp()
    try:
        subprocess.run(['gz', 'service', '-s', '/gui/screenshot', '--reqtype', 'gz.msgs.StringMsg',
                        '--reptype', 'gz.msgs.Boolean', '--timeout', '5000', '--req', f'data: "{tmp}"'],
                       env=GZ_ENV, capture_output=True, timeout=10)
        for _ in range(30):
            files = [f for f in os.listdir(tmp) if f.endswith('.png')]
            if files:
                time.sleep(0.5)  # chờ GUI ghi xong file
                shutil.move(os.path.join(tmp, files[0]), os.path.join(out_dir, name + '.png'))
                print('Đã chụp', name, flush=True)
                return True
            time.sleep(0.2)
    except (OSError, subprocess.TimeoutExpired):
        pass
    finally:
        shutil.rmtree(tmp, ignore_errors=True)
    print('Chụp thất bại', name, flush=True)
    return False


class RouteRecorder(Node):
    def __init__(self, out_dir, shot_names, shots):
        super().__init__('rec_route', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.out_dir, self.shot_names, self.shots = out_dir, shot_names, shots
        self.traj, self.plans, self.events = [], [], []
        self.seen_ids, self.done_ids = set(), set()
        self.last_t = -1.0
        self.leg = 0
        self.need_first_plan = False
        self.create_subscription(Odometry, '/ground_truth/odom', self.on_odom, 50)
        self.create_subscription(Path, '/plan', self.on_plan, 10)
        status_qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(GoalStatusArray, '/navigate_to_pose/_action/status', self.on_status, status_qos)

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def on_odom(self, msg):
        t = self.now()
        if t - self.last_t >= ODOM_PERIOD:
            self.last_t = t
            p = msg.pose.pose.position
            self.traj.append((t, p.x, p.y, self.leg))

    def on_plan(self, msg):
        if self.need_first_plan and msg.poses:
            self.plans.append({'leg': self.leg,
                               'xy': [(q.pose.position.x, q.pose.position.y) for q in msg.poses]})
            self.need_first_plan = False

    def on_status(self, msg):
        for s in msg.status_list:
            gid = bytes(s.goal_info.goal_id.uuid).hex()
            if s.status == GoalStatus.STATUS_EXECUTING and gid not in self.seen_ids:
                self.seen_ids.add(gid)
                self.leg += 1
                self.need_first_plan = True
                self.events.append({'leg': self.leg, 'start': self.now()})
                print(f'Chặng {self.leg} bắt đầu', flush=True)
            elif s.status == GoalStatus.STATUS_SUCCEEDED and gid in self.seen_ids and gid not in self.done_ids:
                self.done_ids.add(gid)
                self.events.append({'leg': self.leg, 'succeeded': self.now()})
                print(f'Chặng {self.leg} SUCCEEDED', flush=True)
                k = len(self.done_ids) - 1
                if self.shots and k < len(self.shot_names):
                    gazebo_shot(self.out_dir, self.shot_names[k])

    def save(self):
        path = os.path.join(self.out_dir, 'route_data.json')
        with open(path, 'w') as f:
            json.dump({'traj': self.traj, 'plans': self.plans, 'events': self.events}, f)
        print(f'Đã lưu {path}: {len(self.traj)} điểm, {len(self.plans)} đường A*', flush=True)


def main():
    args = [a for a in sys.argv[1:] if not a.startswith('--')]
    shots = '--no-shot' not in sys.argv
    if not args:
        print(__doc__)
        sys.exit(1)
    out_dir = args[0]
    shot_names = args[1].split(',') if len(args) > 1 else []
    os.makedirs(out_dir, exist_ok=True)

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = RouteRecorder(out_dir, shot_names, shots)
    stop = {'v': False}
    signal.signal(signal.SIGINT, lambda *_: stop.update(v=True))
    signal.signal(signal.SIGTERM, lambda *_: stop.update(v=True))
    time.sleep(1.0)
    if shots:
        gazebo_shot(out_dir, '00_start_gazebo')
    print('Đang ghi, Ctrl+C để dừng và lưu.', flush=True)
    try:
        while not stop['v']:
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        node.save()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
