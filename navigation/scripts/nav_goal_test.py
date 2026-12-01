#!/usr/bin/env python3
"""Gửi lần lượt các đích NavigateToPose (khung map = world Gazebo) và ghi kết quả.

Chạy:  python3 nav_goal_test.py --ros-args -p use_sim_time:=true
Đích:  tham số goals = "x,y,yaw_deg;x,y,yaw_deg;..."
Sai số cuối tính bằng /ground_truth/odom (chỉ dùng để chấm điểm, không dùng điều khiển).
"""
import math
import time

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from nav_msgs.msg import Odometry, Path
from nav2_msgs.action import NavigateToPose
from action_msgs.msg import GoalStatus

DEFAULT_GOALS = "29.05,9.0,180;29.05,14.75,90;42.0,3.0,0"
STATUS = {GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED', GoalStatus.STATUS_ABORTED: 'ABORTED',
          GoalStatus.STATUS_CANCELED: 'CANCELED'}


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class Tester(Node):
    def __init__(self):
        super().__init__('nav_goal_test')
        self.declare_parameter('goals', DEFAULT_GOALS)
        self.declare_parameter('timeout', 300.0)
        self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.gt = None
        self.plan = None
        self.create_subscription(Odometry, '/ground_truth/odom', self._gt, 10)
        self.create_subscription(Path, '/plan', self._plan, 10)

    def _gt(self, msg):
        self.gt = msg.pose.pose

    def _plan(self, msg):
        if self.plan is None and msg.poses:
            self.plan = msg

    def spin_until(self, future, timeout):
        end = time.monotonic() + timeout
        while rclpy.ok() and not future.done() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.1)
        return future.done()

    def run_goal(self, idx, x, y, yaw_deg):
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = x
        goal.pose.pose.position.y = y
        yaw = math.radians(yaw_deg)
        goal.pose.pose.orientation.z = math.sin(yaw / 2)
        goal.pose.pose.orientation.w = math.cos(yaw / 2)

        self.plan = None
        last_fb = {}
        start_gt = self.gt

        def on_fb(fb):
            last_fb['fb'] = fb.feedback

        print(f'\n[{idx}] ĐÍCH ({x:.2f}; {y:.2f}; {yaw_deg:.0f}°)', flush=True)
        send = self.client.send_goal_async(goal, feedback_callback=on_fb)
        if not self.spin_until(send, 30.0) or not send.result().accepted:
            print(f'[{idx}] Goal bị từ chối', flush=True)
            return None
        handle = send.result()
        t0_sim = self.get_clock().now()
        t0 = time.monotonic()
        result = handle.get_result_async()
        last_print = t0
        timeout = self.get_parameter('timeout').value
        while rclpy.ok() and not result.done():
            rclpy.spin_once(self, timeout_sec=0.1)
            now = time.monotonic()
            if now - last_print > 3.0 and 'fb' in last_fb:
                fb = last_fb['fb']
                print(f'[{idx}]   còn {fb.distance_remaining:5.2f} m, recovery {fb.number_of_recoveries}',
                      flush=True)
                last_print = now
            if now - t0 > timeout:
                print(f'[{idx}] Quá {timeout:.0f} s, huỷ goal', flush=True)
                cancel = handle.cancel_goal_async()
                self.spin_until(cancel, 10.0)
                self.spin_until(result, 10.0)
                break
        sim_s = (self.get_clock().now() - t0_sim).nanoseconds / 1e9
        status = STATUS.get(result.result().status, str(result.result().status)) if result.done() else 'TIMEOUT'
        err_code = result.result().result.error_code if result.done() else -1
        rec = last_fb['fb'].number_of_recoveries if 'fb' in last_fb else 0
        plan_len = 0.0
        if self.plan:
            p = self.plan.poses
            plan_len = sum(math.dist((p[i].pose.position.x, p[i].pose.position.y),
                                     (p[i + 1].pose.position.x, p[i + 1].pose.position.y))
                           for i in range(len(p) - 1))
        rclpy.spin_once(self, timeout_sec=0.2)
        g = self.gt
        dxy = math.dist((g.position.x, g.position.y), (x, y)) if g else float('nan')
        dyaw = math.degrees(abs(math.atan2(math.sin(yaw_of(g.orientation) - yaw),
                                           math.cos(yaw_of(g.orientation) - yaw)))) if g else float('nan')
        row = dict(idx=idx, goal=(x, y, yaw_deg), status=status, error_code=err_code, sim_time_s=sim_s,
                   plan_len_m=plan_len, recoveries=rec, err_xy_cm=dxy * 100, err_yaw_deg=dyaw,
                   start=(start_gt.position.x, start_gt.position.y) if start_gt else None)
        print(f'[{idx}] {status} (code {err_code}) | {sim_s:.1f} s mô phỏng | đường A* {plan_len:.2f} m | '
              f'recovery {rec} | sai số cuối {dxy*100:.1f} cm, {dyaw:.1f}°', flush=True)
        return row


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = Tester()
    rows = []
    try:
        if not node.client.wait_for_server(timeout_sec=20.0):
            raise RuntimeError('Không thấy action /navigate_to_pose')
        end = time.monotonic() + 10
        while node.gt is None and time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
        goals = [tuple(float(v) for v in g.split(',')) for g in node.get_parameter('goals').value.split(';') if g]
        for i, (x, y, yaw) in enumerate(goals, 1):
            row = node.run_goal(i, x, y, yaw)
            rows.append(row)
            if row is None or row['status'] != 'SUCCEEDED':
                print('Dừng, không gửi đích tiếp theo.', flush=True)
                break
        print('\n=== TỔNG KẾT ===')
        for r in rows:
            if r:
                print(r)
    except KeyboardInterrupt:
        print('Người dùng dừng.')
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
