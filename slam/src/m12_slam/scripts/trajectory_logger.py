#!/usr/bin/env python3
"""Ghi quỹ đạo ước lượng khi chạy SLAM trên rosbag; khi bag hết thì lưu bản đồ và posegraph.

Với mỗi /scan: tra TF `global_frame -> base_frame` đúng tem thời gian của scan (chờ tới khi SLAM đã
phát map -> odom đủ mới) và ghi một dòng `t,x,y,yaw` vào `output` (CSV). Node chỉ đọc /scan và /tf,
không đọc ground truth.

Nếu `pose_output` khác rỗng: ghi thêm mọi tin trên `pose_topic` (mặc định /pose, PoseWithCovarianceStamped
slam_toolbox phát sau mỗi scan nó xử lý) thành dòng `t,x,y,yaw,var_x,var_y,var_yaw` (Phase 5). Dòng đầu cho
biết lúc slam_toolbox thật sự bắt đầu định vị: trước đó nó vẫn phát map -> odom đơn vị.

Khi không còn scan mới trong `idle_timeout` giây thực (bag đã phát hết) và hàng đợi đã xử lý xong:
  - nếu `map_prefix` khác rỗng: lấy bản đồ qua `<slam_node>/dynamic_map`, ghi <map_prefix>.pgm/.yaml
    (trinary như map_saver_cli, free_thresh 0.196, ROADMAP bài học 7); gọi `<slam_node>/serialize_map`
    để ghi <map_prefix>.posegraph/.data;
  - rồi thoát (mapping_from_bag.launch.py tắt cả hệ khi node này kết thúc).
Bị tắt giữa chừng (Ctrl-C) thì chỉ đóng file CSV, không lưu bản đồ.

Thoát 0 nếu ghi được quỹ đạo (và lưu bản đồ, nếu có yêu cầu), 1 nếu không.

Ví dụ (mapping_from_bag.launch.py tự chạy):
  ros2 run m12_slam trajectory_logger.py --ros-args -p use_sim_time:=true \\
      -p output:=/tmp/traj.csv -p map_prefix:=/tmp/map
"""
import math
import os
import signal
import sys
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.srv import GetMap
from rclpy.clock import Clock, ClockType
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

# Ngưỡng của map_saver_cli (trinary): ô chưa biết ghi 205 -> 1 - 205/255 = 0,19608 >= 0,196 nên
# map_server đọc lại là chưa biết. Với 0,25, ô chưa biết bị đọc thành ô trống (bài học 7).
FREE_THRESH = 0.196
OCC_THRESH = 0.65
STALE_WALL = 10.0       # s thực: scan không tra được TF sau chừng này thì bỏ (vd. trước map -> odom đầu)


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))


def write_map(prefix, grid):
    """Ghi OccupancyGrid thành <prefix>.pgm/.yaml định dạng map_server (trinary, như map_saver_cli).

    Ngưỡng như map_saver_cli: giá trị >= 65 là vật cản (0), 0..25 là trống (254), còn lại và -1 là
    chưa biết (205).
    """
    info = grid.info
    w, h = info.width, info.height
    data = grid.data
    pix = bytearray(w * h)
    for j in range(h):                           # dòng 0 của grid = y nhỏ nhất = dòng cuối của ảnh
        src = data[j * w:(j + 1) * w]
        row = (h - 1 - j) * w
        for i, v in enumerate(src):
            pix[row + i] = 205 if v < 0 else (0 if v >= 65 else (254 if v <= 25 else 205))
    with open(prefix + '.pgm', 'wb') as f:
        f.write(f'P5\n{w} {h}\n255\n'.encode() + bytes(pix))
    o = info.origin.position
    # slam_toolbox (Karto) làm tròn toạ độ về TÂM ô, còn origin của OccupancyGrid là GÓC ô: ảnh bản đồ
    # bị dời +nửa ô theo x và y so với khung map thật (ROADMAP bài học 24). Trừ nửa ô để ảnh khớp khung
    # map, tức khớp world (D6) và khớp posegraph.
    ox, oy = o.x - info.resolution / 2, o.y - info.resolution / 2
    with open(prefix + '.yaml', 'w') as f:
        f.write(f'image: {os.path.basename(prefix)}.pgm\nmode: trinary\n'
                f'resolution: {info.resolution:.6g}\norigin: [{ox:.6f}, {oy:.6f}, '
                f'{yaw_of(info.origin.orientation):.6f}]\nnegate: 0\n'
                f'occupied_thresh: {OCC_THRESH}\nfree_thresh: {FREE_THRESH}\n')
    return w, h


class TrajectoryLogger(Node):
    def __init__(self):
        super().__init__('trajectory_logger')
        self.declare_parameter('output', 'trajectory.csv')
        self.declare_parameter('global_frame', 'map')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('map_prefix', '')
        self.declare_parameter('slam_node', '/slam_toolbox')
        self.declare_parameter('idle_timeout', 15.0)     # s thực; > 2 x map_update_interval (5 s)
        self.declare_parameter('pose_output', '')
        self.declare_parameter('pose_topic', '/pose')
        self.out_path = os.path.abspath(self.get_parameter('output').value)
        self.gframe = self.get_parameter('global_frame').value
        self.bframe = self.get_parameter('base_frame').value
        self.map_prefix = self.get_parameter('map_prefix').value
        self.slam_node = self.get_parameter('slam_node').value.rstrip('/')
        self.idle = float(self.get_parameter('idle_timeout').value)
        os.makedirs(os.path.dirname(self.out_path), exist_ok=True)
        self.out = open(self.out_path, 'w')
        self.out.write('t,x,y,yaw\n')

        self.buffer = Buffer(cache_time=Duration(seconds=120))
        self.listener = TransformListener(self.buffer, self)
        self.create_subscription(LaserScan, '/scan', self.on_scan, qos_profile_sensor_data)
        self.pose_out = None
        pose_path = self.get_parameter('pose_output').value
        if pose_path:
            self.pose_out = open(os.path.abspath(pose_path), 'w')
            self.pose_out.write('t,x,y,yaw,var_x,var_y,var_yaw\n')
            self.create_subscription(PoseWithCovarianceStamped, self.get_parameter('pose_topic').value,
                                     self.on_pose, 50)
        self.queue = []                 # [(tem Time, giờ thực khi nhận)]
        self.n_rows = self.n_dropped = 0
        self.last_scan_wall = None
        self.last_progress_wall = time.monotonic()
        self.idle_reached = False
        self.exit_code = 0
        self.create_timer(0.05, self.on_timer, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info(f'Ghi {self.gframe} -> {self.bframe} tại mỗi /scan vào {self.out_path}')

    def on_scan(self, msg):
        self.queue.append((Time.from_msg(msg.header.stamp), time.monotonic()))
        self.last_scan_wall = time.monotonic()

    def on_pose(self, msg):
        if self.pose_out is None or self.pose_out.closed:
            return
        p, c = msg.pose.pose, msg.pose.covariance
        self.pose_out.write(f'{Time.from_msg(msg.header.stamp).nanoseconds * 1e-9:.6f},{p.position.x:.6f},'
                            f'{p.position.y:.6f},{yaw_of(p.orientation):.6f},{c[0]:.6g},{c[7]:.6g},'
                            f'{c[35]:.6g}\n')

    def on_timer(self):
        if self.idle_reached:
            return
        now = time.monotonic()
        while self.queue:
            stamp, recv = self.queue[0]
            if self.buffer.can_transform(self.gframe, self.bframe, stamp):
                tf = self.buffer.lookup_transform(self.gframe, self.bframe, stamp)
                tr, q = tf.transform.translation, tf.transform.rotation
                self.out.write(f'{stamp.nanoseconds * 1e-9:.6f},{tr.x:.6f},{tr.y:.6f},'
                               f'{yaw_of(q):.6f}\n')
                self.n_rows += 1
            elif now - recv > STALE_WALL and (len(self.queue) > 1 or now - self.last_scan_wall
                                              > STALE_WALL):
                self.n_dropped += 1
            else:
                break
            self.queue.pop(0)
            self.last_progress_wall = now
        if self.last_scan_wall is not None and now - self.last_scan_wall > self.idle \
                and now - self.last_progress_wall > self.idle:
            self.idle_reached = True      # main() gọi finish() ngoài callback (cần spin riêng)

    def call(self, srv_type, name, request, timeout=30.0):
        cli = self.create_client(srv_type, name)
        if not cli.wait_for_service(timeout_sec=timeout):
            raise RuntimeError(f'không có service {name}')
        fut = cli.call_async(request)
        rclpy.spin_until_future_complete(self, fut, timeout_sec=timeout)
        if fut.result() is None:
            raise RuntimeError(f'{name} không trả lời sau {timeout:.0f} s')
        return fut.result()

    def close_csv(self):
        if self.pose_out is not None and not self.pose_out.closed:
            self.pose_out.close()
        if self.out.closed:
            return
        self.out.close()
        self.get_logger().info(f'Quỹ đạo: {self.n_rows} dòng, bỏ {self.n_dropped} scan '
                               f'(không có TF), còn {len(self.queue)} trong hàng đợi')
        if self.n_rows == 0:
            self.exit_code = 1

    def save_map(self):
        prefix = os.path.abspath(self.map_prefix)
        try:
            res = self.call(GetMap, f'{self.slam_node}/dynamic_map', GetMap.Request())
            w, h = write_map(prefix, res.map)
            self.get_logger().info(f'Bản đồ {w} x {h} ô -> {prefix}.pgm/.yaml')
            from slam_toolbox.srv import SerializePoseGraph
            req = SerializePoseGraph.Request()
            req.filename = prefix
            r = self.call(SerializePoseGraph, f'{self.slam_node}/serialize_map', req, timeout=120.0)
            self.get_logger().info(f'Posegraph -> {prefix}.posegraph/.data (result={r.result})')
            if r.result != 0:
                self.exit_code = 1
        except RuntimeError as e:
            self.get_logger().error(f'Lưu bản đồ lỗi: {e}')
            self.exit_code = 1


_stop_requested = False


def _stop(_sig, _frame):
    global _stop_requested
    _stop_requested = True


def main():
    # Tắt êm như scan_decimator.py (ROADMAP bài học 18).
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, _stop)
    signal.signal(signal.SIGTERM, _stop)
    node = TrajectoryLogger()
    try:
        while rclpy.ok() and not node.idle_reached and not _stop_requested:
            rclpy.spin_once(node, timeout_sec=0.1)
        node.close_csv()
        if node.idle_reached and node.map_prefix and not _stop_requested:
            node.save_map()
    except ExternalShutdownException:
        node.close_csv()
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        signal.signal(signal.SIGTERM, signal.SIG_IGN)
        code = node.exit_code
        node.destroy_node()
        rclpy.try_shutdown()
    sys.exit(code)


if __name__ == '__main__':
    main()
