#!/usr/bin/env python3
"""Smoke test phần SLAM hầm B2 (Phase 6): một lệnh kiểm hệ bàn giao chạy được trên máy này.

Các bước:
  1. File bản đồ: maps/b2_garage.{pgm,yaml,posegraph,data}, maps/b2_structure.{pgm,yaml} có đủ;
     nav2_map_server nạp được cả hai yaml (free_thresh 0.196, kích thước khớp ảnh pgm).
  2. Mở localization.launch.py không GUI, không rviz (trừ khi --gui-engine), robot thả ở home,
     GZ_PARTITION và ROS_DOMAIN_ID riêng, nên không đụng hệ khác đang chạy.
  3. Kiểm: engine sensor (và GUI) đã nạp đúng thư viện; 28 xe + m12_robot; tần số topic theo giờ mô
     phỏng; cây TF (mỗi frame đúng cha); /map của slam_toolbox; /robot_description; vị trí
     map -> base_footprint so với /ground_truth/odom; lidar đo đúng tường đông (3,6 m) và tường nam
     (3,0 m) ở home.
  4. Lái thẳng 1,5 m bằng /cmd_vel (Twist): robot chạy, odom và định vị bám ground truth.
  5. SIGINT launch: thoát mã 0, 0 dòng [ERROR], không còn tiến trình nào của partition.

Dùng:
  ros2 run m12_slam smoke_test.py                               # mặc định repo: sensor ogre2, GPU
  ros2 run m12_slam smoke_test.py --engine ogre --cpu-render    # máy ảo (D9), sensor ogre
  ros2 run m12_slam smoke_test.py --engine ogre2 --cpu-render --gui-engine ogre    # kèm GUI
Tham số: --engine ogre|ogre2 (sensor), --cpu-render, --gui-engine none|ogre|ogre2,
  --domain N (mặc định 100 + pid % 100), --partition P, --log-dir D (mặc định /tmp/m12_smoke_<P>),
  --startup-timeout S (giây thực, mặc định 240).

Thoát 0 khi mọi mục PASS, 1 nếu có mục FAIL, 2 nếu tham số sai. Kết quả in ra và ghi
<log-dir>/result.txt; log của launch ở <log-dir>/launch.log.

Giới hạn: --cpu-render và GUI cần DISPLAY (ROADMAP bài học 1). ground truth chỉ dùng để chấm điểm.
"""
import argparse
import math
import os
import re
import signal
import subprocess
import sys
import time

HOME_POSE = (42.0, 3.0, 0.0)          # = robot.launch.py; ở home tường đông cách 3,6 m, tường nam 3,0 m
WALL_EAST, WALL_SOUTH = 3.6, 3.0
EXPECTED_PARENT = {'odom': 'map', 'wheel_odom': 'odom', 'base_footprint': 'wheel_odom',
                   'base_link': 'base_footprint', 'lidar_link': 'base_link', 'imu_link': 'base_link'}
# topic: (tần số nhỏ nhất, lớn nhất) theo giờ mô phỏng
RATES = {'/scan': (9.0, 11.0), '/scan_full': (9.0, 11.0), '/odom': (20.0, 1000.0),
         '/imu': (90.0, 110.0), '/joint_states': (1.0, 55.0), '/ground_truth/odom': (20.0, 1000.0)}


class Report:
    def __init__(self):
        self.rows = []

    def add(self, name, ok, detail=''):
        self.rows.append((name, bool(ok), detail))
        print(f'[smoke] {"PASS" if ok else "FAIL"}  {name}: {detail}', flush=True)
        return ok

    @property
    def ok(self):
        return bool(self.rows) and all(r[1] for r in self.rows)

    def text(self):
        lines = [f'{"PASS" if ok else "FAIL"}  {n}: {d}' for n, ok, d in self.rows]
        n_fail = sum(not r[1] for r in self.rows)
        lines.append(f'KẾT QUẢ: {"PASS" if self.ok else "FAIL"} ({len(self.rows) - n_fail}/'
                     f'{len(self.rows)} mục đạt)')
        return '\n'.join(lines)


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def angdiff(a, b):
    return (a - b + math.pi) % (2.0 * math.pi) - math.pi


def pgm_size(path):
    """(rộng, cao) của ảnh PGM nhị phân (P5)."""
    with open(path, 'rb') as f:
        data = f.read(512)
    tokens = re.sub(rb'#[^\n]*\n', b' ', data).split()
    if tokens[0] != b'P5':
        raise ValueError(f'{path}: không phải PGM P5')
    return int(tokens[1]), int(tokens[2])


def partition_pids(partition):
    """PID các tiến trình (của người dùng này, trừ chính script) có GZ_PARTITION = partition.
    Lọc theo môi trường, không theo dòng lệnh (ROADMAP bài học 35)."""
    me = os.getpid()
    out = []
    key = b'GZ_PARTITION=' + partition.encode()
    for d in os.listdir('/proc'):
        if not d.isdigit() or int(d) == me:
            continue
        try:
            with open(f'/proc/{d}/environ', 'rb') as f:
                if key in f.read().split(b'\0'):
                    out.append(int(d))
        except OSError:
            continue
    return out


def cmdline(pid):
    try:
        with open(f'/proc/{pid}/cmdline', 'rb') as f:
            return [a.decode(errors='replace') for a in f.read().split(b'\0') if a]
    except OSError:
        return []


def loaded_engines(pid):
    """Engine render đã nạp trong tiến trình: tập con của {'ogre', 'ogre2'}."""
    found = set()
    try:
        with open(f'/proc/{pid}/maps') as f:
            for line in f:
                m = re.search(r'libgz-rendering\d*-(ogre2?)\.so', line)
                if m:
                    found.add(m.group(1))
    except OSError:
        pass
    return found


def gz_sim_procs(partition):
    """{'server': [pid], 'gui': [pid]} các tiến trình `gz sim` của partition."""
    # `gz` là script Ruby, tự ghi lại cmdline thành một chuỗi liền "gz sim -s ..." (không có \0 giữa
    # các tham số). Tiến trình gz_guard.py chạy nó có cmdline tách đúng nhưng không nạp engine: bỏ qua.
    res = {'server': [], 'gui': []}
    for pid in partition_pids(partition):
        line = ' '.join(cmdline(pid))
        if 'gz_guard' in line or not re.match(r'^(\S*/)?gz sim\b', line):
            continue
        tokens = line.split()
        if '-s' in tokens:
            res['server'].append(pid)
        elif '-g' in tokens:
            res['gui'].append(pid)
    return res


def parse_args():
    p = argparse.ArgumentParser(description='Smoke test phần SLAM hầm B2 (xem đầu file).')
    p.add_argument('--engine', choices=('ogre', 'ogre2'), default='ogre2',
                   help='engine của sensor (mặc định ogre2 như repo)')
    p.add_argument('--cpu-render', action='store_true',
                   help='server render bằng CPU (máy ảo GPU ảo, D9); cần DISPLAY')
    p.add_argument('--gui-engine', choices=('none', 'ogre', 'ogre2'), default='none',
                   help='mở GUI Gazebo với engine này (mặc định none: không GUI)')
    p.add_argument('--domain', type=int, default=100 + os.getpid() % 100)
    p.add_argument('--partition', default='')
    p.add_argument('--log-dir', default='')
    p.add_argument('--startup-timeout', type=float, default=240.0)
    return p.parse_args()


class Checker:
    """Node rclpy đọc topic và TF của hệ đang chạy."""

    def __init__(self):
        import rclpy
        from rclpy.node import Node
        from rclpy.parameter import Parameter
        from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy,
                               qos_profile_sensor_data)
        from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
        from nav_msgs.msg import OccupancyGrid, Odometry
        from rosgraph_msgs.msg import Clock
        from sensor_msgs.msg import Imu, JointState, LaserScan
        from std_msgs.msg import String
        from tf2_ros import Buffer, TransformListener

        self.rclpy = rclpy
        self.node = Node('m12_smoke_test',
                         parameter_overrides=[Parameter('use_sim_time', value=True)])
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.stamps = {t: [] for t in RATES}
        self.last = {}
        self.recording = False
        self.sim_now = None
        self.scans = []
        self.map_msg = None
        self.robot_description = None
        self.pose_count = 0
        types = {'/scan': LaserScan, '/scan_full': LaserScan, '/odom': Odometry, '/imu': Imu,
                 '/joint_states': JointState, '/ground_truth/odom': Odometry}
        for topic, typ in types.items():
            self.node.create_subscription(typ, topic, self._cb(topic), qos_profile_sensor_data)
        self.node.create_subscription(Clock, '/clock', self._on_clock, qos_profile_sensor_data)
        self.node.create_subscription(OccupancyGrid, '/map', self._on_map, latched)
        self.node.create_subscription(String, '/robot_description', self._on_desc, latched)
        self.node.create_subscription(PoseWithCovarianceStamped, '/pose', self._on_pose, 10)
        self.cmd_pub = self.node.create_publisher(Twist, '/cmd_vel', 10)
        self.Twist = Twist
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self.node)

    def _cb(self, topic):
        def cb(msg):
            self.last[topic] = msg
            if self.recording:
                st = msg.header.stamp
                self.stamps[topic].append(st.sec + st.nanosec * 1e-9)
            if topic == '/scan':
                self.scans = (self.scans + [msg])[-10:]
        return cb

    def _on_clock(self, msg):
        self.sim_now = msg.clock.sec + msg.clock.nanosec * 1e-9

    def _on_map(self, msg):
        self.map_msg = msg

    def _on_desc(self, msg):
        self.robot_description = msg.data

    def _on_pose(self, _msg):
        self.pose_count += 1

    def spin_until(self, cond, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if cond():
                return True
            self.rclpy.spin_once(self.node, timeout_sec=0.05)
        return cond()

    def spin_for_sim(self, seconds, wall_timeout):
        """Spin tới khi giờ mô phỏng tăng `seconds`; trả về (Δsim, Δwall)."""
        self.spin_until(lambda: self.sim_now is not None, wall_timeout)
        # Xả các tin /clock dồn trong hàng đợi lúc không spin (ví dụ khi chạy `gz model --list`),
        # nếu không thì mốc đầu bị cũ và RTF đo ra lớn hơn thật.
        self.spin_until(lambda: False, 0.5)
        t0, w0 = self.sim_now, time.monotonic()
        if t0 is None:
            return 0.0, 0.0
        self.spin_until(lambda: self.sim_now - t0 >= seconds, wall_timeout)
        return self.sim_now - t0, time.monotonic() - w0

    def lookup(self, parent, child, stamp=None):
        from rclpy.time import Time
        try:
            t = self.tf_buffer.lookup_transform(
                parent, child, Time() if stamp is None else Time.from_msg(stamp))
        except Exception:  # noqa: BLE001 — tf2 ném nhiều kiểu lỗi
            return None
        tr = t.transform.translation
        return tr.x, tr.y, yaw_of(t.transform.rotation)

    def tf_parents(self):
        import yaml
        try:
            data = yaml.safe_load(self.tf_buffer.all_frames_as_yaml()) or {}
        except Exception:  # noqa: BLE001
            return {}
        return {k: v.get('parent') for k, v in data.items() if isinstance(v, dict)}

    def pose_vs_gt(self):
        """(sai số vị trí m, sai số yaw độ) giữa map -> base_footprint và ground truth mới nhất."""
        gt = self.last.get('/ground_truth/odom')
        if gt is None:
            return None
        est = None
        # TF có thể chưa có đúng tem của gt: thử vài lần trong 2 s
        end = time.monotonic() + 2.0
        while est is None and time.monotonic() < end:
            est = self.lookup('map', 'base_footprint', gt.header.stamp)
            if est is None:
                self.rclpy.spin_once(self.node, timeout_sec=0.05)
        if est is None:
            return None
        p = gt.pose.pose
        return (math.hypot(est[0] - p.position.x, est[1] - p.position.y),
                abs(math.degrees(angdiff(est[2], yaw_of(p.orientation)))))

    def destroy(self):
        self.node.destroy_node()


def check_maps(rep, root, env, log_dir):
    maps = os.path.join(root, 'slam', 'maps')
    need = [f'b2_garage.{e}' for e in ('pgm', 'yaml', 'posegraph', 'data')] + \
           [f'b2_structure.{e}' for e in ('pgm', 'yaml')]
    missing = [n for n in need if not os.path.isfile(os.path.join(maps, n))]
    rep.add('File bản đồ', not missing,
            f'thiếu {", ".join(missing)}' if missing else f'đủ {len(need)} file trong {maps}')
    if missing:
        return
    import rclpy
    from lifecycle_msgs.srv import ChangeState
    from nav_msgs.msg import OccupancyGrid
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    import yaml

    node = rclpy.create_node('m12_smoke_maps')
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
    try:
        for name in ('b2_garage', 'b2_structure'):
            ypath = os.path.join(maps, f'{name}.yaml')
            with open(ypath) as f:
                meta = yaml.safe_load(f)
            w, h = pgm_size(os.path.join(maps, meta['image']))
            topic = f'/m12_smoke/{name}'
            got = []
            sub = node.create_subscription(OccupancyGrid, topic, got.append, latched)
            logf = open(os.path.join(log_dir, f'map_server_{name}.log'), 'w')
            proc = subprocess.Popen(
                ['ros2', 'run', 'nav2_map_server', 'map_server', '--ros-args',
                 '-r', f'__node:=m12_smoke_map_server_{name}',
                 '-p', f'yaml_filename:={ypath}', '-p', f'topic_name:={topic}'],
                env=env, stdout=logf, stderr=subprocess.STDOUT, start_new_session=True)
            ok, detail = False, ''
            try:
                cli = node.create_client(ChangeState,
                                         f'/m12_smoke_map_server_{name}/change_state')
                if not cli.wait_for_service(timeout_sec=30.0):
                    detail = 'map_server không lên trong 30 s'
                else:
                    for tid in (1, 3):            # configure, activate
                        req = ChangeState.Request()
                        req.transition.id = tid
                        fut = cli.call_async(req)
                        rclpy.spin_until_future_complete(node, fut, timeout_sec=20.0)
                        if not (fut.done() and fut.result() and fut.result().success):
                            detail = f'chuyển trạng thái {tid} thất bại (xem log)'
                            break
                    else:
                        end = time.monotonic() + 15.0
                        while not got and time.monotonic() < end:
                            rclpy.spin_once(node, timeout_sec=0.1)
                        if not got:
                            detail = f'không nhận được {topic}'
                        else:
                            m = got[0]
                            occ = sum(1 for v in m.data if v == 100)
                            free = sum(1 for v in m.data if v == 0)
                            ft = float(meta.get('free_thresh', -1))
                            ok = (m.info.width == w and m.info.height == h
                                  and abs(m.info.resolution - 0.05) < 1e-9
                                  and abs(ft - 0.196) < 1e-9 and occ > 0 and free > 0
                                  and m.header.frame_id == 'map')
                            detail = (f'{m.info.width}×{m.info.height} ô (pgm {w}×{h}), '
                                      f'{m.info.resolution} m/ô, free_thresh {ft}, frame '
                                      f'{m.header.frame_id}, vật cản {occ}, trống {free}')
            finally:
                os.killpg(proc.pid, signal.SIGINT)
                try:
                    proc.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGKILL)
                    proc.wait()
                logf.close()
                node.destroy_subscription(sub)
            rep.add(f'nav2_map_server nạp {name}.yaml', ok, detail)
    finally:
        node.destroy_node()


def run_live(rep, args, env, log_dir, launch_proc):
    ck = Checker()
    try:
        # Khởi động: có /clock, TF map -> base_footprint, /map
        t0 = time.monotonic()
        up = ck.spin_until(lambda: ck.sim_now is not None and ck.map_msg is not None
                           and ck.lookup('map', 'base_footprint') is not None
                           and launch_proc.poll() is None, args.startup_timeout)
        if launch_proc.poll() is not None:
            rep.add('Khởi động', False, f'launch đã thoát mã {launch_proc.returncode} (xem log)')
            return
        rep.add('Khởi động', up, f'/clock, /map, TF map→base_footprint sau '
                                 f'{time.monotonic() - t0:.0f} s thực' if up else
                f'quá {args.startup_timeout:.0f} s chưa đủ /clock, /map, TF')
        if not up:
            return
        # Đợi lidar ổn định vài giây mô phỏng
        ck.spin_for_sim(2.0, 30.0)

        # Engine đã nạp
        procs = gz_sim_procs(args.partition)
        srv = procs['server']
        eng = set().union(*(loaded_engines(p) for p in srv)) if srv else set()
        rep.add('Engine sensor (server)', eng == {args.engine},
                f'server pid {srv}: nạp {sorted(eng) or "không engine nào"}, cần {args.engine}'
                f'{" + render CPU" if args.cpu_render else ""}')
        if args.gui_engine != 'none':
            gui = procs['gui']
            eng = set().union(*(loaded_engines(p) for p in gui)) if gui else set()
            rep.add('Engine GUI', eng == {args.gui_engine},
                    f'GUI pid {gui}: nạp {sorted(eng) or "không engine nào"}, '
                    f'cần {args.gui_engine}')

        # Model trong world
        try:
            out = subprocess.run(['gz', 'model', '--list'], env=env, capture_output=True,
                                 text=True, timeout=60).stdout
        except subprocess.TimeoutExpired:
            out = ''
        cars = len(re.findall(r'^\s*-\s*car_', out, re.M))
        robot = bool(re.search(r'^\s*-\s*m12_robot\s*$', out, re.M))
        rep.add('Model trong world', cars == 28 and robot, f'{cars} xe car_*, m12_robot: '
                f'{"có" if robot else "không"}')

        # Tần số topic theo giờ mô phỏng, cửa sổ 10 s
        ck.recording = True
        dsim, dwall = ck.spin_for_sim(10.0, 120.0)
        ck.recording = False
        for topic, (lo, hi) in RATES.items():
            s = ck.stamps[topic]
            rate = (len(s) - 1) / (s[-1] - s[0]) if len(s) > 2 and s[-1] > s[0] else 0.0
            rep.add(f'Tần số {topic}', lo <= rate <= hi, f'{rate:.1f} Hz (cần {lo:g}–{hi:g})')
        rtf = dsim / dwall if dwall > 0 else 0.0
        rep.add('RTF (ghi số, không có ngưỡng)', True, f'{rtf:.2f} trên {dsim:.1f} s mô phỏng')

        # Cây TF
        parents = ck.tf_parents()
        bad = {f: parents.get(f) for f, p in EXPECTED_PARENT.items() if parents.get(f) != p}
        rep.add('Cây TF', not bad,
                'map→odom→wheel_odom→base_footprint→base_link→lidar_link, imu_link' if not bad
                else 'sai cha: ' + ', '.join(f'{f}←{p} (cần {EXPECTED_PARENT[f]})'
                                             for f, p in bad.items()))

        # /map của slam_toolbox (dựng từ posegraph) và /robot_description
        m = ck.map_msg
        rep.add('/map (slam_toolbox, posegraph)',
                m is not None and abs(m.info.resolution - 0.05) < 1e-6 and m.info.width > 800
                and m.info.height > 600 and m.header.frame_id == 'map',
                f'{m.info.width}×{m.info.height} ô, {m.info.resolution:.3f} m/ô, frame '
                f'{m.header.frame_id}' if m else 'không có')
        ok_desc = bool(ck.robot_description) and 'm12_robot' in ck.robot_description
        rep.add('/robot_description', ok_desc,
                f'{len(ck.robot_description or "")} ký tự URDF' if ok_desc else 'không có')

        # Định vị ở home so với ground truth
        e = ck.pose_vs_gt()
        rep.add('Định vị ở home (map→base_footprint so với ground truth)',
                e is not None and e[0] <= 0.05 and e[1] <= 1.0,
                f'lệch {e[0] * 100:.1f} cm, {e[1]:.2f}° (cần ≤ 5 cm, ≤ 1°)' if e else
                'không đọc được TF hoặc ground truth')

        # Lidar đo đúng tường (robot đứng ở home, yaw 0)
        errs = {'đông': [], 'nam': []}
        for sc in ck.scans:
            for i, r in enumerate(sc.ranges):
                a = sc.angle_min + i * sc.angle_increment
                for key, a0, d in (('đông', 0.0, WALL_EAST), ('nam', -math.pi / 2, WALL_SOUTH)):
                    da = angdiff(a, a0)
                    if abs(da) <= math.radians(3.0) and math.isfinite(r):
                        errs[key].append(r - d / math.cos(da))
        finite = [r for sc in ck.scans for r in sc.ranges
                  if math.isfinite(r) and sc.range_min < r < sc.range_max]
        total = sum(len(sc.ranges) for sc in ck.scans)
        ok_l, parts = True, []
        for key, v in errs.items():
            if len(v) < 10:
                ok_l = False
                parts.append(f'tường {key}: chỉ {len(v)} tia hợp lệ')
                continue
            mean = sum(v) / len(v)
            rms = math.sqrt(sum(x * x for x in v) / len(v))
            ok_l &= abs(mean) <= 0.03 and rms <= 0.03
            parts.append(f'tường {key} TB {mean * 100:+.1f} cm, RMS {rms * 100:.1f} cm')
        frac = len(finite) / total if total else 0.0
        ok_l &= frac >= 0.5
        rep.add('Lidar đo đúng (≤ 3 cm)', ok_l,
                f'{len(ck.scans)} scan, {frac * 100:.0f}% tia hữu hạn; ' + '; '.join(parts))

        # Lái thẳng 1,5 m bằng /cmd_vel
        gt0 = ck.last['/ground_truth/odom'].pose.pose.position
        od0 = ck.last['/odom'].pose.pose.position
        n_pose0 = ck.pose_count
        cmd = ck.Twist()
        cmd.linear.x = 0.4

        def moved():
            p = ck.last['/ground_truth/odom'].pose.pose.position
            return math.hypot(p.x - gt0.x, p.y - gt0.y)
        end = time.monotonic() + 60.0
        last_pub = 0.0
        while moved() < 1.5 and time.monotonic() < end:
            if time.monotonic() - last_pub > 0.1:
                ck.cmd_pub.publish(cmd)
                last_pub = time.monotonic()
            ck.rclpy.spin_once(ck.node, timeout_sec=0.02)
        for _ in range(5):
            ck.cmd_pub.publish(ck.Twist())
            ck.rclpy.spin_once(ck.node, timeout_sec=0.05)
        ck.spin_for_sim(2.0, 30.0)                 # dừng hẳn, slam_toolbox xử lý scan
        gt1 = ck.last['/ground_truth/odom'].pose.pose.position
        od1 = ck.last['/odom'].pose.pose.position
        d_gt = math.hypot(gt1.x - gt0.x, gt1.y - gt0.y)
        d_od = math.hypot(od1.x - od0.x, od1.y - od0.y)
        rep.add('Lái bằng /cmd_vel (Twist)', d_gt >= 1.4,
                f'ground truth đi {d_gt:.2f} m (cần ≥ 1,4 m)')
        rep.add('Odom khi lái', abs(d_od - d_gt) <= 0.02 * d_gt + 0.01,
                f'odom {d_od:.3f} m, ground truth {d_gt:.3f} m')
        e = ck.pose_vs_gt()
        rep.add('Định vị sau khi lái', e is not None and e[0] <= 0.10 and e[1] <= 2.0
                and ck.pose_count > n_pose0,
                (f'lệch {e[0] * 100:.1f} cm, {e[1]:.2f}° (cần ≤ 10 cm, ≤ 2°); slam_toolbox xử lý '
                 f'{ck.pose_count - n_pose0} scan mới') if e else 'không đọc được TF')
    finally:
        ck.destroy()


def main():
    args = parse_args()
    root = os.environ.get('M12_GARAGE_ROOT', '')
    if not root or not os.path.isdir(root):
        print('[smoke] LỖI: chưa có M12_GARAGE_ROOT; source slam/install/setup.bash', file=sys.stderr)
        return 2
    if (args.cpu_render or args.gui_engine != 'none') and not os.environ.get('DISPLAY'):
        print('[smoke] LỖI: --cpu-render và GUI cần DISPLAY (ROADMAP bài học 1)', file=sys.stderr)
        return 2
    args.partition = args.partition or f'm12_smoke_{os.getpid()}'
    log_dir = args.log_dir or f'/tmp/m12_smoke_{args.partition}'
    os.makedirs(log_dir, exist_ok=True)
    if partition_pids(args.partition):
        print(f'[smoke] LỖI: đã có tiến trình trong partition {args.partition}', file=sys.stderr)
        return 2

    # Đặt trước rclpy.init: node của script cũng dùng domain riêng
    os.environ['ROS_DOMAIN_ID'] = str(args.domain)
    os.environ['GZ_PARTITION'] = args.partition
    env = os.environ.copy()
    print(f'[smoke] sensor {args.engine}{" CPU" if args.cpu_render else " GPU"}, GUI '
          f'{args.gui_engine}, ROS_DOMAIN_ID={args.domain}, GZ_PARTITION={args.partition}, '
          f'log {log_dir}', flush=True)

    import rclpy
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    rep = Report()
    launch_proc = None
    launch_log = os.path.join(log_dir, 'launch.log')
    try:
        check_maps(rep, root, env, log_dir)

        cmd = ['ros2', 'launch', 'm12_slam', 'localization.launch.py', 'rviz:=false',
               f'sensor_engine:={args.engine}', f'gz_partition:={args.partition}',
               f'server_cpu_render:={"true" if args.cpu_render else "false"}']
        cmd += ['gui:=false'] if args.gui_engine == 'none' else \
            ['gui:=true', f'gui_engine:={args.gui_engine}']
        with open(launch_log, 'w') as logf:
            # SIGINT về mặc định: tiến trình nền của shell không tương tác bị đặt SIG_IGN
            # (ROADMAP bài học 17), khi đó ros2 launch không thấy SIGINT.
            launch_proc = subprocess.Popen(
                cmd, env=env, stdout=logf, stderr=subprocess.STDOUT, start_new_session=True,
                preexec_fn=lambda: signal.signal(signal.SIGINT, signal.SIG_DFL))
        print(f'[smoke] {" ".join(cmd)}  (pid {launch_proc.pid})', flush=True)
        run_live(rep, args, env, log_dir, launch_proc)
    except KeyboardInterrupt:
        rep.add('Bị ngắt', False, 'Ctrl-C')
    except Exception as exc:  # noqa: BLE001 — vẫn tắt launch và in báo cáo
        rep.add('Lỗi trong script', False, repr(exc))
    finally:
        if launch_proc is not None:
            t0 = time.monotonic()
            code = launch_proc.poll()
            if code is None:
                launch_proc.send_signal(signal.SIGINT)
                try:
                    code = launch_proc.wait(timeout=30)
                except subprocess.TimeoutExpired:
                    os.killpg(launch_proc.pid, signal.SIGKILL)
                    launch_proc.wait()
                    code = 'treo, đã SIGKILL'
            dt = time.monotonic() - t0
            left = []
            for _ in range(20):
                left = partition_pids(args.partition)
                if not left:
                    break
                time.sleep(0.5)
            for pid in left:
                try:
                    os.kill(pid, signal.SIGKILL)
                except OSError:
                    pass
            rep.add('Tắt bằng SIGINT', code == 0 and not left,
                    f'launch mã {code} sau {dt:.1f} s; tiến trình sót: '
                    f'{" ".join(f"{p} ({" ".join(cmdline(p)[:3])})" for p in left) or "không"}')
            with open(launch_log, errors='replace') as f:
                log = f.read()
            n_err = len(re.findall(r'\[ERROR\]', log))
            n_gz_err = len(re.findall(r'\[Err\]', log))
            rep.add('Log launch', n_err == 0 and n_gz_err == 0,
                    f'{n_err} dòng [ERROR], {n_gz_err} dòng [Err] của gz ({launch_log})')
        rclpy.try_shutdown()
    text = rep.text()
    with open(os.path.join(log_dir, 'result.txt'), 'w') as f:
        f.write(text + '\n')
    print('\n' + text, flush=True)
    return 0 if rep.ok else 1


if __name__ == '__main__':
    sys.exit(main())
