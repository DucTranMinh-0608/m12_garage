"""Định vị trên rosbag (Phase 5): phát lại bag, slam_toolbox localization nạp posegraph, ghi quỹ đạo.

Không cần Gazebo. Bag phát bằng `ros2 bag play --clock` và CHỈ phát /scan, /odom, /tf, /tf_static, nên
slam_toolbox không thể đọc ground truth. trajectory_logger.py ghi TF map -> base_footprint tại mỗi scan
vào <out>/trajectory.csv, và tư thế slam_toolbox phát trên /pose sau mỗi scan nó xử lý vào <out>/pose.csv
(dòng đầu của pose.csv = lúc định vị thật sự bắt đầu; trước đó slam_toolbox phát map -> odom đơn vị). Bag
hết (hoặc hết `duration`) thì launch tự tắt. Chấm điểm bằng
`evaluate.py --loc <out> --bag <bag>`.

Vị trí ban đầu (map_start_pose của slam_toolbox):
  - initial_pose:="x,y,yaw": dùng đúng giá trị này (như người dùng khai vị trí robot);
  - rỗng (mặc định): vị trí thật (/ground_truth/odom trong bag) tại scan đầu tiên từ mốc `start`, cộng
    độ lệch init_dx, init_dy, init_dyaw (khung world) nếu không có reinit_at.
Đặt lại vị trí giữa chừng (reinit_at >= start, cách thử hội tụ chính): bag phát từ `start` với vị trí ban
đầu đúng, tới giây `reinit_at` thì initial_pose.py phát /initialpose = vị trí thật tại scan kế tiếp + độ
lệch init_d*. Đây cũng là cách người dùng sửa vị trí (nút "2D Pose Estimate" của rviz). Cách này không
phụ thuộc scan nào được xử lý đầu tiên sau `--start-offset` (lệch tới 1,4 s, biên bản Phase 5).
Chỉ launch thử đọc ground truth để đặt bài thử; slam_toolbox không đọc.
Phát bag chỉ bắt đầu khi slam_toolbox đã active (đã nạp xong posegraph).

Tham số:
  bag          thư mục bag (bắt buộc)
  out          thư mục kết quả; mặc định $M12_GARAGE_ROOT/slam/results/<tên bag>_loc (ngoài git)
  map          posegraph; mặc định $M12_GARAGE_ROOT/slam/maps/b2_garage
  start        giây tính từ đầu bag để bắt đầu phát (mặc định 0). > 0 thì TF tĩnh trong /tf_static ở
               đầu bag được phát lại bằng static_transform_publisher, sống suốt lần chạy
               (`--start-offset` bỏ mất /tf_static, ROADMAP bài học 8; phát riêng /tf_static bằng một
               `ros2 bag play` nữa thì tiến trình đó thoát ngay, node đến sau không nhận được)
  duration     giây bag cần phát từ `start` (mặc định 0: tới hết bag)
  rate         tốc độ phát (mặc định 1.0; kết quả chính thức chạy rate 1, bài học 26)
  initial_pose "x,y,yaw" (m, m, rad); rỗng = ground truth (+ độ lệch nếu không có reinit_at)
  reinit_at    giây tính từ đầu bag để phát /initialpose (mặc định -1: không phát)
  init_dx, init_dy   m (mặc định 0)
  init_dyaw    độ (mặc định 0)
  slam_params_file, localization_params_file: như slam_toolbox.launch.py
  rviz         false (mặc định) | true

Ví dụ:
  ros2 launch m12_slam localization_bag.launch.py bag:=$M12_GARAGE_ROOT/slam/bags/survey_1 \\
      initial_pose:=42.0,3.0,0.0                                   # bám vị trí cả bag, từ home
  ros2 launch m12_slam localization_bag.launch.py bag:=... start:=967 reinit_at:=977 duration:=100 \\
      init_dx:=0.3 init_dy:=0.4 init_dyaw:=15 out:=/tmp/conv       # thử hội tụ
"""
import math
import os

import yaml
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, LogInfo,
                            OpaqueFunction, RegisterEventHandler, Shutdown, TimerAction)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.event_handlers import OnStateTransition

PKG = 'm12_slam'
PLAY_TOPICS = ['/scan', '/odom', '/tf', '/tf_static']     # không phát /ground_truth/odom


def _yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))


def bag_pose_at(bag, start, skip=None, after=0.0):
    """(t0 của bag, tem scan đầu tiên có tem >= t0 + start + after (bỏ qua `skip` scan), ground truth
    (x, y, yaw) nội suy tại tem đó).

    Phát từ giữa bag (start > 0) thì /scan và /tf bắt đầu cùng lúc, scan đầu tiên thường bị slam_toolbox
    bỏ ("earlier than all the data in the transform cache"), nên mặc định bỏ một scan khi start > 0."""
    import rosbag2_py
    from nav_msgs.msg import Odometry
    from rclpy.serialization import deserialize_message
    from sensor_msgs.msg import LaserScan
    info = rosbag2_py.Info().read_metadata(bag, 'mcap')
    t0 = info.starting_time.timestamp() if hasattr(info.starting_time, 'timestamp') else \
        info.starting_time.nanoseconds * 1e-9
    if skip is None:
        skip = 1 if start > 0 and after == 0 else 0
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='mcap'),
           rosbag2_py.ConverterOptions('cdr', 'cdr'))
    r.set_filter(rosbag2_py.StorageFilter(topics=['/scan', '/ground_truth/odom']))
    r.seek(int((t0 + max(start + after - 1.0, 0.0)) * 1e9))
    t_scan, prev = None, None
    while r.has_next():
        topic, data, _ = r.read_next()
        if topic == '/scan' and t_scan is None:
            m = deserialize_message(data, LaserScan)
            t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            if t >= t0 + start + after - 1e-6:
                if skip:
                    skip -= 1
                else:
                    t_scan = t
        elif topic == '/ground_truth/odom':
            m = deserialize_message(data, Odometry)
            t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            p = (t, m.pose.pose.position.x, m.pose.pose.position.y, _yaw(m.pose.pose.orientation))
            if t_scan is not None and t >= t_scan:
                if prev is None:
                    return t0, t_scan, p[1:]
                a = (t_scan - prev[0]) / max(p[0] - prev[0], 1e-9)
                dyaw = math.atan2(math.sin(p[3] - prev[3]), math.cos(p[3] - prev[3]))
                return t0, t_scan, (prev[1] + a * (p[1] - prev[1]), prev[2] + a * (p[2] - prev[2]),
                                    prev[3] + a * dyaw)
            prev = p
    raise RuntimeError(f'không tìm được /scan và /ground_truth/odom sau mốc {start + after:g} s')


def add_offset(gt, offset):
    yaw = gt[2] + math.radians(offset[2])
    return [gt[0] + offset[0], gt[1] + offset[1], math.atan2(math.sin(yaw), math.cos(yaw))]


def bag_static_tf(bag):
    """Mọi TransformStamped trong /tf_static của bag (thường chỉ ở vài giây đầu)."""
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from tf2_msgs.msg import TFMessage
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='mcap'),
           rosbag2_py.ConverterOptions('cdr', 'cdr'))
    r.set_filter(rosbag2_py.StorageFilter(topics=['/tf_static']))
    out = {}
    while r.has_next():
        _, data, _ = r.read_next()
        for tf in deserialize_message(data, TFMessage).transforms:
            out[tf.child_frame_id] = tf
    if not out:
        raise RuntimeError(f'bag {bag} không có /tf_static')
    return list(out.values())


def _setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context).strip()

    share = get_package_share_directory(PKG)
    bag = os.path.abspath(os.path.expanduser(arg('bag')))
    if not os.path.isfile(os.path.join(bag, 'metadata.yaml')):
        raise RuntimeError(f'bag:={bag}: không phải thư mục rosbag (thiếu metadata.yaml)')
    out = arg('out')
    if not out:
        root = os.environ.get('M12_GARAGE_ROOT', '')
        if not root:
            raise RuntimeError('Chưa có M12_GARAGE_ROOT: source slam/install/setup.bash, '
                               'hoặc truyền out:=<thư mục>')
        out = os.path.join(root, 'slam', 'results', f'{os.path.basename(bag.rstrip("/"))}_loc')
    out = os.path.abspath(os.path.expanduser(out))
    os.makedirs(out, exist_ok=True)
    rate, start, duration = float(arg('rate')), float(arg('start')), float(arg('duration'))
    if rate <= 0 or start < 0 or duration < 0:
        raise RuntimeError('rate phải > 0; start, duration phải >= 0')
    rviz = arg('rviz').lower()
    if rviz not in ('true', 'false'):
        raise RuntimeError(f'rviz:={rviz}: chỉ nhận true hoặc false')

    t0, t_scan, gt = bag_pose_at(bag, start)
    offset = [float(arg('init_dx')), float(arg('init_dy')), float(arg('init_dyaw'))]
    reinit_at = float(arg('reinit_at'))
    if 0 <= reinit_at < start:
        raise RuntimeError(f'reinit_at:={reinit_at:g} phải >= start:={start:g}')
    explicit = arg('initial_pose')
    if explicit:
        pose = [float(v) for v in explicit.split(',')]
        if len(pose) != 3:
            raise RuntimeError(f'initial_pose:={explicit}: phải là "x,y,yaw"')
    else:
        pose = add_offset(gt, offset if reinit_at < 0 else [0.0, 0.0, 0.0])
    pose_txt = ','.join(f'{v:.6f}' for v in pose)
    reinit = None
    if reinit_at >= 0:
        # Scan tem T tới slam_toolbox lúc khoảng T + 0,02-0,05 s (chờ TF odom trong MessageFilter). Phát
        # /initialpose lúc T - 0,03 s: scan T - 0,1 đã được nhận, scan T là scan đầu dùng vị trí mới.
        _, t_re, gt_re = bag_pose_at(bag, reinit_at, skip=0, after=0.05)
        reinit = dict(time=t_re - 0.03, t_scan=t_re, gt=[round(v, 6) for v in gt_re],
                      pose=[round(v, 6) for v in add_offset(gt_re, offset)])
    run = {'bag': bag, 'mode': 'localization', 'map': arg('map') or '(mặc định)', 'rate': rate,
           'start': start, 'duration': duration, 'bag_t0': t0, 't_first_scan': t_scan,
           'gt_at_first_scan': [round(v, 6) for v in gt],
           'init_offset_m_m_deg': offset if (reinit or not explicit) else None,
           'reinit_at': reinit_at if reinit else None, 'reinit': reinit,
           'initial_pose': [round(v, 6) for v in pose], 'initial_pose_source':
               'initial_pose' if explicit else ('ground_truth' if reinit else 'ground_truth + init_offset'),
           'slam_params_file': arg('slam_params_file'),
           'localization_params_file': arg('localization_params_file')}
    with open(os.path.join(out, 'run.yaml'), 'w') as f:
        yaml.safe_dump(run, f, sort_keys=False, allow_unicode=True)

    guard = os.path.join(get_package_prefix('m12_description'), 'lib', 'm12_description',
                         'gz_guard.py')
    qos = os.path.join(share, 'config', 'bag_qos.yaml')
    topics = PLAY_TOPICS + (['/robot_description'] if rviz == 'true' else [])
    cmd = [guard, '--name', 'bag_play', '--', 'ros2', 'bag', 'play', bag, '--clock', '100',
           '--rate', str(rate), '--qos-profile-overrides-path', qos]
    if start > 0:
        cmd += ['--start-offset', str(start)]
    if duration > 0:
        cmd += ['--playback-duration', str(duration)]
    play = ExecuteProcess(cmd=cmd + ['--topics'] + topics, name='bag_play', output='screen')
    actions = [LogInfo(msg=f'[{PKG}] localization trên {bag} từ {start:g} s (rate {rate:g}), vị trí '
                           f'đầu ({pose[0]:.3f}; {pose[1]:.3f}; {math.degrees(pose[2]):.2f}°), '
                           f'thật ({gt[0]:.3f}; {gt[1]:.3f}; {math.degrees(gt[2]):.2f}°) -> {out}')]
    if start > 0:
        # --start-offset bỏ mất /tf_static: phát lại từng TF tĩnh của bag, sống suốt lần chạy.
        for tf in bag_static_tf(bag):
            tr, q = tf.transform.translation, tf.transform.rotation
            child = tf.child_frame_id
            actions.append(Node(
                package='tf2_ros', executable='static_transform_publisher', output='log',
                name=f'static_{child}', exec_name=f'static_{child}',
                prefix=f'{guard} --name static_{child} --',
                arguments=['--x', repr(tr.x), '--y', repr(tr.y), '--z', repr(tr.z),
                           '--qx', repr(q.x), '--qy', repr(q.y), '--qz', repr(q.z), '--qw', repr(q.w),
                           '--frame-id', tf.header.frame_id, '--child-frame-id', child],
                parameters=[{'use_sim_time': True}]))
    logger = Node(
        package=PKG, executable='trajectory_logger.py', name='trajectory_logger', output='screen',
        exec_name='trajectory_logger', prefix=f'{guard} --name trajectory_logger --kill-after 30 --',
        sigterm_timeout='35',
        parameters=[{'use_sim_time': True, 'output': os.path.join(out, 'trajectory.csv'),
                     'map_prefix': '', 'pose_output': os.path.join(out, 'pose.csv')}])

    def on_logger_exit(event, ctx):
        if ctx.is_shutdown:
            return None
        return [LogInfo(msg=f'[{PKG}] trajectory_logger thoát mã {event.returncode}; kết quả: {out}'),
                Shutdown(reason='trajectory_logger xong')]

    slam_args = {'slam_mode': 'localization', 'initial_pose': pose_txt,
                 'slam_params_file': arg('slam_params_file'),
                 'localization_params_file': arg('localization_params_file')}
    if arg('map'):
        slam_args['map'] = arg('map')
    actions += [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'slam_toolbox.launch.py')),
            launch_arguments=slam_args.items()),
        logger,
        RegisterEventHandler(OnProcessExit(target_action=logger, on_exit=on_logger_exit)),
        # slam_toolbox nạp posegraph trong configure; active = đã nạp xong. Chờ thêm 2 s cho /tf_static.
        RegisterEventHandler(OnStateTransition(
            goal_state='active',
            entities=[LogInfo(msg=f'[{PKG}] slam_toolbox active, phát bag sau 2 s'),
                      TimerAction(period=2.0, actions=[play])])),
    ]
    if reinit:
        p = reinit['pose']
        actions.append(Node(
            package=PKG, executable='initial_pose.py', name='initial_pose', output='screen',
            exec_name='initial_pose',
            parameters=[{'use_sim_time': True, 'pose': ','.join(f'{v:.6f}' for v in p),
                         'at_time': reinit['time'], 'timeout': 600.0}]))
        actions.append(LogInfo(msg=f'[{PKG}] /initialpose lúc {reinit["time"]:.2f} s: ({p[0]:.3f}; '
                                   f'{p[1]:.3f}; {math.degrees(p[2]):.2f}°), thật ({reinit["gt"][0]:.3f}; '
                                   f'{reinit["gt"][1]:.3f}; {math.degrees(reinit["gt"][2]):.2f}°)'))
    if rviz == 'true':
        actions.append(Node(package='rviz2', executable='rviz2', name='rviz2', output='screen',
                            exec_name='rviz2', prefix=f'{guard} --name rviz2 --',
                            arguments=['-d', os.path.join(share, 'rviz', 'localization.rviz')],
                            parameters=[{'use_sim_time': True}]))
    return actions


def generate_launch_description():
    share = get_package_share_directory(PKG)
    return LaunchDescription([
        DeclareLaunchArgument('bag', description='Thư mục rosbag'),
        DeclareLaunchArgument('out', default_value='', description='Thư mục kết quả'),
        DeclareLaunchArgument('map', default_value='', description='Posegraph'),
        DeclareLaunchArgument('start', default_value='0', description='Giây bắt đầu phát'),
        DeclareLaunchArgument('duration', default_value='0', description='Giây phát (0: tới hết)'),
        DeclareLaunchArgument('rate', default_value='1.0', description='Tốc độ phát bag'),
        DeclareLaunchArgument('initial_pose', default_value='',
                              description='"x,y,yaw"; rỗng = ground truth + init_d*'),
        DeclareLaunchArgument('reinit_at', default_value='-1',
                              description='Giây (từ đầu bag) phát /initialpose; -1: không'),
        DeclareLaunchArgument('init_dx', default_value='0', description='m'),
        DeclareLaunchArgument('init_dy', default_value='0', description='m'),
        DeclareLaunchArgument('init_dyaw', default_value='0', description='độ'),
        DeclareLaunchArgument('slam_params_file',
                              default_value=os.path.join(share, 'config', 'slam_mapping.yaml'),
                              description='File tham số slam_toolbox (chung với mapping)'),
        DeclareLaunchArgument('localization_params_file',
                              default_value=os.path.join(share, 'config', 'slam_localization.yaml'),
                              description='Tham số riêng của localization'),
        DeclareLaunchArgument('rviz', default_value='false', description='true: mở rviz2'),
        OpaqueFunction(function=_setup),
    ])
