"""Lập bản đồ từ rosbag (Phase 3): phát lại bag, chạy slam_toolbox, lưu bản đồ, posegraph và quỹ đạo.

Không cần Gazebo. Bag phát bằng `ros2 bag play --clock` và CHỈ phát các topic SLAM dùng (/scan,
/odom, /tf, /tf_static; thêm /robot_description khi rviz:=true), nên SLAM không thể đọc ground
truth. trajectory_logger.py ghi TF map -> base_footprint tại mỗi scan vào <out>/trajectory.csv; khi
bag hết, nó lưu <out>/map.pgm/.yaml và <out>/map.posegraph/.data rồi launch tự tắt.

Tham số:
  bag                thư mục bag (bắt buộc), ví dụ do record_route.launch.py ghi
  out                thư mục kết quả; mặc định $M12_GARAGE_ROOT/slam/results/<tên bag>_<slam_mode>
                     (results/ nằm ngoài git). Ghi đè nếu đã có.
  slam_mode          sync (mặc định: xử lý đủ mọi scan, lặp lại được) | async
  rate               tốc độ phát bag (mặc định 1.0)
  slam_params_file   mặc định config/slam_mapping.yaml
  rviz               false (mặc định) | true

Ví dụ:
  ros2 launch m12_slam mapping_from_bag.launch.py bag:=$M12_GARAGE_ROOT/slam/bags/survey_1
"""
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

PKG = 'm12_slam'
PLAY_TOPICS = ['/scan', '/odom', '/tf', '/tf_static']     # không phát /ground_truth/odom


def _setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context).strip()

    share = get_package_share_directory(PKG)
    bag = os.path.abspath(os.path.expanduser(arg('bag')))
    if not os.path.isfile(os.path.join(bag, 'metadata.yaml')):
        raise RuntimeError(f'bag:={bag}: không phải thư mục rosbag (thiếu metadata.yaml)')
    mode = arg('slam_mode')
    out = arg('out')
    if not out:
        root = os.environ.get('M12_GARAGE_ROOT', '')
        if not root:
            raise RuntimeError('Chưa có M12_GARAGE_ROOT: source slam/install/setup.bash, '
                               'hoặc truyền out:=<thư mục>')
        out = os.path.join(root, 'slam', 'results', f'{os.path.basename(bag.rstrip("/"))}_{mode}')
    out = os.path.abspath(os.path.expanduser(out))
    os.makedirs(out, exist_ok=True)
    rate = float(arg('rate'))
    if rate <= 0:
        raise RuntimeError(f'rate:={rate}: phải > 0')
    params = os.path.abspath(os.path.expanduser(arg('slam_params_file')))
    rviz = arg('rviz').lower()
    if rviz not in ('true', 'false'):
        raise RuntimeError(f'rviz:={rviz}: chỉ nhận true hoặc false')
    with open(os.path.join(out, 'run.yaml'), 'w') as f:
        yaml.safe_dump({'bag': bag, 'slam_mode': mode, 'rate': rate, 'slam_params_file': params},
                       f, sort_keys=False, allow_unicode=True)

    guard = os.path.join(get_package_prefix('m12_description'), 'lib', 'm12_description',
                         'gz_guard.py')
    topics = PLAY_TOPICS + (['/robot_description'] if rviz == 'true' else [])
    play = ExecuteProcess(
        cmd=[guard, '--name', 'bag_play', '--',
             'ros2', 'bag', 'play', bag, '--clock', '100', '--rate', str(rate),
             '--qos-profile-overrides-path', os.path.join(share, 'config', 'bag_qos.yaml'),
             '--topics'] + topics,
        name='bag_play', output='screen')
    logger = Node(
        package=PKG, executable='trajectory_logger.py', name='trajectory_logger', output='screen',
        exec_name='trajectory_logger', prefix=f'{guard} --name trajectory_logger --kill-after 30 --',
        sigterm_timeout='35',
        parameters=[{'use_sim_time': True, 'output': os.path.join(out, 'trajectory.csv'),
                     'map_prefix': os.path.join(out, 'map')}])

    def on_logger_exit(event, ctx):
        if ctx.is_shutdown:
            return None
        return [LogInfo(msg=f'[{PKG}] trajectory_logger thoát mã {event.returncode}; kết quả: {out}'),
                Shutdown(reason='trajectory_logger xong')]

    actions = [
        LogInfo(msg=f'[{PKG}] SLAM {mode} trên {bag} (rate {rate}) -> {out}'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'slam_toolbox.launch.py'))),
        logger,
        RegisterEventHandler(OnProcessExit(target_action=logger, on_exit=on_logger_exit)),
        TimerAction(period=5.0, actions=[play]),          # chờ slam_toolbox active
    ]
    if rviz == 'true':
        actions.append(Node(package='rviz2', executable='rviz2', name='rviz2', output='screen',
                            exec_name='rviz2', prefix=f'{guard} --name rviz2 --',
                            arguments=['-d', os.path.join(share, 'rviz', 'slam.rviz')],
                            parameters=[{'use_sim_time': True}]))
    return actions


def generate_launch_description():
    share = get_package_share_directory(PKG)
    return LaunchDescription([
        DeclareLaunchArgument('bag', description='Thư mục rosbag'),
        DeclareLaunchArgument('out', default_value='', description='Thư mục kết quả'),
        DeclareLaunchArgument('slam_mode', default_value='sync', description='sync | async'),
        DeclareLaunchArgument('rate', default_value='1.0', description='Tốc độ phát bag'),
        DeclareLaunchArgument('slam_params_file',
                              default_value=os.path.join(share, 'config', 'slam_mapping.yaml'),
                              description='File tham số slam_toolbox'),
        DeclareLaunchArgument('rviz', default_value='false', description='true: mở rviz2'),
        OpaqueFunction(function=_setup),
    ])
