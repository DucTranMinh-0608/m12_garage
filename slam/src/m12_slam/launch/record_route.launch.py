"""Ghi rosbag theo lộ trình cố định (Phase 3): mở hầm, thả robot, drive_route.py, ros2 bag record.

KHÔNG chạy SLAM, để /tf trong bag không lẫn map -> odom; lập bản đồ sau bằng
mapping_from_bag.launch.py. drive_route.py xong (hoặc lỗi) thì launch tự tắt và bag được đóng.

Bag (mcap, tem giờ mô phỏng, ROADMAP bài học 8) gồm: /scan /odom /tf /tf_static /clock /imu
/ground_truth/odom /robot_description. /ground_truth/odom chỉ để chấm điểm; mapping_from_bag không
phát topic này.

Tham số:
  route   tên lộ trình trong config/route.yaml (mặc định survey)
  bag     thư mục bag ra; mặc định $M12_GARAGE_ROOT/slam/bags/<route>_<giờ> (bags/ nằm ngoài git).
          Thư mục phải chưa tồn tại.
  gui     false (mặc định): không GUI, RTF cao hơn | true
  car_changes  rỗng (mặc định): giữ nguyên xe | "default": kịch bản config/car_changes.yaml | đường dẫn
          file kịch bản. Có thì change_cars.py đổi xe trước (Phase 5, thử "xe thay đổi"), xong mới
          ghi bag và lái; đổi xe lỗi thì tắt launch, không ghi.
  và mọi tham số của m12_description/sim.launch.py (gui_engine, sensor_engine, server_cpu_render,
  gz_partition, x, y, yaw...). Phải thả robot ở home (mặc định) vì lộ trình bắt đầu từ đó.

Ví dụ (máy ảo, D9):
  ros2 launch m12_slam record_route.launch.py server_cpu_render:=true bag:=$HOME/bags/survey_1
"""
import os
import time

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, LogInfo,
                            OpaqueFunction, RegisterEventHandler, Shutdown)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PKG = 'm12_slam'
TOPICS = ['/scan', '/odom', '/tf', '/tf_static', '/clock', '/imu', '/ground_truth/odom',
          '/robot_description']


def shutdown_once(reason):
    """on_exit cho tiến trình: tắt cả hệ, trừ khi hệ đã đang tắt. Phát Shutdown lần hai khi đang tắt
    làm launch_ros báo "Cannot shutdown a ROS adapter that is not running" và launch thoát mã 1."""
    def handler(_event, context):
        return None if context.is_shutdown else [Shutdown(reason=reason)]
    return handler


def _setup(context):
    route = LaunchConfiguration('route').perform(context).strip()
    bag = LaunchConfiguration('bag').perform(context).strip()
    if not bag:
        root = os.environ.get('M12_GARAGE_ROOT', '')
        if not root:
            raise RuntimeError('Chưa có M12_GARAGE_ROOT: source slam/install/setup.bash, '
                               'hoặc truyền bag:=<thư mục>')
        bag = os.path.join(root, 'slam', 'bags', f'{route}_{time.strftime("%Y%m%d_%H%M%S")}')
    bag = os.path.abspath(os.path.expanduser(bag))
    if os.path.exists(bag):
        raise RuntimeError(f'bag:={bag}: đã tồn tại')
    os.makedirs(os.path.dirname(bag), exist_ok=True)

    guard = os.path.join(get_package_prefix('m12_description'), 'lib', 'm12_description',
                         'gz_guard.py')
    # ros2 bag record cần SIGINT để đóng file; cho 12 s trước khi guard SIGKILL, launch chờ 15 s.
    recorder = ExecuteProcess(
        cmd=[guard, '--name', 'bag_record', '--kill-after', '12', '--',
             'ros2', 'bag', 'record', '-s', 'mcap', '--use-sim-time', '-o', bag,
             '--topics'] + TOPICS,
        name='bag_record', output='screen', sigterm_timeout='15',
        on_exit=shutdown_once('bag_record đã thoát'))
    driver = Node(
        package=PKG, executable='drive_route.py', name='drive_route', output='screen',
        exec_name='drive_route', prefix=f'{guard} --name drive_route --',
        parameters=[{'use_sim_time': True, 'route': route}])
    changes = LaunchConfiguration('car_changes').perform(context).strip()
    if changes == 'default':
        changes = os.path.join(get_package_share_directory(PKG), 'config', 'car_changes.yaml')
    elif changes:
        changes = os.path.abspath(os.path.expanduser(changes))
        if not os.path.isfile(changes):
            raise RuntimeError(f'car_changes:={changes}: không có file')

    def on_driver_exit(event, ctx):
        if ctx.is_shutdown:
            return None
        return [LogInfo(msg=f'[{PKG}] drive_route thoát mã {event.returncode}, tắt launch; bag: {bag}'),
                Shutdown(reason='drive_route xong')]

    actions = [
        LogInfo(msg=f'[{PKG}] ghi lộ trình {route} vào {bag}'
                    + (f', đổi xe theo {changes}' if changes else '')),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('m12_description'), 'launch', 'sim.launch.py')),
            launch_arguments={'rviz': 'false'}.items()),
        RegisterEventHandler(OnProcessExit(target_action=driver, on_exit=on_driver_exit)),
    ]
    if not changes:
        return actions + [recorder, driver]
    # change_cars.py tự chờ world sẵn sàng; xong (mã 0) mới ghi và lái.
    changer = ExecuteProcess(
        cmd=[os.path.join(get_package_prefix(PKG), 'lib', PKG, 'change_cars.py'),
             '--scenario', changes, '--timeout', '0'],
        name='change_cars', output='screen')

    def on_changer_exit(event, ctx):
        if ctx.is_shutdown:
            return None
        if event.returncode != 0:
            return [LogInfo(msg=f'[{PKG}] change_cars lỗi (mã {event.returncode}), không ghi bag'),
                    Shutdown(reason='change_cars lỗi')]
        return [recorder, driver]

    return actions + [changer,
                      RegisterEventHandler(OnProcessExit(target_action=changer,
                                                         on_exit=on_changer_exit))]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('route', default_value='survey',
                              description='Tên lộ trình trong config/route.yaml'),
        DeclareLaunchArgument('bag', default_value='',
                              description='Thư mục bag ra (mặc định slam/bags/<route>_<giờ>)'),
        DeclareLaunchArgument('gui', default_value='false', description='true: mở GUI Gazebo'),
        DeclareLaunchArgument('car_changes', default_value='',
                              description='Rỗng | "default" | file kịch bản đổi xe (Phase 5)'),
        OpaqueFunction(function=_setup),
    ])
