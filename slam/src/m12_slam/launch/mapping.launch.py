"""Quét SLAM trực tiếp bằng một lệnh: mở hầm, thả robot, chạy slam_toolbox (online async), rviz.

Gồm m12_description/sim.launch.py (hầm + robot) và slam_toolbox.launch.py. slam_toolbox phát /map và
TF map -> odom. Khung map trùng world Gazebo (D6). Lái tay bằng teleop_twist_keyboard ở terminal
khác, hoặc truyền route:=<tên> để drive_route.py tự lái theo config/route.yaml (chờ SLAM có TF
map -> odom rồi mới chạy; lái xong thì robot đứng yên, launch vẫn chạy để lưu bản đồ).

Lưu bản đồ khi đang chạy (terminal khác):
  ros2 run m12_slam save_map.sh <prefix>      # -> <prefix>.pgm/.yaml/.posegraph/.data

Tham số:
  route              rỗng (mặc định): lái tay | tên lộ trình trong config/route.yaml (survey, loop)
  rviz               true (mặc định) | false: rviz2 với rviz/slam.rviz
  slam_mode          async (mặc định) | sync
  slam_params_file   mặc định config/slam_mapping.yaml
  và mọi tham số của m12_description/sim.launch.py: gui, gui_engine, sensor_engine,
  server_cpu_render, gz_partition, run, verbose, world, gui_config, x, y, yaw. (Tham số rviz của
  sim.launch.py luôn tắt: launch này mở rviz riêng.)

Ví dụ:
  ros2 launch m12_slam mapping.launch.py                                   # mặc định repo (ogre2, GPU)
  ros2 launch m12_slam mapping.launch.py gui_engine:=ogre server_cpu_render:=true    # máy ảo (D9)
  ros2 launch m12_slam mapping.launch.py gui:=false route:=survey          # tự lái lộ trình quét
"""
import os

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PKG = 'm12_slam'


def _setup(context):
    share = get_package_share_directory(PKG)
    route = LaunchConfiguration('route').perform(context).strip()
    rviz = LaunchConfiguration('rviz').perform(context).strip().lower()
    if rviz not in ('true', 'false'):
        raise RuntimeError(f'rviz:={rviz}: chỉ nhận true hoặc false')
    guard = os.path.join(get_package_prefix('m12_description'), 'lib', 'm12_description',
                         'gz_guard.py')
    actions = [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('m12_description'), 'launch', 'sim.launch.py')),
            launch_arguments={'rviz': 'false'}.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'slam_toolbox.launch.py'))),
    ]
    if rviz == 'true':
        actions.append(Node(package='rviz2', executable='rviz2', name='rviz2', output='screen',
                            exec_name='rviz2', prefix=f'{guard} --name rviz2 --',
                            arguments=['-d', os.path.join(share, 'rviz', 'slam.rviz')],
                            parameters=[{'use_sim_time': True}]))
    if route:
        # Lái xong thì đứng yên; không tắt launch để người dùng còn lưu bản đồ.
        actions.append(Node(package=PKG, executable='drive_route.py', name='drive_route',
                            output='screen', exec_name='drive_route',
                            prefix=f'{guard} --name drive_route --',
                            parameters=[{'use_sim_time': True, 'route': route,
                                         'wait_tf': 'map'}]))
    return actions


def generate_launch_description():
    share = get_package_share_directory(PKG)
    return LaunchDescription([
        DeclareLaunchArgument('route', default_value='',
                              description='Rỗng: lái tay | tên lộ trình trong config/route.yaml'),
        DeclareLaunchArgument('rviz', default_value='true', description='true: mở rviz2'),
        DeclareLaunchArgument('slam_mode', default_value='async', description='async | sync'),
        DeclareLaunchArgument('slam_params_file',
                              default_value=os.path.join(share, 'config', 'slam_mapping.yaml'),
                              description='File tham số slam_toolbox'),
        OpaqueFunction(function=_setup),
    ])
