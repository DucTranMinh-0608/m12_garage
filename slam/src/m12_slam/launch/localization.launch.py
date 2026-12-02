"""Định vị trực tiếp bằng một lệnh (Phase 5, D7): mở hầm, thả robot, slam_toolbox localization nạp
posegraph của bản đồ bàn giao, rviz.

Gồm m12_description/sim.launch.py (hầm + robot) và slam_toolbox.launch.py slam_mode:=localization.
slam_toolbox phát TF map -> odom (REP-105) và /map dựng từ posegraph. Khung map trùng world Gazebo (D6),
nên toạ độ trong SDF dùng thẳng được.

Vị trí ban đầu: mặc định là đúng vị trí thả robot (x, y, yaw), vì odom trùng world lúc thả. Robot ở chỗ
khác vị trí đã khai (hoặc định vị sai) thì đặt lại bằng nút "2D Pose Estimate" của rviz, hoặc phát
/initialpose (geometry_msgs/PoseWithCovarianceStamped, frame map), ví dụ:
  ros2 run m12_slam initial_pose.py --ros-args -p use_sim_time:=true -p pose:="21.0,26.6,0.0"

Tham số:
  map                posegraph (có hoặc không có đuôi .posegraph); mặc định
                     $M12_GARAGE_ROOT/slam/maps/b2_garage
  initial_pose       "x,y,yaw" (m, m, rad) ở khung map; rỗng (mặc định) = vị trí thả robot
  route              rỗng (mặc định): lái tay (teleop_twist_keyboard) | tên lộ trình trong
                     config/route.yaml để drive_route.py tự lái (chỉ để thử, D10; phải thả ở home)
  rviz               true (mặc định) | false
  slam_params_file, localization_params_file: như slam_toolbox.launch.py
  và mọi tham số của m12_description/sim.launch.py: gui, gui_engine, sensor_engine,
  server_cpu_render, gz_partition, run, verbose, world, gui_config, x, y, yaw.

Ví dụ:
  ros2 launch m12_slam localization.launch.py                              # mặc định repo (ogre2, GPU)
  ros2 launch m12_slam localization.launch.py gui_engine:=ogre server_cpu_render:=true   # máy ảo (D9)
  ros2 launch m12_slam localization.launch.py x:=21.0 y:=26.6 yaw:=0.0     # thả và định vị giữa L1
"""
import os

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PKG = 'm12_slam'
HOME = {'x': '42.0', 'y': '3.0', 'yaw': '0.0'}          # = m12_description/launch/robot.launch.py


def _setup(context):
    share = get_package_share_directory(PKG)

    def arg(name, default=None):
        return LaunchConfiguration(name, default=default).perform(context).strip()

    rviz = arg('rviz').lower()
    if rviz not in ('true', 'false'):
        raise RuntimeError(f'rviz:={rviz}: chỉ nhận true hoặc false')
    pose = arg('initial_pose') or ','.join(arg(k, HOME[k]) for k in ('x', 'y', 'yaw'))
    route = arg('route')
    guard = os.path.join(get_package_prefix('m12_description'), 'lib', 'm12_description',
                         'gz_guard.py')
    actions = [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('m12_description'), 'launch', 'sim.launch.py')),
            launch_arguments={'rviz': 'false'}.items()),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'slam_toolbox.launch.py')),
            launch_arguments={'slam_mode': 'localization', 'initial_pose': pose}.items()),
    ]
    if rviz == 'true':
        actions.append(Node(package='rviz2', executable='rviz2', name='rviz2', output='screen',
                            exec_name='rviz2', prefix=f'{guard} --name rviz2 --',
                            arguments=['-d', os.path.join(share, 'rviz', 'localization.rviz')],
                            parameters=[{'use_sim_time': True}]))
    if route:
        actions.append(Node(package=PKG, executable='drive_route.py', name='drive_route',
                            output='screen', exec_name='drive_route',
                            prefix=f'{guard} --name drive_route --',
                            parameters=[{'use_sim_time': True, 'route': route,
                                         'wait_tf': 'map'}]))
    return actions


def generate_launch_description():
    share = get_package_share_directory(PKG)
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value='',
                              description='Posegraph; mặc định $M12_GARAGE_ROOT/slam/maps/b2_garage'),
        DeclareLaunchArgument('initial_pose', default_value='',
                              description='"x,y,yaw" ở khung map; rỗng = vị trí thả robot'),
        DeclareLaunchArgument('route', default_value='',
                              description='Rỗng: lái tay | tên lộ trình trong config/route.yaml'),
        DeclareLaunchArgument('rviz', default_value='true', description='true: mở rviz2'),
        DeclareLaunchArgument('slam_params_file',
                              default_value=os.path.join(share, 'config', 'slam_mapping.yaml'),
                              description='File tham số slam_toolbox (chung với mapping)'),
        DeclareLaunchArgument('localization_params_file',
                              default_value=os.path.join(share, 'config', 'slam_localization.yaml'),
                              description='Tham số riêng của localization, nạp sau'),
        OpaqueFunction(function=_setup),
    ])
