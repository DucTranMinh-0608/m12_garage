"""Nav2 (A*) cho hầm B2: map_server + AMCL, Nav2 và RViz trong một lệnh.

Chạy SAU khi hầm + robot đã lên (terminal khác):
    ros2 launch m12_description sim.launch.py [gui:=false]
Rồi:
    ros2 launch ~/project3/m12_garage/navigation/launch/nav_b2.launch.py [rviz:=false]

Tương đương 3 lệnh cũ: nav2_bringup localization_launch.py, navigation_launch.py (khởi động chậm
nav_delay giây để AMCL kịp active) và rviz2 với navigation/rviz/nav_b2.rviz.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

NAV_DIR = os.path.dirname(os.path.dirname(os.path.realpath(__file__)))  # .../navigation
REPO_DIR = os.path.dirname(NAV_DIR)                                      # .../m12_garage


def generate_launch_description():
    bringup = os.path.join(get_package_share_directory('nav2_bringup'), 'launch')
    use_sim_time = LaunchConfiguration('use_sim_time')
    params_file = LaunchConfiguration('params_file')

    args = [
        DeclareLaunchArgument('map', default_value=os.path.join(REPO_DIR, 'slam', 'maps', 'b2_garage.yaml'),
                              description='Bản đồ bàn giao của nhóm SLAM'),
        DeclareLaunchArgument('params_file', default_value=os.path.join(NAV_DIR, 'config', 'nav2_b2.yaml'),
                              description='Tham số Nav2 (planner NavFn use_astar: true)'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true', description='Mở RViz nav_b2.rviz'),
        DeclareLaunchArgument('nav_delay', default_value='5.0',
                              description='Số giây chờ AMCL active trước khi bật Nav2'),
    ]

    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup, 'localization_launch.py')),
        launch_arguments={'map': LaunchConfiguration('map'), 'params_file': params_file,
                          'use_sim_time': use_sim_time, 'autostart': 'true'}.items())

    navigation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup, 'navigation_launch.py')),
        launch_arguments={'params_file': params_file, 'use_sim_time': use_sim_time,
                          'autostart': 'true'}.items())

    rviz = Node(
        package='rviz2', executable='rviz2', name='rviz2_nav', output='log',
        arguments=['-d', os.path.join(NAV_DIR, 'rviz', 'nav_b2.rviz')],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(LaunchConfiguration('rviz')))

    return LaunchDescription(args + [
        localization,
        TimerAction(period=LaunchConfiguration('nav_delay'), actions=[navigation]),
        rviz,
    ])
