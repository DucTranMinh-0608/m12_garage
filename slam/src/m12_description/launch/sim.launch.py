"""Mở hầm B2 và thả robot bằng một lệnh: garage.launch.py + robot.launch.py.

Nhận mọi tham số của hai launch đó (xem docstring của từng file):
  garage.launch.py: gui, gui_engine, sensor_engine, server_cpu_render, run, verbose, world,
                    gui_config
  robot.launch.py:  x, y, yaw, rviz
  chung:            gz_partition

Ví dụ:
  ros2 launch m12_description sim.launch.py                          # mặc định repo: ogre2, GPU
  ros2 launch m12_description sim.launch.py gui_engine:=ogre server_cpu_render:=true rviz:=true
                                                                     # máy phát triển (D9)
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

PKG = 'm12_description'
DEFAULT_PARTITION = 'm12_garage'


def _setup(context):
    # Chốt partition một lần rồi truyền cho cả hai, để server, bridge và lệnh thả chắc chắn cùng
    # partition.
    partition = (LaunchConfiguration('gz_partition').perform(context).strip()
                 or os.environ.get('GZ_PARTITION', '') or DEFAULT_PARTITION)
    launch_dir = os.path.join(get_package_share_directory(PKG), 'launch')
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(launch_dir, name)),
            launch_arguments={'gz_partition': partition}.items())
        for name in ('garage.launch.py', 'robot.launch.py')
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('gz_partition', default_value='',
                              description='GZ_PARTITION; rỗng: lấy biến môi trường, '
                                          f'không có thì {DEFAULT_PARTITION}'),
        OpaqueFunction(function=_setup),
    ])
