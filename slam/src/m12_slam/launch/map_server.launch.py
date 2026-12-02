"""Phát bản đồ có sẵn (file yaml) bằng nav2_map_server, một lệnh (Phase 6, ROADMAP mục 8).

Dùng khi Navigation cần ảnh bản đồ từ file mà không chạy slam_toolbox, ví dụ khi định vị bằng AMCL,
hoặc để có bản đồ đúng tới từng ô (`/map` của slam_toolbox lệch nửa ô, ROADMAP bài học 24).

map_server là lifecycle node: launch tự configure rồi activate bằng `nav2_util lifecycle_bringup`
(có sẵn cùng nav2_map_server, không cần nav2_lifecycle_manager). Tin bản đồ là transient_local, frame
`map` (trùng world Gazebo, D6).

Tham số:
  map            file yaml; mặc định $M12_GARAGE_ROOT/slam/maps/b2_garage.yaml
                 (b2_structure.yaml: bản chỉ có kết cấu, sinh từ SDF, để tham khảo)
  topic          topic phát bản đồ, mặc định /map
  node_name      mặc định map_server
  use_sim_time   mặc định true (mọi node trong mô phỏng dùng giờ mô phỏng)

Không chạy cùng localization.launch.py trên cùng topic /map: slam_toolbox localization cũng phát /map
(dựng từ posegraph). Muốn có cả hai thì đổi topic, ví dụ topic:=/map_file.

Ví dụ:
  ros2 launch m12_slam map_server.launch.py
  ros2 launch m12_slam map_server.launch.py map:=$M12_GARAGE_ROOT/slam/maps/b2_structure.yaml \
      topic:=/map_structure node_name:=map_server_structure
"""
import os

from ament_index_python.packages import get_package_prefix
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch_ros.actions import Node
from launch.substitutions import LaunchConfiguration


def _setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context).strip()

    root = os.environ.get('M12_GARAGE_ROOT', '')
    path = arg('map') or os.path.join(root, 'slam', 'maps', 'b2_garage.yaml')
    if not os.path.isfile(path):
        raise RuntimeError(f'Không thấy file bản đồ: {path} (source slam/install/setup.bash?)')
    sim = arg('use_sim_time').lower()
    if sim not in ('true', 'false'):
        raise RuntimeError(f'use_sim_time:={sim}: chỉ nhận true hoặc false')
    name = arg('node_name')
    guard = os.path.join(get_package_prefix('m12_description'), 'lib', 'm12_description',
                         'gz_guard.py')
    bringup = os.path.join(get_package_prefix('nav2_util'), 'lib', 'nav2_util',
                           'lifecycle_bringup')
    return [
        Node(package='nav2_map_server', executable='map_server', name=name, output='screen',
             exec_name=name, prefix=f'{guard} --name {name} --',
             parameters=[{'yaml_filename': path, 'topic_name': arg('topic'),
                          'frame_id': 'map', 'use_sim_time': sim == 'true'}]),
        # configure + activate; thoát ngay sau khi xong
        ExecuteProcess(cmd=[bringup, name], name='map_server_bringup', output='screen'),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value='',
                              description='File yaml; mặc định slam/maps/b2_garage.yaml'),
        DeclareLaunchArgument('topic', default_value='/map', description='Topic bản đồ'),
        DeclareLaunchArgument('node_name', default_value='map_server', description='Tên node'),
        DeclareLaunchArgument('use_sim_time', default_value='true', description='Giờ mô phỏng'),
        OpaqueFunction(function=_setup),
    ])
