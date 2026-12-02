"""Thả robot m12_robot vào world `parking` đang chạy, kèm robot_state_publisher, TF tĩnh, bridge.

Chạy sau garage.launch.py (hoặc dùng sim.launch.py để chạy cả hai). Nếu server chưa sẵn sàng,
scripts/spawn_robot.py chờ tới khi world trả lời. World đã có m12_robot thì không thả thêm, launch
tắt và in lệnh gỡ robot.

Cây TF (REP-105, slam/docs/ROADMAP.md D6):
  odom -> wheel_odom              TF tĩnh bằng đúng vị trí thả (x, y, yaw): khung odom trùng world
  wheel_odom -> base_footprint    DiffDrive (Gazebo, qua bridge), gốc wheel_odom = chỗ thả
  base_footprint -> base_link -> lidar_link, imu_link, *_wheel_link, caster_link
                                  robot_state_publisher
  map -> odom                     không phát ở đây (slam_toolbox, từ Phase 3)

Lệnh thả và TF tĩnh lấy cùng một bộ tham số x, y, yaw nên không thể lệch nhau.

Tham số:
  x, y, yaw     Vị trí thả ở khung world (m, m, rad). Mặc định home (42,0; 3,0; 0) ở vùng rẽ đông,
                gần tủ robot.
  gz_partition  Như garage.launch.py: mặc định biến GZ_PARTITION, không có thì m12_garage.
  rviz          false (mặc định) | true: mở rviz2 với rviz/robot.rviz.

Mọi node đặt use_sim_time: true. Robot ở lại trong world sau khi tắt launch này; muốn thả lại thì
tắt cả hầm, hoặc gỡ robot trước:
  GZ_PARTITION=m12_garage gz service -s /world/parking/remove --reqtype gz.msgs.Entity \\
    --reptype gz.msgs.Boolean --timeout 5000 --req 'name: "m12_robot" type: MODEL'
"""

import math
import os

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction,
                            RegisterEventHandler, SetEnvironmentVariable, Shutdown)
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

PKG = 'm12_description'
ROBOT = 'm12_robot'
WORLD = 'parking'
DEFAULT_PARTITION = 'm12_garage'
HOME = {'x': '42.0', 'y': '3.0', 'yaw': '0.0'}
SIM_TIME = {'use_sim_time': True}


def _shutdown_once(reason):
    """on_exit: tắt cả hệ, trừ khi hệ đã đang tắt. Khi launch có LifecycleNode (slam_toolbox, Phase 3),
    phát Shutdown lần hai lúc đang tắt làm launch_ros báo "Cannot shutdown a ROS adapter that is not
    running" và ros2 launch thoát mã 1 (ROADMAP bài học 20)."""
    def handler(_event, context):
        return None if context.is_shutdown else [Shutdown(reason=reason)]
    return handler


def _arg(context, name):
    return LaunchConfiguration(name).perform(context).strip()


def _float(context, name):
    v = _arg(context, name)
    try:
        f = float(v)
    except ValueError:
        raise RuntimeError(f'{name}:={v}: phải là số') from None
    if not math.isfinite(f):
        raise RuntimeError(f'{name}:={v}: phải là số hữu hạn')
    return f


def _setup(context):
    x, y, yaw = (_float(context, k) for k in ('x', 'y', 'yaw'))
    rviz = _arg(context, 'rviz').lower()
    if rviz not in ('true', 'false'):
        raise RuntimeError(f'rviz:={rviz}: chỉ nhận true hoặc false')
    partition = (_arg(context, 'gz_partition') or os.environ.get('GZ_PARTITION', '')
                 or DEFAULT_PARTITION)

    share = get_package_share_directory(PKG)
    xacro_file = os.path.join(share, 'urdf', f'{ROBOT}.urdf.xacro')
    description = ParameterValue(Command(['xacro ', xacro_file]), value_type=str)
    # Dạng số cố định để TF tĩnh và lệnh thả dùng đúng cùng một chuỗi.
    sx, sy, syaw = (repr(v) for v in (x, y, yaw))

    # Mọi tiến trình chạy lâu đều qua gz_guard.py, như garage.launch.py: nhận đúng một tín hiệu tắt,
    # quá 4 s chưa thoát thì bị SIGKILL, và chết theo launch kể cả khi launch bị kill -9.
    guard = os.path.join(get_package_prefix(PKG), 'lib', PKG, 'gz_guard.py')

    def guard_prefix(name):
        return f'{guard} --name {name} --'

    actions = [
        SetEnvironmentVariable('GZ_PARTITION', partition),
        LogInfo(msg=f'[{PKG}] thả {ROBOT} tại x={sx} y={sy} yaw={syaw} '
                    f'(world {WORLD}, GZ_PARTITION={partition})'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             name='robot_state_publisher', output='screen',
             exec_name='robot_state_publisher', prefix=guard_prefix('robot_state_publisher'),
             parameters=[{'robot_description': description, **SIM_TIME}]),
        Node(package='tf2_ros', executable='static_transform_publisher',
             name='odom_to_wheel_odom', output='screen',
             exec_name='odom_to_wheel_odom', prefix=guard_prefix('odom_to_wheel_odom'),
             arguments=['--x', sx, '--y', sy, '--z', '0', '--yaw', syaw, '--pitch', '0',
                        '--roll', '0', '--frame-id', 'odom', '--child-frame-id', 'wheel_odom'],
             parameters=[SIM_TIME]),
        Node(package=PKG, executable='scan_decimator.py', name='scan_decimator', output='screen',
             exec_name='scan_decimator', prefix=guard_prefix('scan_decimator'),
             parameters=[{'input': '/scan_full', 'output': '/scan', 'samples': 360,
                          **SIM_TIME}]),
    ]

    # Lệnh thả tự thoát sau khi thả xong; không qua guard để đọc đúng mã thoát. spawn_robot.py chờ
    # world, từ chối nếu robot đã có (create không báo lỗi khi trùng tên), rồi kiểm robot đã vào.
    create_exe = os.path.join(get_package_prefix('ros_gz_sim'), 'lib', 'ros_gz_sim', 'create')
    spawn = ExecuteProcess(
        cmd=[os.path.join(get_package_prefix(PKG), 'lib', PKG, 'spawn_robot.py'),
             '--world', WORLD, '--name', ROBOT, '--',
             create_exe, '-world', WORLD, '-name', ROBOT, '-topic', 'robot_description',
             '-x', sx, '-y', sy, '-z', '0.0', '-Y', syaw],
        name='spawn_robot', output='screen')
    remove_cmd = (f'GZ_PARTITION={partition} gz service -s /world/{WORLD}/remove '
                  f'--reqtype gz.msgs.Entity --reptype gz.msgs.Boolean --timeout 5000 '
                  f'--req \'name: "{ROBOT}" type: MODEL\'')

    def on_spawn_exit(event, ctx):
        if event.returncode == 0:
            return [LogInfo(msg=f'[{PKG}] đã thả {ROBOT}')]
        if ctx.is_shutdown:  # bị tắt trong lúc đang chờ server
            return []
        return [LogInfo(msg=f'[{PKG}] LỖI: thả {ROBOT} thất bại (mã {event.returncode}). Nếu '
                            f'robot đã có trong world (mã 3), gỡ bằng: {remove_cmd}'),
                Shutdown(reason='thả robot thất bại')]

    actions += [spawn, RegisterEventHandler(OnProcessExit(target_action=spawn,
                                                          on_exit=on_spawn_exit))]

    # Bridge: thêm lý do parameter_bridge thỉnh thoảng treo sau SIGINT khi server tắt cùng lúc
    # (ROADMAP bài học 14). Bridge thoát thì tắt cả hệ.
    bridge_exe = os.path.join(get_package_prefix('ros_gz_bridge'), 'lib', 'ros_gz_bridge',
                              'parameter_bridge')
    bridge_cfg = os.path.join(share, 'config', 'robot_bridge.yaml')
    actions.append(ExecuteProcess(
        cmd=guard_prefix('robot_bridge').split() + [
            bridge_exe, '--ros-args', '-r', '__node:=robot_bridge',
            '-p', f'config_file:={bridge_cfg}'],
        name='robot_bridge', output='screen',
        on_exit=_shutdown_once('robot_bridge đã thoát')))

    if rviz == 'true':
        actions.append(Node(package='rviz2', executable='rviz2', name='rviz2', output='screen',
                            exec_name='rviz2', prefix=guard_prefix('rviz2'),
                            arguments=['-d', os.path.join(share, 'rviz', 'robot.rviz')],
                            parameters=[SIM_TIME]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('x', default_value=HOME['x'],
                              description='Vị trí thả, khung world (m). Mặc định home'),
        DeclareLaunchArgument('y', default_value=HOME['y'],
                              description='Vị trí thả, khung world (m). Mặc định home'),
        DeclareLaunchArgument('yaw', default_value=HOME['yaw'],
                              description='Hướng thả, khung world (rad). Mặc định home'),
        DeclareLaunchArgument('gz_partition', default_value='',
                              description='GZ_PARTITION; rỗng: lấy biến môi trường, '
                                          f'không có thì {DEFAULT_PARTITION}'),
        DeclareLaunchArgument('rviz', default_value='false',
                              description='true: mở rviz2 với rviz/robot.rviz'),
        OpaqueFunction(function=_setup),
    ])
