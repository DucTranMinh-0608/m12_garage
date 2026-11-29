"""Chỉ node slam_toolbox (lifecycle), dùng chung cho mapping.launch.py và mapping_from_bag.launch.py.

Tham số:
  slam_mode          async (mặc định) | sync | localization.
                     async: lập bản đồ, bỏ scan khi xử lý không kịp, dùng khi chạy cùng mô phỏng.
                     sync: lập bản đồ, xử lý đủ mọi scan, dùng khi chạy trên rosbag.
                     localization: định vị trên posegraph có sẵn (Phase 5, D7), node
                     localization_slam_toolbox_node, nạp thêm localization_params_file.
  slam_params_file   mặc định share/m12_slam/config/slam_mapping.yaml.
  localization_params_file   (chỉ localization) mặc định config/slam_localization.yaml; nạp SAU
                     slam_params_file nên chỉ cần ghi phần khác chế độ mapping.
  map                (chỉ localization) posegraph, có hoặc không có đuôi .posegraph; mặc định
                     $M12_GARAGE_ROOT/slam/maps/b2_garage. Phải có cả .posegraph và .data.
  initial_pose       (chỉ localization) "x,y,yaw" (m, m, rad) của base_footprint ở khung map (= world,
                     D6) lúc bắt đầu; mặc định "42.0,3.0,0.0" (home).

Từ Jazzy, slam_toolbox là lifecycle node: launch tự phát configure rồi activate như launch mẫu của
gói, không cần lifecycle manager (ROADMAP bài học 5). Node chạy qua gz_guard.py của m12_description
như mọi tiến trình chạy lâu khác (tắt trong <= 4 s, không mồ côi). Node thoát thì tắt cả hệ.
Mọi node đặt use_sim_time: true.
"""
import os

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, EmitEvent, LogInfo, OpaqueFunction,
                            RegisterEventHandler, Shutdown)
from launch.events import matches_action
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from lifecycle_msgs.msg import Transition

PKG = 'm12_slam'
SLAM_MODES = ('async', 'sync', 'localization')
HOME = '42.0,3.0,0.0'


def resolve_map(arg):
    """Đường dẫn posegraph không đuôi (như slam_toolbox cần) từ tham số map; kiểm có .posegraph/.data."""
    m = os.path.expanduser(arg.strip())
    if not m:
        root = os.environ.get('M12_GARAGE_ROOT', '')
        if not root:
            raise RuntimeError('Chưa có M12_GARAGE_ROOT: source slam/install/setup.bash, '
                               'hoặc truyền map:=<posegraph>')
        m = os.path.join(root, 'slam', 'maps', 'b2_garage')
    m = os.path.abspath(m)
    if m.endswith('.posegraph'):
        m = m[:-len('.posegraph')]
    for ext in ('.posegraph', '.data'):
        if not os.path.isfile(m + ext):
            raise RuntimeError(f'map:={arg}: không có {m + ext}')
    return m


def parse_pose(text):
    """"x,y,yaw" -> [x, y, yaw] (float)."""
    try:
        v = [float(t) for t in text.replace(' ', '').split(',')]
    except ValueError:
        v = []
    if len(v) != 3:
        raise RuntimeError(f'initial_pose:={text}: phải là "x,y,yaw" (m, m, rad)')
    return v


def shutdown_once(reason):
    """on_exit cho tiến trình: tắt cả hệ, trừ khi hệ đã đang tắt. Phát Shutdown lần hai khi đang tắt
    làm launch_ros báo "Cannot shutdown a ROS adapter that is not running" và launch thoát mã 1."""
    def handler(_event, context):
        return None if context.is_shutdown else [Shutdown(reason=reason)]
    return handler


def _setup(context):
    mode = LaunchConfiguration('slam_mode').perform(context).strip()
    if mode not in SLAM_MODES:
        raise RuntimeError(f'slam_mode:={mode}: chỉ nhận {" hoặc ".join(SLAM_MODES)}')
    params = os.path.abspath(os.path.expanduser(
        LaunchConfiguration('slam_params_file').perform(context).strip()))
    if not os.path.isfile(params):
        raise RuntimeError(f'slam_params_file:={params}: không có file')
    guard = os.path.join(get_package_prefix('m12_description'), 'lib', 'm12_description',
                         'gz_guard.py')
    plist = [params]
    info = f'tham số {params}'
    if mode == 'localization':
        loc = os.path.abspath(os.path.expanduser(
            LaunchConfiguration('localization_params_file').perform(context).strip()))
        if not os.path.isfile(loc):
            raise RuntimeError(f'localization_params_file:={loc}: không có file')
        posegraph = resolve_map(LaunchConfiguration('map').perform(context))
        pose = parse_pose(LaunchConfiguration('initial_pose').perform(context))
        plist += [loc, {'map_file_name': posegraph, 'map_start_pose': pose}]
        info += (f' + {loc}; bản đồ {posegraph}; vị trí đầu ({pose[0]:.3f}; {pose[1]:.3f}; '
                 f'{pose[2]:.4f} rad)')
    node = LifecycleNode(
        package='slam_toolbox', executable=f'{mode}_slam_toolbox_node', name='slam_toolbox',
        namespace='', output='screen', exec_name='slam_toolbox',
        # slam_toolbox 2.8.5 thỉnh thoảng abort lúc tắt (bài học 37): guard coi đó là thoát bình thường.
        prefix=f'{guard} --name slam_toolbox --tolerate-abort-on-stop --',
        parameters=plist + [{'use_sim_time': True, 'use_lifecycle_manager': False}],
        on_exit=shutdown_once('slam_toolbox đã thoát'))
    configure = EmitEvent(event=ChangeState(
        lifecycle_node_matcher=matches_action(node),
        transition_id=Transition.TRANSITION_CONFIGURE))
    activate = RegisterEventHandler(OnStateTransition(
        target_lifecycle_node=node, start_state='configuring', goal_state='inactive',
        entities=[LogInfo(msg=f'[{PKG}] slam_toolbox đã configure, activate'),
                  EmitEvent(event=ChangeState(
                      lifecycle_node_matcher=matches_action(node),
                      transition_id=Transition.TRANSITION_ACTIVATE))]))
    return [LogInfo(msg=f'[{PKG}] slam_toolbox {mode}, {info}'),
            node, configure, activate]


def generate_launch_description():
    share = get_package_share_directory(PKG)
    return LaunchDescription([
        DeclareLaunchArgument('slam_mode', default_value='async',
                              description='Chế độ slam_toolbox: async | sync | localization'),
        DeclareLaunchArgument('slam_params_file',
                              default_value=os.path.join(share, 'config', 'slam_mapping.yaml'),
                              description='File tham số slam_toolbox'),
        DeclareLaunchArgument('localization_params_file',
                              default_value=os.path.join(share, 'config', 'slam_localization.yaml'),
                              description='(localization) tham số nạp sau slam_params_file'),
        DeclareLaunchArgument('map', default_value='',
                              description='(localization) posegraph; mặc định '
                                          '$M12_GARAGE_ROOT/slam/maps/b2_garage'),
        DeclareLaunchArgument('initial_pose', default_value=HOME,
                              description='(localization) "x,y,yaw" của base_footprint ở khung map'),
        OpaqueFunction(function=_setup),
    ])
