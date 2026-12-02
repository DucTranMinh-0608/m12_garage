"""Mở hầm B2: server và GUI `gz sim` chạy hai tiến trình riêng, kèm bridge /clock.

Đọc thẳng worlds/parking.sdf, models/ và config/gui.config của repo m12_garage (thư mục gốc lấy từ
biến M12_GARAGE_ROOT do `source install/setup.bash` đặt). Không chép, không sửa file của repo.

Tham số:
  gui                true (mặc định) | false: chỉ chạy server.
  gui_engine         Engine của GUI: ogre2 (mặc định, như repo) | ogre.
  sensor_engine      Engine của sensor trên server: ogre2 (mặc định, như repo) | ogre.
  server_cpu_render  false (mặc định) | true: LIBGL_ALWAYS_SOFTWARE=1 chỉ cho tiến trình server
                     (render sensor bằng CPU). Cần trên máy ảo có GPU ảo, nơi gpu_lidar đo sai
                     khi render bằng GPU (D9). Vẫn cần DISPLAY.
  gz_partition       Partition của gz-transport. Mặc định: biến GZ_PARTITION nếu đã đặt, không thì
                     m12_garage (trùng image Docker của repo). Lệnh `gz ...` ở terminal khác phải
                     đặt cùng GZ_PARTITION.
  run                true (mặc định): chạy mô phỏng ngay | false: mở ở trạng thái tạm dừng.
  verbose            Mức log của gz (0–4), mặc định 3.
  world, gui_config  Mặc định worlds/parking.sdf và config/gui.config của repo.

Cờ --render-engine-gui / --render-engine-server thắng giá trị ogre2 ghim trong config/gui.config
và worlds/parking.sdf (đã kiểm ở Phase 0), nên đổi engine không cần sửa hay chép file.

Ví dụ:
  ros2 launch m12_description garage.launch.py                       # mặc định repo: ogre2, GPU
  ros2 launch m12_description garage.launch.py gui_engine:=ogre server_cpu_render:=true
                                                                     # máy phát triển (D9)
  ros2 launch m12_description garage.launch.py gui:=false            # không GUI
"""

import os

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction,
                            SetEnvironmentVariable, Shutdown)
from launch.substitutions import LaunchConfiguration

PKG = 'm12_description'
ENGINES = ('ogre', 'ogre2')
DEFAULT_PARTITION = 'm12_garage'


def _shutdown_once(reason):
    """on_exit: tắt cả hệ, trừ khi hệ đã đang tắt. Khi launch có LifecycleNode (slam_toolbox, Phase 3),
    phát Shutdown lần hai lúc đang tắt làm launch_ros báo "Cannot shutdown a ROS adapter that is not
    running" và ros2 launch thoát mã 1 (ROADMAP bài học 20)."""
    def handler(_event, context):
        return None if context.is_shutdown else [Shutdown(reason=reason)]
    return handler


def _arg(context, name):
    return LaunchConfiguration(name).perform(context).strip()


def _bool(context, name):
    v = _arg(context, name).lower()
    if v not in ('true', 'false'):
        raise RuntimeError(f'{name}:={v}: chỉ nhận true hoặc false')
    return v == 'true'


def _engine(context, name):
    v = _arg(context, name)
    if v not in ENGINES:
        raise RuntimeError(f'{name}:={v}: chỉ nhận {" hoặc ".join(ENGINES)}')
    return v


def _gz_sim_pids(partition):
    """PID các tiến trình `gz sim` của người dùng này đang chạy trong partition cho trước."""
    pids = []
    for d in os.listdir('/proc'):
        if not d.isdigit() or int(d) == os.getpid():
            continue
        try:
            with open(f'/proc/{d}/cmdline', 'rb') as f:
                argv = [a.decode(errors='replace') for a in f.read().split(b'\0') if a]
            if not any(os.path.basename(a) == 'gz' and b == 'sim' for a, b in zip(argv, argv[1:])):
                continue
            with open(f'/proc/{d}/environ', 'rb') as f:
                env = dict(e.split(b'=', 1) for e in f.read().split(b'\0') if b'=' in e)
        except OSError:  # tiến trình đã thoát hoặc của người dùng khác
            continue
        if env.get(b'GZ_PARTITION', b'').decode(errors='replace') == partition:
            pids.append(int(d))
    return pids


def _setup(context):
    root = os.environ.get('M12_GARAGE_ROOT', '')
    if not root or not os.path.isdir(root):
        raise RuntimeError('Chưa có M12_GARAGE_ROOT: source slam/install/setup.bash sau khi build')

    world = _arg(context, 'world') or os.path.join(root, 'worlds', 'parking.sdf')
    gui_config = _arg(context, 'gui_config') or os.path.join(root, 'config', 'gui.config')
    gui = _bool(context, 'gui')
    run = _bool(context, 'run')
    cpu = _bool(context, 'server_cpu_render')
    gui_engine = _engine(context, 'gui_engine')
    sensor_engine = _engine(context, 'sensor_engine')
    verbose = _arg(context, 'verbose')
    partition = (_arg(context, 'gz_partition') or os.environ.get('GZ_PARTITION', '')
                 or DEFAULT_PARTITION)

    for path in [world] + ([gui_config] if gui else []):
        if not os.path.isfile(path):
            raise RuntimeError(f'Không thấy file: {path}')
    if not verbose.isdigit() or int(verbose) > 4:
        raise RuntimeError(f'verbose:={verbose}: chỉ nhận 0–4')

    # Server cũ còn chạy cùng partition sẽ trộn với lần chạy này (bài học 4): dừng ngay.
    old = _gz_sim_pids(partition)
    if old:
        raise RuntimeError(
            f'Đang có gz sim trong partition "{partition}" (pid {" ".join(map(str, old))}). '
            f'Tắt chúng (kill -INT, hoặc kill -9 nếu không thoát) hoặc dùng gz_partition khác.')

    warnings = []
    if not os.environ.get('DISPLAY'):
        if gui:
            warnings.append('không có DISPLAY: GUI sẽ không mở được')
        if cpu:
            warnings.append('không có DISPLAY: sensor render CPU sẽ ra dữ liệu sai (bài học 1)')

    resource = [os.path.join(root, 'models'), os.path.join(root, 'worlds')]
    old_resource = os.environ.get('GZ_SIM_RESOURCE_PATH', '')
    resource += [p for p in old_resource.split(os.pathsep) if p and p not in resource]

    # Mọi tiến trình chạy qua gz_guard.py (tắt trong ≤ 4 s, không mồ côi, xem đầu file script).
    guard = os.path.join(get_package_prefix(PKG), 'lib', PKG, 'gz_guard.py')

    def guarded(name, cmd, guard_opts=(), env=None):
        return ExecuteProcess(
            cmd=[guard, '--name', name, *guard_opts, '--'] + cmd, name=name, output='screen',
            additional_env=env or {}, on_exit=_shutdown_once(f'{name} đã thoát'))

    def gz_proc(name, engine, gz_args, env=None, kill_now=False):
        # ogre (ogre1) luôn segfault khi huỷ scene lúc tắt (Phase 0). GUI không giữ trạng thái gì
        # nên với ogre thì SIGKILL ngay, khỏi chờ nó segfault (đôi khi còn treo trong lúc in
        # backtrace, Phase 1).
        opts = (['--tolerate-segv'] if engine == 'ogre' else []) + (
            ['--kill-after', '0'] if kill_now and engine == 'ogre' else [])
        return guarded(name, ['gz', 'sim'] + gz_args, opts, env)

    server_args = ['-s'] + (['-r'] if run else []) + [
        '-v', verbose, '--render-engine-server', sensor_engine, world]
    server_env = {'LIBGL_ALWAYS_SOFTWARE': '1'} if cpu else {}
    gui_args = ['-g', '-v', verbose, '--render-engine-gui', gui_engine, '--gui-config', gui_config]

    summary = (
        f'[{PKG}] GZ_PARTITION={partition} | sensor: {sensor_engine} '
        f'{"CPU (LIBGL_ALWAYS_SOFTWARE=1)" if cpu else "GPU"} | '
        f'GUI: {gui_engine if gui else "tắt"} | world: {world}')

    actions = [
        SetEnvironmentVariable('GZ_PARTITION', partition),
        SetEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.pathsep.join(resource)),
        LogInfo(msg=summary),
    ]
    actions += [LogInfo(msg=f'[{PKG}] CẢNH BÁO: {w}') for w in warnings]
    actions.append(gz_proc('gz_server', sensor_engine, server_args, server_env))
    if gui:
        actions.append(gz_proc('gz_gui', gui_engine, gui_args, kill_now=True))
    # Bridge /clock. Chạy qua guard thay vì launch_ros Node: parameter_bridge thỉnh thoảng treo sau
    # SIGINT khi server tắt cùng lúc, rồi segfault khi nhận SIGTERM (Phase 1).
    bridge_exe = os.path.join(get_package_prefix('ros_gz_bridge'), 'lib', 'ros_gz_bridge',
                              'parameter_bridge')
    bridge_cfg = os.path.join(get_package_share_directory(PKG), 'config', 'garage_bridge.yaml')
    actions.append(guarded('garage_bridge', [
        bridge_exe, '--ros-args', '-r', '__node:=garage_bridge',
        '-p', f'config_file:={bridge_cfg}']))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true',
                              description='true: mở GUI (tiến trình riêng) | false: chỉ server'),
        DeclareLaunchArgument('gui_engine', default_value='ogre2', choices=list(ENGINES),
                              description='Engine của GUI'),
        DeclareLaunchArgument('sensor_engine', default_value='ogre2', choices=list(ENGINES),
                              description='Engine của sensor trên server'),
        DeclareLaunchArgument('server_cpu_render', default_value='false',
                              description='true: server render bằng CPU (LIBGL_ALWAYS_SOFTWARE=1)'),
        DeclareLaunchArgument('gz_partition', default_value='',
                              description='GZ_PARTITION; rỗng: lấy biến môi trường, '
                                          f'không có thì {DEFAULT_PARTITION}'),
        DeclareLaunchArgument('run', default_value='true',
                              description='true: chạy mô phỏng ngay | false: mở tạm dừng'),
        DeclareLaunchArgument('verbose', default_value='3', description='Mức log của gz (0–4)'),
        DeclareLaunchArgument('world', default_value='',
                              description='File world; rỗng: worlds/parking.sdf của repo'),
        DeclareLaunchArgument('gui_config', default_value='',
                              description='File cấu hình GUI; rỗng: config/gui.config của repo'),
        OpaqueFunction(function=_setup),
    ])
