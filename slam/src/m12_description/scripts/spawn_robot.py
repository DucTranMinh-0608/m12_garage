#!/usr/bin/env python3
"""Thả robot vào world đang chạy, có kiểm trước và sau. Dùng bởi launch/robot.launch.py.

Dùng: spawn_robot.py --world W --name N [--timeout GIÂY] -- <lệnh ros_gz_sim create ...>

1. Chờ world W sẵn sàng (service /world/W/scene/info trả lời). --timeout 0: chờ mãi.
2. Model N đã có trong world thì dừng, mã 3. Lý do: `ros_gz_sim create` vẫn trả mã 0 khi server
   từ chối thả vì trùng tên (chỉ có [Wrn] ở log server), launch sẽ phát thêm một TF tĩnh
   odom -> wheel_odom thứ hai bằng vị trí sai (Phase 2).
3. Chạy lệnh create; lệnh lỗi thì trả mã của nó.
4. Kiểm model N đã xuất hiện trong world (chờ tối đa 10 s), không thấy thì mã 4.

Dùng GZ_PARTITION của môi trường (launch đặt sẵn).
"""
import argparse
import subprocess
import sys
import time

from gz.msgs10.empty_pb2 import Empty
from gz.msgs10.scene_pb2 import Scene
from gz.transport13 import Node

TAG = '[spawn_robot]'


def log(msg):
    print(f'{TAG} {msg}', flush=True)


def models(node, world):
    """Tên các model trong world; None nếu world chưa trả lời."""
    ok, scene = node.request(f'/world/{world}/scene/info', Empty(), Empty, Scene, 2000)
    return [m.name for m in scene.model] if ok else None


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--world', required=True)
    ap.add_argument('--name', required=True)
    ap.add_argument('--timeout', type=float, default=0.0)
    ap.add_argument('cmd', nargs=argparse.REMAINDER)
    args = ap.parse_args()
    cmd = args.cmd[1:] if args.cmd[:1] == ['--'] else args.cmd
    if not cmd:
        ap.error('thiếu lệnh create sau --')

    node = Node()
    start = time.monotonic()
    last_note = start
    while (names := models(node, args.world)) is None:
        now = time.monotonic()
        if args.timeout > 0 and now - start > args.timeout:
            log(f'LỖI: world "{args.world}" không trả lời sau {args.timeout:g} s')
            return 2
        if now - last_note >= 10:
            log(f'đang chờ world "{args.world}" (đã {now - start:.0f} s)...')
            last_note = now
        time.sleep(0.5)

    if args.name in names:
        log(f'LỖI: world "{args.world}" đã có model "{args.name}"; không thả thêm')
        return 3

    rc = subprocess.call(cmd)
    if rc != 0:
        log(f'LỖI: lệnh create thoát mã {rc}')
        return rc

    end = time.monotonic() + 10
    while time.monotonic() < end:
        if args.name in (models(node, args.world) or []):
            return 0
        time.sleep(0.2)
    log(f'LỖI: create báo xong nhưng không thấy model "{args.name}" trong world (xem log server)')
    return 4


if __name__ == '__main__':
    sys.exit(main())
