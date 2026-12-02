#!/usr/bin/env python3
"""Đổi xe trong world đang chạy theo kịch bản config/car_changes.yaml (Phase 5, thử "xe thay đổi", D5).

Gỡ xe bằng service /world/<world>/remove (gz.msgs.Entity), thêm xe bằng /world/<world>/create
(gz.msgs.EntityFactory, sdf_filename model://vehicles/<mẫu>). KHÔNG sửa worlds/parking.sdf: tắt mô phỏng
là world trở lại như cũ.

Các bước:
  1. chờ world trả lời (service /world/<world>/scene/info);
  2. kiểm: mọi xe cần gỡ đang có, mọi tên xe cần thêm chưa có (nếu sai thì dừng, mã 3);
  3. gỡ, thêm;
  4. kiểm lại danh sách model (create/remove trả lời "xong" cả khi server từ chối, như ROADMAP bài học 16),
     chờ tối đa 10 s. Không khớp thì mã 4.

Dùng:
  change_cars.py [--scenario FILE] [--world parking] [--timeout GIÂY]
Mặc định FILE là share/m12_slam/config/car_changes.yaml. --timeout 0: chờ world mãi.
Thoát 0 khi world đã đúng kịch bản.
"""
import argparse
import math
import os
import sys
import time

import yaml
from gz.msgs10.boolean_pb2 import Boolean
from gz.msgs10.empty_pb2 import Empty
from gz.msgs10.entity_factory_pb2 import EntityFactory
from gz.msgs10.entity_pb2 import Entity
from gz.msgs10.scene_pb2 import Scene
from gz.transport13 import Node

TAG = '[change_cars]'


def log(msg):
    print(f'{TAG} {msg}', flush=True)


def models(node, world):
    ok, scene = node.request(f'/world/{world}/scene/info', Empty(), Empty, Scene, 2000)
    return {m.name for m in scene.model} if ok else None


def default_scenario():
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory('m12_slam'), 'config', 'car_changes.yaml')


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument('--scenario', default='')
    ap.add_argument('--world', default='')
    ap.add_argument('--timeout', type=float, default=120.0)
    a, _ = ap.parse_known_args()        # bỏ qua --ros-args nếu chạy qua ros2 run/launch
    path = a.scenario or default_scenario()
    with open(path) as f:
        sc = yaml.safe_load(f)
    world = a.world or sc.get('world', 'parking')
    remove, add = list(sc.get('remove', [])), list(sc.get('add', []))
    log(f'kịch bản {path}: gỡ {len(remove)}, thêm {len(add)} xe trong world "{world}"')

    node = Node()
    start = time.monotonic()
    while (names := models(node, world)) is None:
        if a.timeout > 0 and time.monotonic() - start > a.timeout:
            log(f'LỖI: world "{world}" không trả lời sau {a.timeout:g} s')
            return 2
        time.sleep(0.5)
    n_cars = sum(1 for n in names if n.startswith('car_'))
    missing = [n for n in remove if n not in names]
    clash = [c['name'] for c in add if c['name'] in names]
    if missing or clash:
        log(f'LỖI: world không khớp kịch bản (thiếu: {missing}, đã có: {clash}); không đổi gì')
        return 3

    for name in remove:
        ok, rep = node.request(f'/world/{world}/remove', Entity(name=name, type=Entity.MODEL),
                               Entity, Boolean, 5000)
        log(f'gỡ {name}: {"ok" if ok and rep.data else "LỖI"}')
    for c in add:
        x, y, yaw = (float(v) for v in c['pose'])
        req = EntityFactory(sdf_filename=f'model://vehicles/{c["model"]}', name=c['name'],
                            allow_renaming=False)
        req.pose.position.x, req.pose.position.y, req.pose.position.z = x, y, 0.0
        req.pose.orientation.z, req.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        ok, rep = node.request(f'/world/{world}/create', req, EntityFactory, Boolean, 5000)
        log(f'thêm {c["name"]} ({c["model"]}) tại ({x:g}; {y:g}; {math.degrees(yaw):.0f}°): '
            f'{"ok" if ok and rep.data else "LỖI"}')

    want_gone, want_new = set(remove), {c['name'] for c in add}
    end = time.monotonic() + 10
    while time.monotonic() < end:
        names = models(node, world) or set()
        if not (names & want_gone) and want_new <= names:
            n_after = sum(1 for n in names if n.startswith('car_'))
            log(f'xong: {n_cars} -> {n_after} xe; đổi {len(remove) + len(add)} vị trí')
            return 0
        time.sleep(0.2)
    log(f'LỖI: sau 10 s world vẫn chưa đúng kịch bản (còn {sorted(names & want_gone)}, '
        f'thiếu {sorted(want_new - names)}); xem log server')
    return 4


if __name__ == '__main__':
    sys.exit(main())
