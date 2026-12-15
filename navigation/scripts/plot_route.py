#!/usr/bin/env python3
"""Vẽ lộ trình từ route_data.json (do rec_route.py ghi) lên bản đồ b2_garage.

Nét đứt: đường A* (/plan đầu tiên của mỗi chặng). Nét liền: quỹ đạo thật /ground_truth/odom.
Ra:  10_ban_do_toan_lo_trinh.png và 11.., 12.., ... _ban_do_chang_<k>.png; in chiều dài từng chặng.

Ví dụ (mặc định là lộ trình start → car_C06 → car_C01 → start → car_A01 → start):
  python3 plot_route.py --data anh_navigation/route_data.json --out anh_navigation
Lộ trình khác:
  python3 plot_route.py --data d/route_data.json --out d \
      --stops "start,42,3,0;car_C06,29.05,15.5,90;start,42,3,0" \
      --labels "car_C06,31.45,15.465"
"""
import argparse
import json
import math
import os

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import yaml  # noqa: E402
from PIL import Image  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_MAP = os.path.normpath(os.path.join(HERE, '..', '..', 'slam', 'maps', 'b2_garage.yaml'))
# Điểm dừng: tên, x, y, yaw(độ). Điểm đầu là nơi xuất phát.
DEFAULT_STOPS = ('start,42,3,0;car_C06,29.05,15.5,90;car_C01,9.85,15.0,90;'
                 'start,42,3,0;car_A01,7.4,28.8,90;start,42,3,0')
# Nhãn xe lấy từ worlds/parking.sdf
DEFAULT_LABELS = 'car_A01,7.4,32.47;car_C01,7.45,15.175;car_C06,31.45,15.465'
HOME = (42.0, 3.0)
COLORS = plt.rcParams['axes.prop_cycle'].by_key()['color']


def parse_items(text):
    out = []
    for item in filter(None, text.split(';')):
        name, *nums = item.split(',')
        out.append((name.strip(), *map(float, nums)))
    return out


def length(xy):
    return sum(math.dist(xy[i], xy[i + 1]) for i in range(len(xy) - 1))


def load_map(yaml_path):
    with open(yaml_path) as f:
        meta = yaml.safe_load(f)
    img = Image.open(os.path.join(os.path.dirname(yaml_path), meta['image']))
    ox, oy = meta['origin'][:2]
    w, h = img.size
    extent = [ox, ox + w * meta['resolution'], oy, oy + h * meta['resolution']]
    return img, extent


def draw_base(ax, img, extent, labels):
    ax.imshow(img, cmap='gray', extent=extent, origin='upper', vmin=0, vmax=255)
    for name, x, y in labels:
        ax.text(x, y, name, fontsize=8, ha='center', va='center',
                bbox=dict(boxstyle='round,pad=0.2', fc='yellow', alpha=0.85))
    ax.plot(*HOME, marker='*', color='black', markersize=14)
    ax.text(HOME[0] - 4.2, HOME[1] - 2.0, 'start/home', fontsize=8)
    ax.set_xlim(extent[0], extent[1])
    ax.set_ylim(extent[2], extent[3])
    ax.set_aspect('equal')
    ax.set_xlabel('x (m) – khung map = world')
    ax.set_ylabel('y (m)')


def draw_leg(ax, leg, name, color, traj, plan, goal):
    if plan:
        ax.plot(*zip(*plan), '--', color=color, lw=1.2)
    if traj:
        ax.plot(*zip(*traj), '-', color=color, lw=2.0, label=f'{leg}. {name}')
    _, gx, gy, gyaw = goal
    ax.plot(gx, gy, 'o', mfc='none', mec=color, ms=12, mew=2)
    ax.arrow(gx, gy, 1.2 * math.cos(math.radians(gyaw)), 1.2 * math.sin(math.radians(gyaw)),
             color=color, width=0.06, head_width=0.45, length_includes_head=True)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--data', required=True, help='route_data.json')
    ap.add_argument('--out', required=True, help='thư mục ghi ảnh')
    ap.add_argument('--map', default=DEFAULT_MAP, help='file yaml bản đồ (mặc định slam/maps/b2_garage.yaml)')
    ap.add_argument('--stops', default=DEFAULT_STOPS, help='"tên,x,y,yaw_độ;..." điểm đầu là xuất phát')
    ap.add_argument('--labels', default=DEFAULT_LABELS, help='"tên,x,y;..." nhãn vẽ trên bản đồ')
    args = ap.parse_args()

    with open(args.data) as f:
        data = json.load(f)
    stops = parse_items(args.stops)
    labels = parse_items(args.labels)
    img, extent = load_map(args.map)
    os.makedirs(args.out, exist_ok=True)

    legs = sorted({p['leg'] for p in data['plans']} | {t[3] for t in data['traj'] if t[3] > 0})
    plans = {p['leg']: [tuple(q) for q in p['xy']] for p in data['plans']}
    trajs = {k: [(t[1], t[2]) for t in data['traj'] if t[3] == k] for k in legs}

    def leg_name(k):
        if k < len(stops):
            return f'{stops[k - 1][0]} → {stops[k][0]}'
        return f'chặng {k}'

    def goal_of(k):
        return stops[k] if k < len(stops) else (None, *trajs[k][-1], 0.0)

    route = ' → '.join(s[0] for s in stops[:len(legs) + 1])
    fig, ax = plt.subplots(figsize=(13, 10))
    draw_base(ax, img, extent, labels)
    for k in legs:
        draw_leg(ax, k, leg_name(k), COLORS[(k - 1) % len(COLORS)], trajs[k], plans.get(k), goal_of(k))
    ax.set_title(f'Lộ trình A*: {route}\n(nét đứt: đường A* /plan; nét liền: quỹ đạo thật /ground_truth/odom)')
    ax.legend(loc='upper right', fontsize=9)
    fig.tight_layout()
    fig.savefig(os.path.join(args.out, '10_ban_do_toan_lo_trinh.png'), dpi=120)
    plt.close(fig)

    print(f'{"Chặng":<28} {"A* (m)":>8} {"thật (m)":>9}')
    for k in legs:
        la, lt = length(plans.get(k, [])), length(trajs[k])
        print(f'{k}. {leg_name(k):<25} {la:8.2f} {lt:9.2f}')
        fig, ax = plt.subplots(figsize=(13, 10))
        draw_base(ax, img, extent, labels)
        draw_leg(ax, k, leg_name(k), COLORS[(k - 1) % len(COLORS)], trajs[k], plans.get(k), goal_of(k))
        ax.set_title(f'Chặng {k}: {leg_name(k)}  –  đường A* {la:.2f} m, quỹ đạo thật {lt:.2f} m')
        ax.legend(loc='upper right', fontsize=9)
        fig.tight_layout()
        fig.savefig(os.path.join(args.out, f'{10 + k}_ban_do_chang_{k}.png'), dpi=120)
        plt.close(fig)
    print('Đã ghi ảnh vào', args.out)


if __name__ == '__main__':
    main()
