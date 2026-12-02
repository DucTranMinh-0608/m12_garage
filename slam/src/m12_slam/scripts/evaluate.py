#!/usr/bin/env python3
"""Đánh giá một kết quả SLAM của hầm B2 so với ground truth và hình học SDF (slam/docs/ROADMAP.md Phase 4).

Đầu vào: thư mục kết quả của mapping_from_bag.launch.py (map.yaml/.pgm, map.posegraph/.data,
trajectory.csv) và bag gốc (lấy /ground_truth/odom). Khung map = world Gazebo (D6): so trực tiếp, không
căn chỉnh thêm.

Chỉ số và ngưỡng (ROADMAP Phase 4; cách tính chỉ số 1-5 theo evaluate.py của project B1):
  1 ATE              RMSE vị trí so với ground truth                                       <= 0,10 m
  2 Sai số lớn nhất  max vị trí                                                            <= 0,25 m
  3 Sai số hướng     RMSE yaw                                                              <= 2°
     Tính cho hai quỹ đạo: (a) trực tuyến, TF map -> base_footprint tại mỗi scan (trajectory.csv);
     (b) đồ thị, tư thế ĐÃ TỐI ƯU cuối cùng của các đỉnh posegraph (bản đồ được dựng từ đây).
  4 Độ chính xác     tỉ lệ ô vật cản của bản đồ cách vật cản thật <= 0,10 m                 >= 90%
     Vật cản thật: lát cắt SDF ở 0,60 m (b2_geometry.py), xe tô bằng bao lồi lát cắt mesh.
  5 Liên thông       nở vật cản 0,4 m; đi qua ô trống (8 hướng) từ home tới mọi lối đi,
                     vùng rẽ và 14 ô gạch chéo                                              có
  Vị trí 15 cột      khớp mô hình cột vào ĐIỂM SCAN THÔ chiếu theo tư thế posegraph (không đo trên lưới
                     5 cm). Cột giữa: tâm (x, y). Cột sát tường (lộ 0,6 x 0,3 m): x theo hai mặt bên (nếu
                     thấy), y theo mặt trước. Trục không đủ điểm thì không tính       tb <= 0,05 m, max <= 0,10 m
  Kích thước hầm     mặt trong 4 tường từ điểm scan thô (khớp đường thẳng, bỏ đoạn gần cột, xe, tủ)
                                                                            45,6 x 34,6 m, sai <= 0,10 m
  Khung toạ độ       tâm cột B2-B3 trên bản đồ                                     (22,8; 17,8) ± 0,10 m
  Xe                 mỗi xe: phần đầu xe quay ra lối đi (mép lát cắt) có ô vật cản trong 0,10 m
                     trên >= 50% bề ngang (thấy thân xe, không chỉ 2 bánh)                   28/28
Kèm theo: phủ (ô chưa biết theo vùng), khép vòng (cạnh đồ thị nối hai đỉnh cách > 40 chỉ số), góc xoay
của từng tường, ảnh chồng bản đồ lên hình học SDF (--png).

posegraph_dump (C++, cùng gói) đọc map.posegraph/.data, ghi <result>/posegraph.scans.csv/.edges.csv.

Định vị (Phase 5, --loc: thư mục kết quả của localization_bag.launch.py, có trajectory.csv và run.yaml):
  Bám vị trí   chỉ số 1-3 như trên cho quỹ đạo định vị (TF map -> base_footprint tại mỗi scan), so
               thẳng với ground truth ở khung world, không căn chỉnh                 như chỉ số 1-3
  Hội tụ (--converge)  quãng đường robot đi (theo ground truth) từ scan đầu tiên tới khi sai số vị trí
               <= 0,10 m và GIỮ ở mức đó tới hết cửa sổ (--converge-window, mặc định 20 m quãng đường
               tính từ scan đầu, hoặc tới hết dữ liệu nếu ngắn hơn)                          <= 5 m
  Sau hội tụ   sai số vị trí và yaw lớn nhất từ lúc hội tụ tới hết cửa sổ            <= 0,10 m, <= 2°

Ví dụ:
  evaluate.py --result $M12_GARAGE_ROOT/slam/results/survey_1_sync --bag $M12_GARAGE_ROOT/slam/bags/survey_1
  evaluate.py --result R --bag B --png R/overlay.png --json R/eval.json
  evaluate.py --map slam/maps/b2_garage.yaml        # chỉ phần bản đồ (chỉ số 4, 5, phủ, xe)
  evaluate.py --loc R --bag B                         # định vị: bám vị trí (chỉ số 1-3)
  evaluate.py --loc R --bag B --converge              # định vị: thêm hội tụ
"""
import argparse
import json
import math
import os
import shutil
import subprocess
import sys
from collections import deque

import numpy as np
from scipy import ndimage
from scipy.optimize import least_squares

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
import b2_geometry as geo  # noqa: E402

THRESH = {'ate': 0.10, 'max': 0.25, 'yaw_deg': 2.0, 'map_acc': 0.90, 'map_dist': 0.10, 'inflate': 0.40,
          'pillar_mean': 0.05, 'pillar_max': 0.10, 'dim': 0.10, 'frame': 0.10, 'car_cov': 0.50,
          'converge_err': 0.10, 'converge_dist': 5.0, 'converge_window': 20.0, 'converge_yaw_deg': 2.0}
LOOP_GAP = 40               # = scan_buffer_size: cạnh nối hai đỉnh cách hơn chừng này chỉ số là khép vòng
FRAME_PILLAR = 'B2-B3'
AXIS_MIN_POINTS = 10        # số điểm scan tối thiểu trên mặt vuông góc với một trục để đo trục đó
                            # (nhiễu lidar σ 1 cm: trung bình 10 điểm sai ~0,3 cm)


# ---------------------------------------------------------------------------- dữ liệu
def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y ** 2 + q.z ** 2))


def wrap(a):
    return np.arctan2(np.sin(a), np.cos(a))


def read_gt(bag):
    """(t, x, y, yaw không gói) của /ground_truth/odom, t = tem header."""
    import rosbag2_py
    from nav_msgs.msg import Odometry
    from rclpy.serialization import deserialize_message
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='mcap'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    r.set_filter(rosbag2_py.StorageFilter(topics=['/ground_truth/odom']))
    rows = []
    while r.has_next():
        _, data, _ = r.read_next()
        m = deserialize_message(data, Odometry)
        p = m.pose.pose.position
        rows.append((m.header.stamp.sec + m.header.stamp.nanosec * 1e-9, p.x, p.y, yaw_of(m.pose.pose.orientation)))
    if not rows:
        raise SystemExit(f'Bag {bag} không có /ground_truth/odom')
    a = np.array(sorted(rows))
    return a[:, 0], a[:, 1], a[:, 2], np.unwrap(a[:, 3])


def posegraph_dump(result):
    """Đọc (hoặc tạo) <result>/posegraph.scans.csv/.edges.csv -> (scans dict, edges n x 2)."""
    prefix = os.path.join(result, 'map')
    out = os.path.join(result, 'posegraph')
    sc, ed = out + '.scans.csv', out + '.edges.csv'
    if not os.path.isfile(prefix + '.posegraph'):
        raise SystemExit(f'Thiếu {prefix}.posegraph')
    stale = not (os.path.isfile(sc) and os.path.isfile(ed)) or \
        os.path.getmtime(sc) < os.path.getmtime(prefix + '.posegraph')
    if stale:
        exe = shutil.which('posegraph_dump')
        if exe is None:
            from ament_index_python.packages import get_package_prefix
            exe = os.path.join(get_package_prefix('m12_slam'), 'lib', 'm12_slam', 'posegraph_dump')
        r = subprocess.run([exe, prefix, out], capture_output=True, text=True)
        if r.returncode != 0:
            raise SystemExit(f'posegraph_dump lỗi (mã {r.returncode}): {r.stderr.strip()}')
    rows = []
    with open(sc) as f:
        next(f)
        for line in f:
            rows.append(np.array(line.split(','), float))
    head = np.array([r[:16] for r in rows])
    cols = ['id', 't', 'x', 'y', 'yaw', 'odom_x', 'odom_y', 'odom_yaw', 'sensor_x', 'sensor_y', 'sensor_yaw',
            'angle_min', 'angle_increment', 'range_min', 'range_max', 'n']
    scans = {c: head[:, k] for k, c in enumerate(cols)}
    scans['ranges'] = [r[16:16 + int(r[15])] for r in rows]
    edges = np.loadtxt(ed, delimiter=',', skiprows=1, ndmin=2).astype(int)
    return scans, edges


def scan_points(scans, max_range=19.9):
    """Điểm cuối tia (khung map) của mọi scan trong đồ thị theo tư thế lidar đã tối ưu: (N x 2, id scan)."""
    P, ids = [], []
    for k, r in enumerate(scans['ranges']):
        a = scans['angle_min'][k] + scans['angle_increment'][k] * np.arange(len(r)) + scans['sensor_yaw'][k]
        ok = np.isfinite(r) & (r >= scans['range_min'][k]) & (r <= max_range)
        P.append(np.column_stack([scans['sensor_x'][k] + r[ok] * np.cos(a[ok]),
                                  scans['sensor_y'][k] + r[ok] * np.sin(a[ok])]))
        ids.append(np.full(int(ok.sum()), k))
    return np.vstack(P), np.concatenate(ids)


# ---------------------------------------------------------------------------- chỉ số 1-3
def traj_metrics(t, x, y, yaw, gt):
    gt_t, gx, gy, gyaw = gt
    keep = (t >= gt_t[0]) & (t <= gt_t[-1])
    t, x, y, yaw = t[keep], x[keep], y[keep], yaw[keep]
    ex, ey = x - np.interp(t, gt_t, gx), y - np.interp(t, gt_t, gy)
    e = np.hypot(ex, ey)
    eyaw = np.degrees(np.abs(wrap(yaw - np.interp(t, gt_t, gyaw))))
    k = int(np.argmax(e))
    s = dict(n=int(len(e)), ate=float(np.sqrt(np.mean(e ** 2))), max=float(e[k]),
             max_at=[round(float(x[k]), 2), round(float(y[k]), 2), round(float(t[k]), 1)],
             yaw_rmse_deg=float(np.sqrt(np.mean(eyaw ** 2))), yaw_max_deg=float(eyaw.max()),
             mean_dx=float(ex.mean()), mean_dy=float(ey.mean()))
    s['pass'] = bool(s['ate'] <= THRESH['ate'] and s['max'] <= THRESH['max'] and
                     s['yaw_rmse_deg'] <= THRESH['yaw_deg'])
    return s, (t, ex, ey, eyaw)


def loop_closures(scans, edges):
    """Cạnh nối hai đỉnh cách > LOOP_GAP chỉ số. Thời điểm = tem của đỉnh mới hơn (lúc cạnh được thêm)."""
    id2k = {int(i): k for k, i in enumerate(scans['id'])}
    out = []
    for a, b in edges:
        if abs(int(a) - int(b)) > LOOP_GAP:
            ka, kb = sorted((id2k[int(a)], id2k[int(b)]))
            out.append((float(scans['t'][kb]), int(scans['id'][ka]), int(scans['id'][kb]),
                        round(float(scans['x'][ka]), 2), round(float(scans['y'][ka]), 2)))
    out.sort()
    near = sum(1 for a, b in edges if 1 < abs(int(a) - int(b)) <= LOOP_GAP)
    return dict(vertices=int(len(scans['id'])), edges=int(len(edges)), near_links=near,
                loop_closures=len(out), first_t=out[0][0] if out else None,
                list=[dict(t=round(o[0], 1), a=o[1], b=o[2], at=[o[3], o[4]]) for o in out])


# ---------------------------------------------------------------------------- bản đồ
class GroundTruth:
    """Hình học SDF ở 0,60 m: lưới mịn 1 cm có xe (bao lồi), trường khoảng cách, bản đồ 5 cm."""

    def __init__(self):
        self.models = geo.load_world()
        self.occ, self.free, self.fine = geo.rasterize(self.models, res=0.01, with_cars=True)
        self.dist = geo.distance_field(self.occ, self.fine)
        self.pillars = geo.pillars(self.models)
        self.struct = geo.structure_boxes(self.models)
        self.cars = geo.car_info(self.models)

    def distance(self, x, y):
        j, i = self.fine.index(x, y)
        ok = self.fine.inside(j, i)
        d = np.full(np.shape(x), np.inf, np.float32)
        d[ok] = self.dist[j[ok], i[ok]]
        return d

    def near_car(self, x, y, margin):
        """Điểm nằm trong hộp bao (lát cắt) của một xe nở thêm margin."""
        m = np.zeros(np.shape(x), bool)
        for _, _, _, bb, _ in self.cars:
            m |= (x > bb[0] - margin) & (x < bb[2] + margin) & (y > bb[1] - margin) & (y < bb[3] + margin)
        return m


def cell_points(grid, mask):
    j, i = np.nonzero(mask)
    return grid.origin[0] + (i + 0.5) * grid.res, grid.origin[1] + (j + 0.5) * grid.res


def clusters(px, py, res, min_cells=3, top=10):
    """Gom ô (tâm) liền kề 8 hướng; các cụm lớn nhất: số ô, khung bao."""
    key = {(round(a / res), round(b / res)): k for k, (a, b) in enumerate(zip(px, py))}
    seen, out = set(), []
    for start in key:
        if start in seen:
            continue
        seen.add(start)
        q, comp = deque([start]), []
        while q:
            c = q.popleft()
            comp.append(key[c])
            for di in (-1, 0, 1):
                for dj in (-1, 0, 1):
                    n = (c[0] + di, c[1] + dj)
                    if n in key and n not in seen:
                        seen.add(n)
                        q.append(n)
        if len(comp) >= min_cells:
            out.append(dict(cells=len(comp), x=[round(float(px[comp].min()), 2), round(float(px[comp].max()), 2)],
                            y=[round(float(py[comp].min()), 2), round(float(py[comp].max()), 2)]))
    return sorted(out, key=lambda c: -c['cells'])[:top]


def map_accuracy(occ, grid, gt):
    """Chỉ số 4 và độ phủ biên (tỉ lệ ô biên vật cản thật thấy được có ô vật cản SLAM trong 0,10 m)."""
    px, py = cell_points(grid, occ)
    d = gt.distance(px, py)
    out = dict(occupied_cells=int(len(px)))
    for th in (0.05, 0.10, 0.20):
        out[f'within_{th:.2f}'] = float(np.mean(d <= th + 1e-9)) if len(px) else 0.0
    out['accuracy'] = out['within_0.10']
    out['pass'] = bool(out['accuracy'] >= THRESH['map_acc'])
    far = d > 0.20
    out['far_cells'] = int(far.sum())
    out['far_clusters'] = clusters(px[far], py[far], grid.res)
    near_car = gt.near_car(px, py, 0.10)
    out['accuracy_structure'] = float(np.mean(d[~near_car] <= 0.10 + 1e-9)) if (~near_car).any() else 0.0
    out['accuracy_cars'] = float(np.mean(d[near_car] <= 0.10 + 1e-9)) if near_car.any() else 0.0
    return out


def inflate(mask, radius_cells):
    yy, xx = np.mgrid[-radius_cells:radius_cells + 1, -radius_cells:radius_cells + 1]
    return ndimage.binary_dilation(mask, structure=(xx ** 2 + yy ** 2) <= radius_cells ** 2)


def connectivity_targets():
    t = {f'ô {k}': ((v[0] + v[2]) / 2, (v[1] + v[3]) / 2) for k, v in geo.hatched_cells().items()}
    for x in (8.0, 15.0, 22.8, 30.0, 37.0):
        t[f'L1 x={x:g}'] = (x, 26.6)
        t[f'L2 x={x:g}'] = (x, 9.0)
    for y in (3.0, 9.0, 17.8, 26.6, 30.0):
        t[f'rẽ tây y={y:g}'] = (3.0, y)
        t[f'rẽ đông y={y:g}'] = (42.6, y)
    return t


def connectivity(occ, free, grid):
    """Chỉ số 5: BFS 8 hướng qua ô trống (ô chưa biết không đi được), vật cản nở 0,4 m."""
    r = int(math.ceil(THRESH['inflate'] / grid.res))
    passable = free & ~inflate(occ, r)
    j0, i0 = grid.index(*geo.HOME)
    if not (grid.inside(j0, i0) and passable[j0, i0]):
        return dict(connected=False, reason='home không nằm trên ô đi được', reached={}, failed=['home'])
    lab, _ = ndimage.label(passable, structure=np.ones((3, 3)))
    home = lab[j0, i0]
    reached, failed = {}, []
    k = int(round(0.10 / grid.res))
    for name, (x, y) in connectivity_targets().items():
        j, i = grid.index(x, y)
        win = lab[max(j - k, 0):j + k + 1, max(i - k, 0):i + k + 1]
        ok = bool((win == home).any())
        reached[name] = ok
        if not ok:
            failed.append(name)
    j, i = grid.index(3.0, 33.0)
    entrance = bool((lab[max(j - k, 0):j + k + 1, max(i - k, 0):i + k + 1] == home).any())
    return dict(connected=not failed, n_targets=len(reached), failed=failed, entrance_stop_3_33=entrance)


def coverage(occ, free, grid, gt):
    """Tỉ lệ ô chưa biết theo vùng, bỏ ô có tâm cách vật cản thật < 0,10 m (như Phase 3)."""
    cx, cy = grid.centers()
    X, Y = np.meshgrid(cx, cy)
    unk = ~(occ | free)
    near = gt.distance(X, Y) < 0.10
    out, tu, tn = {}, 0, 0
    for name, (x0, y0, x1, y1) in geo.REGIONS.items():
        m = (X >= x0) & (X <= x1) & (Y >= y0) & (Y <= y1) & ~near
        n, u = int(m.sum()), int((unk & m).sum())
        out[name] = 100.0 * u / max(n, 1)
        tu, tn = tu + u, tn + n
    out['tổng'] = 100.0 * tu / max(tn, 1)
    cu = cn = 0
    worst = (0.0, '')
    for name, (x0, y0, x1, y1) in geo.hatched_cells().items():
        m = (X >= x0) & (X <= x1) & (Y >= y0) & (Y <= y1) & ~near
        n, u = int(m.sum()), int((unk & m).sum())
        cu, cn = cu + u, cn + n
        if n and u / n > worst[0]:
            worst = (u / n, name)
    out['ô gạch chéo'] = 100.0 * cu / max(cn, 1)
    out['ô gạch chéo tệ nhất'] = [worst[1], round(100.0 * worst[0], 2)]
    return out


def cars_check(occ, grid, gt):
    """Mỗi xe: mép lát cắt ở đầu xe quay ra lối đi gần nhất, chia bin 5 cm theo x; tỉ lệ bin có ô vật cản
    SLAM trong 0,10 m. Kèm số ô vật cản SLAM trong hộp bao xe."""
    d_occ = ndimage.distance_transform_edt(~occ) * grid.res
    out = {}
    for name, model, seg, bb, c in gt.cars:
        aisle_y = 26.6 if c[1] > 17.8 else 9.0
        up = aisle_y > c[1]                         # lối đi ở phía y lớn hơn -> lấy mép max y
        L = np.hypot(seg[:, 2] - seg[:, 0], seg[:, 3] - seg[:, 1])
        n = np.maximum(np.ceil(L / 0.005).astype(int), 1)
        t = np.concatenate([np.linspace(0, 1, k + 1) for k in n])
        rep = np.repeat(np.arange(len(seg)), n + 1)
        px = seg[rep, 0] + t * (seg[rep, 2] - seg[rep, 0])
        py = seg[rep, 1] + t * (seg[rep, 3] - seg[rep, 1])
        bins = np.floor((px - bb[0]) / 0.05).astype(int)
        cov = []
        for b in np.unique(bins):
            sel = bins == b
            k = np.argmax(py[sel]) if up else np.argmin(py[sel])
            ex, ey = px[sel][k], py[sel][k]
            j, i = grid.index(ex, ey)
            cov.append(bool(grid.inside(j, i) and d_occ[j, i] <= THRESH['map_dist'] + grid.res / 2 + 1e-9))
        j0, i0 = grid.index(bb[0], bb[1])
        j1, i1 = grid.index(bb[2], bb[3])
        n_occ = int(occ[max(j0, 0):j1 + 1, max(i0, 0):i1 + 1].sum())
        out[name] = dict(model=model, end='bắc' if up else 'nam', coverage=float(np.mean(cov)), cells=n_occ)
    ok = [v['coverage'] >= THRESH['car_cov'] and v['cells'] > 0 for v in out.values()]
    return dict(cars=out, n_ok=int(sum(ok)), n=len(ok), pass_=bool(all(ok)),
                min_coverage=float(min(v['coverage'] for v in out.values())))


# ---------------------------------------------------------------------------- cột, tường (điểm thô)
def pillar_faces(cx, cy):
    """Mặt nhìn thấy của cột: [(tên mặt, x0, y0, x1, y1)] và cửa sổ lấy điểm."""
    if cy <= 0.01:                                  # sát tường nam: lộ 0,6 x 0,3, mặt trước y = 0,3
        f = [('w', cx - 0.3, 0.0, cx - 0.3, 0.3), ('e', cx + 0.3, 0.0, cx + 0.3, 0.3),
             ('n', cx - 0.3, 0.3, cx + 0.3, 0.3)]
        win = (cx - 0.6, 0.08, cx + 0.6, 0.6)
    elif cy >= 34.59:                               # sát tường bắc, mặt trước y = 34,3
        f = [('w', cx - 0.3, 34.3, cx - 0.3, 34.6), ('e', cx + 0.3, 34.3, cx + 0.3, 34.6),
             ('s', cx - 0.3, 34.3, cx + 0.3, 34.3)]
        win = (cx - 0.6, 34.0, cx + 0.6, 34.52)
    else:
        f = [('w', cx - 0.3, cy - 0.3, cx - 0.3, cy + 0.3), ('e', cx + 0.3, cy - 0.3, cx + 0.3, cy + 0.3),
             ('s', cx - 0.3, cy - 0.3, cx + 0.3, cy - 0.3), ('n', cx - 0.3, cy + 0.3, cx + 0.3, cy + 0.3)]
        win = (cx - 0.6, cy - 0.6, cx + 0.6, cy + 0.6)
    return f, win


def _seg_dist(px, py, s, dx, dy):
    x0, y0, x1, y1 = s[1] + dx, s[2] + dy, s[3] + dx, s[4] + dy
    vx, vy = x1 - x0, y1 - y0
    t = np.clip(((px - x0) * vx + (py - y0) * vy) / (vx * vx + vy * vy), 0, 1)
    return np.hypot(px - x0 - t * vx, py - y0 - t * vy)


def pillar_fit(P, gt):
    """Độ lệch (dx, dy) của từng cột trên bản đồ so với SDF, từ điểm scan thô."""
    out = {}
    for name, cx, cy in gt.pillars:
        faces, (wx0, wy0, wx1, wy1) = pillar_faces(cx, cy)
        m = (P[:, 0] > wx0) & (P[:, 0] < wx1) & (P[:, 1] > wy0) & (P[:, 1] < wy1)
        px, py = P[m, 0], P[m, 1]
        keep = ~gt.near_car(px, py, 0.05)
        px, py = px[keep], py[keep]
        if len(px) < AXIS_MIN_POINTS:
            out[name] = dict(sdf=[cx, cy], points=int(len(px)), dx=None, dy=None)
            continue

        def resid(p):
            return np.min([_seg_dist(px, py, f, p[0], p[1]) for f in faces], axis=0)

        best = None                                  # tìm thô 1 cm rồi tinh bằng bình phương nhỏ nhất
        for dx in np.arange(-0.15, 0.1501, 0.01):
            for dy in np.arange(-0.15, 0.1501, 0.01):
                c = float((np.minimum(resid((dx, dy)), 0.05) ** 2).sum())
                if best is None or c < best[0]:
                    best = (c, dx, dy)
        sol = least_squares(resid, [best[1], best[2]], loss='soft_l1', f_scale=0.02)
        dx, dy = sol.x
        ds = np.array([_seg_dist(px, py, f, dx, dy) for f in faces])
        lab, inl = ds.argmin(axis=0), ds.min(axis=0) < 0.04
        nx = int(sum(((lab == k) & inl).sum() for k, f in enumerate(faces) if f[0] in 'we'))
        ny = int(sum(((lab == k) & inl).sum() for k, f in enumerate(faces) if f[0] in 'sn'))
        r = resid((dx, dy))[inl]
        out[name] = dict(sdf=[cx, cy], points=int(len(px)), n_x=nx, n_y=ny,
                         dx=float(dx) if nx >= AXIS_MIN_POINTS else None,
                         dy=float(dy) if ny >= AXIS_MIN_POINTS else None,
                         rms_inlier=float(np.sqrt(np.mean(r ** 2))) if len(r) else None)
    errs, axes = [], []
    for v in out.values():
        comp = [c for c in (v['dx'], v['dy']) if c is not None]
        if comp:
            v['err'] = float(math.hypot(*comp))
            errs.append(v['err'])
        axes += comp
    s = dict(pillars=out, measured=len(errs), axes=len(axes),
             mean=float(np.mean(errs)) if errs else None, max=float(np.max(errs)) if errs else None)
    s['pass'] = bool(errs and s['mean'] <= THRESH['pillar_mean'] and s['max'] <= THRESH['pillar_max'])
    fp = out.get(FRAME_PILLAR)
    if fp and fp['dx'] is not None and fp['dy'] is not None:
        s['frame'] = dict(pillar=FRAME_PILLAR, at=[fp['sdf'][0] + fp['dx'], fp['sdf'][1] + fp['dy']],
                          err=fp['err'], pass_=bool(fp['err'] <= THRESH['frame']))
    return s


WALLS = {   # tên: (trục đo, vị trí mặt trong SDF, đoạn dọc tường được dùng)
    'tây': ('x', 0.0, (0.5, 34.1)),
    'đông': ('x', 45.6, (1.5, 34.1)),               # bỏ đoạn tủ robot (y < 0,95)
    'nam': ('y', 0.0, (0.5, 45.1)),
    'bắc': ('y', 34.6, (6.0, 45.1)),                # bỏ lối vào (x 0,5-5,5)
}


def wall_fit(P, gt):
    """Mặt trong 4 tường từ điểm thô: khớp đường thẳng (vị trí tại giữa đoạn, góc xoay)."""
    out = {}
    for name, (axis, pos, (s0, s1)) in WALLS.items():
        u = P[:, 0] if axis == 'x' else P[:, 1]      # toạ độ vuông góc tường
        v = P[:, 1] if axis == 'x' else P[:, 0]      # toạ độ dọc tường
        m = (np.abs(u - pos) < 0.15) & (v > s0) & (v < s1)
        px, py = P[m, 0], P[m, 1]
        keep = ~gt.near_car(px, py, 0.10)
        for _, cx, cy in gt.pillars:                 # bỏ đoạn sát cột (cột nằm trên tường nam/bắc)
            keep &= ~((np.abs(px - cx) < 0.6) & (np.abs(py - cy) < 0.6))
        uu, vv = (u[m][keep], v[m][keep])
        vm = 0.5 * (s0 + s1)
        sol = least_squares(lambda p: uu - (p[0] + p[1] * (vv - vm)), [pos, 0.0], loss='soft_l1', f_scale=0.02)
        a, b = sol.x
        rot = -math.degrees(math.atan(b)) if axis == 'x' else math.degrees(math.atan(b))
        out[name] = dict(sdf=pos, at=float(a), err=float(a - pos), rot_deg=float(rot), points=int(len(uu)),
                         at_ends=[float(a + b * (s0 - vm)), float(a + b * (s1 - vm))])
    dim_x = out['đông']['at'] - out['tây']['at']
    dim_y = out['bắc']['at'] - out['nam']['at']
    return dict(walls=out, dim_x=float(dim_x), dim_y=float(dim_y),
                pass_=bool(abs(dim_x - 45.6) <= THRESH['dim'] and abs(dim_y - 34.6) <= THRESH['dim']))


# ---------------------------------------------------------------------------- ảnh
def render(path, occ, free, grid, gt, traj=None, graph=None, loops=None, scale=2):
    from PIL import Image, ImageDraw
    img = np.full(occ.shape + (3,), (170, 170, 200), np.uint8)
    img[free] = (255, 255, 255)
    img[occ] = (0, 0, 0)
    img = img[::-1]
    h, w = occ.shape
    im = Image.fromarray(img).resize((w * scale, h * scale), Image.NEAREST)
    d = ImageDraw.Draw(im)

    def px(x, y):
        return ((x - grid.origin[0]) / grid.res * scale, (h - (y - grid.origin[1]) / grid.res) * scale)

    for _, x0, y0, x1, y1 in gt.struct:
        d.rectangle([px(x0, y1), px(x1, y0)], outline=(220, 0, 0))
    for _, _, seg, _, _ in gt.cars:
        for s in seg:
            d.line([px(s[0], s[1]), px(s[2], s[3])], fill=(255, 140, 0))
    if traj is not None:
        d.line([px(a, b) for a, b in zip(traj[0][::5], traj[1][::5])], fill=(0, 120, 255), width=1)
    if graph is not None and loops:
        id2k = {int(i): k for k, i in enumerate(graph['id'])}
        for lc in loops:
            ka, kb = id2k[lc['a']], id2k[lc['b']]
            pa = px(graph['x'][ka], graph['y'][ka])
            pb = px(graph['x'][kb], graph['y'][kb])
            d.line([pa, pb], fill=(0, 170, 0), width=3)
            for c in (pa, pb):
                d.ellipse([c[0] - 4, c[1] - 4, c[0] + 4, c[1] + 4], outline=(0, 170, 0), width=2)
    im.save(path)


# ---------------------------------------------------------------------------- chạy
# ---------------------------------------------------------------------------- định vị (Phase 5)
def gt_path(gt, t):
    """Quãng đường ground truth (m) từ đầu bag tới từng thời điểm t."""
    gt_t, gx, gy, _ = gt
    s = np.concatenate([[0.0], np.cumsum(np.hypot(np.diff(gx), np.diff(gy)))])
    return np.interp(t, gt_t, s)


def convergence(t, err, eyaw, gt, window):
    """Hội tụ của một lần thử: t, err (m), eyaw (độ) theo từng dòng quỹ đạo, từ scan đầu tiên."""
    s = gt_path(gt, t) - gt_path(gt, t[0])
    win = s <= window
    n_win = int(win.sum())
    out = dict(window_m=float(min(window, s[-1])), window_full=bool(s[-1] >= window),
               err0=float(err[0]), yaw0_deg=float(eyaw[0]), max_err_window=float(err[win].max()))
    bad = np.where(err[win] > THRESH['converge_err'])[0]
    if len(bad) == 0:
        k = 0
    elif bad[-1] + 1 >= n_win:
        out.update(converged=False, distance=None, time=None, post_max_err=None, post_max_yaw_deg=None,
                   pass_=False)
        return out
    else:
        k = int(bad[-1]) + 1
    post = slice(k, n_win)
    out.update(converged=True, distance=float(s[k]), time=float(t[k] - t[0]),
               at=[round(float(t[k]), 2)], post_max_err=float(err[post].max()),
               post_max_yaw_deg=float(eyaw[post].max()), post_rmse_yaw_deg=float(np.sqrt(np.mean(eyaw[post] ** 2))))
    out['pass_'] = bool(out['distance'] <= THRESH['converge_dist'] and
                        out['post_max_err'] <= THRESH['converge_err'] and
                        out['post_max_yaw_deg'] <= THRESH['converge_yaw_deg'])
    return out


def evaluate_loc(a):
    """Đánh giá một kết quả localization_bag.launch.py."""
    import yaml
    loc = os.path.abspath(a.loc)
    if not a.bag:
        raise SystemExit('Cần --bag để lấy ground truth')
    rep = dict(loc=loc, bag=os.path.abspath(a.bag))
    rp = os.path.join(loc, 'run.yaml')
    if os.path.isfile(rp):
        with open(rp) as f:
            run = yaml.safe_load(f)
        rep['run'] = {k: run.get(k) for k in ('start', 'duration', 'rate', 'initial_pose', 'gt_at_first_scan',
                                               'init_offset_m_m_deg', 'initial_pose_source', 'reinit')}
    gt = read_gt(a.bag)
    tr = np.loadtxt(os.path.join(loc, 'trajectory.csv'), delimiter=',', skiprows=1, ndmin=2)
    if len(tr) == 0:
        raise SystemExit(f'{loc}/trajectory.csv rỗng')
    # Trước scan đầu tiên slam_toolbox xử lý, nó vẫn phát map -> odom đơn vị (odom trùng world lúc thả,
    # D6), nên các dòng đó "đúng" mà không do định vị. Bỏ chúng: bắt đầu từ tin /pose đầu tiên.
    pp = os.path.join(loc, 'pose.csv')
    if os.path.isfile(pp):
        pose = np.loadtxt(pp, delimiter=',', skiprows=1, ndmin=2)
        if len(pose) == 0:
            raise SystemExit(f'{pp} rỗng: slam_toolbox không xử lý scan nào')
        # TF map -> odom mang tem "scan + transform_timeout (0,2 s)" nên tf2 còn nội suy với giá trị
        # đơn vị tới 0,2 s sau tin /pose đầu: bỏ thêm 0,3 s.
        run = rep.get('run') or {}
        ip = run.get('initial_pose')
        if run.get('reinit'):
            # Lần thử đặt lại vị trí giữa chừng: chấm từ lúc phát /initialpose. Các dòng trước khi
            # slam_toolbox xử lý scan đầu với vị trí mới còn mang vị trí cũ (đúng); mọi dòng lệch sau đó
            # đều được tính, nên không cần biết chính xác tin /pose nào là lần khớp đầu.
            # Tin /pose mang tem của scan; slam_toolbox bận thì scan dùng vị trí mới có tem sớm hơn
            # /initialpose (đã thấy 0,3 s). Lần khớp đầu thường có phương sai lớn (0,5-2,5 m²) nhưng khi
            # khớp ngay ra vị trí đúng thì không: chỉ dùng phương sai để báo "lệch sau lần khớp đầu".
            re_ = run['reinit']
            ts, ip = re_['t_scan'], re_['pose']
            flag = (pose[:, 0] >= ts - 0.5) & (pose[:, 0] <= ts + 2.0) & \
                (np.maximum(pose[:, 4], pose[:, 5]) > 0.1)
            first = pose[np.argmax(flag):np.argmax(flag) + 1] if flag.any() else None
            t_start = re_['time']
            drop = int((tr[:, 0] < t_start).sum())
            tr = tr[tr[:, 0] >= t_start]
            t_ref = first[0, 0] if first is not None else ts
            q, _ = traj_metrics(np.array([t_ref]), np.array([ip[0]]), np.array([ip[1]]), np.array([ip[2]]), gt)
            rep['init_err'] = dict(m=float(q['max']), yaw_deg=float(q['yaw_max_deg']), dx=float(q['mean_dx']),
                                   dy=float(q['mean_dy']), at=float(t_ref), matched_scan_found=first is not None)
            rep['pose_topic'] = dict(n=int(len(pose)), t_first=float(t_ref), rows_before_dropped=drop)
            if first is not None:
                p0, _ = traj_metrics(first[:, 0], first[:, 1], first[:, 2], first[:, 3], gt)
                rep['pose_topic'].update(first_err=float(p0['max']), first_yaw_err_deg=float(p0['yaw_max_deg']))
            if len(tr) == 0:
                raise SystemExit('không có dòng quỹ đạo nào sau /initialpose')
        else:
            t_start = pose[0, 0] + 0.3
            drop = int((tr[:, 0] < t_start - 1e-6).sum())
            tr = tr[tr[:, 0] >= t_start - 1e-6]
            p0, _ = traj_metrics(pose[:1, 0], pose[:1, 1], pose[:1, 2], pose[:1, 3], gt)
            if ip:      # độ lệch đặt thực tế: vị trí khai so với vị trí thật lúc scan đầu được xử lý
                q, _ = traj_metrics(pose[:1, 0], np.array([ip[0]]), np.array([ip[1]]), np.array([ip[2]]), gt)
                rep['init_err'] = dict(m=float(q['max']), yaw_deg=float(q['yaw_max_deg']),
                                       dx=float(q['mean_dx']), dy=float(q['mean_dy']))
            rep['pose_topic'] = dict(n=int(len(pose)), t_first=float(pose[0, 0]), rows_before_dropped=drop,
                                     first_err=float(p0['max']), first_yaw_err_deg=float(p0['yaw_max_deg']))
        if len(tr) == 0:
            raise SystemExit('không có dòng quỹ đạo nào sau tin /pose đầu tiên')
    rep['traj_loc'], (t, ex, ey, eyaw) = traj_metrics(tr[:, 0], tr[:, 1], tr[:, 2], tr[:, 3], gt)
    err = np.hypot(ex, ey)
    rep['traj_loc'].update(t_first=float(t[0]), t_last=float(t[-1]),
                           path_m=float(gt_path(gt, t[-1]) - gt_path(gt, t[0])))
    if a.converge:
        rep['convergence'] = convergence(t, err, eyaw, gt, a.converge_window)
    return rep


def print_loc(r):
    s = r['traj_loc']
    run = r.get('run', {})
    if run:
        print(f'Lần chạy: start {run.get("start")} s, vị trí đầu {run.get("initial_pose")} '
              f'({run.get("initial_pose_source")}), thật {run.get("gt_at_first_scan")}, lệch đặt '
              f'{run.get("init_offset_m_m_deg")}')
        if run.get('reinit'):
            re_ = run['reinit']
            print(f'  /initialpose lúc {re_["time"]:.2f} s: {re_["pose"]}, thật {re_["gt"]}')
    print(f'Quỹ đạo định vị: n={s["n"]}, t {s["t_first"]:.1f}-{s["t_last"]:.1f} s, {s["path_m"]:.1f} m; '
          f'ATE {s["ate"] * 100:.2f} cm  max {s["max"] * 100:.2f} cm tại ({s["max_at"][0]}; {s["max_at"][1]}) '
          f't={s["max_at"][2]}  yaw RMSE {s["yaw_rmse_deg"]:.3f}° (max {s["yaw_max_deg"]:.3f}°)  lệch TB '
          f'({s["mean_dx"] * 100:+.2f}; {s["mean_dy"] * 100:+.2f}) cm -> chỉ số 1-3: {ok(s["pass"])}')
    if 'init_err' in r:
        e = r['init_err']
        print(f'Lệch đặt thực tế (vị trí khai so với vị trí thật lúc scan đầu được xử lý): {e["m"] * 100:.1f} cm '
              f'({e["dx"] * 100:+.1f}; {e["dy"] * 100:+.1f}), {e["yaw_deg"]:.2f}°')
    if 'pose_topic' in r:
        p = r['pose_topic']
        fe = (f'lệch {p["first_err"] * 100:.1f} cm, {p["first_yaw_err_deg"]:.2f}° (sau lần khớp đầu)'
              if 'first_err' in p else 'không nhận ra tin của lần khớp đầu (phương sai nhỏ)')
        print(f'/pose: {p["n"]} tin, mốc t = {p["t_first"]:.2f} s, {fe}; bỏ {p["rows_before_dropped"]} dòng quỹ đạo trước đó')
    if 'convergence' in r:
        c = r['convergence']
        head = (f'Hội tụ: lệch ở dòng đầu {c["err0"] * 100:.1f} cm, {c["yaw0_deg"]:.2f}°; cửa sổ '
                f'{c["window_m"]:.1f} m{"" if c["window_full"] else " (hết dữ liệu trước 20 m)"}')
        if c['converged']:
            print(f'{head}; hội tụ sau {c["distance"]:.2f} m ({c["time"]:.1f} s); sau hội tụ max '
                  f'{c["post_max_err"] * 100:.1f} cm, yaw max {c["post_max_yaw_deg"]:.2f}° -> {ok(c["pass_"])}')
        else:
            print(f'{head}; KHÔNG hội tụ (max trong cửa sổ {c["max_err_window"] * 100:.1f} cm) -> {ok(False)}')


def evaluate(a):
    rep = {}
    result = os.path.abspath(a.result) if a.result else None
    map_yaml = a.map or (os.path.join(result, 'map.yaml') if result else None)
    gt = GroundTruth()
    scans = edges = None
    traj_xy = None
    if result:
        rep['result'] = result
        if not a.bag:
            raise SystemExit('Cần --bag để lấy ground truth')
        gtt = read_gt(a.bag)
        rep['bag'] = os.path.abspath(a.bag)
        tp = os.path.join(result, 'trajectory.csv')
        if os.path.isfile(tp):
            tr = np.loadtxt(tp, delimiter=',', skiprows=1, ndmin=2)
            rep['traj_online'], _ = traj_metrics(tr[:, 0], tr[:, 1], tr[:, 2], tr[:, 3], gtt)
            traj_xy = (tr[:, 1], tr[:, 2])
            t0 = tr[0, 0]
            rep['first_scan'] = dict(t=float(t0), err_m=float(math.hypot(
                tr[0, 1] - np.interp(t0, gtt[0], gtt[1]), tr[0, 2] - np.interp(t0, gtt[0], gtt[2]))),
                err_deg=float(abs(math.degrees(wrap(tr[0, 3] - np.interp(t0, gtt[0], gtt[3]))))))
        scans, edges = posegraph_dump(result)
        rep['traj_graph'], _ = traj_metrics(scans['t'], scans['x'], scans['y'], scans['yaw'], gtt)
        rep['loops'] = loop_closures(scans, edges)
        P, _ = scan_points(scans)
        rep['pillars'] = pillar_fit(P, gt)
        rep['walls'] = wall_fit(P, gt)
    if map_yaml:
        occ, free, grid, meta = geo.read_map(map_yaml)
        rep['map'] = dict(file=os.path.abspath(map_yaml), size=[int(grid.shape[1]), int(grid.shape[0])],
                          origin=list(meta['origin']), free_thresh=meta['free_thresh'])
        rep['accuracy'] = map_accuracy(occ, grid, gt)
        rep['connectivity'] = connectivity(occ, free, grid)
        rep['coverage'] = coverage(occ, free, grid, gt)
        rep['cars'] = cars_check(occ, grid, gt)
        if a.png:
            render(a.png, occ, free, grid, gt, traj_xy, scans, rep.get('loops', {}).get('list'))
    return rep


def ok(b):
    return 'ĐẠT' if b else 'KHÔNG ĐẠT'


def cm(v):
    return '  –  ' if v is None else f'{v * 100:+5.1f}'


def print_report(r):
    if 'traj_online' in r:
        f = r['first_scan']
        print(f'Khung map ở scan đầu (t={f["t"]:.1f} s): lệch {f["err_m"] * 100:.3f} cm, {f["err_deg"]:.4f}°')
    for key, name in (('traj_online', 'Quỹ đạo trực tuyến (trajectory.csv)'),
                      ('traj_graph', 'Quỹ đạo đồ thị (đỉnh posegraph đã tối ưu)')):
        if key in r:
            s = r[key]
            print(f'{name}: n={s["n"]}  ATE {s["ate"] * 100:.2f} cm  max {s["max"] * 100:.2f} cm tại '
                  f'({s["max_at"][0]}; {s["max_at"][1]}) t={s["max_at"][2]}  yaw RMSE {s["yaw_rmse_deg"]:.3f}° '
                  f'(max {s["yaw_max_deg"]:.3f}°)  lệch TB ({s["mean_dx"] * 100:+.2f}; {s["mean_dy"] * 100:+.2f}) cm'
                  f'  -> chỉ số 1-3: {ok(s["pass"])}')
    if 'loops' in r:
        lp = r['loops']
        ft = 'không có' if lp['first_t'] is None else f't = {lp["first_t"]:.1f} s'
        print(f'Đồ thị: {lp["vertices"]} đỉnh, {lp["edges"]} cạnh; khép vòng {lp["loop_closures"]} '
              f'(lần đầu {ft}), liên kết gần {lp["near_links"]}')
    if 'pillars' in r:
        p = r['pillars']
        print('Cột (độ lệch trên bản đồ so với SDF, cm; "–" = trục không đủ điểm):')
        for name, v in p['pillars'].items():
            extra = '' if v['dx'] is None and v['dy'] is None else \
                f'  điểm {v["points"]} (x {v.get("n_x", 0)}, y {v.get("n_y", 0)}) rms {v["rms_inlier"] * 100:.2f} cm'
            print(f'  {name} ({v["sdf"][0]:g}; {v["sdf"][1]:g}): dx {cm(v["dx"])} dy {cm(v["dy"])}{extra}')
        if p['measured']:
            print(f'  {p["measured"]} cột, {p["axes"]} trục: TB {p["mean"] * 100:.2f} cm, max {p["max"] * 100:.2f} cm'
                  f'  -> {ok(p["pass"])}')
        if 'frame' in p:
            fr = p['frame']
            print(f'  Khung: cột {fr["pillar"]} tại ({fr["at"][0]:.3f}; {fr["at"][1]:.3f}), lệch '
                  f'{fr["err"] * 100:.2f} cm -> {ok(fr["pass_"])}')
    if 'walls' in r:
        w = r['walls']
        print('Tường (mặt trong): ' + '; '.join(
            f'{k} {v["at"]:.3f} (lệch {v["err"] * 100:+.1f} cm, xoay {v["rot_deg"]:+.3f}°)' for k, v in w['walls'].items()))
        print(f'  Kích thước hầm {w["dim_x"]:.3f} x {w["dim_y"]:.3f} m -> {ok(w["pass_"])}')
    if 'accuracy' in r:
        m = r['accuracy']
        print(f'Bản đồ {r["map"]["file"]}: {r["map"]["size"][0]} x {r["map"]["size"][1]} ô, origin '
              f'{r["map"]["origin"][:2]}, free_thresh {r["map"]["free_thresh"]}')
        print(f'  Chỉ số 4: {m["occupied_cells"]} ô vật cản, cách vật cản thật <= 5 / 10 / 20 cm: '
              f'{m["within_0.05"] * 100:.2f} / {m["within_0.10"] * 100:.2f} / {m["within_0.20"] * 100:.2f}% '
              f'(kết cấu {m["accuracy_structure"] * 100:.2f}%, quanh xe {m["accuracy_cars"] * 100:.2f}%) '
              f'-> {ok(m["pass"])}')
        for c in m['far_clusters'][:5]:
            print(f'    cụm > 20 cm: {c["cells"]} ô, x {c["x"]}, y {c["y"]}')
        c = r['connectivity']
        print(f'  Chỉ số 5: {c["n_targets"] - len(c["failed"])}/{c["n_targets"]} điểm đích nối được với home'
              + (f' (không tới: {", ".join(c["failed"])})' if c['failed'] else '')
              + f'; điểm dừng lối vào (3; 33): {"có" if c["entrance_stop_3_33"] else "không"} -> {ok(c["connected"])}')
        cv = r['coverage']
        print('  Ô chưa biết (%): ' + ', '.join(f'{k} {v:.2f}' for k, v in cv.items() if not isinstance(v, list))
              + f'; ô tệ nhất {cv["ô gạch chéo tệ nhất"]}')
        cs = r['cars']
        low = [f'{k} {v["coverage"] * 100:.0f}%' for k, v in cs['cars'].items() if v['coverage'] < 0.8]
        print(f'  Xe: {cs["n_ok"]}/{cs["n"]} thấy thân xe ở đầu quay ra lối đi (>= 50% bề ngang), thấp nhất '
              f'{cs["min_coverage"] * 100:.0f}%' + (f'; < 80%: {", ".join(low)}' if low else '')
              + f' -> {ok(cs["pass_"])}')


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter, epilog=__doc__)
    ap.add_argument('--result', help='thư mục kết quả mapping_from_bag (map.*, trajectory.csv)')
    ap.add_argument('--bag', help='bag gốc có /ground_truth/odom (bắt buộc khi có --result)')
    ap.add_argument('--map', help='bản đồ .yaml cần đánh giá (mặc định <result>/map.yaml)')
    ap.add_argument('--png', help='ghi ảnh chồng bản đồ lên hình học SDF')
    ap.add_argument('--json', help='ghi kết quả JSON (mặc định <result>/eval.json hoặc <loc>/eval.json)')
    ap.add_argument('--loc', help='thư mục kết quả localization_bag (trajectory.csv, run.yaml)')
    ap.add_argument('--converge', action='store_true', help='(--loc) tính hội tụ')
    ap.add_argument('--converge-window', type=float, default=THRESH['converge_window'],
                    help='(--loc) cửa sổ "giữ" tính theo quãng đường từ scan đầu, m (mặc định 20)')
    a = ap.parse_args()
    if a.loc:
        if a.result or a.map:
            ap.error('--loc không dùng cùng --result/--map')
        r = evaluate_loc(a)
        print_loc(r)
        with open(a.json or os.path.join(a.loc, 'eval.json'), 'w') as f:
            json.dump(r, f, indent=1, ensure_ascii=False)
        return 0
    if not (a.result or a.map):
        ap.error('cần --result, --map hoặc --loc')
    r = evaluate(a)
    print_report(r)
    out = a.json or (os.path.join(a.result, 'eval.json') if a.result else None)
    if out:
        with open(out, 'w') as f:
            json.dump(r, f, indent=1, ensure_ascii=False)
    return 0


if __name__ == '__main__':
    sys.exit(main())
