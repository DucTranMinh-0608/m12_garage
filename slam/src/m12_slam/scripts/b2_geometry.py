#!/usr/bin/env python3
"""Hình học hầm B2 đọc thẳng từ SDF của repo (chỉ đọc): lát cắt mọi vật cản ở độ cao lidar.

Dùng chung cho gt_map_from_sdf.py, evaluate.py, export_map.py (slam/docs/ROADMAP.md Phase 4).

Nguồn: worlds/parking.sdf (thẻ <include> khung hầm và 28 xe) và models/ (model.sdf, mesh .obj/.dae).
Lidar (gpu_lidar) quét theo mesh HIỂN THỊ, không theo hộp va chạm (ROADMAP mục 1), nên lát cắt lấy từ
<visual>: hộp, trụ và mesh. Mỗi tam giác mesh được biến đổi về khung world (scale của mesh -> pose
visual -> pose link -> pose model) rồi cắt bằng mặt phẳng z = const, ra các đoạn thẳng. Đoạn thẳng của
mỗi model được tô kín trên lưới mịn (mặc định 1 cm) thành vùng vật cản.

Không cần ROS: chỉ numpy, scipy (ndimage), thư viện chuẩn.
"""
import math
import os
import re
import xml.etree.ElementTree as ET

import numpy as np
from scipy import ndimage

LIDAR_Z = 0.60          # m, độ cao mặt quét (urdf/m12_robot.urdf.xacro, ROADMAP mục 4)

# Toạ độ quy ước của hầm (khung world = khung map, D6). Kích thước hầm, cột, tường đọc từ SDF;
# các vùng dưới đây là quy ước của lộ trình quét (config/route.yaml) và ảnh sàn floor_row_*.png.
HOME = (42.0, 3.0)
GARAGE = (0.0, 0.0, 45.6, 34.6)                       # mặt trong tường: x0, y0, x1, y1
REGIONS = {                                           # x0, y0, x1, y1
    'L1': (6.0, 23.6, 39.6, 29.6),
    'L2': (6.0, 6.0, 39.6, 12.0),
    'rẽ tây': (0.0, 0.0, 6.0, 34.6),
    'rẽ đông': (39.6, 0.0, 45.6, 34.6),
    'lối vào': (0.5, 31.6, 5.5, 34.6),                # 3 m trước lối vào, trong hầm
}
ENTRANCE_GAP = (0.5, 34.6, 5.5, 34.9)                 # khe tường lối vào (tia ra sân trả inf)
B_CELLS = [6.95, 11.75, 16.55, 21.35, 26.15, 30.95, 35.75]     # x tâm ô gạch chéo dãy B
C_CELLS = [9.85, 14.65, 19.45, 24.25, 29.05, 33.85, 38.65]     # x tâm ô gạch chéo dãy C
B_CELL_Y = (18.1, 23.6)
C_CELL_Y = (12.0, 17.5)
CELL_W = 1.9


def hatched_cells():
    """{tên: (x0, y0, x1, y1)} 14 ô gạch chéo của robot."""
    out = {}
    for i, x in enumerate(B_CELLS):
        out[f'B{i + 1}'] = (x - CELL_W / 2, B_CELL_Y[0], x + CELL_W / 2, B_CELL_Y[1])
    for i, x in enumerate(C_CELLS):
        out[f'C{i + 1}'] = (x - CELL_W / 2, C_CELL_Y[0], x + CELL_W / 2, C_CELL_Y[1])
    return out


def repo_root():
    root = os.environ.get('M12_GARAGE_ROOT', '')
    if root and os.path.isfile(os.path.join(root, 'worlds', 'parking.sdf')):
        return root
    # scripts/ -> m12_slam -> src -> slam -> repo (khi chạy từ nguồn hoặc qua symlink-install)
    here = os.path.dirname(os.path.realpath(__file__))
    cand = os.path.abspath(os.path.join(here, '..', '..', '..', '..'))
    if os.path.isfile(os.path.join(cand, 'worlds', 'parking.sdf')):
        return cand
    raise SystemExit('Không tìm thấy repo (worlds/parking.sdf): source slam/install/setup.bash '
                     '(đặt M12_GARAGE_ROOT)')


# ---------------------------------------------------------------------------- biến đổi
def pose_matrix(text):
    """'x y z roll pitch yaw' (SDF) -> ma trận 4x4. R = Rz(yaw) Ry(pitch) Rx(roll)."""
    v = [float(a) for a in (text or '').split()] if text else []
    v += [0.0] * (6 - len(v))
    x, y, z, r, p, w = v[:6]
    cr, sr, cp, sp, cw, sw = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(w), math.sin(w)
    m = np.eye(4)
    m[:3, :3] = [[cw * cp, cw * sp * sr - sw * cr, cw * sp * cr + sw * sr],
                 [sw * cp, sw * sp * sr + cw * cr, sw * sp * cr - cw * sr],
                 [-sp, cp * sr, cp * cr]]
    m[:3, 3] = (x, y, z)
    return m


def _apply(m, v):
    return v @ m[:3, :3].T + m[:3, 3]


# ---------------------------------------------------------------------------- mesh
def load_obj(path):
    """(V n x 3, F m x 3) từ Wavefront OBJ; đa giác chia quạt thành tam giác."""
    vs, fs = [], []
    with open(path, errors='replace') as f:
        for line in f:
            if line.startswith('v '):
                vs.append([float(a) for a in line.split()[1:4]])
            elif line.startswith('f '):
                idx = []
                for tok in line.split()[1:]:
                    i = int(tok.split('/')[0])
                    idx.append(i - 1 if i > 0 else len(vs) + i)
                for k in range(1, len(idx) - 1):
                    fs.append((idx[0], idx[k], idx[k + 1]))
    return np.array(vs, float), np.array(fs, int).reshape(-1, 3)


def _dae_node_matrix(node, ns):
    m = np.eye(4)
    for child in node:
        tag = child.tag.split('}')[-1]
        vals = [float(a) for a in (child.text or '').split()]
        t = np.eye(4)
        if tag == 'matrix':
            t = np.array(vals).reshape(4, 4)
        elif tag == 'translate':
            t[:3, 3] = vals
        elif tag == 'scale':
            t[:3, :3] = np.diag(vals)
        elif tag == 'rotate':
            ax = np.array(vals[:3]) / np.linalg.norm(vals[:3])
            a = math.radians(vals[3])
            k = np.array([[0, -ax[2], ax[1]], [ax[2], 0, -ax[0]], [-ax[1], ax[0], 0]])
            t[:3, :3] = np.eye(3) + math.sin(a) * k + (1 - math.cos(a)) * k @ k
        else:
            continue
        m = m @ t
    return m


def load_dae(path):
    """(V, F) từ Collada: <triangles>/<polylist>, biến đổi node của visual_scene, đơn vị <unit meter>.

    Như ColladaLoader của gz-common: toạ độ nhân hệ số <unit meter>.
    """
    root = ET.parse(path).getroot()
    ns = {'c': root.tag.split('}')[0].strip('{')}
    unit = root.find('c:asset/c:unit', ns)
    meter = float(unit.get('meter', 1.0)) if unit is not None else 1.0
    geoms = {}
    for g in root.findall('.//c:library_geometries/c:geometry', ns):
        mesh = g.find('c:mesh', ns)
        if mesh is None:
            continue
        sources = {s.get('id'): np.array([float(a) for a in s.find('c:float_array', ns).text.split()])
                   for s in mesh.findall('c:source', ns) if s.find('c:float_array', ns) is not None}
        verts = mesh.find('c:vertices', ns)
        pos_id = [i.get('source') for i in verts.findall('c:input', ns)
                  if i.get('semantic') == 'POSITION'][0].lstrip('#')
        P = sources[pos_id].reshape(-1, 3)
        faces = []
        for prim in list(mesh.findall('c:triangles', ns)) + list(mesh.findall('c:polylist', ns)):
            inputs = prim.findall('c:input', ns)
            stride = max(int(i.get('offset')) for i in inputs) + 1
            voff = [int(i.get('offset')) for i in inputs if i.get('semantic') == 'VERTEX'][0]
            p = np.array([int(a) for a in prim.find('c:p', ns).text.split()]).reshape(-1, stride)[:, voff]
            if prim.tag.endswith('polylist'):
                vc = [int(a) for a in prim.find('c:vcount', ns).text.split()]
                k = 0
                for n in vc:
                    for j in range(1, n - 1):
                        faces.append((p[k], p[k + j], p[k + j + 1]))
                    k += n
            else:
                faces.extend(p.reshape(-1, 3).tolist())
        geoms[g.get('id')] = (P, np.array(faces, int).reshape(-1, 3))
    Vs, Fs = [], []

    def walk(node, parent):
        m = parent @ _dae_node_matrix(node, ns)
        for ig in node.findall('c:instance_geometry', ns):
            gid = ig.get('url').lstrip('#')
            if gid in geoms:
                P, F = geoms[gid]
                Vs.append(_apply(m, P))
                Fs.append(F + sum(len(v) for v in Vs[:-1]))
        for ch in node.findall('c:node', ns):
            walk(ch, m)

    for vsn in root.findall('.//c:library_visual_scenes/c:visual_scene', ns):
        for node in vsn.findall('c:node', ns):
            walk(node, np.eye(4))
    if not Vs:
        raise SystemExit(f'{path}: không có hình học')
    return np.vstack(Vs) * meter, np.vstack(Fs)


def box_mesh(sx, sy, sz):
    c = np.array([[x, y, z] for x in (-sx / 2, sx / 2) for y in (-sy / 2, sy / 2) for z in (-sz / 2, sz / 2)])
    F = [(0, 1, 3), (0, 3, 2), (4, 6, 7), (4, 7, 5), (0, 4, 5), (0, 5, 1),
         (2, 3, 7), (2, 7, 6), (0, 2, 6), (0, 6, 4), (1, 5, 7), (1, 7, 3)]
    return c, np.array(F)


def cylinder_mesh(r, length, n=64):
    a = np.linspace(0, 2 * math.pi, n, endpoint=False)
    ring = np.column_stack([r * np.cos(a), r * np.sin(a)])
    V = np.vstack([np.column_stack([ring, np.full(n, -length / 2)]),
                   np.column_stack([ring, np.full(n, length / 2)]),
                   [[0, 0, -length / 2], [0, 0, length / 2]]])
    F = []
    for i in range(n):
        j = (i + 1) % n
        F += [(i, j, n + j), (i, n + j, n + i), (2 * n, j, i), (2 * n + 1, n + i, n + j)]
    return V, np.array(F)


def slice_mesh(V, F, z):
    """Đoạn thẳng (k x 4: x0 y0 x1 y1) giao giữa các tam giác và mặt phẳng z."""
    if len(F) == 0:
        return np.zeros((0, 4))
    z = z + 1e-7                                     # tránh đỉnh nằm đúng trên mặt phẳng
    T = V[F]                                         # m x 3 x 3
    d = T[:, :, 2] - z
    s = d > 0
    cnt = s.sum(axis=1)
    T, d, s = T[(cnt == 1) | (cnt == 2)], d[(cnt == 1) | (cnt == 2)], s[(cnt == 1) | (cnt == 2)]
    pts = []
    for a, b in ((0, 1), (1, 2), (2, 0)):
        cross = s[:, a] != s[:, b]
        t = np.where(cross, d[:, a] / np.where(cross, d[:, a] - d[:, b], 1.0), 0.0)
        p = T[:, a, :2] + t[:, None] * (T[:, b, :2] - T[:, a, :2])
        pts.append((cross, p))
    out = np.zeros((len(T), 4))
    k = np.zeros(len(T), int)
    for cross, p in pts:
        first = cross & (k == 0)
        second = cross & (k == 1)
        out[first, 0:2] = p[first]
        out[second, 2:4] = p[second]
        k += cross
    return out[k == 2]


# ---------------------------------------------------------------------------- SDF
def _resolve_uri(uri, model_dir, models_dir):
    if uri.startswith('model://'):
        return os.path.join(models_dir, uri[len('model://'):])
    if uri.startswith('file://'):
        return uri[len('file://'):]
    return os.path.join(model_dir, uri)


def _visual_mesh(geom, model_dir, models_dir, cache):
    """(V, F) trong khung visual, hoặc None nếu hình học không cắt được (plane...)."""
    mesh = geom.find('mesh')
    if mesh is not None:
        path = _resolve_uri(mesh.findtext('uri').strip(), model_dir, models_dir)
        if path not in cache:
            ext = os.path.splitext(path)[1].lower()
            if ext == '.obj':
                cache[path] = load_obj(path)
            elif ext == '.dae':
                cache[path] = load_dae(path)
            else:
                raise SystemExit(f'Chưa hỗ trợ mesh {path}')
        V, F = cache[path]
        sc = mesh.findtext('scale')
        if sc:
            V = V * np.array([float(a) for a in sc.split()])
        return V, F
    box = geom.find('box')
    if box is not None:
        return box_mesh(*[float(a) for a in box.findtext('size').split()])
    cyl = geom.find('cylinder')
    if cyl is not None:
        return cylinder_mesh(float(cyl.findtext('radius')), float(cyl.findtext('length')))
    return None


class Model:
    """Một model trong world: tên, loại (uri), danh sách lát cắt [(tên visual, đoạn thẳng)]."""

    def __init__(self, name, uri, pose):
        self.name, self.uri, self.pose = name, uri, pose
        self.slices = []
        self.floors = []            # [(x0, y0, x1, y1)] mặt trên của hộp visual ở z ~ 0 (sàn)
        self.boxes = []             # [(tên visual, x0, y0, x1, y1)] hộp thẳng trục cắt được ở z

    @property
    def is_car(self):
        return '/vehicles/' in self.uri or self.name.startswith('car_')

    def segments(self):
        return np.vstack([s for _, s in self.slices]) if self.slices else np.zeros((0, 4))


def load_world(z=LIDAR_Z, root=None):
    """[Model] của worlds/parking.sdf, mọi visual cắt ở độ cao z (khung world)."""
    root = root or repo_root()
    models_dir = os.path.join(root, 'models')
    world = ET.parse(os.path.join(root, 'worlds', 'parking.sdf')).getroot().find('world')
    cache = {}
    out = []
    for inc in world.findall('include'):
        uri = inc.findtext('uri').strip()
        mdir = _resolve_uri(uri, '', models_dir)
        msdf = ET.parse(os.path.join(mdir, 'model.sdf')).getroot().find('model')
        name = inc.findtext('name') or msdf.get('name')
        M = Model(name.strip(), uri, pose_matrix(inc.findtext('pose')))
        for link in msdf.findall('link'):
            L = M.pose @ pose_matrix(link.findtext('pose'))
            for vis in link.findall('visual'):
                g = vis.find('geometry')
                mv = _visual_mesh(g, mdir, models_dir, cache)
                if mv is None:
                    continue
                T = L @ pose_matrix(vis.findtext('pose'))
                V = _apply(T, mv[0])
                zmin, zmax = V[:, 2].min(), V[:, 2].max()
                if g.find('box') is not None and abs(zmax) < 0.01:
                    M.floors.append((V[:, 0].min(), V[:, 1].min(), V[:, 0].max(), V[:, 1].max()))
                if not (zmin <= z <= zmax):
                    continue
                seg = slice_mesh(V, mv[1], z)
                if len(seg):
                    M.slices.append((vis.get('name'), seg))
                    if g.find('box') is not None:
                        M.boxes.append((vis.get('name'), seg[:, [0, 2]].min(), seg[:, [1, 3]].min(),
                                        seg[:, [0, 2]].max(), seg[:, [1, 3]].max()))
        out.append(M)
    return out


def pillars(models):
    """[(tên, x, y)] tâm các cột (visual 'pillar_*' của khung hầm)."""
    out = []
    for m in models:
        for name, x0, y0, x1, y1 in m.boxes:
            if name.startswith('pillar'):
                out.append((name.replace('pillar_', ''), (x0 + x1) / 2, (y0 + y1) / 2))
    return sorted(out, key=lambda p: (-p[2], p[1]))


def structure_boxes(models):
    """[(tên, x0, y0, x1, y1)] mọi hộp của khung hầm cắt ở z (tường, cột, tủ robot)."""
    return [b for m in models if not m.is_car for b in m.boxes]


# ---------------------------------------------------------------------------- lưới
class Grid:
    """Lưới đều: origin = góc dưới trái của ô (0, 0), hàng 0 = y nhỏ nhất."""

    def __init__(self, origin, res, shape):
        self.origin = (float(origin[0]), float(origin[1]))
        self.res = float(res)
        self.shape = shape          # (ny, nx)

    def index(self, x, y):
        return (np.floor((np.asarray(y) - self.origin[1]) / self.res).astype(int),
                np.floor((np.asarray(x) - self.origin[0]) / self.res).astype(int))

    def centers(self):
        ny, nx = self.shape
        return (self.origin[0] + (np.arange(nx) + 0.5) * self.res,
                self.origin[1] + (np.arange(ny) + 0.5) * self.res)

    def inside(self, j, i):
        return (j >= 0) & (i >= 0) & (j < self.shape[0]) & (i < self.shape[1])


def _fill_segments(occ, grid, seg):
    """Tô vùng kín của các đoạn thẳng (quét dòng, chẵn-lẻ) + chính các đoạn + lấp lỗ kín."""
    if len(seg) == 0:
        return
    res = grid.res
    x0, y0 = seg[:, [0, 2]].min(), seg[:, [1, 3]].min()
    x1, y1 = seg[:, [0, 2]].max(), seg[:, [1, 3]].max()
    j0, i0 = grid.index(x0 - 2 * res, y0 - 2 * res)
    j1, i1 = grid.index(x1 + 2 * res, y1 + 2 * res)
    j0, i0, j1, i1 = max(j0, 0), max(i0, 0), min(j1 + 1, grid.shape[0]), min(i1 + 1, grid.shape[1])
    win = np.zeros((j1 - j0, i1 - i0), bool)
    ox, oy = grid.origin[0] + i0 * res, grid.origin[1] + j0 * res
    # 1. Đường viền: lấy mẫu dày dọc mỗi đoạn
    L = np.hypot(seg[:, 2] - seg[:, 0], seg[:, 3] - seg[:, 1])
    n = np.maximum(np.ceil(L / (res / 3)).astype(int), 1)
    t = np.concatenate([np.linspace(0, 1, k + 1) for k in n])
    rep = np.repeat(np.arange(len(seg)), n + 1)
    px = seg[rep, 0] + t * (seg[rep, 2] - seg[rep, 0])
    py = seg[rep, 1] + t * (seg[rep, 3] - seg[rep, 1])
    ii = np.clip(np.floor((px - ox) / res).astype(int), 0, win.shape[1] - 1)
    jj = np.clip(np.floor((py - oy) / res).astype(int), 0, win.shape[0] - 1)
    win[jj, ii] = True
    # 2. Quét dòng chẵn-lẻ tại tâm mỗi hàng; hàng có số giao điểm lẻ (lưới hở) thì bỏ qua
    ya, yb = seg[:, 1], seg[:, 3]
    for r in range(win.shape[0]):
        yc = oy + (r + 0.5) * res
        c = (np.minimum(ya, yb) <= yc) & (np.maximum(ya, yb) > yc)
        if not c.any():
            continue
        s = seg[c]
        xs = np.sort(s[:, 0] + (yc - s[:, 1]) * (s[:, 2] - s[:, 0]) / (s[:, 3] - s[:, 1]))
        if len(xs) % 2:
            continue
        for a, b in zip(xs[0::2], xs[1::2]):
            ia = max(int(math.floor((a - ox) / res + 0.5)), 0)
            ib = min(int(math.floor((b - ox) / res + 0.5)), win.shape[1])
            win[r, ia:ib] = True
    # 3. Lấp lỗ kín còn sót (vỏ trong/ngoài của mesh)
    win = ndimage.binary_fill_holes(win)
    occ[j0:j1, i0:i1] |= win


def _fill_hull(occ, grid, seg):
    """Tô bao lồi của các đầu mút đoạn thẳng (thân xe nhìn từ trên xuống)."""
    from scipy.spatial import ConvexHull
    P = np.vstack([seg[:, 0:2], seg[:, 2:4]])
    H = P[ConvexHull(P).vertices]                    # ngược chiều kim đồng hồ
    j0, i0 = grid.index(H[:, 0].min(), H[:, 1].min())
    j1, i1 = grid.index(H[:, 0].max(), H[:, 1].max())
    j0, i0, j1, i1 = max(j0, 0), max(i0, 0), min(j1 + 1, grid.shape[0]), min(i1 + 1, grid.shape[1])
    cx = grid.origin[0] + (np.arange(i0, i1) + 0.5) * grid.res
    cy = grid.origin[1] + (np.arange(j0, j1) + 0.5) * grid.res
    X, Y = np.meshgrid(cx, cy)
    inside = np.ones(X.shape, bool)
    for a, b in zip(H, np.roll(H, -1, axis=0)):
        inside &= (b[0] - a[0]) * (Y - a[1]) - (b[1] - a[1]) * (X - a[0]) >= 0
    occ[j0:j1, i0:i1] |= inside
    _fill_segments(occ, grid, seg)


def rasterize(models, res=0.01, with_cars=True, margin=0.5, align=0.05):
    """(occ bool, free bool, Grid) lưới mịn: occ = vùng vật cản đã tô kín; free = sàn không bị chiếm.

    Khung hầm (hộp) tô theo đường viền lát cắt. Xe tô bằng BAO LỒI của lát cắt: ở 0,60 m mesh xe dáng
    SUV hở (vòm bánh cao hơn mặt quét, khoang máy không có mặt trong), tia có thể lọt vào trong lát
    cắt, nhưng vật cản thật là cả thân xe.

    Lưới căn sao cho tâm ô của lưới thô `align` (0,05 m) nằm ở bội số của align, và mỗi ô thô chứa
    đúng (align/res)^2 ô mịn (export bản đồ 0,05 m bằng gộp khối).
    """
    segs = [m.segments() for m in models if (with_cars or not m.is_car)]
    allseg = np.vstack([s for s in segs if len(s)])
    floors = [f for m in models for f in m.floors]
    xs = np.concatenate([allseg[:, [0, 2]].ravel()] + [np.array([f[0], f[2]]) for f in floors])
    ys = np.concatenate([allseg[:, [1, 3]].ravel()] + [np.array([f[1], f[3]]) for f in floors])
    ox = math.floor((xs.min() - margin) / align) * align - align / 2
    oy = math.floor((ys.min() - margin) / align) * align - align / 2
    k = int(round(align / res))
    nx = int(math.ceil((xs.max() + margin - ox) / align)) * k
    ny = int(math.ceil((ys.max() + margin - oy) / align)) * k
    grid = Grid((ox, oy), res, (ny, nx))
    occ = np.zeros((ny, nx), bool)
    for m in models:
        if m.is_car and with_cars:
            _fill_hull(occ, grid, m.segments())
        elif not m.is_car:
            _fill_segments(occ, grid, m.segments())
    free = np.zeros((ny, nx), bool)
    cx, cy = grid.centers()
    for f in floors:
        i0, i1 = np.searchsorted(cx, f[0]), np.searchsorted(cx, f[2])
        j0, j1 = np.searchsorted(cy, f[1]), np.searchsorted(cy, f[3])
        free[j0:j1, i0:i1] = True
    free &= ~occ
    return occ, free, grid


def downsample(occ, free, grid, res):
    """Lưới thô `res` từ lưới mịn: ô thô là vật cản nếu có ít nhất một ô mịn vật cản; trống nếu mọi ô mịn
    trống; còn lại chưa biết."""
    k = int(round(res / grid.res))
    ny, nx = occ.shape[0] // k, occ.shape[1] // k
    o = occ[:ny * k, :nx * k].reshape(ny, k, nx, k).any(axis=(1, 3))
    f = free[:ny * k, :nx * k].reshape(ny, k, nx, k).all(axis=(1, 3)) & ~o
    return o, f, Grid(grid.origin, res, (ny, nx))


def distance_field(occ, grid):
    """Khoảng cách (m) từ tâm mỗi ô mịn tới tâm ô vật cản gần nhất."""
    return ndimage.distance_transform_edt(~occ).astype(np.float32) * grid.res


def write_pgm_yaml(prefix, occ, free, grid, comment=''):
    """Bản đồ map_server trinary: 0 vật cản, 254 trống, 205 chưa biết; free_thresh 0.196 (bài học 7)."""
    img = np.full(occ.shape, 205, np.uint8)
    img[free] = 254
    img[occ] = 0
    img = img[::-1]
    h, w = img.shape
    with open(prefix + '.pgm', 'wb') as f:
        f.write(f'P5\n{w} {h}\n255\n'.encode() + img.tobytes())
    head = ''.join(f'# {line}\n' for line in comment.splitlines()) if comment else ''
    with open(prefix + '.yaml', 'w') as f:
        f.write(f'{head}image: {os.path.basename(prefix)}.pgm\nmode: trinary\nresolution: {grid.res:g}\n'
                f'origin: [{grid.origin[0]:.6f}, {grid.origin[1]:.6f}, 0.000000]\nnegate: 0\n'
                f'occupied_thresh: 0.65\nfree_thresh: 0.196\n')


def read_map(yaml_path):
    """Bản đồ map_server -> (occ, free, Grid), hàng 0 = y nhỏ nhất. Đọc như map_server (trinary)."""
    import yaml
    meta = yaml.safe_load(open(yaml_path))
    path = os.path.join(os.path.dirname(os.path.abspath(yaml_path)), meta['image'])
    data = open(path, 'rb').read()
    m = re.match(rb'P5\s+(?:#[^\n]*\n\s*)*(\d+)\s+(\d+)\s+(\d+)\s', data)
    if not m:
        raise SystemExit(f'{path}: chỉ đọc PGM P5')
    w, h = int(m.group(1)), int(m.group(2))
    img = np.frombuffer(data[m.end():m.end() + w * h], np.uint8).reshape(h, w)[::-1]
    p = img / 255.0 if meta.get('negate', 0) else (255 - img.astype(float)) / 255.0
    if abs(meta['origin'][2]) > 1e-9:
        raise SystemExit(f'{yaml_path}: chỉ hỗ trợ origin yaw = 0')
    occ = p > meta['occupied_thresh']
    free = p < meta['free_thresh']
    return occ, free, Grid(meta['origin'][:2], meta['resolution'], img.shape), meta


# ---------------------------------------------------------------------------- xe
def car_info(models):
    """[(tên, uri, đoạn thẳng, (x0, y0, x1, y1) hộp bao lát cắt, tâm model (x, y))]."""
    out = []
    for m in models:
        if m.is_car:
            s = m.segments()
            bb = (s[:, [0, 2]].min(), s[:, [1, 3]].min(), s[:, [0, 2]].max(), s[:, [1, 3]].max()) \
                if len(s) else None
            out.append((m.name, m.uri.split('/')[-1], s, bb, (m.pose[0, 3], m.pose[1, 3])))
    return out
