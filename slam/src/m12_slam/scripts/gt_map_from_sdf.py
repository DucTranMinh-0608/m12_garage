#!/usr/bin/env python3
"""Bản đồ chuẩn của hầm B2 sinh từ SDF: lát cắt mọi vật cản ở độ cao lidar (slam/docs/ROADMAP.md Phase 4).

Đọc worlds/parking.sdf và models/ của repo (chỉ đọc, không sửa), cắt mọi <visual> (hộp, trụ, mesh
.obj/.dae) ở z = 0,60 m (b2_geometry.py), tô kín trên lưới 1 cm rồi gộp về lưới 0,05 m:
  - ô vật cản (0): có ít nhất một ô 1 cm bị chiếm (tường, cột, tủ robot; xe nếu không có --no-cars);
  - ô trống (254): nằm trọn trên sàn (hầm 45,6 x 34,6 m và sân ngoài lối vào), không bị chiếm;
  - còn lại chưa biết (205).
Xe tô bằng bao lồi của lát cắt mesh (vật cản thật là cả thân xe).

Khung toạ độ: world Gazebo = khung map (D6). Tâm ô ở bội số của 0,05 m. File .yaml chuẩn map_server
(trinary, free_thresh 0.196, bài học 7).

Dùng:
  gt_map_from_sdf.py --out slam/maps/b2_structure --no-cars   # bản chỉ có kết cấu (bàn giao, D5)
  gt_map_from_sdf.py --out /tmp/b2_gt                         # bản có 28 xe (để đánh giá)
"""
import argparse
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
import b2_geometry as geo  # noqa: E402


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter, epilog=__doc__)
    ap.add_argument('--out', required=True, help='tiền tố file ra (<out>.pgm, <out>.yaml)')
    ap.add_argument('--no-cars', action='store_true', help='chỉ kết cấu: tường, cột, tủ robot')
    ap.add_argument('--res', type=float, default=0.05, help='độ phân giải (m), mặc định 0.05')
    ap.add_argument('--z', type=float, default=geo.LIDAR_Z, help='độ cao mặt cắt (m), mặc định 0.60')
    a = ap.parse_args()
    out = os.path.abspath(os.path.expanduser(a.out))
    if not os.path.isdir(os.path.dirname(out)):
        raise SystemExit(f'Thư mục {os.path.dirname(out)} không tồn tại')

    models = geo.load_world(a.z)
    occ, free, fine = geo.rasterize(models, res=0.01, with_cars=not a.no_cars, align=a.res)
    o, f, grid = geo.downsample(occ, free, fine, a.res)
    cars = [m for m in models if m.is_car]
    what = 'chỉ kết cấu (tường, cột, tủ robot)' if a.no_cars else f'kết cấu và {len(cars)} xe'
    comment = (f'Bản đồ chuẩn hầm B2 sinh từ SDF ({what}), lát cắt z = {a.z:g} m.\n'
               f'Sinh bởi m12_slam/scripts/gt_map_from_sdf.py từ worlds/parking.sdf và models/; '
               f'khung map = world Gazebo (D6).')
    geo.write_pgm_yaml(out, o, f, grid, comment)
    n_struct = len(geo.structure_boxes(models))
    print(f'{out}.pgm/.yaml: {grid.shape[1]} x {grid.shape[0]} ô, {grid.res:g} m/ô, origin '
          f'({grid.origin[0]:.3f}; {grid.origin[1]:.3f}); {what}: {n_struct} hộp kết cấu'
          + ('' if a.no_cars else f', {len(cars)} xe') +
          f'; ô vật cản {int(o.sum())}, ô trống {int(f.sum())}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
