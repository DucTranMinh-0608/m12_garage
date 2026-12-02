#!/usr/bin/env python3
"""Chọn bản đồ bàn giao trong các kết quả SLAM trên bag và ghi ra slam/maps/ (slam/docs/ROADMAP.md Phase 4).

1. Đánh giá mọi thư mục kết quả bằng evaluate.py (bag gốc đọc từ <result>/run.yaml, hoặc --bags).
2. Chỉ giữ bản đạt mọi tiêu chí Phase 4 (chỉ số 1-5 cho cả quỹ đạo trực tuyến lẫn đồ thị, cột, kích thước
   hầm, khung toạ độ, xe). Chọn bản có ATE đồ thị nhỏ nhất (bản đồ dựng từ tư thế các đỉnh đồ thị); hoà
   thì sai số cột trung bình nhỏ hơn.
3. Ghi <out>.pgm/.yaml (ảnh của slam_toolbox, yaml thêm chú thích nguồn; origin giữ nguyên như
   trajectory_logger.py đã ghi, tức đã trừ nửa ô, bài học 24; free_thresh 0.196, bài học 7) và chép
   posegraph <out>.posegraph/.data (khung map = world, D6; nạp được bằng slam_toolbox localization).
4. Đọc lại file .yaml đã ghi, kiểm chỉ số 4, 5 và xe; không đạt thì xoá file vừa ghi và báo lỗi.

Không dịch origin, không sửa ảnh: khung map đã trùng world từ lúc quét (D6).

Ví dụ:
  export_map.py --results $M12_GARAGE_ROOT/slam/results/survey_{1,2,3}_sync --out $M12_GARAGE_ROOT/slam/maps/b2_garage
"""
import argparse
import json
import os
import shutil
import sys
from types import SimpleNamespace

import yaml

sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
import evaluate as ev  # noqa: E402


def criteria(r):
    """[(tên, đạt)] mọi tiêu chí Phase 4 đo được từ một kết quả."""
    p = r['pillars']
    return [('chỉ số 1-3 quỹ đạo trực tuyến', r['traj_online']['pass']),
            ('chỉ số 1-3 quỹ đạo đồ thị', r['traj_graph']['pass']),
            ('chỉ số 4', r['accuracy']['pass']),
            ('chỉ số 5', r['connectivity']['connected']),
            ('vị trí cột', p['pass']),
            ('kích thước hầm', r['walls']['pass_']),
            ('khung toạ độ', bool(p.get('frame', {}).get('pass_'))),
            ('xe', r['cars']['pass_'])]


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter, epilog=__doc__)
    ap.add_argument('--results', nargs='+', required=True, help='thư mục kết quả mapping_from_bag')
    ap.add_argument('--bags', nargs='*', help='bag gốc theo cùng thứ tự (mặc định đọc <result>/run.yaml)')
    ap.add_argument('--out', required=True, help='tiền tố file ra, ví dụ slam/maps/b2_garage')
    a = ap.parse_args()
    if a.bags and len(a.bags) != len(a.results):
        raise SystemExit('--bags phải cùng số lượng với --results')
    out = os.path.abspath(os.path.expanduser(a.out))
    if not os.path.isdir(os.path.dirname(out)):
        raise SystemExit(f'Thư mục {os.path.dirname(out)} không tồn tại')

    cands = []
    for k, res in enumerate(a.results):
        res = os.path.abspath(res)
        bag = a.bags[k] if a.bags else yaml.safe_load(open(os.path.join(res, 'run.yaml')))['bag']
        print(f'== {res} (bag {bag})')
        r = ev.evaluate(SimpleNamespace(result=res, bag=bag, map=None, png=None))
        ev.print_report(r)
        with open(os.path.join(res, 'eval.json'), 'w') as f:
            json.dump(r, f, indent=1, ensure_ascii=False)
        crit = criteria(r)
        bad = [n for n, okk in crit if not okk]
        print(f'-> {"đạt mọi tiêu chí" if not bad else "KHÔNG đạt: " + ", ".join(bad)}\n')
        if not bad:
            cands.append((r['traj_graph']['ate'], r['pillars']['mean'], res, bag, r))
    if not cands:
        raise SystemExit('Không có kết quả nào đạt mọi tiêu chí: không ghi bản đồ')
    cands.sort(key=lambda c: (c[0], c[1]))
    ate, pmean, best, bag, r = cands[0]
    print(f'Chọn {best}: ATE đồ thị {ate * 100:.2f} cm, cột TB {pmean * 100:.2f} cm')

    meta = yaml.safe_load(open(os.path.join(best, 'map.yaml')))
    name = os.path.basename(out)
    written = []
    try:
        shutil.copyfile(os.path.join(best, meta['image']), out + '.pgm')
        written.append(out + '.pgm')
        o = meta['origin']
        with open(out + '.yaml', 'w') as f:
            f.write(f'# Bản đồ bàn giao hầm B2 (slam/docs/ROADMAP.md Phase 4). Khung map = world Gazebo (D6).\n'
                    f'# slam_toolbox sync trên bag {os.path.basename(bag.rstrip("/"))}; kết quả {best}.\n'
                    f'# origin đã trừ nửa ô so với /map của slam_toolbox (bài học 24). Chọn bởi export_map.py.\n'
                    f'image: {name}.pgm\nmode: trinary\nresolution: {meta["resolution"]}\n'
                    f'origin: [{o[0]:.6f}, {o[1]:.6f}, {o[2]:.6f}]\nnegate: 0\n'
                    f'occupied_thresh: 0.65\nfree_thresh: 0.196\n')
        written.append(out + '.yaml')
        for ext in ('posegraph', 'data'):
            shutil.copyfile(os.path.join(best, f'map.{ext}'), f'{out}.{ext}')
            written.append(f'{out}.{ext}')
        chk = ev.evaluate(SimpleNamespace(result=None, bag=None, map=out + '.yaml', png=None))
        good = chk['accuracy']['pass'] and chk['connectivity']['connected'] and chk['cars']['pass_'] \
            and abs(chk['accuracy']['accuracy'] - r['accuracy']['accuracy']) < 1e-9
        print(f'Kiểm lại {out}.yaml: chỉ số 4 {chk["accuracy"]["accuracy"] * 100:.2f}%, chỉ số 5 '
              f'{"có" if chk["connectivity"]["connected"] else "KHÔNG"}, xe {chk["cars"]["n_ok"]}/{chk["cars"]["n"]}')
        if not good:
            raise SystemExit('Bản đồ ghi ra không khớp kết quả đã chọn')
    except BaseException:
        for p in written:
            if os.path.exists(p):
                os.remove(p)
        raise
    print('Đã ghi ' + ', '.join(os.path.basename(p) for p in written) + f' vào {os.path.dirname(out)}')
    return 0


if __name__ == '__main__':
    sys.exit(main())
