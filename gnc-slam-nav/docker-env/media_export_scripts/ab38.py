"""Anàlisi de les graelles de l'A/B (Fase 38a): fantasmes, obstacles reals, A* i distància real."""
import math
import sys

import numpy as np

sys.path.insert(0, '/workspace/ros2_ws/src/drone_slam_nav')
import drone_slam_nav.obstacles as ob  # noqa: E402
from drone_slam_nav.planner_3d import densify_path, plan_path_3d  # noqa: E402
from drone_slam_nav.voxel_map_3d import OCCUPIED  # noqa: E402

W = ob.all_world_boxes(ob.load_obstacles('/workspace/ros2_ws/src/drone_slam_nav/config/obstacles.yaml'))
BOXES = [(k, b) for k, v in W.items() for b in v]
CURT = {'h': ((-6.8, -5.7, 0.3), (-4.6, 2.7, 3.8)), 'b': ((4.6, -5.7, 0.3), (8.0, 2.7, 3.8))}
GOAL = {'h': (-9.125, -2.75, 2.0), 'b': (10.0, -1.5, 2.0)}
REAL = {'h': 'hesco_w', 'b': 'building_frame_e'}


def dist_box(p, b):
    c, s = math.cos(b.yaw), math.sin(b.yaw)
    d = p - np.array([b.x, b.y, b.z0 + b.sz / 2])
    loc = np.stack([c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1], d[:, 2]], 1)
    h = np.array([b.sx, b.sy, b.sz]) / 2
    return np.linalg.norm(np.maximum(np.abs(loc) - h, 0), axis=1)


def dist_all(p, nom=None):
    return np.min([dist_box(p, b) for k, b in BOXES if nom is None or k == nom], axis=0)


def main(etiquetes):
    for et in etiquetes:
        z = np.load(f'/workspace/.nit_5d/fase38/grid_{et}.npz')
        g, origin, res = z['grid'], z['origin'], float(z['res'])
        iz, iy, ix = np.nonzero(g == OCCUPIED)
        c = origin + (np.column_stack([ix, iy, iz]) + 0.5) * res
        alt = c[:, 2] >= 0.3
        dreal = dist_all(c)
        fals = alt & (dreal > 0.40)                      # > 1,6 vòxels de qualsevol obstacle real
        lo, hi = CURT[et[0]]
        cort = ((c >= lo) & (c <= hi)).all(1)
        dobj = dist_all(c, REAL[et[0]])
        obj = alt & (dobj <= 0.20)
        out = [f'{et:5s} ocupats(z>=0,3) {int(alt.sum()):5d} | FALSOS (>0,40 m de tot obstacle real) '
               f'{int(fals.sum()):4d}, dins la cortina {int((fals & cort).sum()):4d} | '
               f'{REAL[et[0]]} ocupats (<=0,20 m) {int(obj.sum()):3d}']
        for nom, kw in (('60ms', {}), ('lliure', dict(max_expansions=50000, time_budget_ms=3000))):
            pts, info = plan_path_3d(g, origin, res, np.array([0.0, 0, 2.0]), GOAL[et[0]], **kw)
            if pts is None:
                out.append(f'   A*[{nom}] SENSE CAMÍ ({info["motiu"]}), {info["ms"]:.1f} ms')
                continue
            dp = densify_path(pts, 0.1)
            dmin = dist_all(dp)
            st = info['astar']
            out.append(f'   A*[{nom}] {info["llargada"]:.2f} m, z {pts[:, 2].min():.2f}..'
                       f'{pts[:, 2].max():.2f}, {info["ms"]:.1f} ms (passada {st["passada"]}), '
                       f'distància mínima REAL a obstacles {dmin.min():.2f} m, '
                       f'dins la cortina {int(((dp >= lo) & (dp <= hi)).all(1).sum() * 0.1 * 10) / 10:.1f} m')
        print('\n'.join(out))


if __name__ == '__main__':
    main(sys.argv[1:])
