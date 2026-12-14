#!/usr/bin/env python3
"""G3: fantasmes del fum i distància del camí a hesco_w, al MATEIX instant del bag, per a A i B.

S'executa DINS del contenidor. Llegeix el rosbag de sortida de cada passada offline (record de
/map3d/grid_bytes, /plan i /ground_truth/pose) i agafa la graella publicada més a prop de l'instant t*
(segons des del primer missatge de /ground_truth/pose = inici del bag d'entrada reproduït).
Criteris idèntics a .nit_5d/fase38/ab38.py (Fase 38a, el teaser):
  - "fals" = vòxel OCUPAT amb z >= 0,3 m a > 0,40 m de tota caixa real d'obstacles.yaml;
  - "dins la cortina" = dins la capsa del fum de sector_hesco (-6,8..-4,6; -5,7..2,7; 0,3..3,8);
  - "hesco_w ocupats" = vòxels ocupats a <= 0,20 m d'hesco_w;
  - distància real del camí = mínima de /plan (densificat cada 0,1 m) a les caixes reals;
  - A més, l'A* fora de línia de ab38.py (des de (0, 0, 2), modes 60 ms i lliure) sobre la mateixa graella.
Ús: python3 g3_analisi.py <bag_A> <bag_B> <t_estrella_s> <sortida.json>
"""
import json
import math
import sys

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

sys.path.insert(0, '/workspace/ros2_ws/src/drone_slam_nav')
import drone_slam_nav.obstacles as ob  # noqa: E402
from drone_slam_nav.planner_3d import densify_path, plan_path_3d  # noqa: E402
from drone_slam_nav.voxel_map_3d import OCCUPIED, decode_grid_meta  # noqa: E402

W = ob.all_world_boxes(ob.load_obstacles('/workspace/ros2_ws/src/drone_slam_nav/config/obstacles.yaml'))
BOXES = [(k, b) for k, v in W.items() for b in v]
CURT = ((-6.8, -5.7, 0.3), (-4.6, 2.7, 3.8))
GOAL = np.array([-9.125, -2.75, 2.0])


def dist_box(p, b):
    c, s = math.cos(b.yaw), math.sin(b.yaw)
    d = p - np.array([b.x, b.y, b.z0 + b.sz / 2])
    loc = np.stack([c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1], d[:, 2]], 1)
    h = np.array([b.sx, b.sy, b.sz]) / 2
    return np.linalg.norm(np.maximum(np.abs(loc) - h, 0), axis=1)


def dist_all(p, nom=None):
    return np.min([dist_box(p, b) for k, b in BOXES if nom is None or k == nom], axis=0)


def llegeix(bag):
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='mcap'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    tipus = {t.name: t.type for t in r.get_all_topics_and_types()}
    cls = {k: get_message(v) for k, v in tipus.items()}
    t_gt0 = None
    grids, plans = [], []
    while r.has_next():
        topic, data, t = r.read_next()
        if topic == '/ground_truth/pose' and t_gt0 is None:
            t_gt0 = t
        if topic in ('/map3d/grid_bytes', '/plan'):
            (grids if topic == '/map3d/grid_bytes' else plans).append((t, deserialize_message(data, cls[topic])))
    return t_gt0, grids, plans


def analitza(bag, t_est):
    t0, grids, plans = llegeix(bag)
    tg = np.array([(t - t0) * 1e-9 for t, _ in grids])
    k = int(np.argmin(np.abs(tg - t_est)))
    msg = grids[k][1]
    shape, origin, res = decode_grid_meta([(d.label, d.size, d.stride) for d in msg.layout.dim])
    g = np.frombuffer(bytes(msg.data), dtype=np.uint8).reshape(shape)
    iz, iy, ix = np.nonzero(g == OCCUPIED)
    c = np.asarray(origin) + (np.column_stack([ix, iy, iz]) + 0.5) * res
    alt = c[:, 2] >= 0.3
    fals = alt & (dist_all(c) > 0.40)
    cort = ((c >= CURT[0]) & (c <= CURT[1])).all(1)
    hesco = alt & (dist_all(c, 'hesco_w') <= 0.20)
    out = {'t_graella_s': round(float(tg[k]), 2), 'ocupats_z_ge_0_3': int(alt.sum()),
           'falsos': int(fals.sum()), 'falsos_dins_cortina': int((fals & cort).sum()),
           'hesco_w_ocupats': int(hesco.sum())}
    # Mateix A* fora de línia que ab38.py (Fase 38a): des de (0, 0, 2) fins a l'objectiu, sobre aquesta graella
    for nom, kw in (('60ms', {}), ('lliure', dict(max_expansions=50000, time_budget_ms=3000))):
        pts, info = plan_path_3d(g, np.asarray(origin), res, np.array([0.0, 0, 2.0]), GOAL, **kw)
        if pts is None:
            out[f'astar38_{nom}'] = f'sense camí ({info["motiu"]})'
            continue
        dp = densify_path(pts, 0.1)
        out[f'astar38_{nom}'] = {'long_m': round(float(info['llargada']), 2),
                                 'dist_min_real_m': round(float(dist_all(dp).min()), 3),
                                 'dist_min_hesco_w_m': round(float(dist_all(dp, 'hesco_w').min()), 3),
                                 'm_dins_cortina': round(float(((dp >= CURT[0]) & (dp <= CURT[1])).all(1).sum() * 0.1), 1),
                                 'ms': round(float(info['ms']), 1)}
    tp = np.array([(t - t0) * 1e-9 for t, _ in plans]) if plans else np.array([])
    ok = np.nonzero(tp <= t_est + 0.5)[0]
    if len(ok):
        pm = plans[ok[-1]][1]
        pts = np.array([[p.pose.position.x, p.pose.position.y, p.pose.position.z] for p in pm.poses])
        if len(pts) >= 2:
            dens = [pts[0]]
            for a, b in zip(pts[:-1], pts[1:]):
                n = max(1, int(np.linalg.norm(b - a) / 0.1))
                dens += [a + (b - a) * i / n for i in range(1, n + 1)]
            dens = np.array(dens)
            out['pla_t_s'] = round(float(tp[ok[-1]]), 2)
            out['pla_punts'] = int(len(pts))
            out['pla_long_m'] = round(float(np.linalg.norm(np.diff(pts, axis=0), axis=1).sum()), 2)
            out['pla_dist_min_real_m'] = round(float(dist_all(dens).min()), 3)
            out['pla_dist_min_hesco_w_m'] = round(float(dist_all(dens, 'hesco_w').min()), 3)
            out['pla_z_max_m'] = round(float(pts[:, 2].max()), 2)
        else:
            out['pla'] = 'buit (sense camí)'
    return out


def main():
    bag_a, bag_b, t_est, sortida = sys.argv[1], sys.argv[2], float(sys.argv[3]), sys.argv[4]
    res = {'t_estrella_s': t_est, 'A_lidar_sol': analitza(bag_a, t_est), 'B_fusio': analitza(bag_b, t_est)}
    json.dump(res, open(sortida, 'w'), indent=2)
    print(json.dumps(res, indent=1))


if __name__ == '__main__':
    main()
