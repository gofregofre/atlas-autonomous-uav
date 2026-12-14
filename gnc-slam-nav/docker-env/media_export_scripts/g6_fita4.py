#!/usr/bin/env python3
"""G6 Fita 4: CSV de trajectòria, mapa final (PNG + YAML), balises i mètriques, des del rosbag NOU.

Entrada: la sortida de bag_a_dades.py (gt.csv, est.csv, px4.csv, status.csv, map_final.npz, plan_final.csv).
Estimació = EKF 2D del projecte (/ekf/pose, balises range-bearing), que és el que pinta RViz2 a la Fita 4.
L'EKF 2D no estima l'alçada: z_est_m = alçada de l'EKF2 de PX4 (vehicle_local_position, NED -> ENU),
amb el seu zero desplaçat al z real de terra abans d'armar (com fa el vigilant).

Ús: python3 g6_fita4.py <dir_dades> [--out ~/atlas_media_export] [--ws ~/drone_sim_ws]
"""
import argparse
import json
import math
import os

import numpy as np
import pandas as pd
import yaml
from matplotlib import image as mpimg

R_COLUMNA = 0.30
R_DRON = 0.386
MIN_ALT = 1.0
OBJECTIU = (8.5, 8.5)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('dades')
    ap.add_argument('--out', default=os.path.expanduser('~/atlas_media_export'))
    ap.add_argument('--ws', default=os.path.expanduser('~/drone_sim_ws'))
    ap.add_argument('--hz', type=float, default=20.0)
    a = ap.parse_args()
    d = a.dades
    gt = pd.read_csv(os.path.join(d, 'gt.csv'))
    est = pd.read_csv(os.path.join(d, 'est.csv'))
    px4 = pd.read_csv(os.path.join(d, 'px4.csv'))
    st = pd.read_csv(os.path.join(d, 'status.csv'))

    armat = st[st['arming_state'] == 2]['t_bag_s']
    t_arm, t_des = float(armat.iloc[0]), float(st[(st['t_bag_s'] > armat.iloc[0]) &
                                                    (st['arming_state'] == 1)]['t_bag_s'].iloc[0])
    t_ini = max(t_arm - 2.0, gt['t_bag_s'].iloc[0], est['t_bag_s'].iloc[0], px4['t_bag_s'].iloc[0])
    t_fi = min(t_des + 2.0, gt['t_bag_s'].iloc[-1], est['t_bag_s'].iloc[-1], px4['t_bag_s'].iloc[-1])
    t = np.arange(t_ini, t_fi, 1.0 / a.hz)

    terra = px4[px4['t_bag_s'] < t_arm].tail(20)
    gt_terra = gt[gt['t_bag_s'] < t_arm].tail(20)
    dz = float(gt_terra['z'].median() - terra['z_enu'].median())
    est_z_varia = float(est['z'].std()) > 0.05

    def it(df, col):
        return np.interp(t, df['t_bag_s'], df[col])

    out = pd.DataFrame({
        't_s': np.round(t - t_ini, 3),
        'x_gt_m': it(gt, 'x'), 'y_gt_m': it(gt, 'y'), 'z_gt_m': it(gt, 'z'),
        'x_est_m': it(est, 'x'), 'y_est_m': it(est, 'y'),
        'z_est_m': it(est, 'z') if est_z_varia else it(px4, 'z_enu') + dz,
        'armat': ((t >= t_arm) & (t < t_des)).astype(int),
    })
    os.makedirs(a.out, exist_ok=True)
    out.to_csv(os.path.join(a.out, 'G6_fita4_traj.csv'), index=False, float_format='%.3f')

    # --- mètriques (EKF contra la realitat a cada missatge de l'EKF, com l'ekf_monitor) ---
    g_t = gt['t_bag_s'].values
    idx = np.searchsorted(g_t, est['t_bag_s'].values, side='right') - 1
    ok = idx >= 0
    e, g = est[ok].reset_index(drop=True), gt.iloc[idx[ok]].reset_index(drop=True)
    ex, ey = e['x'] - g['x'], e['y'] - g['y']
    eth = np.arctan2(np.sin(e['yaw'] - g['yaw']), np.cos(e['yaw'] - g['yaw']))
    exy = np.hypot(ex, ey)
    nees = []
    for k in range(len(e)):
        S = np.array([[e.cxx[k], e.cxy[k], e.cxt[k]], [e.cxy[k], e.cyy[k], e.cyt[k]],
                      [e.cxt[k], e.cyt[k], e.ctt[k]]])
        v = np.array([ex[k], ey[k], eth[k]])
        nees.append(float(v @ np.linalg.solve(S, v)))
    nees = np.array(nees)
    arm_e = ((e['t_bag_s'] >= t_arm) & (e['t_bag_s'] < t_des)).values
    conv = (e['t_bag_s'] - e['t_bag_s'].iloc[0] > 1.0).values      # sense la 1a s (Sigma0 gran)

    bcfg = yaml.safe_load(open(os.path.join(a.ws, 'ros2_ws/src/drone_slam_nav/config/beacons.yaml')))
    bal = [(b['name'], float(b['x']), float(b['y'])) for b in bcfg['beacons']]
    ga = gt[(gt['t_bag_s'] >= t_arm) & (gt['t_bag_s'] < t_des)]
    en_vol = ga[ga['z'] >= MIN_ALT]
    dmin, on = math.inf, None
    for nom, bx, by in bal:
        dd = np.hypot(en_vol['x'] - bx, en_vol['y'] - by) - R_COLUMNA
        k = int(np.argmin(dd))
        if dd.iloc[k] < dmin:
            dmin, on = float(dd.iloc[k]), (nom, round(float(en_vol['x'].iloc[k]), 2),
                                            round(float(en_vol['y'].iloc[k]), 2), round(float(en_vol['z'].iloc[k]), 2))
    d_obj = np.hypot(ga['x'] - OBJECTIU[0], ga['y'] - OBJECTIU[1])
    met = {
        'font': 'rosbag media_export/bags/fita4_g4 (vol NOU, 2026-12-11), no el vol de la captura 04',
        'mostres_ekf_total': int(len(e)), 'mostres_ekf_armat': int(arm_e.sum()),
        'ekf_rms_xy_m_tot': round(float(np.sqrt(np.mean(exy[conv] ** 2))), 4),
        'ekf_rms_xy_m_armat': round(float(np.sqrt(np.mean(exy[arm_e] ** 2))), 4),
        'ekf_max_xy_m_armat': round(float(exy[arm_e].max()), 4),
        'ekf_rms_yaw_deg_armat': round(float(np.degrees(np.sqrt(np.mean(eth[arm_e] ** 2)))), 3),
        'nees_mitja_tot': round(float(nees[conv].mean()), 3),
        'nees_mitja_armat': round(float(nees[arm_e].mean()), 3),
        'nees_dins_95_pct_armat': round(float(100 * np.mean(nees[arm_e] < 7.815)), 1),
        'dist_min_superficie_columna_m': round(dmin, 3), 'dist_min_on': on,
        'marge_sobre_helix_m': round(dmin - R_DRON, 3),
        'objectiu_dist_final_m': round(float(d_obj.iloc[-1]), 3),
        'objectiu_dist_min_m': round(float(d_obj.min()), 3),
        'z_gt_max_m': round(float(ga['z'].max()), 3),
        'dist_2d_armat_m': round(float(np.hypot(np.diff(ga['x']), np.diff(ga['y'])).sum()), 2),
        'durada_armat_s': round(t_des - t_arm, 2),
        't_arm_s_csv': round(t_arm - t_ini, 3), 't_desarm_s_csv': round(t_des - t_ini, 3),
        'z_est_font': '/ekf/pose z' if est_z_varia else 'PX4 EKF2 (vehicle_local_position) + desplaçament de terra',
    }

    # --- mapa final (convenció map_saver: lliure 254, ocupat 0, desconegut 205) ---
    m = np.load(os.path.join(d, 'map_final.npz'))
    w, h, res = int(m['width']), int(m['height']), float(m['resolution'])
    data = m['data'].reshape(h, w).astype(int)
    img = np.full((h, w), 205, np.uint8)
    img[(data >= 0) & (data <= 19)] = 254
    img[data >= 65] = 0
    mpimg.imsave(os.path.join(a.out, 'G6_fita4_mapa.png'), np.flipud(img), cmap='gray', vmin=0, vmax=255)
    org = [float(x) for x in m['origin']]
    yaml.safe_dump({'image': 'G6_fita4_mapa.png', 'mode': 'trinary', 'resolution': res,
                    'origin': [org[0], org[1], org[2]], 'negate': 0,
                    'occupied_thresh': 0.65, 'free_thresh': 0.196,
                    'frame': str(m['frame']), 'amplada_cel': w, 'alcada_cel': h,
                    'nota': 'ultim /map del rosbag; valors OccupancyGrid: lliure <= 19, ocupat >= 65'},
                   open(os.path.join(a.out, 'G6_fita4_mapa.yaml'), 'w'), sort_keys=False, allow_unicode=True)
    met['mapa'] = {'cel_lliures': int(((data >= 0) & (data <= 19)).sum()), 'cel_ocupades': int((data >= 65).sum()),
                   'cel_desconegudes': int((data < 0).sum()), 'resolucio_m': res, 'mida': [w, h]}
    pd.DataFrame([{'id': n, 'x': x, 'y': y} for n, x, y in bal] +
                 [{'id': 'objectiu', 'x': OBJECTIU[0], 'y': OBJECTIU[1]}]).to_csv(
        os.path.join(a.out, 'G6_fita4_balises.csv'), index=False)

    p = os.path.join(a.out, 'metriques_g6.json')
    tot = json.load(open(p)) if os.path.exists(p) else {}
    tot['fita4'] = met
    json.dump(tot, open(p, 'w'), indent=2, ensure_ascii=False)
    print(json.dumps(met, indent=1, ensure_ascii=False))


if __name__ == '__main__':
    main()
