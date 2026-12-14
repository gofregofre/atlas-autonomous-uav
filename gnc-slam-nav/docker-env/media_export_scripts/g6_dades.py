#!/usr/bin/env python3
"""G6: exporta trajectories i dades FDIR REALS dels logs dels vols ja fets i recalcula les metriques.

NO toca cap fitxer del repo ni dels vols: nomes llegeix i escriu a ~/atlas_media_export/.

Fonts (vols reals, CSV escrits pels jutges en vol):
  5a  Ruta E, vol `v2c` ......... vols_fita5/vig_v2c.csv (+ ev_v2c.csv)        [vigilant, 20 Hz]
  5c  vol `c2` de la captura 07 . teaser_atlas/logs_5c/vig_c2.csv (+ ev_c2.csv) [vigilant, 20 Hz]
  5b  4 atacs ................... vols_fita5/fdir_atac_<atac>.csv + launch_atac_<atac>.log [fdir_monitor, 20 Hz]

Marc: el vigilant ja escriu en ENU del mon (map); la posicio de PX4 hi surt sumant-hi el desplacament
realitat-PX4 fixat a terra amb el dron desarmat (vigilant.py), igual que fa ell per calcular l'error.

Us:  python3 g6_dades.py [--ws ~/drone_sim_ws] [--out ~/atlas_media_export]
Escriu els CSV, G6_5b_*_events.json i metriques_g6.json (el llegeix fer_metriques.py).
"""
import argparse
import json
import math
import os
import re
import sys

import numpy as np
import pandas as pd

MIN_ALT_EN_VOL = 1.0    # m: com nav_monitor (min_altitude per defecte): per sota no compta la distancia

ATACS = {  # nom de sortida -> nom del vol (vols_fita5/*_atac_<vol>.*)
    'jamming': 'jamming_v2',
    'salt10': 'step',
    'subporta': 'step35',
    'rana': 'rana_bullida',
}


def obstacles_world(ws):
    """Caixes reals de la zona de combat, amb el codi del paquet (nomes lectura, sense ROS)."""
    sys.path.insert(0, os.path.join(ws, 'ros2_ws/src/drone_slam_nav'))
    from drone_slam_nav import obstacles as obs  # noqa: E402
    cfg = obs.load_obstacles(os.path.join(ws, 'ros2_ws/src/drone_slam_nav/config/obstacles.yaml'))
    return obs, obs.all_world_boxes(cfg)


def traj_from_vig(path, marge_s=2.0):
    """Trajectoria real i estimada (ENU) del csv del vigilant, retallada a [armat - 2 s, desarmat + 2 s]."""
    v = pd.read_csv(path)
    arm = v.index[v['armat'] == 1]
    t_arm, t_desarm = v.loc[arm[0], 't'], v.loc[arm[-1], 't']
    w = v[(v['t'] >= t_arm - marge_s) & (v['t'] <= t_desarm + marge_s)].copy()
    t0 = w['t'].iloc[0]
    out = pd.DataFrame({
        't_s': (w['t'] - t0).round(3),
        'x_gt_m': w['gt_x'], 'y_gt_m': w['gt_y'], 'z_gt_m': w['gt_z'],
        'x_est_m': w['px4_x'], 'y_est_m': w['px4_y'], 'z_est_m': w['px4_z'],
        'armat': w['armat'].astype(int),
    })
    return v, out.reset_index(drop=True), dict(t_arm_s=float(t_arm - t0), t_desarm_s=float(t_desarm - t0),
                                                t0_vigilant_s=float(t0))


def metriques_traj(v, obs=None, boxes=None):
    """Metriques recalculades amb les mostres ARMAT (el que fa el vigilant)."""
    a = v[v['armat'] == 1]
    exy = np.hypot(a['px4_x'] - a['gt_x'], a['px4_y'] - a['gt_y'])
    ez = (a['px4_z'] - a['gt_z']).abs()
    z_terra = float(v[v['armat'] == 0]['gt_z'].iloc[:20].median())   # z real a terra abans d'armar
    m = {
        'mostres_armat': int(len(a)),
        'durada_armat_s': round(float(a['t'].iloc[-1] - a['t'].iloc[0]), 2),
        'rms_xy_m': round(float(np.sqrt(np.mean(exy ** 2))), 4),
        'max_xy_m': round(float(exy.max()), 4),
        'rms_xy_col_err_m': round(float(np.sqrt(np.mean(a['err'] ** 2))), 4),
        'max_err_z_m': round(float(ez.max()), 4),
        'z_gt_max_enu_m': round(float(a['gt_z'].max()), 3),
        'z_terra_armat_enu_m': round(z_terra, 3),
        'alcada_max_sobre_armat_m': round(float(a['gt_z'].max() - z_terra), 3),
        'dist_2d_armat_m': round(float(np.hypot(np.diff(a['gt_x']), np.diff(a['gt_y'])).sum()), 2),
        'final_gt_xy': [round(float(a['gt_x'].iloc[-1]), 3), round(float(a['gt_y'].iloc[-1]), 3)],
    }
    if boxes:
        best = (math.inf, None, None)
        for x, y, z in zip(a['gt_x'], a['gt_y'], a['gt_z']):
            if z < MIN_ALT_EN_VOL:
                continue
            d = obs.surface_distances(x, y, z, obstacles=boxes)
            nom = min(d, key=d.get)
            if d[nom] < best[0]:
                best = (d[nom], nom, (round(x, 2), round(y, 2), round(z, 2)))
        m['dist_min_superficie_m'] = round(best[0], 3)
        m['dist_min_obstacle'] = best[1]
        m['dist_min_on'] = best[2]
    return m


def ev_rebuig(path):
    """Mostres de visio del csv de l'ev_monitor i quantes superen test ratio 1,0 (rebutjades per l'EKF2)."""
    e = pd.read_csv(path)
    r = e[['ratio_n', 'ratio_e']].max(axis=1)
    fus = e['cs_ev_pos'].astype(str) == 'True'
    return {'mostres_ev_total': int(len(e)), 'mostres_ev_amb_cs_ev_pos': int(fus.sum()),
            'rebutjades_ratio_gt_1': int((r > 1.0).sum()), 'ratio_max': round(float(r.max()), 3)}


def veredicte_fdir(log):
    """Linies VEREDICTE del fdir_monitor i instants del fdir_node (rellotge de paret) del launch log."""
    txt = open(log, encoding='utf-8', errors='replace').read()
    d = {}
    m = re.search(r'ATAC al GPS: (\w+) \(inici t = ([\d.]+) s del jutge\)', txt)
    d['tipus'], d['t_atac_jutge_s'] = m.group(1), float(m.group(2))
    m = re.search(r'detecció: SOSPITA ([+-]\d+) ms, ALARMA_GPS ([+-]\d+) ms \(motiu (\w+)\)', txt)
    d['sospita_ms'], d['alarma_ms'], d['motiu'] = int(m.group(1)), int(m.group(2)), m.group(3)
    m = re.search(r'porta EV \+(\d+) ms, cs_gnss_pos False \+(\d+) ms, cs_ev_pos True \+(\d+) ms.*?'
                  r'atac -> EKF2 en visió: \+(\d+) ms', txt)
    d['porta_des_alarma_ms'], d['gnss_off_des_alarma_ms'] = int(m.group(1)), int(m.group(2))
    d['cs_ev_pos_des_alarma_ms'], d['atac_a_ekf2_visio_ms'] = int(m.group(3)), int(m.group(4))
    m = re.search(r'error PX4-realitat: màx ([\d.]+) m, RMS ([\d.]+) m \((\d+) mostres\)', txt)
    d['err_max_m'], d['err_rms_m'], d['err_mostres'] = float(m.group(1)), float(m.group(2)), int(m.group(3))
    # rellotge de paret del fdir_node (ns de ROS): alarma, ACK de la 43006 i porta oberta
    pat = r'\[fdir_node\]: SOSPITA -> ALARMA_GPS|\[fdir_node\]: NOMINAL -> ALARMA_GPS'
    w = {}
    for nom, rx in [('alarma', r'\[(\d+\.\d+)\] \[fdir_node\]: \w+ -> ALARMA_GPS'),
                    ('ack_43006', r'\[(\d+\.\d+)\] \[fdir_node\]: ACK ACCEPTED de l\'ordre 43006'),
                    ('porta_oberta', r'\[(\d+\.\d+)\] \[ev_publisher\]: porta EV OBERTA'),
                    ('isolat', r'\[(\d+\.\d+)\] \[fdir_node\]: ALARMA_GPS -> ISOLAT'),
                    ('recuperat', r'\[(\d+\.\d+)\] \[fdir_node\]: ISOLAT -> RECUPERAT_SENSE_GPS')]:
        m = re.search(rx, txt)
        w[nom] = float(m.group(1)) if m else None
    del pat
    d['paret'] = w
    m = re.search(r'ACK ACCEPTED de l\'ordre 43006 als (\d+) ms de l\'alarma \((\d+) ordres enviades\)', txt)
    d['ack_ms_segons_fdir_node'], d['ordres_43006'] = int(m.group(1)), int(m.group(2))
    return d


def fdir_export(csv, log, nom, out):
    f = pd.read_csv(csv)
    k = f[f['fdir'].notna() & f['err_xy'].notna() & f['nis'].notna()].copy()
    o = pd.DataFrame({'t_s': k['t'].round(3), 'estat_fdir': k['fdir'], 'nis': k['nis'], 'err_m': k['err_xy']})
    o.to_csv(os.path.join(out, f'G6_5b_{nom}_fdir.csv'), index=False)

    vd = veredicte_fdir(log)
    ta = vd['t_atac_jutge_s']
    t_al = ta + vd['alarma_ms'] / 1000
    w = vd['paret']
    # Rellotge de paret -> rellotge del jutge: l'alarma del fdir_node = l'alarma que dateja el jutge.
    def a_jutge(x):
        return None if (x is None or w['alarma'] is None) else round(t_al + (x - w['alarma']), 3)

    # Comprovacio independent amb el CSV (mostres a 20 Hz: resolucio ~50 ms)
    post = f[f['t'] >= ta - 0.5]
    alarm_csv = post[post['fdir'].isin(['ALARMA_GPS', 'ISOLAT', 'RECUPERAT_SENSE_GPS'])]['t']
    ev_csv = post[post['cs_ev_pos'].astype(str) == 'True']['t']
    a = f[f['armat'] == 1]
    ev = {
        'vol': os.path.basename(csv), 'atac': vd['tipus'], 'motiu_alarma': vd['motiu'],
        'rellotge': 't_s del CSV G6_5b_*_fdir.csv (segons des que arrenca el jutge fdir_monitor)',
        'esdeveniments_s': {
            'inici_atac': round(ta, 3),
            'sospita': round(ta + vd['sospita_ms'] / 1000, 3),
            'alarma_gps': round(t_al, 3),
            'ordre_43006_enviada': a_jutge(w['alarma']),
            'ack_43006': a_jutge(w['ack_43006']),
            'obertura_fdir_ev_gate': a_jutge(w['porta_oberta']),
            'isolat': a_jutge(w['isolat']),
            'recuperat_sense_gps': a_jutge(w['recuperat']),
            'cs_ev_pos_true_dds': round(t_al + vd['cs_ev_pos_des_alarma_ms'] / 1000, 3),
            'ekf2_en_lidar_ulog': round(ta + vd['atac_a_ekf2_visio_ms'] / 1000, 3),
        },
        'retards_ms': {
            'alarma_des_atac': vd['alarma_ms'], 'sospita_des_atac': vd['sospita_ms'],
            'ack_des_alarma_fdir_node': vd['ack_ms_segons_fdir_node'],
            'porta_des_alarma': vd['porta_des_alarma_ms'],
            'gnss_off_des_alarma': vd['gnss_off_des_alarma_ms'],
            'cs_ev_pos_des_alarma_dds_5Hz': vd['cs_ev_pos_des_alarma_ms'],
            'atac_a_ekf2_visio_ulog': vd['atac_a_ekf2_visio_ms'],
        },
        'fonts': {
            'inici_atac, sospita, alarma_gps, retards': 'línies VEREDICTE FDIR del fdir_monitor (launch log)',
            'ordre_43006_enviada, ack_43006, obertura_fdir_ev_gate, isolat, recuperat':
                'rellotge de paret del fdir_node/ev_publisher (launch log), alineat amb l\'alarma',
            'ekf2_en_lidar_ulog': 'veredicte del jutge (atac -> EKF2 en visió, mesurat amb l\'ulog)',
            'nota': 'l\'ordre 43006 s\'envia en el mateix callback que l\'alarma (fdir_node)',
        },
        'comprovacio_csv_20Hz': {
            'primera_mostra_alarma_o_posterior_s': round(float(alarm_csv.iloc[0]), 3) if len(alarm_csv) else None,
            'primera_mostra_cs_ev_pos_true_s': round(float(ev_csv.iloc[0]), 3) if len(ev_csv) else None,
        },
    }
    json.dump(ev, open(os.path.join(out, f'G6_5b_{nom}_events.json'), 'w'), indent=2, ensure_ascii=False)

    err = a['err_xy'].dropna()
    met = {
        'mostres_armat': int(len(err)),
        'rms_xy_m': round(float(np.sqrt(np.mean(err ** 2))), 4),
        'max_xy_m': round(float(err.max()), 4),
        'max_xy_des_atac_m': round(float(a[a['t'] >= ta]['err_xy'].max()), 4),
        'z_gt_max_m_amunt': round(float((-a['gt_z']).max()), 3) if a['gt_z'].mean() < 0 else
        round(float(a['gt_z'].max()), 3),
        'alarma_ms_jutge': vd['alarma_ms'],
        'alarma_ms_csv20Hz': (round((float(alarm_csv.iloc[0]) - ta) * 1000) if len(alarm_csv) else None),
        'atac_a_ekf2_visio_ms_ulog': vd['atac_a_ekf2_visio_ms'],
        'veredicte_jutge': {'err_max_m': vd['err_max_m'], 'err_rms_m': vd['err_rms_m'],
                            'mostres': vd['err_mostres']},
        'estats_vistos': sorted(set(k['fdir'])),
    }
    return met


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--ws', default=os.path.expanduser('~/drone_sim_ws'))
    ap.add_argument('--out', default=os.path.expanduser('~/atlas_media_export'))
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    obs, boxes = obstacles_world(a.ws)
    res = {}

    for nom, vig, evc, font in [
        ('5a_rutaE', 'vols_fita5/vig_v2c.csv', 'vols_fita5/ev_v2c.csv', 'vol v2c (Ruta E, 0 % GPS)'),
        ('5c_c2', 'teaser_atlas/logs_5c/vig_c2.csv', 'teaser_atlas/logs_5c/ev_c2.csv', 'vol c2 de la captura 07'),
    ]:
        v, tr, temps = traj_from_vig(os.path.join(a.ws, vig))
        tr.to_csv(os.path.join(a.out, f'G6_{nom}_traj.csv'), index=False, float_format='%.3f')
        m = metriques_traj(v, obs, boxes)
        m.update(ev_rebuig(os.path.join(a.ws, evc)))
        m.update(temps)
        m['font'] = f'{vig} ({font})'
        res[nom] = m

    res['5b'] = {}
    for nom, vol in ATACS.items():
        res['5b'][nom] = fdir_export(os.path.join(a.ws, f'vols_fita5/fdir_atac_{vol}.csv'),
                                     os.path.join(a.ws, f'vols_fita5/launch_atac_{vol}.log'), nom, a.out)
        res['5b'][nom]['font'] = f'vols_fita5/fdir_atac_{vol}.csv + launch_atac_{vol}.log'
    json.dump(res, open(os.path.join(a.out, 'metriques_g6.json'), 'w'), indent=2, ensure_ascii=False)
    print(json.dumps(res, indent=1, ensure_ascii=False))


if __name__ == '__main__':
    main()
