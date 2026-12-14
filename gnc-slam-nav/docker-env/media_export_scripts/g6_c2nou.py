#!/usr/bin/env python3
"""Mètriques i CSV extra del vol `c2m` NOU (2026-12-11), el que es veu a G2 (rosbag c2_g2).

Mateix càlcul que g6_dades.py (vigilant a 20 Hz, mostres armat). Afegeix 'c2_nou' a metriques_g6.json i
escriu G6_5c_c2m_nou_traj.csv (extra: el G6_5c_c2_traj.csv oficial és el vol de la captura 07).
Ús: python3 g6_c2nou.py [--ws ~/drone_sim_ws] [--out ~/atlas_media_export] [--vol c2m]
"""
import argparse
import json
import os

import g6_dades as G


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--ws', default=os.path.expanduser('~/drone_sim_ws'))
    ap.add_argument('--out', default=os.path.expanduser('~/atlas_media_export'))
    ap.add_argument('--vol', default='c2m')
    a = ap.parse_args()
    d = os.path.join(a.ws, 'media_export/vols', a.vol)
    obs, boxes = G.obstacles_world(a.ws)
    v, tr, temps = G.traj_from_vig(os.path.join(d, f'vig_{a.vol}.csv'))
    tr.to_csv(os.path.join(a.out, f'G6_5c_{a.vol}_nou_traj.csv'), index=False, float_format='%.3f')
    m = G.metriques_traj(v, obs, boxes)
    m.update(G.ev_rebuig(os.path.join(d, f'ev_{a.vol}.csv')))
    m.update(temps)
    m['font'] = f'media_export/vols/{a.vol}/vig_{a.vol}.csv (vol NOU 2026-12-11, rosbag c2_g2)'
    p = os.path.join(a.out, 'metriques_g6.json')
    tot = json.load(open(p))
    tot['c2_nou'] = m
    json.dump(tot, open(p, 'w'), indent=2, ensure_ascii=False)
    print(json.dumps(m, indent=1, ensure_ascii=False))


if __name__ == '__main__':
    main()
