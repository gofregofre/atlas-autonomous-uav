#!/usr/bin/env python3
"""Afegeix a ~/atlas_media_export/metriques_g6.json:
  - 'g3': resultat de g3_analisi.py (bags/g3_resultat.json) + resum del vol d1m (vols/d1m/script_d1m.log);
  - 'g1_c2g1': resum del vol de G1 (vols/c2g1/script_c2g1.log).
Les xifres dels vols són les línies RESUM/Vigilant que escriuen els jutges (sense recalcular).
"""
import json
import os
import re

ME = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.expanduser('~/atlas_media_export/metriques_g6.json')


def resum_vol(log):
    t = open(log, errors='replace').read()
    f = lambda pat: float(re.search(pat, t).group(1))  # noqa: E731
    return {
        'vigilant_rms_xy_m': f(r'Vigilant: estat final.*?RMS ([\d.]+) m'),
        'vigilant_max_xy_m': f(r'Vigilant: estat final.*?màx ([\d.]+) m'),
        'dist_min_superficie_m': f(r'MÍNIM a superfície: ([\d.]+) m'),
        'dist_min_obstacle': re.search(r'MÍNIM a superfície: [\d.]+ m \((\w+),', t).group(1),
        'objectiu_min_m': f(r'objectiu: mínim ([\d.]+) m'),
        'z_max_m': f(r'z \[[\d.]+, ([\d.]+)\] m'),
        'ev_mesures': int(f(r'RESUM TOTAL: (\d+) mesures')),
        'ev_interval_max_ms': f(r'interval màx (\d+) ms'),
        'ev_ratio_gt_1': int(f(r'ratio posició p95 [\d.]+ màx [\d.]+ \(>1: (\d+)\)')),
        'encallat': 'ENCALLAMENT' in t,
        'font': os.path.relpath(log, os.path.dirname(ME)),
    }


M = json.load(open(OUT))
g3 = json.load(open(os.path.join(ME, 'bags', 'g3_resultat.json')))
g3['vol_d1m'] = resum_vol(os.path.join(ME, 'vols', 'd1m', 'script_d1m.log'))
g3['t_estrella_bag_entrada_s'] = 62.0
g3['nota_temps'] = ('t* = 62,0 s des del primer /ground_truth/pose del bag d1_g3 (16,5 s després d\'armar; dron a '
                    '(-1,12; -1,19; 1,60), a 4,6 m a l\'est de la cortina, volant-hi). Les graelles analitzades són '
                    'les últimes publicades després d\'aturar el play a t* (t_graella ~64 s al bag de sortida).')
M['g3'] = g3
t72 = os.path.join(ME, 'bags', 'g3_resultat_t72.json')
if os.path.exists(t72):   # 2n instant (sessió 2): hesco_w ja confirmat darrere el fum
    g = json.load(open(t72))
    g['t_estrella_bag_entrada_s'] = 72.0
    g['nota_temps'] = ('t* = 72,0 s des del primer /ground_truth/pose del bag d1_g3; mateixa càmera i mateix mètode que '
                       'a 62 s; graelles analitzades a ~74 s del bag de sortida (g3_A_t72_out, g3_B_t72_out).')
    M['g3_t72'] = g
M['g1_c2g1'] = resum_vol(os.path.join(ME, 'vols', 'c2g1', 'script_c2g1.log'))
c2n = os.path.join(ME, 'vols', 'c2n', 'script_c2n.log')
if os.path.exists(c2n):   # vol c2n (sessió 2): repetició de c2 sense captura per regravar G2; també ENCALLAT
    M['c2n'] = resum_vol(c2n)
json.dump(M, open(OUT, 'w'), indent=1, ensure_ascii=False)
print(json.dumps({'g3': g3, 'g3_t72': M.get('g3_t72'), 'g1_c2g1': M['g1_c2g1']}, indent=1, ensure_ascii=False))
