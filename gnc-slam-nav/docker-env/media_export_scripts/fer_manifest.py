#!/usr/bin/env python3
"""Escriu ~/atlas_media_export/manifest.json: [{fitxer, presa, origen, durada_s, resolucio, fps, factor_replay, sha256}].
Tornar-lo a executar SEMPRE que canviï qualsevol fitxer de sortida (els sha256 canvien).
Ús: ~/miniconda3/envs/atlas_media/bin/python fer_manifest.py
"""
import glob
import hashlib
import json
import os
import subprocess

import pandas as pd
from PIL import Image

E = os.path.expanduser('~/atlas_media_export')
os.chdir(E)
FP = os.path.expanduser('~/miniconda3/envs/atlas_media/bin/ffprobe')


def sha(f):
    return hashlib.sha256(open(f, 'rb').read()).hexdigest()


# prefix del fitxer -> (presa, origen, factor_replay). L'ordre importa: el primer prefix que encaixa guanya.
ORIG = {
    'G1': ('G1', 'vol NOU c2g1 (2026-12-11), captura en directe de Gazebo; tall 70,0-84,0 s; bag de trajectòria media_export/bags/c2_g1', 1.0),
    'G2': ('G2', 'rosbag media_export/bags/c2_g2 (vol NOU c2m, 2026-12-11)', 3.0),
    'G3_fum_A_lidar_sol_t72': ('G3', 'rosbag media_export/bags/d1_g3 (vol NOU d1m) -> nodes reals 5d fora de línia, use_radar=false; t*=72,0 s (2n instant)', 1.0),
    'G3_fum_B_fusio_t72': ('G3', 'rosbag media_export/bags/d1_g3 (vol NOU d1m) -> nodes reals 5d fora de línia, use_radar=true; t*=72,0 s (2n instant)', 1.0),
    'G3_fum_A': ('G3', 'rosbag media_export/bags/d1_g3 (vol NOU d1m) -> nodes reals 5d fora de línia, use_radar=false; t*=62,0 s', 1.0),
    'G3_fum_B': ('G3', 'rosbag media_export/bags/d1_g3 (vol NOU d1m) -> nodes reals 5d fora de línia, use_radar=true; t*=62,0 s', 1.0),
    'G4': ('G4', 'rosbag media_export/bags/fita4_g4 (vol NOU Fita 4, 2026-12-11)', 3.0),
    'G6_5a': ('G6', 'vols_fita5/vig_v2c.csv + ev_v2c.csv (vol v2c)', None),
    'G6_5b': ('G6', 'logs del jutge fdir_monitor dels vols d\'atac reals (jamming_v2, step, step35, rana_bullida)', None),
    'G6_5c_c2_': ('G6', 'teaser_atlas/logs_5c/vig_c2.csv + ev_c2.csv (vol c2 de la captura 07)', None),
    'G6_5c_c2m': ('G6', 'media_export/vols/c2m/vig_c2m.csv (vol NOU c2m, el de G2)', None),
    'G6_fita4': ('G6', 'rosbag media_export/bags/fita4_g4 (vol NOU Fita 4)', None),
    'metriques': ('METRIQUES', 'recalculat pels scripts de media_export/', None),
    'g5_info': ('G5', 'g5_prototip.py (llavor 7)', None),
    'METRIQUES': ('METRIQUES', 'fer_metriques.py', None),
    'README': ('README', 'escrit a mà', None),
}


def orig(f):
    for k, v in ORIG.items():
        if f.startswith(k):
            return v
    return ('?', '?', None)


M = []
for f in sorted(glob.glob('*')):
    if os.path.isdir(f) or f == 'manifest.json':
        continue
    presa, origen, fr = orig(f)
    e = {'fitxer': f, 'presa': presa, 'origen': origen, 'durada_s': None, 'resolucio': None, 'fps': None,
         'factor_replay': fr, 'sha256': sha(f)}
    if f.endswith('.mp4'):
        o = subprocess.run([FP, '-v', 'error', '-select_streams', 'v:0', '-show_entries', 'stream=width,height,r_frame_rate',
                            '-show_entries', 'format=duration', '-of', 'json', f], capture_output=True, text=True).stdout
        j = json.loads(o)
        s = j['streams'][0]
        num, den = s['r_frame_rate'].split('/')
        e.update(durada_s=round(float(j['format']['duration']), 3), resolucio=f"{s['width']}x{s['height']}",
                 fps=int(num) / int(den))
    elif f.endswith('.png'):
        e['resolucio'] = '%dx%d' % Image.open(f).size
    elif f.endswith('.csv'):
        d = pd.read_csv(f)
        if 't_s' in d:
            e['durada_s'] = round(float(d.t_s.iloc[-1] - d.t_s.iloc[0]), 2)
            e['fps'] = 20.0
    M.append(e)

pngs = sorted(glob.glob('G5_matplotlib_prototip/*.png'))
h = hashlib.sha256(''.join(sha(p) for p in pngs).encode()).hexdigest()
M.append({'fitxer': 'G5_matplotlib_prototip/0000.png…0449.png', 'presa': 'G5',
          'origen': 'g5_prototip.py (prototip corregit, llavor 7), 450 PNG',
          'durada_s': len(pngs) / 30, 'resolucio': '%dx%d' % Image.open(pngs[0]).size, 'fps': 30,
          'factor_replay': None, 'sha256': h,
          'nota_sha256': 'sha256 de la concatenació (en ordre) dels sha256 hex de cada PNG'})
json.dump(M, open('manifest.json', 'w'), indent=1, ensure_ascii=False)
for e in M:
    print(e['fitxer'], e['presa'], e['durada_s'], e['resolucio'], e['fps'], e['factor_replay'], e['sha256'][:12])
