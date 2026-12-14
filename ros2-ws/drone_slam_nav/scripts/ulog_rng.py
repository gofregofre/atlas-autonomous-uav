"""Sensor de distància 1D (rangefinder) i alçada de l'EKF2 en un ulog (Fita 5c, Fase 32).

Per a cada tram armat: una línia per segon (alçada real, alçada de PX4, error, làser, dist_bottom i
flags cs_rng_hgt / cs_rng_terrain / cs_gnd_effect / cs_baro_hgt / cs_rng_fault) i un RESUM amb els
criteris 7 i 8 de docs/PLA_FITA_5C.md §4 (error d'alçada, gnd_effect per sobre de 0,6 m del terra
local mesurat pel làser (DIARI §51), salts de z,
fusions i rebuigs del làser).

Ús (dins del contenidor, amb la pila de ROS 2 ATURADA; ulogs a
/workspace/PX4-Autopilot/build/px4_sitl_default/rootfs/log/<data>/):
  PYTHONPATH=/workspace/ros2_ws/src/drone_slam_nav/scripts/pylib python3 ulog_rng.py <fitxer.ulg> [PAS_S]
PAS_S = segons entre línies (per defecte 1; 0 = només el resum).
Alçades "respecte de l'armat": 0 = on era el dron en armar (real de Gazebo i de PX4 per separat).
"""
import sys
import numpy as np
from pyulog import ULog

TOPICS = ['vehicle_status', 'estimator_status_flags', 'distance_sensor', 'vehicle_local_position',
          'vehicle_local_position_groundtruth', 'estimator_aid_src_rng_hgt']
FLAGS = ['cs_rng_hgt', 'cs_rng_terrain', 'cs_gnd_effect', 'cs_baro_hgt', 'cs_rng_fault']

u = ULog(sys.argv[1], TOPICS)
pas = float(sys.argv[2]) if len(sys.argv) > 2 else 1.0
d = {x.name: x.data for x in u.data_list if x.multi_id == 0}
for nom in TOPICS[:-1]:
    if nom not in d:
        sys.exit(f'ERROR: el ulog no té {nom} (és un vol amb el model x500_lidar3d_rng?)')


def at(top, key, tt):
    """Valor del camp `key` del tòpic `top` a l'instant tt (interpolació lineal)."""
    return np.interp(tt, top['timestamp'].astype(np.int64), top[key].astype(float))


vs, f, ds = d['vehicle_status'], d['estimator_status_flags'], d['distance_sensor']
lp, gt = d['vehicle_local_position'], d['vehicle_local_position_groundtruth']
t = vs['timestamp'].astype(np.int64)
arm = np.concatenate([[0], (vs['arming_state'] == 2).astype(int), [0]])
t2 = np.concatenate([[t[0]], t, [t[-1]]])
for a, b in zip(t2[1:][np.diff(arm) == 1], t2[1:][np.diff(arm) == -1]):
    gz0, pz0 = at(gt, 'z', a), at(lp, 'z', a)
    print(f'TRAM armat {(a - t[0]) / 1e6:.1f}..{(b - t[0]) / 1e6:.1f} s ({(b - a) / 1e6:.1f} s) | '
          f'orientació del làser: {sorted(set(ds["orientation"].tolist()))} (25 = cap avall)')
    if pas > 0:
        print('  t(s)  real   px4   error  làser dist_b vàlid | rng_hgt rng_terr gnd_eff baro_hgt rng_fault')
        for tt in np.arange(a - 2e6, b + 2e6, pas * 1e6):
            real, px = -(at(gt, 'z', tt) - gz0), -(at(lp, 'z', tt) - pz0)
            fl = '        '.join(str(int(round(at(f, k, tt)))) for k in FLAGS)
            print(f'  {(tt - a) / 1e6:5.1f} {real:5.2f} {px:5.2f} {px - real:+6.2f} {at(ds, "current_distance", tt):6.2f}'
                  f' {at(lp, "dist_bottom", tt):6.2f}   {int(round(at(lp, "dist_bottom_valid", tt)))}   |    {fl}')
    # Resum amb mostres de vehicle_local_position (50 Hz) dins del tram armat
    w = (lp['timestamp'] >= a) & (lp['timestamp'] <= b)
    tl = lp['timestamp'][w].astype(np.int64)
    real = -(np.interp(tl, gt['timestamp'], gt['z']) - gz0)
    err = -(lp['z'][w] - pz0) - real
    salt = np.abs(np.diff(lp['z'][w]))
    wf = (f['timestamp'] >= a) & (f['timestamp'] <= b)
    real_f = -(np.interp(f['timestamp'][wf], gt['timestamp'], gt['z']) - gz0)
    alt = real_f > 0.6
    # Alçada sobre la superfície LOCAL (DIARI §51): làser − la seva lectura a terra abans d'armar. El
    # terreny de baylands no és pla (+0,4 m on aterra c2) i a sobre d'un obstacle el terra "puja".
    ok = np.isfinite(ds['current_distance'])        # el làser pot donar NaN/inf fora de rang
    ds_t, ds_d = ds['timestamp'][ok], ds['current_distance'][ok]
    w0 = (ds_t >= a - 2e6) & (ds_t < a)
    l0 = float(np.median(ds_d[w0])) if w0.any() else float(ds_d[0])
    h_loc = np.interp(f['timestamp'][wf], ds_t, ds_d) - l0
    alt_loc = h_loc > 0.6
    print(f'  RESUM alçada PX4 − realitat: de {err.min():+.2f} a {err.max():+.2f} m, |màx| {np.abs(err).max():.2f} m, '
          f'RMS {np.sqrt(np.mean(err ** 2)):.2f} m | alçada real màx {real.max():.2f} m')
    print(f'  RESUM flags: rng_terrain True {100 * f["cs_rng_terrain"][wf].mean():.0f} % del tram | '
          f'gnd_effect True amb > 0,6 m sobre el terra LOCAL (làser − {l0:.2f}): '
          f'{int(f["cs_gnd_effect"][wf][alt_loc].sum())}/{int(alt_loc.sum())} mostres '
          f'(sobre el terra d\'enlairament: {int(f["cs_gnd_effect"][wf][alt].sum())}/{int(alt.sum())}) | '
          f'rng_fault: {int(f["cs_rng_fault"][wf].sum())} | dist_bottom_valid False: {int((lp["dist_bottom_valid"][w] == 0).sum())}')
    print(f'  RESUM salts de z (mostres consecutives): màx {salt.max():.3f} m, > 0,3 m: {int((salt > 0.3).sum())}')
    r = d.get('estimator_aid_src_rng_hgt')
    if r is not None:
        wr = (r['timestamp'] >= a) & (r['timestamp'] <= b)
        print(f'  RESUM làser a l\'EKF2: {int(wr.sum())} mostres, fusionades {int(r["fused"][wr].sum())}, '
              f'rebutjades {int(r["innovation_rejected"][wr].sum())}, innovació |màx| {np.abs(r["innovation"][wr]).max():.3f} m')
