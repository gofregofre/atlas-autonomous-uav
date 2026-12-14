"""Veredicte de PX4 per CADA tram armat d'un ulog: forats de visió (arribada), fusions de l'EKF2, forats de
setpoints fins al LAND, silencis de QGC, failsafes i error d'alçada (Fita 5a, Fase 27).

Ús (dins del contenidor, amb la pila de ROS 2 ATURADA; els ulogs són a
/workspace/PX4-Autopilot/build/px4_sitl_default/rootfs/log/<data>/, un de nou per cada armat):
  PYTHONPATH=/workspace/ros2_ws/src/drone_slam_nav/scripts/pylib python3 ulog_seg.py <fitxer.ulg> [...]
pylib/ = pyulog 1.4.0 (no és al repo: `pip install --target scripts/pylib --no-deps pyulog==1.4.0`).
"""
import sys, numpy as np
from pyulog import ULog
u = ULog(sys.argv[1], ['vehicle_visual_odometry', 'vehicle_status', 'failsafe_flags', 'estimator_aid_src_ev_pos', 'estimator_aid_src_ev_yaw',
                       'manual_control_setpoint', 'offboard_control_mode', 'vehicle_local_position', 'vehicle_local_position_groundtruth'])
d = {x.name: x.data for x in u.data_list if x.multi_id == 0}
vs = d['vehicle_status']; t = vs['timestamp'].astype(np.int64); arm = (vs['arming_state'] == 2).astype(int)
arm2 = np.concatenate([[0], arm, [0]]); t2 = np.concatenate([[t[0]], t, [t[-1]]])
ini = t2[1:][np.diff(arm2) == 1]; fi = t2[1:][np.diff(arm2) == -1]
T0 = t[0]
def gaps(x, a, b):
    x = x.astype(np.int64); x = x[(x >= a) & (x <= b)]
    if len(x) < 2: return 0, 0.0
    dt = np.diff(x) / 1e3; return len(x), dt.max()
for a, b in zip(ini, fi):
    w = (t >= a) & (t <= b)
    print(f'TRAM armat {(a-T0)/1e6:.1f}..{(b-T0)/1e6:.1f} s ({(b-a)/1e6:.1f} s) | nav_state: {sorted(set(vs["nav_state"][w].tolist()))} | failsafe màx: {int(vs["failsafe"][w].max())}')
    land = t[w][vs['nav_state'][w] == 18]; tl = land[0] if len(land) else b
    v = d['vehicle_visual_odometry']
    n1, g1 = gaps(v['timestamp'], a, b); n2, g2 = gaps(v['timestamp'], a - 5e6, b + 5e6)
    ret = (v['timestamp_sample'] == v['timestamp'])[(v['timestamp'] >= a) & (v['timestamp'] <= b)]
    print(f'  visió arribada a PX4: armat {n1} mesures, màx {g1:.0f} ms | armat±5 s: màx {g2:.0f} ms | retallades {100*ret.mean():.0f} %')
    e = d['estimator_aid_src_ev_pos']; tf = np.unique(e['time_last_fuse'].astype(np.int64)); n3, g3 = gaps(tf, a, b)
    we = (e['timestamp'] >= a) & (e['timestamp'] <= b)
    ey = d['estimator_aid_src_ev_yaw']; wy = (ey['timestamp'] >= a) & (ey['timestamp'] <= b)
    print(f'  EKF2: {n3} fusions de posició, màx {g3:.0f} ms entre fusions; ràtio pos màx {max(e["test_ratio[0]"][we].max(), e["test_ratio[1]"][we].max()):.3f}; yaw fusionat {int(ey["fused"][wy].sum())}/{int(wy.sum())}, ràtio yaw màx {ey["test_ratio"][wy].max():.3f}')
    n4, g4 = gaps(d['offboard_control_mode']['timestamp'], a, tl); n5, g5 = gaps(d['manual_control_setpoint']['timestamp'], a, b)
    ff = d['failsafe_flags']; wf = (ff['timestamp'] >= a) & (ff['timestamp'] <= tl)
    print(f'  setpoints (fins al LAND): {n4}, màx {g4:.0f} ms | QGC màx {g5:.0f} ms | offboard_lost abans del LAND: {int(ff["offboard_control_signal_lost"][wf].sum())}, manual_lost: {int(ff["manual_control_signal_lost"][(ff["timestamp"] >= a) & (ff["timestamp"] <= b)].sum())}')
    lp, gt = d['vehicle_local_position'], d['vehicle_local_position_groundtruth']
    wl = (lp['timestamp'] >= a) & (lp['timestamp'] <= b)
    zg = np.interp(lp['timestamp'][wl], gt['timestamp'], gt['z']); dz = -(lp['z'][wl] - zg); dz0 = dz[0]
    print(f'  alçada PX4 − realitat (respecte de l\'armat): de {(dz - dz0).min():+.2f} a {(dz - dz0).max():+.2f} m; alçada real màx {-(zg.min()):.2f} m')
