"""Error de rumb de PX4 (vehicle_attitude contra vehicle_attitude_groundtruth) en funció del temps des que
arrenca el log (DIARI_ERRORS §26). '*' = l'EKF2 ja fusiona el yaw de la visió.

Ús (dins del contenidor, amb la pila de ROS 2 ATURADA; els ulogs són a
/workspace/PX4-Autopilot/build/px4_sitl_default/rootfs/log/<data>/, un de nou per cada armat):
  PYTHONPATH=/workspace/ros2_ws/src/drone_slam_nav/scripts/pylib python3 ulog_yaw.py <fitxer.ulg> [...]
pylib/ = pyulog 1.4.0 (no és al repo: `pip install --target scripts/pylib --no-deps pyulog==1.4.0`).
"""
import sys, numpy as np
from pyulog import ULog
def yaw(d):
    w, x, y, z = (d[f'q[{i}]'] for i in range(4))
    return np.degrees(np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))
for f in sys.argv[1:]:
    try:
        u = ULog(f, ['vehicle_attitude', 'vehicle_attitude_groundtruth', 'estimator_status_flags'])
        d = {x.name: x.data for x in u.data_list if x.multi_id == 0}
        a, g, fl = d['vehicle_attitude'], d['vehicle_attitude_groundtruth'], d['estimator_status_flags']
    except Exception as e:
        print(f.split('/')[-1], 'no es pot llegir:', e); continue
    t0 = int(u.start_timestamp); ta = a['timestamp']
    e = (yaw(a) - np.interp(ta, g['timestamp'], yaw(g)) + 180) % 360 - 180
    ev = fl['timestamp'][fl['cs_ev_yaw'] == 1]
    tev = (ev[0] - t0) / 1e6 if len(ev) else float('inf')
    out = []
    for s in (5, 15, 30, 60, 90, 120, 180, 240, 300, 450, 600, 900, 1800, 3600):
        w = (ta >= t0 + (s - 5) * 1e6) & (ta < t0 + (s + 5) * 1e6)
        if w.any(): out.append(f"{s}s:{e[w].mean():+.1f}{'*' if s > tev else ''}")
    print(f.split('/')[-1], f'(PX4 uptime inicial {t0/1e6:.0f} s; visió yaw des de {tev:.0f} s; * = amb visió)', ' '.join(out))
