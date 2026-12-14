"""Quins camps de failsafe_flags / vehicle_status canvien durant un vol (per saber per què PX4 ha fet un failsafe).

Ús (dins del contenidor, amb la pila de ROS 2 ATURADA; els ulogs són a
/workspace/PX4-Autopilot/build/px4_sitl_default/rootfs/log/<data>/, un de nou per cada armat):
  PYTHONPATH=/workspace/ros2_ws/src/drone_slam_nav/scripts/pylib python3 ulog_ff.py <fitxer.ulg> [...]
pylib/ = pyulog 1.4.0 (no és al repo: `pip install --target scripts/pylib --no-deps pyulog==1.4.0`).
"""
import sys
import numpy as np
from pyulog import ULog
u = ULog(sys.argv[1])
t0 = u.start_timestamp
for nom in ('failsafe_flags', 'vehicle_status', 'vehicle_control_mode'):
    x = [d for d in u.data_list if d.name == nom and d.multi_id == 0][0].data
    ts = x['timestamp'].astype(np.int64) - t0
    for c, v in x.items():
        if c.startswith('timestamp') or c.endswith('timestamp') or len(np.unique(v)) == 1 or len(np.unique(v)) > 6:
            continue
        canvis = [f"{ts[i]/1e6:.2f}s->{v[i]}" for i in range(1, len(v)) if v[i] != v[i-1]]
        print(f"{nom}.{c}: inici {v[0]} | " + ' '.join(canvis[:8]))
