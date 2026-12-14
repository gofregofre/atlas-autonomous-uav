#!/usr/bin/env python3
"""Llegeix un rosbag (mcap) i n'extreu sèries per a G6 (s'executa DINS del contenidor, amb ROS 2 Jazzy).

Ús (dins px4_ros2_sim):
  source /opt/ros/jazzy/setup.bash && source /workspace/ros2_ws/install/setup.bash
  python3 /workspace/media_export/bag_a_dades.py <bag_dir> <sortida_dir> [--gt /ground_truth/pose]
          [--est /ekf/pose] [--map /map]

Escriu a <sortida_dir>:
  gt.csv   t_bag_s,x,y,z,yaw          (cada missatge, temps de RECEPCIÓ del bag)
  est.csv  t_bag_s,x,y,z,yaw,cxx,cxy,cyy,cxt,cyt,ctt   (si el tipus porta covariància)
  px4.csv  t_bag_s,x_enu,y_enu,z_enu  (de /fmu/out/vehicle_local_position_v1, NED -> ENU)
  status.csv t_bag_s,arming_state,nav_state
  map_final.npz  dades, amplada, alçada, resolució, origen (últim /map)
  plan_final.csv x,y (últim /plan)
  bag_info.json  inici, durada, missatges per tòpic
"""
import argparse
import csv
import json
import math
import os

import numpy as np
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message


def yaw_q(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('bag')
    ap.add_argument('out')
    ap.add_argument('--gt', default='/ground_truth/pose')
    ap.add_argument('--est', default='/ekf/pose')
    ap.add_argument('--map', default='/map')
    ap.add_argument('--plan', default='/plan')
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)

    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=a.bag, storage_id='mcap'),
           rosbag2_py.ConverterOptions('cdr', 'cdr'))
    tipus = {t.name: t.type for t in r.get_all_topics_and_types()}
    voler = {a.gt, a.est, a.map, a.plan, '/fmu/out/vehicle_local_position_v1', '/fmu/out/vehicle_status_v4'}
    r.set_filter(rosbag2_py.StorageFilter(topics=[t for t in voler if t in tipus]))
    cls = {t: get_message(tipus[t]) for t in voler if t in tipus}

    gt, est, px4, st = [], [], [], []
    mapa = plan = None
    n = {}
    t0 = None
    while r.has_next():
        topic, data, t_ns = r.read_next()
        t0 = t_ns if t0 is None else t0
        t = (t_ns - t0) * 1e-9
        n[topic] = n.get(topic, 0) + 1
        m = deserialize_message(data, cls[topic])
        if topic == a.gt:
            p = m.pose
            gt.append((t, p.position.x, p.position.y, p.position.z, yaw_q(p.orientation)))
        elif topic == a.est:
            if hasattr(m.pose, 'covariance'):
                p, c = m.pose.pose, m.pose.covariance
                est.append((t, p.position.x, p.position.y, p.position.z, yaw_q(p.orientation),
                            c[0], c[1], c[7], c[5], c[11], c[35]))
            else:
                p = m.pose
                est.append((t, p.position.x, p.position.y, p.position.z, yaw_q(p.orientation)))
        elif topic == '/fmu/out/vehicle_local_position_v1':
            px4.append((t, m.y, m.x, -m.z))          # NED -> ENU (x = Est = y_NED, y = Nord = x_NED)
        elif topic == '/fmu/out/vehicle_status_v4':
            st.append((t, m.arming_state, m.nav_state))
        elif topic == a.map:
            mapa = m
        elif topic == a.plan:
            plan = [(ps.pose.position.x, ps.pose.position.y) for ps in m.poses]

    def wr(nom, cap, files):
        with open(os.path.join(a.out, nom), 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(cap)
            w.writerows(files)

    wr('gt.csv', ['t_bag_s', 'x', 'y', 'z', 'yaw'], gt)
    if est and len(est[0]) > 5:
        wr('est.csv', ['t_bag_s', 'x', 'y', 'z', 'yaw', 'cxx', 'cxy', 'cyy', 'cxt', 'cyt', 'ctt'], est)
    else:
        wr('est.csv', ['t_bag_s', 'x', 'y', 'z', 'yaw'], est)
    wr('px4.csv', ['t_bag_s', 'x_enu', 'y_enu', 'z_enu'], px4)
    wr('status.csv', ['t_bag_s', 'arming_state', 'nav_state'], st)
    if plan:
        wr('plan_final.csv', ['x', 'y'], plan)
    if mapa is not None:
        i = mapa.info
        np.savez(os.path.join(a.out, 'map_final.npz'), data=np.array(mapa.data, dtype=np.int8),
                 width=i.width, height=i.height, resolution=i.resolution,
                 origin=[i.origin.position.x, i.origin.position.y, yaw_q(i.origin.orientation)],
                 frame=mapa.header.frame_id)
    json.dump({'bag': a.bag, 't0_bag_ns': t0, 'durada_s': t, 'missatges': n, 'tipus': tipus},
              open(os.path.join(a.out, 'bag_info.json'), 'w'), indent=2)
    print(json.dumps(n, indent=1))


if __name__ == '__main__':
    main()
