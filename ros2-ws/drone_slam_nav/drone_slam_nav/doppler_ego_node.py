"""Node doppler_ego (Fita 5d, Fase 37): ego-velocitat del dron amb el Doppler del radar (D6).

És "cervell": només llegeix /radar/points (com un radar real); no sap res de Gazebo, de la pose
real ni del fum. Matemàtica a drone_slam_nav/doppler_ego.py (RANSAC + mínims quadrats).

Entrada:
  /radar/points          (PointCloud2 base_link: x, y, z, rcs, doppler)
Sortida:
  /radar/ego_velocity    (TwistWithCovarianceStamped, base_link, MATEIX segell que el núvol):
                          velocitat del radar (0,33 m sobre base_link) en eixos FLU de base_link;
                          covariància 3 × 3 a la part lineal; angular desconeguda (−1 a la
                          diagonal). Només es publica si la ego-velocitat és fiable.

Les deteccions incoherents (objectes mòbils o ecos falsos) es compten al log.
Ús:
  ros2 run drone_slam_nav doppler_ego
"""
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import deserialize_message

from geometry_msgs.msg import TwistWithCovarianceStamped
from sensor_msgs.msg import PointCloud2

from .doppler_ego import DEFAULT_EGO, directions_from_points, ego_velocity
from .mmwave_core import unpack_radar_points
from .spin_util import spin_events


class DopplerEgo(Node):

    def __init__(self):
        super().__init__('doppler_ego')
        self.declare_parameter('input', '/radar/points')
        self.declare_parameter('output', '/radar/ego_velocity')
        self.declare_parameter('seed', 3)
        self.declare_parameter('log_period', 10.0)
        for k, v in DEFAULT_EGO.items():
            self.declare_parameter(k, v)
        g = self.get_parameter
        self.params = {k: type(v)(g(k).value) for k, v in DEFAULT_EGO.items()}
        self.rng = np.random.default_rng(int(g('seed').value))
        self.st = self._stats_buides()
        self.pub = self.create_publisher(TwistWithCovarianceStamped, g('output').value, 10)
        self.create_subscription(PointCloud2, g('input').value, self._on_radar,
                                 qos_profile_sensor_data, raw=True)
        if g('log_period').value > 0:
            self.create_timer(float(g('log_period').value), self._log)
        self.get_logger().info(f"{g('input').value} -> {g('output').value}: RANSAC "
                               f"{self.params['iterations']} trios, llindar "
                               f"{self.params['inlier_th']} m/s")

    @staticmethod
    def _stats_buides():
        return {'n': 0, 'ok': 0, 'ms': [], 'inl': 0, 'det': 0, 'rebutjades': 0, 'motius': {},
                'sxy': [], 't0': time.monotonic()}

    def _on_radar(self, raw):
        t0 = time.perf_counter()
        msg = deserialize_message(raw, PointCloud2)
        off = {f.name: f.offset for f in msg.fields}
        s = self.st
        s['n'] += 1
        if msg.width * msg.height == 0 or 'doppler' not in off:
            s['motius']['buit'] = s['motius'].get('buit', 0) + 1
            return
        xyz, _, dop = unpack_radar_points(msg.data, msg.point_step, off)
        dirs, _ = directions_from_points(xyz)
        est = ego_velocity(dirs, dop, self.params, self.rng)
        n_valid = int(np.isfinite(dop).sum())
        s['det'] += n_valid
        s['ms'].append(1000.0 * (time.perf_counter() - t0))
        if not est.ok:
            clau = est.reason.split(' (')[0]
            s['motius'][clau] = s['motius'].get(clau, 0) + 1
            return
        s['ok'] += 1
        s['inl'] += est.n_inliers
        s['rebutjades'] += n_valid - est.n_inliers
        s['sxy'].append(float(np.sqrt(max(est.cov[0, 0], est.cov[1, 1]))))
        out = TwistWithCovarianceStamped()
        out.header = msg.header                 # segell i marc (base_link) del radar
        out.twist.twist.linear.x, out.twist.twist.linear.y, out.twist.twist.linear.z = (
            float(est.v[0]), float(est.v[1]), float(est.v[2]))
        cov = np.full(36, 0.0)
        cov.reshape(6, 6)[:3, :3] = est.cov
        cov[21] = cov[28] = cov[35] = -1.0      # angular: no es mesura
        out.twist.covariance = cov.tolist()
        self.pub.publish(out)

    def _log(self):
        s = self.st
        dt = time.monotonic() - s['t0']
        if s['n'] == 0:
            self.get_logger().warn(f'Cap escombrada del radar en {dt:.0f} s')
        else:
            ms = sorted(s['ms']) or [float('nan')]
            ok = max(s['ok'], 1)
            sxy = sorted(s['sxy']) or [float('nan')]
            self.get_logger().info(
                f"{s['n'] / dt:.1f} Hz | fiable {100.0 * s['ok'] / s['n']:.0f} % | "
                f"{s['inl'] / ok:.1f} estàtiques i {s['rebutjades'] / ok:.1f} rebutjades "
                f"(mòbils o falses) per escombrada | sigma xy p50 {sxy[len(sxy) // 2]:.3f} m/s"
                f" | {ms[len(ms) // 2]:.2f} ms p50, màx {ms[-1]:.2f} ms"
                + (f" | no fiable: {s['motius']}" if s['motius'] else ''))
        self.st = self._stats_buides()


def main(args=None):
    rclpy.init(args=args)
    node = DopplerEgo()
    spin_events(node)   # EventsExecutor + tancament segur (DIARI §57)


if __name__ == '__main__':
    main()
