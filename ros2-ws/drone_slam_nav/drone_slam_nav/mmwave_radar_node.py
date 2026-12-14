"""Node mmwave_radar_node (Fita 5d, Fase 37): radar mmWave de 77 GHz emulat.

Fa de "món" (com smoke_sim_node): Gazebo no té cap radar; aquest node el fabrica a partir del
núvol NET del LiDAR (/lidar3d/points, abans del fum: les ones de 3,9 mm travessen el fum).
Física i paràmetres a drone_slam_nav/mmwave_core.py.

Entrades:
  /lidar3d/points     (PointCloud2, lidar3d_link, 10 Hz, net)
  /ground_truth/pose  (PoseStamped 'map', 50 Hz): NOMÉS per fabricar el Doppler (velocitat real
                       del radar, D6: recta sobre >= 0,1 s, sense repeticions del temporitzador)
Sortides:
  /radar/points       (PointCloud2 base_link, camps x, y, z, rcs, doppler en float32; MATEIX segell
                       que el núvol del LiDAR; punts a base_link amb +0,33 m en z, D3)
  /radar/fov_marker   (Marker LINE_LIST cian a base_link, RELIABLE + TRANSIENT_LOCAL, cada 1 s)

Sense velocitat recent el radar continua publicant posicions però amb Doppler NaN (i ho compta).

CPU: subscripcions raw=True + EventsExecutor (DIARI_ERRORS §42).

Ús:
  ros2 run drone_slam_nav mmwave_radar_node
"""
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_sensor_data)
from rclpy.serialization import deserialize_message

from builtin_interfaces.msg import Time
from geometry_msgs.msg import Point, PoseStamped
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Header
from visualization_msgs.msg import Marker

from .mmwave_core import (DEFAULT_RADAR, RADAR_FIELDS, RADAR_ORIGIN, RADAR_POINT_STEP,
                          PoseVelocity, cloud_data_from_cdr, fov_segments, lidar_xyz_from_bytes, n_bins,
                          grid_bins, grid_matches, pack_radar_points, pose_from_cdr,
                          radar_origin_from_pose, simulate_radar)
from .px4_pose import quat_rot
from .smoke_core import grid_directions
from .spin_util import spin_events


class MmwaveRadar(Node):

    def __init__(self):
        super().__init__('mmwave_radar_node')
        self.declare_parameter('input', '/lidar3d/points')
        self.declare_parameter('output', '/radar/points')
        self.declare_parameter('pose_topic', '/ground_truth/pose')
        self.declare_parameter('frame_id', 'base_link')
        self.declare_parameter('seed', 2)
        self.declare_parameter('vel_window', 0.2)        # s (D6: >= 0,1 s)
        self.declare_parameter('vel_min_span', 0.1)      # s
        self.declare_parameter('vel_max_window', 0.4)    # s (finestra de reserva, dron quiet)
        self.declare_parameter('max_pose_age', 0.3)      # s
        self.declare_parameter('marker_period', 1.0)     # s
        self.declare_parameter('log_period', 10.0)       # s
        self.declare_parameter('grid_height', 16)        # graella del gpu_lidar (x500_lidar3d)
        self.declare_parameter('grid_width', 360)
        for k, v in DEFAULT_RADAR.items():
            self.declare_parameter(k, v)
        g = self.get_parameter
        self.params = {k: type(v)(g(k).value) for k, v in DEFAULT_RADAR.items()}
        self.frame = g('frame_id').value
        self.rng = np.random.default_rng(int(g('seed').value))
        self.vel = PoseVelocity(window=float(g('vel_window').value),
                                min_span=float(g('vel_min_span').value),
                                max_window=float(g('vel_max_window').value),
                                max_age=float(g('max_pose_age').value))
        self.q = None                       # últim quaternió (x, y, z, w) de base_link a 'map'
        self.layout = None                  # (bytes de data, point_step, camps) del núvol
        self.grid_shape = (int(g('grid_height').value), int(g('grid_width').value))
        self.n_grid = self.grid_shape[0] * self.grid_shape[1]
        self.grid_ok, self.grid = None, None
        self.st = self._stats_buides()

        self.fields = [PointField(name=n, offset=o, datatype=PointField.FLOAT32, count=1)
                       for n, o in RADAR_FIELDS]
        qos_latched = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                 history=HistoryPolicy.KEEP_LAST, depth=1)
        self.pub = self.create_publisher(PointCloud2, g('output').value, qos_profile_sensor_data)
        self.pub_fov = self.create_publisher(Marker, '/radar/fov_marker', qos_latched)
        self.create_subscription(PointCloud2, g('input').value, self._on_cloud,
                                 qos_profile_sensor_data, raw=True)
        self.create_subscription(PoseStamped, g('pose_topic').value, self._on_pose, 10, raw=True)
        self.marker = self._build_marker()
        self._publish_marker()
        if g('marker_period').value > 0:
            self.create_timer(float(g('marker_period').value), self._publish_marker)
        if g('log_period').value > 0:
            self.create_timer(float(g('log_period').value), self._log)
        p = self.params
        n_az, n_el = n_bins(p)
        self.get_logger().info(
            f"{g('input').value} (net) -> {g('output').value} ({self.frame}, +{RADAR_ORIGIN[2]:.2f}"
            f" m en z, D3): FOV ±{p['az_fov_deg']:.0f}° × ±{p['el_fov_deg']:.0f}° (D4), "
            f"{n_az} × {n_el} cel·les, {p['r_min']}–{p['r_max']} m, sigma_v {p['sigma_v']} m/s")

    @staticmethod
    def _stats_buides():
        return {'n': 0, 'sense_vel': 0, 'ms': [], 'det': 0, 'clutter': 0, 'deser': 0,
                't0': time.monotonic()}

    # ------------------------------------------------------------ entrades

    def _on_pose(self, raw):
        v = pose_from_cdr(raw)                   # 50 Hz: sense deserialitzar (CPU)
        if v is None:
            p = deserialize_message(raw, PoseStamped).pose
            v = (p.position.x, p.position.y, p.position.z, p.orientation.x, p.orientation.y,
                 p.orientation.z, p.orientation.w)
        self.vel.add(time.monotonic(), radar_origin_from_pose(*v))
        self.q = v[3:]

    def _cloud_xyz(self, raw):
        """(segell, punts (N, 3) float32). Amb la disposició ja coneguda (mida, point_step i
        camps del primer núvol), llegeix les dades directament dels bytes (cloud_data_from_cdr);
        si no quadra, deserialitza el missatge sencer i torna a aprendre la disposició."""
        if self.layout is not None:
            r = cloud_data_from_cdr(raw, self.layout[0])
            if r is not None:
                (sec, nsec), data = r
                return Time(sec=sec, nanosec=nsec), lidar_xyz_from_bytes(data, *self.layout[1:])
        msg = deserialize_message(raw, PointCloud2)
        off = {f.name: f.offset for f in msg.fields}
        self.layout = (len(msg.data), msg.point_step, off)
        self.st['deser'] += 1
        return msg.header.stamp, lidar_xyz_from_bytes(msg.data, msg.point_step, off)

    def _grid(self, xyz):
        """GridBins si el núvol és la graella ordenada 16 × 360 de Gazebo (comprovat un sol cop
        amb les direccions reals dels punts); si no, None (camí general, més car)."""
        if self.grid_ok is None and len(xyz) == self.n_grid:
            dirs = grid_directions(*self.grid_shape)
            self.grid_ok = grid_matches(xyz, dirs)
            self.grid = grid_bins(dirs, self.params) if self.grid_ok else None
            self.get_logger().info(
                f'Núvol = graella ordenada {self.grid_shape[0]} × {self.grid_shape[1]}: '
                f"{'SÍ, cel·les precalculades (' + str(len(self.grid.idx)) + ' rajos al FOV)' if self.grid_ok else 'NO, camí general'}")
        return self.grid if len(xyz) == self.n_grid else None

    def _on_cloud(self, raw):
        t0 = time.perf_counter()
        stamp, xyz = self._cloud_xyz(raw)
        v_map = self.vel.velocity(time.monotonic())
        if v_map is None or self.q is None:
            v_body = None
            self.st['sense_vel'] += 1
        else:
            v_body = quat_rot(self.q).T @ v_map   # map -> eixos de base_link
        det = simulate_radar(xyz, v_body, self.params, self.rng, grid=self._grid(xyz))
        m = len(det['xyz'])
        out = PointCloud2(header=Header(stamp=stamp, frame_id=self.frame), height=1, width=m,
                          fields=self.fields, is_bigendian=False, point_step=RADAR_POINT_STEP,
                          row_step=RADAR_POINT_STEP * m, is_dense=True)   # MATEIX segell (D8)
        out.data = pack_radar_points(det['xyz'], det['rcs'], det['doppler'])
        self.pub.publish(out)
        s = self.st
        s['n'] += 1
        s['det'] += m
        s['clutter'] += int(det['clutter'].sum())
        s['ms'].append(1000.0 * (time.perf_counter() - t0))

    # ------------------------------------------------------------ sortides

    def _build_marker(self):
        m = Marker()
        m.header.frame_id = self.frame
        m.ns, m.id = 'radar_fov', 0
        m.type, m.action = Marker.LINE_LIST, Marker.ADD
        m.pose.orientation.w = 1.0
        m.scale.x = 0.04
        m.color.r, m.color.g, m.color.b, m.color.a = 0.0, 0.9, 1.0, 0.6
        for a, b in fov_segments(self.params):
            m.points.append(Point(x=float(a[0]), y=float(a[1]), z=float(a[2])))
            m.points.append(Point(x=float(b[0]), y=float(b[1]), z=float(b[2])))
        return m

    def _publish_marker(self):
        self.marker.header.stamp = self.get_clock().now().to_msg()
        self.pub_fov.publish(self.marker)

    def _log(self):
        s = self.st
        dt = time.monotonic() - s['t0']
        if s['n'] == 0:
            self.get_logger().warn(f'Cap núvol del LiDAR en {dt:.0f} s')
        else:
            ms = sorted(s['ms'])
            self.get_logger().info(
                f"{s['n'] / dt:.1f} Hz | {s['det'] / s['n']:.1f} deteccions/escombrada "
                f"({s['clutter'] / s['n']:.1f} falses) | callback p50 {ms[len(ms) // 2]:.2f} ms,"
                f" màx {ms[-1]:.2f} ms | repeticions de pose descartades {self.vel.repeats} | "
                f"núvols deserialitzats sencers {s['deser']}")
            if s['sense_vel']:
                self.get_logger().warn(f"{s['sense_vel']} de {s['n']} escombrades amb Doppler NaN"
                                       f' (sense velocitat real recent)')
        self.st = self._stats_buides()


def main(args=None):
    rclpy.init(args=args)
    node = MmwaveRadar()
    spin_events(node)   # EventsExecutor + tancament segur (DIARI §57)


if __name__ == '__main__':
    main()
