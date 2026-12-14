"""Node smoke_sim_node (Fita 5d, Fase 36): fum volumètric aplicat al núvol del LiDAR 3D.

Fa de "món": Gazebo no simula fum, i aquest node l'afegeix per programa al núvol NET
(física a drone_slam_nav/smoke_core.py: Beer-Lambert en doble camí + retrodispersió).

Entrades:
  /lidar3d/points      (PointCloud2, lidar3d_link, 10 Hz, graella ordenada 16 × 360 de Gazebo)
  /ground_truth/pose   (PoseStamped, 'map' ENU, 50 Hz): on és el LiDAR dins el món (el fum és
                        part del món simulat; el "cervell" no llegeix mai ni aquesta pose ni
                        config/smoke_zones.yaml)
Sortides:
  /lidar3d/points_degraded  (PointCloud2: MATEIXA capçalera (segell exacte, D8), marc, camps,
                             mida i ordre; x/y/z dels rajos afectats i intensitat sintètica, D1)
  /smoke/markers            (MarkerArray 'map', RELIABLE + TRANSIENT_LOCAL, cada 2 s, <= 25
                             esferes: 3 halos + volutes, D8)

Si no hi ha pose recent (> max_pose_age s), el núvol surt sense fum (només intensitat sintètica)
i es compta i s'avisa al log: no es pot saber per on passen els rajos.

CPU: subscripcions raw=True + EventsExecutor (DIARI_ERRORS §42): la pose (50 Hz) només es
guarda en bytes i es deserialitza un cop per núvol.

Ús:
  ros2 run drone_slam_nav smoke_sim_node --ros-args -p scenario:=sector_hesco
  (escenaris a config/smoke_zones.yaml: cap, sector_hesco, sector_building, immersio_360)
"""
import math
import os
import time

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_sensor_data)
from rclpy.serialization import deserialize_message

from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import PointCloud2
from visualization_msgs.msg import Marker, MarkerArray

from .px4_pose import quat_rot
from .smoke_core import (ATENUAT, PERDUT, RETRO, degrade_cloud_bytes, grid_directions,
                         load_smoke_config, smoke_marker_spheres, visibility_m)
from .spin_util import spin_events
from .voxel_map_3d import LIDAR_OFFSET


def _default_zones_file():
    try:
        return os.path.join(get_package_share_directory('drone_slam_nav'), 'config',
                            'smoke_zones.yaml')
    except Exception:  # noqa: BLE001  (fora d'una instal·lació colcon)
        return os.path.join(os.path.dirname(__file__), '..', 'config', 'smoke_zones.yaml')


class SmokeSim(Node):

    def __init__(self):
        super().__init__('smoke_sim_node')
        self.declare_parameter('zones_file', _default_zones_file())
        self.declare_parameter('scenario', 'sector_hesco')
        self.declare_parameter('input', '/lidar3d/points')
        self.declare_parameter('output', '/lidar3d/points_degraded')
        self.declare_parameter('pose_topic', '/ground_truth/pose')
        self.declare_parameter('max_pose_age', 0.3)      # s
        self.declare_parameter('seed', 1)
        self.declare_parameter('markers_period', 2.0)    # s (0,5 Hz)
        self.declare_parameter('max_spheres', 25)        # D8
        self.declare_parameter('log_period', 10.0)       # s
        g = self.get_parameter
        self.scenario = g('scenario').value
        self.zones, self.params = load_smoke_config(g('zones_file').value, self.scenario)
        self.max_age = float(g('max_pose_age').value)
        self.rng = np.random.default_rng(int(g('seed').value))
        self.offset = np.asarray(LIDAR_OFFSET, dtype=float)
        self.grids = {}                  # (height, width) -> direccions de la graella
        self.pose = None                 # (bytes PoseStamped, instant d'arribada)
        self.st = self._stats_buides()

        qos_latched = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                 history=HistoryPolicy.KEEP_LAST, depth=1)
        self.pub = self.create_publisher(PointCloud2, g('output').value, qos_profile_sensor_data)
        self.pub_mk = self.create_publisher(MarkerArray, '/smoke/markers', qos_latched)
        self.create_subscription(PointCloud2, g('input').value, self._on_cloud,
                                 qos_profile_sensor_data, raw=True)
        self.create_subscription(PoseStamped, g('pose_topic').value, self._on_pose, 10, raw=True)
        self.markers = self._build_markers(int(g('max_spheres').value))
        self._publish_markers()
        if g('markers_period').value > 0:
            self.create_timer(float(g('markers_period').value), self._publish_markers)
        if g('log_period').value > 0:
            self.create_timer(float(g('log_period').value), self._log)

        desc = '; '.join(f'{z.name} centre ({z.x:.1f}, {z.y:.1f}, {z.z:.1f}) semieixos '
                         f'({z.rx:.1f}, {z.ry:.1f}, {z.rz:.1f}) beta0 {z.beta0:.2f}/m '
                         f'(visibilitat {visibility_m(z.beta0):.1f} m)' for z in self.zones)
        self.get_logger().info(f"{g('input').value} -> {g('output').value}: escenari "
                               f"'{self.scenario}' ({desc or 'sense fum'}); "
                               f'{len(self.markers.markers)} esferes a /smoke/markers')

    @staticmethod
    def _stats_buides():
        return {'n': 0, 'sense_pose': 0, 'ms': [], 'ms_fum': [], 'rajos': 0, 'atenuat': 0, 'retro': 0,
                'perdut': 0, 't0': time.monotonic()}

    # ------------------------------------------------------------ entrades

    def _on_pose(self, raw):
        self.pose = (raw, time.monotonic())

    def _pose_lidar(self):
        """(R_map_lidar, origen a 'map') del LiDAR, o None si no hi ha pose recent."""
        if self.pose is None or time.monotonic() - self.pose[1] > self.max_age:
            return None
        p = deserialize_message(self.pose[0], PoseStamped).pose
        R = quat_rot((p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w))
        origen = R @ self.offset + np.array([p.position.x, p.position.y, p.position.z])
        return R, origen

    def _on_cloud(self, raw):
        t0 = time.perf_counter()
        msg = deserialize_message(raw, PointCloud2)
        off = {f.name: f.offset for f in msg.fields}
        n = msg.width * msg.height
        grid = None
        if msg.height > 1 and n * msg.point_step == len(msg.data):
            clau = (msg.height, msg.width)
            if clau not in self.grids:
                self.grids[clau] = grid_directions(msg.height, msg.width)
            grid = self.grids[clau]
        pose = self._pose_lidar()
        if pose is None:
            self.st['sense_pose'] += 1
            R, origen, zones = np.eye(3), np.zeros(3), []
        else:
            (R, origen), zones = pose, self.zones
        t1 = time.perf_counter()
        data, codi = degrade_cloud_bytes(msg.data, msg.point_step, off, grid, R, origen, zones,
                                         self.params, self.rng)
        self.st['ms_fum'].append(1000.0 * (time.perf_counter() - t1))
        out = PointCloud2(header=msg.header, height=msg.height, width=msg.width,
                          fields=msg.fields, is_bigendian=msg.is_bigendian,
                          point_step=msg.point_step, row_step=msg.row_step, is_dense=False)
        out.data = data
        self.pub.publish(out)

        s = self.st
        s['n'] += 1
        s['ms'].append(1000.0 * (time.perf_counter() - t0))
        s['rajos'] += len(codi)
        s['atenuat'] += int((codi == ATENUAT).sum())
        s['retro'] += int((codi == RETRO).sum())
        s['perdut'] += int((codi == PERDUT).sum())

    # ------------------------------------------------------------ sortides

    def _build_markers(self, max_spheres):
        arr = MarkerArray()
        for i, e in enumerate(smoke_marker_spheres(self.zones, max_spheres=max_spheres)):
            m = Marker()
            m.header.frame_id = 'map'
            m.ns, m.id = 'fum', i
            m.type, m.action = Marker.SPHERE, Marker.ADD
            (m.pose.position.x, m.pose.position.y, m.pose.position.z) = map(float, e['center'])
            m.pose.orientation.z = math.sin(e['yaw'] / 2.0)
            m.pose.orientation.w = math.cos(e['yaw'] / 2.0)
            (m.scale.x, m.scale.y, m.scale.z) = map(float, e['scale'])
            m.color.r, m.color.g, m.color.b = 0.55, 0.53, 0.50
            m.color.a = float(e['alpha'])
            arr.markers.append(m)
        return arr

    def _publish_markers(self):
        ara = self.get_clock().now().to_msg()
        for m in self.markers.markers:
            m.header.stamp = ara
        self.pub_mk.publish(self.markers)

    def _log(self):
        s = self.st
        dt = time.monotonic() - s['t0']
        if s['n'] == 0:
            self.get_logger().warn(f'Cap núvol en {dt:.0f} s')
        else:
            ms, mf = sorted(s['ms']), sorted(s['ms_fum'])
            r = max(s['rajos'], 1)
            self.get_logger().info(
                f"{s['n'] / dt:.1f} Hz | fum p50 {mf[len(mf) // 2]:.2f} ms, màx {mf[-1]:.2f} ms"
                f" | callback sencer p50 {ms[len(ms) // 2]:.2f} ms, màx {ms[-1]:.2f} ms"
                f" | rajos: atenuats {100.0 * s['atenuat'] / r:.1f} %, retrodispersió "
                f"{100.0 * s['retro'] / r:.1f} %, perduts {100.0 * s['perdut'] / r:.1f} %")
            if s['sense_pose']:
                self.get_logger().warn(f"{s['sense_pose']} de {s['n']} núvols SENSE fum: "
                                       f'pose del món > {self.max_age} s o inexistent')
        self.st = self._stats_buides()


def main(args=None):
    rclpy.init(args=args)
    node = SmokeSim()
    spin_events(node)   # EventsExecutor + tancament segur (DIARI §57)


if __name__ == '__main__':
    main()
