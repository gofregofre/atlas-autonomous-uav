"""Node mapper_3d (Fita 5c, Fase 33): mapa d'ocupació 3D a partir del LiDAR 3D i la pose de PX4.

IMPORTANT ("cervell"): el mapa es construeix amb la pose ESTIMADA per l'EKF2 (/px4/pose i
l'actitud de PX4), mai amb /ground_truth. Si l'EKF2 s'equivoca, el mapa surt desplaçat.

Entrades:
  /lidar3d/points            (PointCloud2, marc lidar3d_link, 10 Hz) — SENCER, amb terra:
                              /lidar3d/points_filtered tallaria els obstacles baixos (PLA_FITA_5C
                              §2.1 [DECISIÓ] 4).
  /px4/pose                  (PoseWithCovarianceStamped, ENU, 'map'): posició de base_link
  /fmu/out/vehicle_attitude  (PX4, QoS BEST_EFFORT): actitud completa (roll, pitch, yaw)

Cada 1/rate s (2 Hz): últim núvol (amb la pose i l'actitud de quan va arribar) -> 1 de cada
`azimuth_stride` punts -> marc 'map' (voxel_map_3d.lidar_to_map) -> VoxelMap3D.update_rays.
Només si la pose i l'actitud tenen <= max_age s i |roll|, |pitch| < max_tilt_deg (també a terra:
així el mapa ja veu els obstacles abans d'enlairar-se).

Publica (1 Hz, RELIABLE + TRANSIENT_LOCAL, depth 1):
  /map3d/grid_bytes  (std_msgs/UInt8MultiArray, 663.552 B: 0 desconegut, 1 lliure, 2 ocupat;
                      forma, origen i resolució a layout.dim, vegeu encode_grid_meta)
  /map3d/occupied    (sensor_msgs/PointCloud2 xyz, 'map': centres dels vòxels ocupats, per a RViz2)

CPU (prova a terra 5a, 2026-12-08): amb l'executor per defecte de rclpy i deserialitzant-ho tot,
13,1 % d'un nucli, i el mapa només n'era ~2,7 %. La resta era rclpy: cada missatge rebut costa
~1,08 ms (mesurat amb una subscripció buida a l'actitud de PX4, 49 Hz -> 5,3 %), i n'arriben ~80/s.
Per això: (1) subscripcions raw=True (els callbacks només guarden bytes; es deserialitza a 2 Hz,
només el que s'integra) i (2) EventsExecutor (rclpy.experimental, 0,40 ms/missatge mesurat).

Fita 5d (Fase 38): fusió LiDAR + radar mmWave en 2 capes (drone_slam_nav/sensor_fusion_3d.py).
MAI llegeix config/smoke_zones.yaml ni /ground_truth: el fum es dedueix de la intensitat baixa i
la dispersió del LiDAR i de l'espai lliure que veu el radar.
  cloud_topic   (defecte /lidar3d/points; a la 5d /lidar3d/points_degraded, el núvol amb fum)
  smoke_filter  (defecte false) detector de fum per intensitat + dispersió: impactes de fum amb
                pes 0,05 i comptador de sospita per vòxel
  use_radar     (defecte false) capa L_radar amb /radar/points (base_link, +0,33 m en z, D3) +
                ray-clearing D7 + L_fused. Publica també:
     /map3d/radar_occupied (PointCloud2 'map', 1 Hz): vòxels confirmats pel radar (cian a RViz2)
     /radar/points_map     (PointCloud2 'map', a cada integració): deteccions de l'últim radar
     /radar/fov_map        (Marker LINE_LIST 'map' amb la pose del dron): con del radar
  Amb smoke_filter: /map3d/smoke_points (PointCloud2 'map'): punts de l'últim núvol presos per fum.
Amb tot a false el mapa és EXACTAMENT el de la 5c (test_sensor_fusion_3d). El planificador i el
seguidor no canvien: /map3d/grid_bytes continua amb els codis 0/1/2 (2 = ocupat fusionat).
No hi ha TF map -> base_link a la pila: per això el radar es publica ja passat a 'map'.

Ús:
  ros2 run drone_slam_nav mapper_3d
  ros2 run drone_slam_nav mapper_3d --ros-args -p cloud_topic:=/lidar3d/points_degraded \
      -p use_radar:=true -p smoke_filter:=true
"""
import array
import math
import time
from collections import deque

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_sensor_data)
from rclpy.serialization import deserialize_message

from geometry_msgs.msg import PoseWithCovarianceStamped
from px4_msgs.msg import VehicleAttitude
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from geometry_msgs.msg import Point
from std_msgs.msg import Header, MultiArrayDimension, UInt8MultiArray
from visualization_msgs.msg import Marker

from .frames import roll_pitch_flu_from_px4_q
from .ground_filter import xyz_from_buffer
from .mmwave_core import DEFAULT_RADAR, fov_segments, unpack_radar_points
from .px4_pose import quat_px4_to_enu_flu
from .sensor_fusion_3d import (SMOKE, FusionMap3D, classify_cloud, merge_params, radar_fov_mask,
                               radar_to_map)
from .spin_util import spin_events
from .stabilize import rot_enu_flu_from_px4_q
from .voxel_map_3d import FREE, OCCUPIED, encode_grid_meta, lidar_to_map

TOPIC_CLOUD = '/lidar3d/points'
TOPIC_POSE = '/px4/pose'
TOPIC_ATTITUDE = '/fmu/out/vehicle_attitude'
TOPIC_GRID = '/map3d/grid_bytes'
TOPIC_OCCUPIED = '/map3d/occupied'
TOPIC_RADAR_OCC = '/map3d/radar_occupied'
TOPIC_RADAR_MAP = '/radar/points_map'
TOPIC_RADAR_FOV = '/radar/fov_map'
TOPIC_SMOKE_PTS = '/map3d/smoke_points'
P_FUSIO = merge_params()


def _offsets_xyz(msg):
    camps = {f.name: f.offset for f in msg.fields}
    return camps['x'], camps['y'], camps['z']


def _intensity(msg):
    """Camp 'intensity' (float32) del núvol, o None si no en té."""
    camps = {f.name: f.offset for f in msg.fields}
    if 'intensity' not in camps:
        return None
    raw = np.frombuffer(msg.data, dtype=np.uint8).reshape(-1, msg.point_step)
    o = camps['intensity']
    return raw[:, o:o + 4].copy().view(np.float32).reshape(-1)


class Mapper3D(Node):

    def __init__(self):
        super().__init__('mapper_3d')
        self.declare_parameter('rate', 2.0)              # Hz d'integració
        self.declare_parameter('publish_rate', 1.0)      # Hz de publicació
        self.declare_parameter('azimuth_stride', 2)      # 1 de cada N punts (16x360 -> 16x180)
        self.declare_parameter('max_range', 20.0)        # m; més lluny el raig només allibera
        self.declare_parameter('max_tilt_deg', 25.0)
        self.declare_parameter('max_age', 0.5)           # s: pose i actitud massa velles = no
        self.declare_parameter('occ_th', 0.65)
        self.declare_parameter('log_period', 10.0)       # s
        # Fita 5d (Fase 38)
        self.declare_parameter('cloud_topic', TOPIC_CLOUD)
        self.declare_parameter('use_radar', False)
        self.declare_parameter('smoke_filter', False)
        self.declare_parameter('radar_topic', '/radar/points')
        p = {n: self.get_parameter(n).value for n in [
            'rate', 'publish_rate', 'azimuth_stride', 'max_range', 'max_tilt_deg', 'max_age',
            'occ_th', 'log_period', 'cloud_topic', 'use_radar', 'smoke_filter', 'radar_topic']}
        self.p = p
        self.stride = max(1, int(p['azimuth_stride']))
        self.max_tilt = math.radians(p['max_tilt_deg'])

        self.map = FusionMap3D()          # sense radar ni classes = VoxelMap3D de la 5c
        self.meta = encode_grid_meta(self.map.shape, self.map.origin, self.map.res)
        self.fov_pts = [Point(x=float(v[0]), y=float(v[1]), z=float(v[2]))
                        for seg in fov_segments(DEFAULT_RADAR) for v in seg]
        self.radar_q = deque(maxlen=10)   # (bytes /radar/points, pose, att, instant)
        self.n_radar = 0
        self.n_clean = self.n_low = self.n_smoke = 0
        self.n_sense_intensitat = 0
        self.cleared = 0

        # raw=True: es guarden els BYTES serialitzats + l'instant d'arribada (time.monotonic)
        self.pose = None          # (bytes PoseWithCovarianceStamped, instant)
        self.att = None           # (bytes VehicleAttitude, instant)
        self.snapshot = None      # (bytes núvol, pose, att, instant) en arribar el núvol
        self.n_updates = 0
        self.n_skipped = {}
        self.ms_int = []          # temps d'integració (ms) des de l'últim log
        self.ms_pub = []
        self.rajos = []
        self.n_occ = self.n_free = 0

        qos_px4 = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             history=HistoryPolicy.KEEP_LAST, depth=1)
        qos_map = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             history=HistoryPolicy.KEEP_LAST, depth=1)
        self.create_subscription(PointCloud2, p['cloud_topic'], self._on_cloud,
                                 qos_profile_sensor_data, raw=True)
        if p['use_radar']:
            self.create_subscription(PointCloud2, p['radar_topic'], self._on_radar,
                                     qos_profile_sensor_data, raw=True)
            self.pub_radar_occ = self.create_publisher(PointCloud2, TOPIC_RADAR_OCC, qos_map)
            self.pub_radar_map = self.create_publisher(PointCloud2, TOPIC_RADAR_MAP, 5)
            self.pub_fov = self.create_publisher(Marker, TOPIC_RADAR_FOV, 5)
        if p['smoke_filter']:
            self.pub_smoke = self.create_publisher(PointCloud2, TOPIC_SMOKE_PTS, 5)
        self.create_subscription(PoseWithCovarianceStamped, TOPIC_POSE, self._on_pose, 10,
                                 raw=True)
        self.create_subscription(VehicleAttitude, TOPIC_ATTITUDE, self._on_attitude, qos_px4,
                                 raw=True)
        self.pub_grid = self.create_publisher(UInt8MultiArray, TOPIC_GRID, qos_map)
        self.pub_occ = self.create_publisher(PointCloud2, TOPIC_OCCUPIED, qos_map)
        self.create_timer(1.0 / p['rate'], self._on_timer)
        self.create_timer(1.0 / p['publish_rate'], self._publish)
        if p['log_period'] > 0:
            self.create_timer(p['log_period'], self._log)

        nz, ny, nx = self.map.shape
        self.get_logger().info(
            f'Mapa 3D {nx}x{ny}x{nz} vòxels de {self.map.res} m (origen {tuple(self.map.origin)}), '
            f"{p['cloud_topic']} sencer 1/{self.stride}, abast {p['max_range']} m, "
            f"integra a {p['rate']} Hz -> {TOPIC_GRID}, {TOPIC_OCCUPIED} a {p['publish_rate']} Hz; "
            f"detector de fum {'SÍ' if p['smoke_filter'] else 'no'}, radar "
            f"{p['radar_topic'] + ' (2 capes, D7)' if p['use_radar'] else 'no'}")

    # ------------------------------------------------------------ entrades

    # Només guarden bytes: deserialitzar costa i només cal 2 cops per segon (vegeu capçalera).

    def _on_pose(self, raw):
        self.pose = (raw, time.monotonic())

    def _on_attitude(self, raw):
        self.att = (raw, time.monotonic())

    def _on_cloud(self, raw):
        # Pose i actitud D'AQUEST moment (no les de quan es processi).
        self.snapshot = (raw, self.pose, self.att, time.monotonic())

    def _on_radar(self, raw):
        self.radar_q.append((raw, self.pose, self.att, time.monotonic()))

    # ------------------------------------------------------------ integració

    def _skip(self, motiu):
        self.n_skipped[motiu] = self.n_skipped.get(motiu, 0) + 1

    def _pose_valida(self, pose, att, t, que):
        """(R map<-cos, posició, q PX4) si la pose i l'actitud són recents i el dron no està
        massa inclinat; si no, None (i es compta el motiu)."""
        if pose is None or att is None:
            self._skip(f'{que}: sense /px4/pose o actitud')
            return None
        if t - pose[1] > self.p['max_age'] or t - att[1] > self.p['max_age']:
            self._skip(f"{que}: pose o actitud > {self.p['max_age']} s")
            return None
        q = deserialize_message(att[0], VehicleAttitude).q
        roll, pitch = roll_pitch_flu_from_px4_q(q)
        if abs(roll) > self.max_tilt or abs(pitch) > self.max_tilt:
            self._skip(f'{que}: dron massa inclinat')
            return None
        pos = deserialize_message(pose[0], PoseWithCovarianceStamped).pose.pose.position
        return rot_enu_flu_from_px4_q(q), np.array([pos.x, pos.y, pos.z]), q

    def _on_timer(self):
        t0 = time.perf_counter()
        fet = self._integra_lidar()
        if self.p['use_radar']:
            fet = self._integra_radar() or fet
        if fet:
            self.ms_int.append((time.perf_counter() - t0) * 1000.0)

    def _integra_lidar(self):
        if self.snapshot is None:
            self._skip('sense núvol nou')
            return False
        raw_cloud, pose, att, t_cloud = self.snapshot
        self.snapshot = None             # cada núvol s'integra com a molt un cop
        v = self._pose_valida(pose, att, t_cloud, 'LiDAR')
        if v is None:
            return False
        R, pos, _ = v
        msg = deserialize_message(raw_cloud, PointCloud2)
        xyz = xyz_from_buffer(msg.data, msg.point_step, _offsets_xyz(msg))
        classes = None
        if self.p['smoke_filter']:
            # El detector necessita el núvol SENCER i ordenat (veïns de la imatge de distàncies)
            cl, usada = classify_cloud(xyz, _intensity(msg), msg.height, msg.width, P_FUSIO)
            if usada:
                classes = cl[::self.stride]
            else:
                self.n_sense_intensitat += 1
        xyz = xyz[::self.stride]
        fin = np.isfinite(xyz).all(axis=1)
        punts, origen = lidar_to_map(xyz[fin], R, pos)
        if classes is not None:
            classes = classes[fin]
            self.n_clean += int((classes == 0).sum())
            self.n_low += int((classes == 1).sum())
            self.n_smoke += int((classes == SMOKE).sum())
            if self.p['smoke_filter']:
                self.pub_smoke.publish(point_cloud2.create_cloud_xyz32(
                    Header(stamp=msg.header.stamp, frame_id='map'),
                    punts[classes == SMOKE].astype(np.float32)))
        n, _, _ = self.map.integrate_lidar(origen, punts, classes, max_range=self.p['max_range'])
        self.rajos.append(n)
        self.n_updates += 1
        return True

    def _integra_radar(self):
        """Totes les escombrades de radar arribades des de l'última integració (10 Hz -> ~5)."""
        fet = False
        darrera = None
        while self.radar_q:
            raw, pose, att, t = self.radar_q.popleft()
            v = self._pose_valida(pose, att, t, 'radar')
            if v is None:
                continue
            R, pos, q = v
            msg = deserialize_message(raw, PointCloud2)
            offs = {f.name: f.offset for f in msg.fields}
            xyz, _, _ = unpack_radar_points(msg.data, msg.point_step, offs)
            xyz = xyz[radar_fov_mask(xyz, P_FUSIO)]
            pm, om = radar_to_map(xyz, R, pos)
            _, nc = self.map.integrate_radar(om, pm)
            self.cleared += nc
            self.n_radar += 1
            darrera = (msg.header.stamp, pm, pos, q)
            fet = True
        if darrera is not None:
            stamp, pm, pos, q = darrera
            h = Header(stamp=stamp, frame_id='map')
            self.pub_radar_map.publish(point_cloud2.create_cloud_xyz32(h, pm.astype(np.float32)))
            m = Marker(header=h, ns='radar_fov', id=0, type=Marker.LINE_LIST, action=Marker.ADD)
            m.pose.position.x, m.pose.position.y, m.pose.position.z = (float(v) for v in pos)
            qx, qy, qz, qw = quat_px4_to_enu_flu(q)
            m.pose.orientation.x, m.pose.orientation.y = qx, qy
            m.pose.orientation.z, m.pose.orientation.w = qz, qw
            m.scale.x = 0.03
            m.color.r, m.color.g, m.color.b, m.color.a = 0.0, 0.9, 1.0, 0.6
            m.points = self.fov_pts
            self.pub_fov.publish(m)
        return fet

    # ------------------------------------------------------------ sortides

    def _publish(self):
        t0 = time.perf_counter()
        header = Header(stamp=self.get_clock().now().to_msg(), frame_id='map')
        g, pts, radar_pts = self.map.outputs(self.p['occ_th'])     # UN sol càlcul de L_fused
        msg = UInt8MultiArray()
        msg.layout.dim = [MultiArrayDimension(label=lab, size=size, stride=stride)
                          for lab, size, stride in self.meta]
        msg.layout.data_offset = 0
        msg.data = array.array('B', g.tobytes())
        self.pub_grid.publish(msg)
        self.pub_occ.publish(point_cloud2.create_cloud_xyz32(header, pts))
        if self.p['use_radar']:
            self.pub_radar_occ.publish(point_cloud2.create_cloud_xyz32(header, radar_pts))
        self.ms_pub.append((time.perf_counter() - t0) * 1000.0)
        self.n_occ, self.n_free = int((g == OCCUPIED).sum()), int((g == FREE).sum())

    def _log(self):
        def mm(v):
            return f'{np.mean(v):.1f}/{np.max(v):.1f}' if v else '-'
        text = (f'integracions={self.n_updates}  rajos/escombrada={mm(self.rajos)}  '
                f'integrar ms mitjana/màx={mm(self.ms_int)}  publicar ms={mm(self.ms_pub)}  '
                f'vòxels ocupats={self.n_occ} lliures={self.n_free}')
        if self.p['smoke_filter']:
            tot = max(1, self.n_clean + self.n_low + self.n_smoke)
            text += (f'  punts net/feble/fum={self.n_clean}/{self.n_low}/{self.n_smoke} '
                     f'({100.0 * self.n_smoke / tot:.1f} % fum)  vòxels sospitosos='
                     f'{self.map.suspect_count()}')
            if self.n_sense_intensitat:
                text += f'  núvols SENSE senyal d\'intensitat={self.n_sense_intensitat}'
        if self.p['use_radar']:
            text += (f'  radar escombrades={self.n_radar}  netejats (D7)={self.cleared}  '
                     f'confirmats radar={len(self.map._radar_conf_idx())}')
        if self.n_skipped:
            text += '  saltades: ' + ', '.join(f'{k}: {v}' for k, v in self.n_skipped.items())
        self.get_logger().info(text)
        self.n_skipped, self.ms_int, self.ms_pub, self.rajos = {}, [], [], []
        self.n_clean = self.n_low = self.n_smoke = self.n_sense_intensitat = 0
        self.n_radar = self.cleared = 0


def main(args=None):
    rclpy.init(args=args)
    node = Mapper3D()
    spin_events(node)   # EventsExecutor + tancament segur (DIARI §57)


if __name__ == '__main__':
    main()
