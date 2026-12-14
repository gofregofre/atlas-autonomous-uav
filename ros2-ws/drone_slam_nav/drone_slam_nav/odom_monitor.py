"""Monitor de l'odometria LiDAR (KISS-ICP): el "jutge" que la compara amb la realitat.

Va en un node SEPARAT: usa la realitat NOMÉS per puntuar. Res del que publica
el pot llegir cap node "cervell" (només serveix per a RViz2 i per al log).

Entrades:
  /kiss/odometry      nav_msgs/Odometry: pose del LiDAR en `odom_lidar`
                      (stamp = el de l'escaneig, temps de simulació de Gazebo)
  /ground_truth/pose  PoseStamped 50 Hz: pose de `base_link` en `map` (ENU),
                      amb stamp de rellotge real
  /lidar3d/points     PointCloud2: NOMÉS es llegeix header.stamp per saber quan
                      ha arribat cada escaneig (les dades no es toquen)

Sortides (només per a RViz2, frame `map`):
  /odom_monitor/path_est, /odom_monitor/path_real   trajectòries estimada i real
  /odom_monitor/pose_est                            pose estimada (base_link)
  /odom_monitor/cloud_map   núvol sense terra (`cloud_topic`) col·locat amb la pose ESTIMADA
                            del LiDAR (T_map_odom · T_kiss): si l'estimació és bona, els punts
                            cauen sobre els obstacles reals (/obstacles/markers)

Alçada (`z_source`): 'kiss' = la de KISS-ICP (sense terra la perd: −1,4 m en l'enlairament);
'px4' = la de PX4 (/fmu/out/vehicle_local_position_v1, EKF2; amb GPS actiu fusiona baròmetre i
GPS, sense GPS serà només el baròmetre). És el que farà el sistema final: x, y, yaw del LiDAR i
z de PX4. S'aplica a la pose estimada, a la trajectòria, al núvol de RViz2 i a l'error z.

Mesures:
  - ancoratge: amb la primera mostra vàlida, T_map_odom = anchor_odom(T_gt, T_kiss);
    a partir d'aleshores T_est = odom_to_body(T_map_odom, T_kiss) (lidar_odom.py)
  - error xy/z/yaw cada missatge d'odometria; RMS i màxims acumulats
  - deriva = 100·error_xy/distància real recorreguda ("m per cada 100 m")
  - latència KISS = temps entre l'arribada del núvol i la del missatge d'odometria

Ús:
  ros2 run drone_slam_nav odom_monitor --ros-args -p csv:=/tmp/odom.csv
"""
import math
from collections import deque

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_sensor_data)

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from px4_msgs.msg import VehicleLocalPosition
from sensor_msgs.msg import PointCloud2

from .ground_filter import xyz_from_buffer
from .lidar_odom import (anchor_odom, odom_to_body, pose_error, pose_to_transform,
                         rot_to_quat, with_z, yaw_from_rot)
from .stabilize import rotate_points, write_xyz

TOPIC_ODOM = '/kiss/odometry'
TOPIC_GROUND_TRUTH = '/ground_truth/pose'
TOPIC_POINTS = '/lidar3d/points'
TOPIC_PX4_POS = '/fmu/out/vehicle_local_position_v1'


def _stamp_key(stamp):
    return (stamp.sec, stamp.nanosec)


class OdomMonitor(Node):

    def __init__(self):
        super().__init__('odom_monitor')
        self.declare_parameter('max_age', 0.1)       # s: realitat més llunyana no es compara
        self.declare_parameter('log_period', 2.0)    # s entre línies de log
        self.declare_parameter('dist_step', 0.01)    # m: pas mínim per acumular distància real
        self.declare_parameter('path_step', 0.05)    # m entre punts de les trajectòries
        self.declare_parameter('path_max', 5000)     # punts màxims per trajectòria
        self.declare_parameter('csv', '')            # fitxer de sortida ('' = no)
        self.declare_parameter('odom_topic', TOPIC_ODOM)  # /lidar_odom/odometry si s'estabilitza
        self.declare_parameter('cloud_topic', '/lidar3d/points_filtered')  # núvol per a RViz2
        self.declare_parameter('cloud_period', 0.2)  # s entre núvols a RViz2 (0 = cap)
        self.declare_parameter('z_source', 'kiss')   # 'kiss' o 'px4' (vegeu el docstring)
        self.declare_parameter('max_z_age', 0.5)     # s: alçada de PX4 més vella = no es fa servir
        self.max_age = self.get_parameter('max_age').value
        self.max_z_age = self.get_parameter('max_z_age').value
        self.log_period = self.get_parameter('log_period').value
        self.dist_step = self.get_parameter('dist_step').value
        self.path_step = self.get_parameter('path_step').value
        self.path_max = self.get_parameter('path_max').value

        self.arrivals = {}               # (sec, nanosec) del núvol -> instant d'arribada
        self.reals = deque()             # (instant d'arribada, T_gt) dels últims 2 s
        self.T_map_odom = None           # ancoratge (fins que no hi és, no hi ha error)
        self.t0 = None                   # instant de l'ancoratge
        self.ref_dist = None             # última posició real per acumular distància
        self.dist = 0.0
        self.errs_xy, self.errs_z, self.errs_yaw = [], [], []
        self.lats = []                   # latències KISS (ms)
        self.sense_nuvol = 0             # odometries sense núvol corresponent
        self.skipped = 0                 # odometries sense realitat prou propera
        self.n_odom_period = 0           # missatges d'odometria des de l'últim log

        self.z_px4 = None                # (instant d'arribada, z ENU de base_link)
        self.sense_z = 0                 # mostres sense alçada de PX4 recent (es queda la de KISS)
        self.z_source = self.get_parameter('z_source').value
        if self.z_source not in ('kiss', 'px4'):
            raise ValueError(f"z_source ha de ser 'kiss' o 'px4', no {self.z_source!r}")
        self.clouds = {}                 # (sec, nanosec) -> PointCloud2 (per a RViz2)
        self.cloud_period = self.get_parameter('cloud_period').value
        self.t_cloud = None              # última publicació de /odom_monitor/cloud_map

        self.path_est = Path()
        self.path_real = Path()
        self.path_est.header.frame_id = self.path_real.header.frame_id = 'map'

        csv = self.get_parameter('csv').value
        self.csv = open(csv, 'w', encoding='utf-8') if csv else None
        if self.csv:
            self.csv.write('t,dist,exy,ez,eyaw_deg,lat_ms,xr,yr,zr,xe,ye,ze\n')

        self.create_subscription(Odometry, self.get_parameter('odom_topic').value,
                                 self._on_odom, 10)
        self.create_subscription(PoseStamped, TOPIC_GROUND_TRUTH, self._on_real, 10)
        self.create_subscription(PointCloud2, TOPIC_POINTS, self._on_cloud,
                                 qos_profile_sensor_data)
        self.pub_path_est = self.create_publisher(Path, '/odom_monitor/path_est', 10)
        self.pub_path_real = self.create_publisher(Path, '/odom_monitor/path_real', 10)
        if self.z_source == 'px4':
            qos_px4 = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                 history=HistoryPolicy.KEEP_LAST, depth=1)
            self.create_subscription(VehicleLocalPosition, TOPIC_PX4_POS, self._on_px4_pos,
                                     qos_px4)
        self.pub_pose_est = self.create_publisher(PoseStamped, '/odom_monitor/pose_est', 10)
        self.pub_cloud = self.create_publisher(PointCloud2, '/odom_monitor/cloud_map', 2)
        if self.cloud_period > 0.0:
            self.create_subscription(PointCloud2, self.get_parameter('cloud_topic').value,
                                     self._on_cloud_vis, qos_profile_sensor_data)
        self.create_timer(self.log_period, self._log)
        self.create_timer(0.5, self._publish_paths)

    def _on_cloud(self, msg):
        now = self.get_clock().now()
        self.arrivals[_stamp_key(msg.header.stamp)] = now
        talla = now.nanoseconds - int(5e9)
        self.arrivals = {k: v for k, v in self.arrivals.items()
                         if v.nanoseconds > talla}

    def _on_px4_pos(self, msg):
        if msg.z_valid:
            self.z_px4 = (self.get_clock().now(), -float(msg.z))   # NED (avall) -> ENU (amunt)

    def _z_recent(self, now):
        """Alçada de PX4 si és recent; si no, None."""
        if self.z_px4 is None or (now - self.z_px4[0]).nanoseconds * 1e-9 > self.max_z_age:
            return None
        return self.z_px4[1]

    def _on_cloud_vis(self, msg):
        self.clouds[_stamp_key(msg.header.stamp)] = msg
        if len(self.clouds) > 20:
            self.clouds.pop(next(iter(self.clouds)))

    def _publish_cloud(self, stamp, T_map_lidar, now):
        """Núvol del LiDAR en `map` amb la pose estimada (màx 1 cada cloud_period s)."""
        if self.cloud_period <= 0.0 or (
                self.t_cloud is not None
                and (now - self.t_cloud).nanoseconds * 1e-9 < self.cloud_period):
            return
        msg = self.clouds.get(stamp)
        if msg is None:
            return
        off = {f.name: f.offset for f in msg.fields}
        offsets = (off['x'], off['y'], off['z'])
        data = bytes(msg.data)
        xyz = rotate_points(xyz_from_buffer(data, msg.point_step, offsets), T_map_lidar[:3, :3])
        out = PointCloud2(height=msg.height, width=msg.width, fields=msg.fields,
                          is_bigendian=msg.is_bigendian, point_step=msg.point_step,
                          row_step=msg.row_step, is_dense=msg.is_dense)
        out.header.frame_id = 'map'
        out.header.stamp = now.to_msg()
        out.data = write_xyz(data, msg.point_step, xyz + T_map_lidar[:3, 3], offsets)
        self.pub_cloud.publish(out)
        self.t_cloud = now

    def _on_real(self, msg):
        now = self.get_clock().now()
        p, q = msg.pose.position, msg.pose.orientation
        T_gt = pose_to_transform([p.x, p.y, p.z], [q.x, q.y, q.z, q.w])
        self.reals.append((now, T_gt))
        while self.reals and (now - self.reals[0][0]).nanoseconds > int(2e9):
            self.reals.popleft()
        if self.ref_dist is None:
            self.ref_dist = T_gt[:3, 3].copy()
        d = float(np.linalg.norm(T_gt[:3, 3] - self.ref_dist))
        if d > self.dist_step:
            self.dist += d
            self.ref_dist = T_gt[:3, 3].copy()
        self._append(self.path_real, msg)

    def _on_odom(self, msg):
        now = self.get_clock().now()
        self.n_odom_period += 1
        stamp = _stamp_key(msg.header.stamp)
        if stamp in self.arrivals:
            t_scan = self.arrivals[stamp]
            self.lats.append((now - t_scan).nanoseconds * 1e-6)
        else:
            t_scan = now
            self.sense_nuvol += 1
        if not self.reals:
            return
        t_real, T_gt = min(self.reals, key=lambda r: abs((r[0] - t_scan).nanoseconds))
        if abs((t_real - t_scan).nanoseconds) * 1e-9 > self.max_age:
            self.skipped += 1
            return

        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        T_kiss = pose_to_transform([p.x, p.y, p.z], [q.x, q.y, q.z, q.w])
        if self.T_map_odom is None:
            self.T_map_odom = anchor_odom(T_gt, T_kiss)
            self.t0 = now
            yaw = math.degrees(yaw_from_rot(T_gt[:3, :3]))
            x, y, z = T_gt[:3, 3]
            self.get_logger().info(
                f'Ancorat: pose real x {x:.3f} y {y:.3f} z {z:.3f} m, yaw {yaw:.1f}°')
            return

        T_est = odom_to_body(self.T_map_odom, T_kiss)
        T_map_lidar = self.T_map_odom @ T_kiss
        if self.z_source == 'px4':
            z = self._z_recent(now)
            if z is None:
                self.sense_z += 1
            else:
                dz_corr = z - T_est[2, 3]
                T_est = with_z(T_est, z)
                T_map_lidar = with_z(T_map_lidar, T_map_lidar[2, 3] + dz_corr)
        dxy, dz, dyaw = pose_error(T_est, T_gt)
        self.errs_xy.append(dxy)
        self.errs_z.append(dz)
        self.errs_yaw.append(dyaw)
        if self.csv:
            t = (now - self.t0).nanoseconds * 1e-9
            xr, yr, zr = T_gt[:3, 3]
            xe, ye, ze = T_est[:3, 3]
            lat = self.lats[-1] if self.lats else float('nan')
            self.csv.write(f'{t:.3f},{self.dist:.3f},{dxy:.4f},{dz:.4f},'
                           f'{math.degrees(dyaw):.4f},{lat:.2f},'
                           f'{xr:.4f},{yr:.4f},{zr:.4f},{xe:.4f},{ye:.4f},{ze:.4f}\n')
        est_msg = PoseStamped()
        est_msg.header.frame_id = 'map'
        est_msg.header.stamp = now.to_msg()
        est_msg.pose.position.x, est_msg.pose.position.y, est_msg.pose.position.z = T_est[:3, 3]
        (est_msg.pose.orientation.x, est_msg.pose.orientation.y,
         est_msg.pose.orientation.z, est_msg.pose.orientation.w) = rot_to_quat(T_est[:3, :3])
        self._append(self.path_est, est_msg)
        self.pub_pose_est.publish(est_msg)
        self._publish_cloud(stamp, T_map_lidar, now)

    def _append(self, path, msg):
        p = msg.pose.position
        if path.poses:
            q = path.poses[-1].pose.position
            if math.hypot(p.x - q.x, p.y - q.y) < self.path_step:
                return
        path.poses.append(msg)
        if len(path.poses) > self.path_max:
            del path.poses[0]

    def _publish_paths(self):
        stamp = self.get_clock().now().to_msg()
        for path, pub in ((self.path_est, self.pub_path_est),
                          (self.path_real, self.pub_path_real)):
            path.header.stamp = stamp
            pub.publish(path)

    def _resum(self):
        """Línia amb les xifres acumulades ('' si encara no hi ha dades)."""
        if not self.errs_xy:
            return ''
        rms_xy = math.sqrt(np.mean(np.square(self.errs_xy)))
        rms_yaw = math.degrees(math.sqrt(np.mean(np.square(self.errs_yaw))))
        return (f'n={len(self.errs_xy)}: RMS xy {rms_xy:5.3f} m (màx {max(self.errs_xy):4.2f}), '
                f'RMS yaw {rms_yaw:5.2f}° (màx {math.degrees(max(abs(e) for e in self.errs_yaw)):4.1f}°), '
                f'màx |dz| {max(abs(e) for e in self.errs_z):4.2f} m')

    def _log(self):
        if self.T_map_odom is None:
            self.get_logger().warn(f"Esperant ancoratge: calen {TOPIC_ODOM}, "
                                   f"{TOPIC_GROUND_TRUTH} i {TOPIC_POINTS} recents")
            return
        if not self.errs_xy:
            self.get_logger().warn('Ancorat però encara sense cap comparació vàlida')
            return
        exy, ez, eyaw = self.errs_xy[-1], self.errs_z[-1], self.errs_yaw[-1]
        deriva = f'{100.0 * exy / self.dist:5.1f} m/100 m' if self.dist > 5.0 else '-'
        lat = ''
        if self.lats:
            lat = (f'latència KISS mitja {np.mean(self.lats):5.1f} ms '
                   f'(màx {max(self.lats):5.1f})')
        rate = self.n_odom_period / self.log_period
        self.n_odom_period = 0
        self.get_logger().info(
            f'error xy {exy:5.3f} m | z {ez:+6.3f} m | yaw {math.degrees(eyaw):6.2f}° | '
            f'dist {self.dist:5.1f} m, deriva {deriva} | {self._resum()} | '
            f'{lat} | {rate:4.1f} Hz | omesos: {self.skipped} velles, '
            f'{self.sense_nuvol} sense núvol'
            + (f' | z de PX4 (sense: {self.sense_z})' if self.z_source == 'px4' else ''))

    def summary(self):
        """Línia final en aturar (Ctrl+C) i tancament del csv."""
        self.get_logger().info(
            f'RESUM FINAL: dist {self.dist:.2f} m | {self._resum() or "sense dades"} | '
            f'latència mitja {np.mean(self.lats):.1f} ms' if self.lats else
            'RESUM FINAL: sense dades')
        if self.csv:
            self.csv.close()


def main(args=None):
    rclpy.init(args=args)
    node = OdomMonitor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.summary()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
