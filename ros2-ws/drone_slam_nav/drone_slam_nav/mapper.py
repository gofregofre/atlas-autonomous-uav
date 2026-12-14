"""Node mapper: mapa d'ocupació 2D a partir de la càmera de profunditat i la pose de l'EKF.

IMPORTANT ("cervell"): el mapa es construeix amb la pose ESTIMADA (/ekf/pose), mai amb
/ground_truth. Si l'EKF s'equivoca, el mapa sortirà desplaçat o borrós: és el que passaria
en un dron real.

Entrades:
  /depth_camera/points        (sensor_msgs/PointCloud2, camera_link en FLU; via ros_gz_bridge)
  /ekf/pose                   (x, y, yaw estimats + altitud de PX4)
  /fmu/out/vehicle_attitude   (només roll i pitch: per anivellar el núvol)

Cada 1/rate s (2 Hz): últim núvol -> base_link -> anivellat -> franja d'alçada -> escàner
(r, phi) -> GridMap2D.update(x, y, yaw, escàner).

Publica:
  /map                (nav_msgs/OccupancyGrid, frame 'map', 0..100 o -1 = desconegut)
  /depth_scan/points  (sensor_msgs/PointCloud2, frame 'map': on toca cada raig de l'escàner)

Ús:
  ros2 run drone_slam_nav mapper
"""
import math

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_sensor_data)

from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid
from px4_msgs.msg import VehicleAttitude
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2
from std_msgs.msg import Header

from .depth_scan import CAMERA_OFFSET, camera_to_body, level_points, points_to_scan
from .frames import roll_pitch_flu_from_px4_q, yaw_from_quaternion
from .grid_map import GridMap2D, grid_origin_xy, occupancy_values

TOPIC_CLOUD = '/depth_camera/points'
TOPIC_EKF_POSE = '/ekf/pose'
TOPIC_ATTITUDE = '/fmu/out/vehicle_attitude'
TOPIC_MAP = '/map'
TOPIC_SCAN = '/depth_scan/points'


class Mapper(Node):

    def __init__(self):
        super().__init__('mapper')

        self.declare_parameter('rate', 2.0)              # Hz d'actualització del mapa
        self.declare_parameter('publish_rate', 1.0)      # Hz de publicació de /map
        self.declare_parameter('size_m', 30.0)           # mapa quadrat de size_m x size_m
        self.declare_parameter('resolution', 0.1)        # m per cel·la
        self.declare_parameter('z_min', -0.5)            # franja d'alçada respecte del dron (m)
        self.declare_parameter('z_max', 0.5)
        self.declare_parameter('fov_deg', 70.0)          # una mica menys que els 73° del sensor
        self.declare_parameter('n_bins', 140)            # sectors de l'escàner (0.5° cadascun)
        self.declare_parameter('min_range', 0.3)         # m
        self.declare_parameter('max_range', 8.0)         # m (més lluny: massa incert)
        self.declare_parameter('stride', 2)              # 1 de cada `stride` files i columnes
        self.declare_parameter('min_altitude', 1.0)      # m; més avall veuria el terra
        self.declare_parameter('max_tilt_deg', 20.0)     # no mapejar amb el dron massa inclinat
        self.declare_parameter('max_sigma_theta_deg', 5.0)  # no mapejar si l'EKF dubta del yaw

        # Fase 27: d'on ve la pose estimada (/px4/pose sense GPS ni balises)
        self.declare_parameter('pose_topic', TOPIC_EKF_POSE)
        p = {n: self.get_parameter(n).value for n in [
            'rate', 'publish_rate', 'size_m', 'resolution', 'z_min', 'z_max', 'fov_deg',
            'n_bins', 'min_range', 'max_range', 'stride', 'min_altitude', 'max_tilt_deg',
            'max_sigma_theta_deg']}
        self.p = p
        self.pose_topic = str(self.get_parameter('pose_topic').value)
        self.fov = math.radians(p['fov_deg'])
        self.max_tilt = math.radians(p['max_tilt_deg'])
        self.max_sigma_theta = math.radians(p['max_sigma_theta_deg'])

        n = int(round(p['size_m'] / p['resolution']))
        self.grid = GridMap2D(files=n, columnes=n, resolucio=p['resolution'],
                              origen_cela=(n // 2, n // 2))

        self.pose = None        # última /ekf/pose (x, y, yaw, z, sigma_yaw)
        self.roll_pitch = None  # últim (roll, pitch) FLU de PX4
        self.snapshot = None    # (núvol, pose, roll_pitch) de l'últim núvol rebut
        self.n_updates = 0
        self.n_skipped = {}

        qos_px4 = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             history=HistoryPolicy.KEEP_LAST, depth=1)
        qos_map = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             history=HistoryPolicy.KEEP_LAST, depth=1)
        self.create_subscription(PointCloud2, TOPIC_CLOUD, self._on_cloud, qos_profile_sensor_data)
        self.create_subscription(PoseWithCovarianceStamped, self.pose_topic, self._on_pose, 10)
        self.create_subscription(VehicleAttitude, TOPIC_ATTITUDE, self._on_attitude, qos_px4)
        self.pub_map = self.create_publisher(OccupancyGrid, TOPIC_MAP, qos_map)
        self.pub_scan = self.create_publisher(PointCloud2, TOPIC_SCAN, 10)
        self.create_timer(1.0 / p['rate'], self._on_timer)
        self.create_timer(1.0 / p['publish_rate'], self._publish_map)
        self.create_timer(5.0, self._log)

        self.get_logger().info(
            f"Mapa {n}x{n} cel·les de {p['resolution']} m (±{p['size_m'] / 2:.0f} m), "
            f"franja z=[{p['z_min']}, {p['z_max']}] m, abast {p['max_range']} m, "
            f"actualització a {p['rate']} Hz -> {TOPIC_MAP}")

    # ------------------------------------------------------------ entrades

    def _on_pose(self, msg):
        q = msg.pose.pose.orientation
        sigma_yaw = math.sqrt(max(msg.pose.covariance[35], 0.0))
        self.pose = (msg.pose.pose.position.x, msg.pose.pose.position.y,
                     yaw_from_quaternion(q.x, q.y, q.z, q.w), msg.pose.pose.position.z,
                     sigma_yaw)

    def _on_attitude(self, msg):
        self.roll_pitch = roll_pitch_flu_from_px4_q(msg.q)

    def _on_cloud(self, msg):
        # Guardem el núvol amb la pose i l'actitud D'AQUEST moment (no les de quan es processi).
        if self.pose is not None and self.roll_pitch is not None:
            self.snapshot = (msg, self.pose, self.roll_pitch)

    # ------------------------------------------------------------ mapa

    def _skip(self, motiu):
        self.n_skipped[motiu] = self.n_skipped.get(motiu, 0) + 1

    def _on_timer(self):
        if self.snapshot is None:
            self._skip('sense dades (núvol, /ekf/pose o actitud)')
            return
        msg, (x, y, yaw, z, sigma_yaw), (roll, pitch) = self.snapshot
        self.snapshot = None          # cada núvol s'integra com a molt una vegada

        if z < self.p['min_altitude']:
            self._skip(f"altitud < {self.p['min_altitude']} m")
            return
        if abs(roll) > self.max_tilt or abs(pitch) > self.max_tilt:
            self._skip('dron massa inclinat')
            return
        if sigma_yaw > self.max_sigma_theta:
            self._skip('EKF amb yaw incert')
            return

        s = self.p['stride']
        xyz = point_cloud2.read_points_numpy(msg, field_names=('x', 'y', 'z'))
        if msg.height > 1:          # núvol organitzat (imatge): podem saltar files i columnes
            xyz = xyz.reshape(msg.height, msg.width, 3)[::s, ::s].reshape(-1, 3)

        punts = level_points(camera_to_body(xyz, CAMERA_OFFSET), roll, pitch)
        scan = points_to_scan(punts, z_min=self.p['z_min'], z_max=self.p['z_max'],
                              fov=self.fov, n_bins=self.p['n_bins'],
                              min_range=self.p['min_range'], max_range=self.p['max_range'])
        self.grid.update(x, y, yaw, scan, max_range=self.p['max_range'])
        self.n_updates += 1
        self._publish_scan(scan, x, y, yaw, z)

    # ------------------------------------------------------------ sortides

    def _publish_scan(self, scan, x, y, yaw, z):
        hits = scan[np.isfinite(scan[:, 0])]
        ang = yaw + hits[:, 1]
        pts = np.column_stack([x + hits[:, 0] * np.cos(ang), y + hits[:, 0] * np.sin(ang),
                               np.full(len(hits), z)]).astype(np.float32)
        header = self._header()
        self.pub_scan.publish(point_cloud2.create_cloud_xyz32(header, pts))

    def _publish_map(self):
        msg = OccupancyGrid()
        msg.header = self._header()
        msg.info.map_load_time = msg.header.stamp
        msg.info.resolution = float(self.grid.res)
        msg.info.width = self.grid.columnes
        msg.info.height = self.grid.files
        msg.info.origin.position.x, msg.info.origin.position.y = grid_origin_xy(self.grid)
        msg.info.origin.orientation.w = 1.0
        msg.data = occupancy_values(self.grid).tolist()
        self.pub_map.publish(msg)

    def _header(self):
        return Header(stamp=self.get_clock().now().to_msg(), frame_id='map')

    def _log(self):
        valors = occupancy_values(self.grid)
        ocupades = int((valors > 65).sum())
        lliures = int(((valors >= 0) & (valors < 35)).sum())
        text = (f'actualitzacions={self.n_updates}  cel·les ocupades={ocupades} '
                f'lliures={lliures}')
        if self.n_skipped:
            text += '  saltades: ' + ', '.join(f'{k}: {v}' for k, v in self.n_skipped.items())
            self.n_skipped = {}
        self.get_logger().info(text)


def main(args=None):
    rclpy.init(args=args)
    node = Mapper()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
