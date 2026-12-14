"""Node EKF: el "cervell" que estima la pose 2D del dron (x, y, theta) en ENU.

IMPORTANT: aquest node NO llegeix mai /ground_truth/pose. Només veu el que tindria un dron:
  - Predicció: odometria = increments de la pose de PX4 (/fmu/out/vehicle_local_position_v1)
    + soroll segons les alphas  ->  EKF.predict(trans, rot1, rot2)        (a `rate` Hz)
  - Correcció: /beacons/measurements ([id, r, phi] per balisa)  ->  EKF.correct(z, landmarks)
  - Soroll de procés R = diag(q_xy², q_xy², q_theta²)·dt: el que l'odometria NO explica
    (p. ex. la posició de PX4/GPS es desvia uns mm/s encara que el dron estigui quiet).
    Sense R, amb el dron quiet l'EKF es torna massa confiat (σ de mm amb errors de cm).

Inicialització: primera pose de PX4 amb incertesa gran en el yaw (PX4 té biaix de yaw).

Publica:
  /ekf/pose  (geometry_msgs/PoseWithCovarianceStamped, frame 'map' = ENU del món)

Ús:
  ros2 run drone_slam_nav ekf_node
"""
import math

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from geometry_msgs.msg import PoseWithCovarianceStamped
from px4_msgs.msg import VehicleLocalPosition
from std_msgs.msg import Float64MultiArray

from .beacons import default_config_path, landmarks_xy, load_beacons, unpack_measurements
from .ekf import EKF
from .frames import ned_to_enu, yaw_ned_to_enu
from .odometry import add_odometry_noise, covariance_3x3_to_ros, odometry_from_poses

TOPIC_LOCAL_POSITION = '/fmu/out/vehicle_local_position_v1'
TOPIC_MEASUREMENTS = '/beacons/measurements'
TOPIC_EKF_POSE = '/ekf/pose'


class EkfNode(Node):

    def __init__(self):
        super().__init__('ekf_node')

        self.declare_parameter('config', '')
        self.declare_parameter('rate', 10.0)                              # Hz de predicció
        # Alphas de DRON (veure odometry.py): (a1 rot<-rot, a2 rot<-trans, a3 trans<-trans,
        # a4 trans<-rot). Les del codi original (0.05, 0.06, 0.02, 0.01) són de robot amb rodes.
        self.declare_parameter('alphas', [1e-5, 5e-4, 0.01, 1e-5])
        self.declare_parameter('sigma_r', 0.05)          # m    (ha de coincidir amb beacon_sensor)
        self.declare_parameter('sigma_phi_deg', 1.0)     # graus (ídem)
        self.declare_parameter('sigma0_xy', 0.5)         # m, incertesa inicial de posició
        self.declare_parameter('sigma0_theta_deg', 45.0) # graus, incertesa inicial de yaw
        self.declare_parameter('min_trans', 0.005)       # m, per sota: dron quiet
        self.declare_parameter('q_xy', 0.03)             # m/√s, soroll de procés en x, y
        self.declare_parameter('q_theta_deg', 1.0)       # °/√s, soroll de procés en yaw
        self.declare_parameter('seed', -1)

        path = self.get_parameter('config').value or default_config_path()
        rate = self.get_parameter('rate').value
        self.alphas = tuple(self.get_parameter('alphas').value)
        sigma_r = self.get_parameter('sigma_r').value
        sigma_phi = math.radians(self.get_parameter('sigma_phi_deg').value)
        self.sigma0_xy = self.get_parameter('sigma0_xy').value
        self.sigma0_theta = math.radians(self.get_parameter('sigma0_theta_deg').value)
        self.min_trans = self.get_parameter('min_trans').value
        seed = self.get_parameter('seed').value
        self.q_xy = self.get_parameter('q_xy').value
        self.q_theta = math.radians(self.get_parameter('q_theta_deg').value)

        self.landmarks = landmarks_xy(load_beacons(path))
        self.Q = np.diag([sigma_r**2, sigma_phi**2])
        self.rng = np.random.default_rng(None if seed < 0 else seed)

        self.ekf = None          # es crea amb la primera pose vàlida de PX4
        self.px4_pose = None     # última pose PX4 (x, y, theta, z) en ENU
        self.odo_prev = None     # pose PX4 de l'últim predict
        self.t_prev = None       # instant (s) de l'últim predict
        self.n_correccions = 0

        qos_px4 = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             history=HistoryPolicy.KEEP_LAST,
                             depth=1)
        self.create_subscription(VehicleLocalPosition, TOPIC_LOCAL_POSITION, self._on_px4, qos_px4)
        self.create_subscription(Float64MultiArray, TOPIC_MEASUREMENTS, self._on_measurements, 10)
        self.pub = self.create_publisher(PoseWithCovarianceStamped, TOPIC_EKF_POSE, 10)
        self.create_timer(1.0 / rate, self._on_timer)
        self.create_timer(1.0, self._log)

        self.get_logger().info(f'EKF: {len(self.landmarks)} balises, alphas={self.alphas}, '
                               f'Q=diag({sigma_r} m, {math.degrees(sigma_phi):.1f}°)^2, '
                               f'predicció a {rate:.0f} Hz -> {TOPIC_EKF_POSE}')

    # ------------------------------------------------------------ entrades

    def _on_px4(self, msg):
        if not msg.xy_valid:
            return
        x, y, z = ned_to_enu(msg.x, msg.y, msg.z)
        self.px4_pose = (x, y, yaw_ned_to_enu(msg.heading), z)

        if self.ekf is None:
            sigma0 = np.diag([self.sigma0_xy**2, self.sigma0_xy**2, self.sigma0_theta**2])
            self.ekf = EKF(mu0=self.px4_pose[:3], sigma0=sigma0, alphas=self.alphas, Q=self.Q)
            self.odo_prev = self.px4_pose
            self.t_prev = self._now_s()
            self.get_logger().info(f'EKF inicialitzat amb la pose de PX4 ({x:.2f}, {y:.2f}, '
                                   f'{math.degrees(self.px4_pose[2]):.1f}°) '
                                   f'± ({self.sigma0_xy} m, {math.degrees(self.sigma0_theta):.0f}°)')

    def _on_measurements(self, msg):
        if self.ekf is None:
            return
        try:
            ids, z = unpack_measurements(msg.data)
        except ValueError as e:
            self.get_logger().warn(f'Mesura descartada: {e}')
            return
        valids = [(i, zi) for i, zi in zip(ids, z) if 0 <= i < len(self.landmarks)]
        if len(valids) != len(ids):
            self.get_logger().warn(f'ids de balisa desconeguts: {ids}')
        if not valids:
            return

        # Primer portem la predicció fins ara, perquè la mesura és d'aquest instant.
        self._predict()
        self.ekf.correct([zi for _, zi in valids], [self.landmarks[i] for i, _ in valids])
        self.n_correccions += 1
        self._publish()

    # ------------------------------------------------------------ EKF

    def _now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _predict(self):
        """Predict amb l'odometria acumulada des de l'últim predict (també si no s'ha mogut)."""
        if self.ekf is None or self.px4_pose is None:
            return
        rot1, trans, rot2 = odometry_from_poses(self.odo_prev, self.px4_pose, self.min_trans)
        self.odo_prev = self.px4_pose
        rot1, trans, rot2 = add_odometry_noise(rot1, trans, rot2, self.alphas, self.rng)

        ara = self._now_s()
        dt = min(max(ara - self.t_prev, 0.0), 1.0)
        self.t_prev = ara
        self.ekf.R = np.diag([self.q_xy**2, self.q_xy**2, self.q_theta**2]) * dt
        self.ekf.predict(trans, rot1, rot2)

    def _on_timer(self):
        self._predict()
        self._publish()

    def _publish(self):
        if self.ekf is None:
            return
        mu, sigma = self.ekf.mu, self.ekf.sigma
        theta = float(mu[2, 0])

        msg = PoseWithCovarianceStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.pose.pose.position.x = float(mu[0, 0])
        msg.pose.pose.position.y = float(mu[1, 0])
        msg.pose.pose.position.z = float(self.px4_pose[3])   # altitud: la de PX4 (2.5D)
        msg.pose.pose.orientation.z = math.sin(theta / 2.0)  # quaternió d'un gir pur en Z
        msg.pose.pose.orientation.w = math.cos(theta / 2.0)
        msg.pose.covariance = covariance_3x3_to_ros(sigma)
        self.pub.publish(msg)

    def _log(self):
        if self.ekf is None:
            self.get_logger().warn(f'Esperant una posició vàlida de PX4 a {TOPIC_LOCAL_POSITION}')
            return
        mu, s = self.ekf.mu, self.ekf.sigma
        self.get_logger().info(
            f'mu = ({mu[0, 0]:6.2f}, {mu[1, 0]:6.2f}, {math.degrees(mu[2, 0]):7.1f}°)  '
            f'σ = ({math.sqrt(s[0, 0]):.3f} m, {math.sqrt(s[1, 1]):.3f} m, '
            f'{math.degrees(math.sqrt(s[2, 2])):.2f}°)  correccions={self.n_correccions}')


def main(args=None):
    rclpy.init(args=args)
    node = EkfNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
