"""Monitor de l'EKF: el "jutge" que compara l'estimació amb la realitat (Gazebo).

Va en un node SEPARAT de l'EKF perquè el cervell no vegi mai la realitat.

Entrades: /ekf/pose (PoseWithCovarianceStamped), /ground_truth/pose (PoseStamped)
Sortides: /ekf/path, /ground_truth/path (nav_msgs/Path) per veure les trajectòries a RViz2/Foxglove
Log cada segon:
  - error de posició (m) i de yaw (°), i les 2σ que declara l'EKF;
  - NEES (si l'EKF és coherent: mitjana ≈ 3, i < 7.81 el 95 % de les vegades);
  - resum acumulat: RMS i màxim de l'error, i % de mostres dins de l'el·lipse del 95 %.

Ús:
  ros2 run drone_slam_nav ekf_monitor
"""
import math

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.time import Time

from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Path

from .frames import yaw_from_quaternion
from .odometry import covariance_ros_to_3x3, pose_error_nees

CHI2_3DOF_95 = 7.815
TOPIC_EKF_POSE = '/ekf/pose'
TOPIC_GROUND_TRUTH = '/ground_truth/pose'


def _xyyaw(pose):
    q = pose.orientation
    return pose.position.x, pose.position.y, yaw_from_quaternion(q.x, q.y, q.z, q.w)


class EkfMonitor(Node):

    def __init__(self):
        super().__init__('ekf_monitor')
        self.declare_parameter('max_age', 0.2)        # s: realitat més vella que això no es compara
        self.declare_parameter('path_step', 0.05)     # m entre punts de les trajectòries
        self.declare_parameter('path_max', 5000)      # punts màxims per trajectòria
        self.max_age = self.get_parameter('max_age').value
        self.path_step = self.get_parameter('path_step').value
        self.path_max = self.get_parameter('path_max').value

        self.real = None          # (PoseStamped, instant de recepció)
        self.ultim = None         # (exy, eth, nees, sigma) de l'última comparació
        self.errs_xy, self.errs_th, self.nees = [], [], []

        self.path_ekf = Path()
        self.path_real = Path()
        self.path_ekf.header.frame_id = self.path_real.header.frame_id = 'map'

        self.create_subscription(PoseStamped, TOPIC_GROUND_TRUTH, self._on_real, 10)
        self.create_subscription(PoseWithCovarianceStamped, TOPIC_EKF_POSE, self._on_ekf, 10)
        self.pub_path_ekf = self.create_publisher(Path, '/ekf/path', 10)
        self.pub_path_real = self.create_publisher(Path, '/ground_truth/path', 10)
        self.create_timer(1.0, self._log)
        self.create_timer(0.5, self._publish_paths)

    def _on_real(self, msg):
        self.real = (msg, self.get_clock().now())
        self._append(self.path_real, msg)

    def _on_ekf(self, msg):
        est = PoseStamped(header=msg.header, pose=msg.pose.pose)
        self._append(self.path_ekf, est)
        if self.real is None:
            return
        real_msg, rebut = self.real
        if (self.get_clock().now() - rebut).nanoseconds * 1e-9 > self.max_age:
            return

        sigma = covariance_ros_to_3x3(msg.pose.covariance)
        exy, eth, nees = pose_error_nees(_xyyaw(msg.pose.pose), _xyyaw(real_msg.pose), sigma)
        self.errs_xy.append(exy)
        self.errs_th.append(eth)
        self.nees.append(nees)
        self.ultim = (exy, eth, nees, sigma)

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
        for path, pub in ((self.path_ekf, self.pub_path_ekf), (self.path_real, self.pub_path_real)):
            path.header.stamp = stamp
            pub.publish(path)

    def _log(self):
        if self.ultim is None:
            self.get_logger().warn(f'Esperant {TOPIC_EKF_POSE} i {TOPIC_GROUND_TRUTH} recents')
            return
        exy, eth, nees, s = self.ultim
        dos_sigma_xy = 2.0 * math.sqrt(max(s[0, 0], s[1, 1]))
        dos_sigma_th = math.degrees(2.0 * math.sqrt(s[2, 2]))
        rms_xy = math.sqrt(np.mean(np.square(self.errs_xy)))
        rms_th = math.degrees(math.sqrt(np.mean(np.square(self.errs_th))))
        max_xy = max(self.errs_xy)
        max_th = math.degrees(max(abs(e) for e in self.errs_th))
        dins = 100.0 * np.mean(np.array(self.nees) < CHI2_3DOF_95)
        self.get_logger().info(
            f'error xy {exy:5.3f} m (2σ {dos_sigma_xy:5.3f}) | yaw {math.degrees(eth):6.2f}° '
            f'(2σ {dos_sigma_th:5.2f}°) | NEES {nees:5.2f} || n={len(self.nees)}: '
            f'RMS xy {rms_xy:5.3f} m (màx {max_xy:4.2f}), RMS yaw {rms_th:5.2f}° (màx {max_th:4.1f}°), '
            f'NEES mitjà {np.mean(self.nees):5.2f}, '
            f'dins 95 %: {dins:4.1f} %')


def main(args=None):
    rclpy.init(args=args)
    node = EkfMonitor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
