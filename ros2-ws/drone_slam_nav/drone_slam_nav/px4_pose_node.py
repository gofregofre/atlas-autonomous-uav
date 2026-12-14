"""Node px4_pose (Fita 5a, Fase 27): la pose de l'EKF2 de PX4 en el format de /ekf/pose.

  /fmu/out/vehicle_odometry (NED, ~100 Hz)  ->  /px4/pose (PoseWithCovarianceStamped, ENU, 'map')

Sense GPS ni balises, és la pose que han de fer servir mapper, planner_node i path_follower
(paràmetre pose_topic:=/px4/pose). Conversió i seguretat (NaN -> σ enorme) a px4_pose.py.
Només ESCOLTA PX4: no hi envia res.

Paràmetres: rate (20.0 Hz, màxim de publicació), log_period (10.0 s, σ al log; 0 = mai).
"""
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from geometry_msgs.msg import PoseWithCovarianceStamped
from px4_msgs.msg import VehicleOdometry

from .px4_pose import odometry_to_pose_enu, pose_valida, sigmes_de_cov36

TOPIC_ODOMETRY = '/fmu/out/vehicle_odometry'
TOPIC_POSE = '/px4/pose'


class Px4PoseNode(Node):

    def __init__(self):
        super().__init__('px4_pose')
        self.declare_parameter('rate', 20.0)
        self.declare_parameter('log_period', 10.0)
        self.periode = 1.0 / float(self.get_parameter('rate').value)
        self.log_period = float(self.get_parameter('log_period').value)
        qos_px4 = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             history=HistoryPolicy.KEEP_LAST, depth=1)
        self.pub = self.create_publisher(PoseWithCovarianceStamped, TOPIC_POSE, 10)
        self.create_subscription(VehicleOdometry, TOPIC_ODOMETRY, self._on_odom, qos_px4)
        self.t_pub = None
        self.t_log = None
        self.n_rebuts = 0
        self.n_publicats = 0
        self.n_invalids = 0
        self.get_logger().info(f'{TOPIC_ODOMETRY} -> {TOPIC_POSE} (màx {1.0 / self.periode:.0f} Hz)')

    def _ara(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_odom(self, msg):
        self.n_rebuts += 1
        ara = self._ara()
        if self.t_pub is not None and ara - self.t_pub < self.periode * 0.9:
            return
        if msg.pose_frame != VehicleOdometry.POSE_FRAME_NED or not pose_valida(msg.position, msg.q):
            self.n_invalids += 1
            return
        p, q, cov = odometry_to_pose_enu(msg.position, msg.q, msg.position_variance,
                                         msg.orientation_variance)
        out = PoseWithCovarianceStamped()
        out.header.stamp = self.get_clock().now().to_msg()
        out.header.frame_id = 'map'
        out.pose.pose.position.x, out.pose.pose.position.y, out.pose.pose.position.z = p
        (out.pose.pose.orientation.x, out.pose.pose.orientation.y,
         out.pose.pose.orientation.z, out.pose.pose.orientation.w) = q
        out.pose.covariance = cov
        self.pub.publish(out)
        self.t_pub = ara
        self.n_publicats += 1
        if self.log_period > 0 and (self.t_log is None or ara - self.t_log > self.log_period):
            s_xy, s_yaw = sigmes_de_cov36(cov)
            self.get_logger().info(f'ENU ({p[0]:.2f}, {p[1]:.2f}, {p[2]:.2f}) m  σxy {s_xy:.3f} m  '
                                   f'σyaw {math.degrees(s_yaw):.2f}°  (rebuts {self.n_rebuts}, '
                                   f'publicats {self.n_publicats}, invàlids {self.n_invalids})')
            self.t_log = ara


def main(args=None):
    rclpy.init(args=args)
    node = Px4PoseNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
