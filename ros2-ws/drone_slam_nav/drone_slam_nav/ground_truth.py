"""Pose REAL del dron (Gazebo) publicada a ROS 2 + comparació del yaw amb PX4.

Per què no ros_gz_bridge: en convertir gz.msgs.Pose_V a tf2_msgs/TFMessage es perden els
noms dels objectes. Aquí llegim Gazebo directament (gz.transport13) i filtrem pel nom del model.

Publica:
  /ground_truth/pose  (geometry_msgs/PoseStamped, frame 'map' = ENU del món Gazebo)
Mostra cada `log_period` s: yaw Gazebo, yaw PX4 (convertit a ENU) i la diferència.

Ús:
  ros2 run drone_slam_nav ground_truth
"""
import math
import os
import threading
import time

# Gazebo (start_sim.sh) corre amb GZ_IP=127.0.0.1; sense això no el trobem.
# S'ha de fixar ABANS d'importar gz.transport13.
os.environ.setdefault('GZ_IP', '127.0.0.1')

import rclpy  # noqa: E402
from rclpy.executors import ExternalShutdownException  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy  # noqa: E402

from geometry_msgs.msg import PoseStamped  # noqa: E402
from px4_msgs.msg import VehicleLocalPosition  # noqa: E402

from gz.msgs10.pose_v_pb2 import Pose_V  # noqa: E402
from gz.transport13 import Node as GzNode  # noqa: E402

from .ekf import angle_wrap  # noqa: E402
from .frames import ned_to_enu, yaw_from_quaternion, yaw_ned_to_enu  # noqa: E402

TOPIC_LOCAL_POSITION = '/fmu/out/vehicle_local_position_v1'
TOPIC_GROUND_TRUTH = '/ground_truth/pose'


class GroundTruth(Node):

    def __init__(self):
        super().__init__('ground_truth')

        self.declare_parameter('world', 'baylands')
        self.declare_parameter('model', 'x500_depth_0')
        self.declare_parameter('rate', 50.0)        # Hz de publicació a ROS 2
        self.declare_parameter('log_period', 1.0)   # s entre línies de comparació
        self.declare_parameter('timeout', 0.5)      # s sense dades de Gazebo -> no publicar

        world = self.get_parameter('world').value
        self.model = self.get_parameter('model').value
        rate = self.get_parameter('rate').value
        log_period = self.get_parameter('log_period').value
        self.timeout = self.get_parameter('timeout').value

        qos_px4 = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             history=HistoryPolicy.KEEP_LAST,
                             depth=1)
        self.create_subscription(VehicleLocalPosition, TOPIC_LOCAL_POSITION,
                                 self._on_px4_position, qos_px4)
        self.pub_pose = self.create_publisher(PoseStamped, TOPIC_GROUND_TRUTH, 10)

        # El callback de Gazebo corre en un fil propi de gz-transport: guardem només
        # l'última pose (protegida amb un lock) i publiquem des dels timers de ROS 2.
        self._lock = threading.Lock()
        self._gz_pose = None   # (x, y, z, qx, qy, qz, qw) en ENU del món
        self._gz_time = None   # time.monotonic() de l'última pose rebuda
        self._px4 = None

        self._gz_node = GzNode()
        gz_topic = f'/world/{world}/pose/info'
        self._gz_node.subscribe(Pose_V, gz_topic, self._on_gz_poses)

        self.create_timer(1.0 / rate, self._publish)
        self.create_timer(log_period, self._log_comparison)
        self.get_logger().info(f"Escoltant Gazebo '{gz_topic}' (model '{self.model}') "
                               f'-> {TOPIC_GROUND_TRUTH}')

    # ------------------------------------------------------------ callbacks

    def _on_gz_poses(self, msg):
        for pose in msg.pose:
            if pose.name == self.model:
                p, q = pose.position, pose.orientation
                with self._lock:
                    self._gz_pose = (p.x, p.y, p.z, q.x, q.y, q.z, q.w)
                    self._gz_time = time.monotonic()
                return

    def _on_px4_position(self, msg):
        self._px4 = msg

    # ------------------------------------------------------------ timers

    def _fresh_pose(self):
        """Última pose de Gazebo, o None si no n'ha arribat cap en `timeout` segons.

        Si Gazebo s'atura no hem de continuar publicant l'última pose com si fos actual.
        """
        with self._lock:
            gz, t = self._gz_pose, self._gz_time
        if gz is None or time.monotonic() - t > self.timeout:
            return None
        return gz

    def _publish(self):
        gz = self._fresh_pose()
        if gz is None:
            return
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        (msg.pose.position.x, msg.pose.position.y, msg.pose.position.z,
         msg.pose.orientation.x, msg.pose.orientation.y,
         msg.pose.orientation.z, msg.pose.orientation.w) = gz
        self.pub_pose.publish(msg)

    def _log_comparison(self):
        gz = self._fresh_pose()
        px4 = self._px4
        if gz is None or px4 is None:
            self.get_logger().warn(f'Sense dades recents: Gazebo={"OK" if gz else "NO"}, '
                                   f'PX4={"OK" if px4 else "NO"} (no es publica la pose real)')
            return

        yaw_gz = yaw_from_quaternion(*gz[3:])
        yaw_px4 = yaw_ned_to_enu(px4.heading)
        x_px4, y_px4, _ = ned_to_enu(px4.x, px4.y, px4.z)
        dyaw = math.degrees(angle_wrap(yaw_px4 - yaw_gz))

        self.get_logger().info(
            f'ENU  Gazebo: ({gz[0]:6.2f}, {gz[1]:6.2f}) yaw {math.degrees(yaw_gz):7.1f}° | '
            f'PX4: ({x_px4:6.2f}, {y_px4:6.2f}) yaw {math.degrees(yaw_px4):7.1f}° | '
            f'dyaw(PX4-Gz) {dyaw:6.1f}°  '
            f'[heading_good={px4.heading_good_for_control}]')


def main(args=None):
    rclpy.init(args=args)
    node = GroundTruth()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
