"""Node lidar_stabilizer (Fita 5a): núvol estabilitzat amb l'actitud de PX4 per a KISS-ICP.

Abans de KISS-ICP:
  /lidar3d/points_filtered (marc del LiDAR) + /fmu/out/vehicle_attitude
    -> /lidar3d/points_stabilized : p_S = R_SL · p_L  (anivellat i amb el yaw "aturat")
Després de KISS-ICP:
  /kiss/odometry (pose del marc S) -> /lidar_odom/odometry : T_odom_L = T_kiss · R_SL
  (R_SL de cada núvol es guarda pel seu segell i s'aparella amb l'odometria del mateix segell)

Per què i per què el bucle amb PX4 no la contamina: docs a stabilize.py i DIARI_ERRORS §11.
Sense actitud de PX4 recent el núvol NO es passa (es descarta i s'avisa): un núvol sense
estabilitzar entraria al mapa de KISS-ICP girat respecte dels altres i hi quedaria com un
"fantasma" que estira l'ICP (passava amb els 2 primers núvols: DIARI_ERRORS §12).

Ús:
  ros2 run drone_slam_nav lidar_stabilizer
"""
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_sensor_data)

from nav_msgs.msg import Odometry
from px4_msgs.msg import VehicleAttitude
from sensor_msgs.msg import PointCloud2

from .ground_filter import xyz_from_buffer
from .lidar_odom import pose_to_transform, rot_to_quat
from .stabilize import rot_enu_flu_from_px4_q, rotate_points, unstabilize, write_xyz

TOPIC_ATTITUDE = '/fmu/out/vehicle_attitude'
TOPIC_ODOM_IN = '/kiss/odometry'
TOPIC_ODOM_OUT = '/lidar_odom/odometry'
TOPIC_OUT = '/lidar3d/points_stabilized'
FRAME_S = 'lidar3d_stab'
MAX_GUARDATS = 100            # rotacions guardades (10 s a 10 Hz)


class LidarStabilizer(Node):

    def __init__(self):
        super().__init__('lidar_stabilizer')
        self.declare_parameter('input', '/lidar3d/points_filtered')
        self.declare_parameter('max_attitude_age', 0.5)    # s
        self.declare_parameter('log_period', 10.0)         # s
        self.max_age = self.get_parameter('max_attitude_age').value

        self.R_att = None        # última rotació cos -> ENU de PX4
        self.t_att = None
        self.R_per_segell = {}   # segell del núvol -> R_SL aplicada
        self.st = self._stats_buides()

        qos_px4 = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             history=HistoryPolicy.KEEP_LAST, depth=1)
        entrada = self.get_parameter('input').value
        self.pub_cloud = self.create_publisher(PointCloud2, TOPIC_OUT, qos_profile_sensor_data)
        self.pub_odom = self.create_publisher(Odometry, TOPIC_ODOM_OUT, 10)
        self.create_subscription(PointCloud2, entrada, self._on_cloud, qos_profile_sensor_data)
        self.create_subscription(VehicleAttitude, TOPIC_ATTITUDE, self._on_attitude, qos_px4)
        self.create_subscription(Odometry, TOPIC_ODOM_IN, self._on_odom, 10)
        self.create_timer(self.get_parameter('log_period').value, self._log)
        self.get_logger().info(f'{entrada} -> {TOPIC_OUT} (actitud de PX4); '
                               f'{TOPIC_ODOM_IN} -> {TOPIC_ODOM_OUT} (gir desfet)')

    @staticmethod
    def _stats_buides():
        return {'n': 0, 'sense_actitud': 0, 'odom': 0, 'odom_sense_parella': 0, 'ms': [],
                't0': time.monotonic()}

    def _on_attitude(self, msg):
        self.R_att = rot_enu_flu_from_px4_q(msg.q)
        self.t_att = self.get_clock().now().nanoseconds * 1e-9

    def _on_cloud(self, msg):
        t0 = time.perf_counter()
        ara = self.get_clock().now().nanoseconds * 1e-9
        if self.R_att is None or ara - self.t_att > self.max_age:
            self.st['sense_actitud'] += 1
            return
        R = self.R_att
        segell = (msg.header.stamp.sec, msg.header.stamp.nanosec)
        self.R_per_segell[segell] = R
        if len(self.R_per_segell) > MAX_GUARDATS:
            self.R_per_segell.pop(next(iter(self.R_per_segell)))

        off = {f.name: f.offset for f in msg.fields}
        offsets = (off['x'], off['y'], off['z'])
        data = bytes(msg.data)
        xyz = xyz_from_buffer(data, msg.point_step, offsets)
        out = PointCloud2(header=msg.header, height=msg.height, width=msg.width, fields=msg.fields,
                          is_bigendian=msg.is_bigendian, point_step=msg.point_step,
                          row_step=msg.row_step, is_dense=msg.is_dense)
        out.header.frame_id = FRAME_S
        out.data = write_xyz(data, msg.point_step, rotate_points(xyz, R), offsets)
        self.pub_cloud.publish(out)
        self.st['n'] += 1
        self.st['ms'].append(1000.0 * (time.perf_counter() - t0))

    def _on_odom(self, msg):
        segell = (msg.header.stamp.sec, msg.header.stamp.nanosec)
        R = self.R_per_segell.pop(segell, None)
        if R is None:
            self.st['odom_sense_parella'] += 1
            return
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        T = unstabilize(pose_to_transform([p.x, p.y, p.z], [q.x, q.y, q.z, q.w]), R)
        out = Odometry(header=msg.header, child_frame_id='lidar3d_link')
        out.pose.pose.position.x, out.pose.pose.position.y, out.pose.pose.position.z = (
            float(v) for v in T[:3, 3])
        (out.pose.pose.orientation.x, out.pose.pose.orientation.y,
         out.pose.pose.orientation.z, out.pose.pose.orientation.w) = rot_to_quat(T[:3, :3])
        self.pub_odom.publish(out)
        self.st['odom'] += 1

    def _log(self):
        s = self.st
        dt = time.monotonic() - s['t0']
        if s['n'] == 0:
            self.get_logger().warn(f"Cap núvol publicat en {dt:.0f} s "
                                   f"({s['sense_actitud']} descartats per manca d'actitud de PX4)")
        else:
            ms = sorted(s['ms'])
            self.get_logger().info(
                f"núvols {s['n'] / dt:.1f} Hz (p50 {ms[len(ms) // 2]:.1f} ms, màx {ms[-1]:.1f} ms) | "
                f"odometria {s['odom'] / dt:.1f} Hz, sense parella {s['odom_sense_parella']}")
            if s['sense_actitud']:
                self.get_logger().warn(f"{s['sense_actitud']} núvols DESCARTATS "
                                       '(cap actitud de PX4 recent)')
        self.st = self._stats_buides()


def main(args=None):
    rclpy.init(args=args)
    node = LidarStabilizer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
