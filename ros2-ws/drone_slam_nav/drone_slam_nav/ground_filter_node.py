"""Node ground_filter (Fita 5a): treu el terra del núvol del LiDAR 3D abans de KISS-ICP.

Entrades:
  /lidar3d/points            (PointCloud2, marc lidar3d_link, 10 Hz; del pont de Gazebo o d'un rosbag)
  /fmu/out/vehicle_attitude  (PX4; només roll i pitch, per anivellar)
Sortida:
  /lidar3d/points_filtered   (PointCloud2: els MATEIXOS punts, marc i camps, sense terra ni ±inf)

Regla (ground_filter.keep_mask): es conserva un punt si és finit i, en el marc anivellat del
LiDAR, z > z_min (per defecte −1,0 m). Si no hi ha actitud de PX4 o té més de `max_attitude_age`
s (p. ex. en reproduir un rosbag que no la té), s'anivella amb roll = pitch = 0 i s'avisa.
Els núvols amb el mateix segell que l'anterior (dos ponts alhora) es descarten.

Ús:
  ros2 run drone_slam_nav ground_filter
  ros2 run drone_slam_nav ground_filter --ros-args -p z_min:=-1.0
  ros2 run drone_slam_nav ground_filter --ros-args -p input:=/lidar3d/points_degraded
  (Fita 5d, correcció D2: amb fum, KISS-ICP ha de rebre el núvol DEGRADAT, no el net)
"""
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_sensor_data)

from px4_msgs.msg import VehicleAttitude
from sensor_msgs.msg import PointCloud2

from .frames import roll_pitch_flu_from_px4_q
from .ground_filter import keep_mask, select_points, xyz_from_buffer

TOPIC_IN = '/lidar3d/points'
TOPIC_OUT = '/lidar3d/points_filtered'
TOPIC_ATTITUDE = '/fmu/out/vehicle_attitude'


class GroundFilter(Node):

    def __init__(self):
        super().__init__('ground_filter')
        self.declare_parameter('z_min', -1.0)              # m, respecte del LiDAR anivellat
        self.declare_parameter('use_attitude', True)
        self.declare_parameter('max_attitude_age', 0.5)    # s
        self.declare_parameter('log_period', 10.0)         # s
        self.declare_parameter('input', TOPIC_IN)          # 5d (D2): /lidar3d/points_degraded
        self.topic_in = self.get_parameter('input').value
        self.z_min = self.get_parameter('z_min').value
        self.use_att = self.get_parameter('use_attitude').value
        self.max_age = self.get_parameter('max_attitude_age').value

        self.roll_pitch = None   # (roll, pitch) FLU de PX4
        self.t_att = None        # instant de recepció (s, rellotge del node)
        self.ultim_segell = None
        self.st = self._stats_buides()

        qos_px4 = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             history=HistoryPolicy.KEEP_LAST, depth=1)
        # KISS-ICP se subscriu amb SensorDataQoS (BEST_EFFORT): publicar igual
        self.pub = self.create_publisher(PointCloud2, TOPIC_OUT, qos_profile_sensor_data)
        self.create_subscription(PointCloud2, self.topic_in, self._on_cloud,
                                 qos_profile_sensor_data)
        if self.use_att:
            self.create_subscription(VehicleAttitude, TOPIC_ATTITUDE, self._on_attitude, qos_px4)
        self.create_timer(self.get_parameter('log_period').value, self._log)
        self.get_logger().info(f'{self.topic_in} -> {TOPIC_OUT}: fora els punts amb z anivellada '
                               f'< {self.z_min} m respecte del LiDAR i els no finits; '
                               f'anivellar amb PX4: {"sí" if self.use_att else "no"}')

    @staticmethod
    def _stats_buides():
        return {'n': 0, 'repetits': 0, 'sense_actitud': 0, 'punts': 0, 'conservats': 0,
                'ms': [], 't0': time.monotonic()}

    def _on_attitude(self, msg):
        self.roll_pitch = roll_pitch_flu_from_px4_q(msg.q)
        self.t_att = self.get_clock().now().nanoseconds * 1e-9

    def _actitud(self):
        """(roll, pitch) a fer servir: el de PX4 si és recent; si no, (0, 0)."""
        ara = self.get_clock().now().nanoseconds * 1e-9
        if self.roll_pitch is not None and ara - self.t_att <= self.max_age:
            return self.roll_pitch, True
        return (0.0, 0.0), False

    def _on_cloud(self, msg):
        segell = (msg.header.stamp.sec, msg.header.stamp.nanosec)
        if segell == self.ultim_segell:
            self.st['repetits'] += 1
            return
        self.ultim_segell = segell
        t0 = time.perf_counter()

        off = {f.name: f.offset for f in msg.fields}
        data = bytes(msg.data)
        xyz = xyz_from_buffer(data, msg.point_step, (off['x'], off['y'], off['z']))
        (roll, pitch), amb_actitud = self._actitud()
        mask = keep_mask(xyz, roll, pitch, self.z_min)
        n_ok = int(mask.sum())

        out = PointCloud2(header=msg.header, height=1, width=n_ok, fields=msg.fields,
                          is_bigendian=msg.is_bigendian, point_step=msg.point_step,
                          row_step=msg.point_step * n_ok, is_dense=True)
        out.data = select_points(data, msg.point_step, mask)
        self.pub.publish(out)

        self.st['n'] += 1
        self.st['sense_actitud'] += 0 if amb_actitud else 1
        self.st['punts'] += len(xyz)
        self.st['conservats'] += n_ok
        self.st['ms'].append(1000.0 * (time.perf_counter() - t0))

    def _log(self):
        s = self.st
        dt = time.monotonic() - s['t0']
        if s['n'] == 0:
            self.get_logger().warn(f'Cap núvol a {self.topic_in} en {dt:.0f} s')
        else:
            ms = sorted(s['ms'])
            self.get_logger().info(
                f"{s['n'] / dt:.1f} Hz | conservats {100.0 * s['conservats'] / max(s['punts'], 1):.1f} % "
                f"({s['conservats'] / s['n']:.0f} de {s['punts'] / s['n']:.0f} punts/núvol) | "
                f"càlcul p50 {ms[len(ms) // 2]:.1f} ms, màx {ms[-1]:.1f} ms | "
                f"repetits descartats {s['repetits']}")
            if s['sense_actitud']:
                self.get_logger().warn(f"{s['sense_actitud']} de {s['n']} núvols anivellats amb "
                                       f'roll = pitch = 0 (sense actitud de PX4 recent)')
        self.st = self._stats_buides()


def main(args=None):
    rclpy.init(args=args)
    node = GroundFilter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
