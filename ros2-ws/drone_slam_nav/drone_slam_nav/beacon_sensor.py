"""Sensor simulat de balises: mesures (r, phi) amb soroll Q a partir de la pose REAL.

Entrada:  /ground_truth/pose   (geometry_msgs/PoseStamped, ENU; el publica `ground_truth`)
          config/beacons.yaml  (posicions de les balises, ENU)
Sortida:  /beacons/measurements (std_msgs/Float64MultiArray)
          data = [id_0, r_0, phi_0, id_1, r_1, phi_1, ...]  (-, m, rad)
          id = índex de la balisa dins del YAML. Només hi van les balises VISTES
          (ara totes; més endavant camp de visió/abast). Llegir-lo amb unpack_measurements().
          layout.dim[0] = 'beacon' (N balises vistes), layout.dim[1] = 'id_r_phi' (3 valors).
          phi és relatiu al rumb del dron (positiu = a l'esquerra, antihorari).
          /beacons/markers (visualization_msgs/MarkerArray, 1 Hz): columnes i noms per a RViz2.

Ús:
  ros2 run drone_slam_nav beacon_sensor
  ros2 run drone_slam_nav beacon_sensor --ros-args -p sigma_r:=0.1 -p sigma_phi_deg:=2.0
"""
import math

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Float64MultiArray, MultiArrayDimension
from visualization_msgs.msg import Marker, MarkerArray

from .beacons import (column_center_z, default_config_path, landmarks_xy, load_beacons,
                      pack_measurements, simulate_measurements)
from .frames import yaw_from_quaternion

TOPIC_GROUND_TRUTH = '/ground_truth/pose'
TOPIC_MEASUREMENTS = '/beacons/measurements'


class BeaconSensor(Node):

    def __init__(self):
        super().__init__('beacon_sensor')

        self.declare_parameter('config', '')            # buit = beacons.yaml del paquet
        self.declare_parameter('rate', 5.0)             # Hz
        self.declare_parameter('sigma_r', 0.05)         # m
        self.declare_parameter('sigma_phi_deg', 1.0)    # graus
        self.declare_parameter('seed', -1)              # -1 = aleatori cada execució

        path = self.get_parameter('config').value or default_config_path()
        rate = self.get_parameter('rate').value
        sigma_r = self.get_parameter('sigma_r').value
        sigma_phi = math.radians(self.get_parameter('sigma_phi_deg').value)
        seed = self.get_parameter('seed').value

        cfg = load_beacons(path)
        self.cfg = cfg
        self.noms = [b['name'] for b in cfg['beacons']]
        self.landmarks = landmarks_xy(cfg)
        self.Q = np.diag([sigma_r**2, sigma_phi**2])
        self.rng = np.random.default_rng(None if seed < 0 else seed)

        self.pose = None   # (x, y, yaw) REAL en ENU
        self.create_subscription(PoseStamped, TOPIC_GROUND_TRUTH, self._on_pose, 10)
        self.pub = self.create_publisher(Float64MultiArray, TOPIC_MEASUREMENTS, 10)
        self.pub_markers = self.create_publisher(MarkerArray, '/beacons/markers', 10)
        self.markers = self._build_markers()
        self.create_timer(1.0 / rate, self._tick)
        self.create_timer(1.0, self._log)

        self.get_logger().info(f'{len(self.landmarks)} balises de {path}; '
                               f'Q = diag({sigma_r:.3f} m, {math.degrees(sigma_phi):.2f}°)^2; '
                               f'{rate:.1f} Hz -> {TOPIC_MEASUREMENTS}')

    def _on_pose(self, msg):
        p, q = msg.pose.position, msg.pose.orientation
        self.pose = (p.x, p.y, yaw_from_quaternion(q.x, q.y, q.z, q.w))

    def _tick(self):
        if self.pose is None:
            return
        # De moment es veuen totes les balises (ids 0..N-1). Aquí aniria el filtre de
        # camp de visió / abast màxim quan el fem més realista.
        self.ultims_ids = list(range(len(self.landmarks)))
        visibles = [self.landmarks[i] for i in self.ultims_ids]
        self.ultimes = simulate_measurements(*self.pose, visibles, self.Q, self.rng)

        n = len(self.ultims_ids)
        msg = Float64MultiArray()
        msg.layout.dim = [
            MultiArrayDimension(label='beacon', size=n, stride=3 * n),
            MultiArrayDimension(label='id_r_phi', size=3, stride=3),
        ]
        msg.data = pack_measurements(self.ultims_ids, self.ultimes)
        self.pub.publish(msg)

    def _build_markers(self):
        col = self.cfg['column']
        z = column_center_z(self.cfg)
        markers = MarkerArray()
        for i, b in enumerate(self.cfg['beacons']):
            for tipus in (Marker.CYLINDER, Marker.TEXT_VIEW_FACING):
                m = Marker()
                m.header.frame_id = 'map'
                m.ns = 'beacons' if tipus == Marker.CYLINDER else 'beacon_names'
                m.id = i
                m.type = tipus
                m.action = Marker.ADD
                m.pose.position.x, m.pose.position.y = b['x'], b['y']
                m.pose.orientation.w = 1.0
                m.color.r, m.color.g, m.color.b = b['color']
                m.color.a = 0.8
                if tipus == Marker.CYLINDER:
                    m.pose.position.z = z
                    m.scale.x = m.scale.y = 2.0 * col['radius']
                    m.scale.z = col['height']
                else:
                    m.pose.position.z = z + col['height'] / 2.0 + 0.5
                    m.scale.z = 0.6
                    m.text = f"[{i}] {b['name']}"
                markers.markers.append(m)
        return markers

    def _log(self):
        stamp = self.get_clock().now().to_msg()
        for m in self.markers.markers:
            m.header.stamp = stamp
        self.pub_markers.publish(self.markers)
        if self.pose is None:
            self.get_logger().warn(f'Esperant {TOPIC_GROUND_TRUTH} (està corrent ground_truth?)')
            return
        if not hasattr(self, 'ultimes'):
            return
        x, y, yaw = self.pose
        text = ' | '.join(f'[{i}] {self.noms[i]}: r={z[0, 0]:5.2f} m φ={math.degrees(z[1, 0]):7.1f}°'
                          for i, z in zip(self.ultims_ids, self.ultimes))
        self.get_logger().info(f'Pose real ({x:5.2f}, {y:5.2f}, {math.degrees(yaw):6.1f}°) -> {text}')


def main(args=None):
    rclpy.init(args=args)
    node = BeaconSensor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
