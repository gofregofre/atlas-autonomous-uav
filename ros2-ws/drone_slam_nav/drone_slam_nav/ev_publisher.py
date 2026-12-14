"""Node ev_publisher (Fita 5a, Fase 24): l'odometria LiDAR com a "visió externa" de PX4.

  /lidar_odom/odometry (pose del LiDAR, marc odom amb eixos ENU, segell de SIMULACIÓ)
  -> pose del cos (base_link = LiDAR − 0,33 m)
  -> ancoratge únic: el primer cop es desplaça perquè coincideixi amb la posició de l'EKF2
  -> NED / FRD (px4_ev.py)
  -> /fmu/in/vehicle_visual_odometry (px4_msgs/VehicleOdometry, pose_frame NED)

Rellotge: timestamp_sample = hora de ROS (µs) en què va ARRIBAR el núvol cru amb el mateix
segell (/lidar3d/points); l'agent XRCE el passa al rellotge de PX4 (px4_ev.ArrivalClock).
Variàncies: fixes per paràmetre (KISS-ICP publica sempre 0,1, que no vol dir res).
Velocitat: NaN (no l'enviem; l'EKF2 la ignora).

QUÈ EN FA PX4: res mentre EKF2_EV_CTRL = 0 (valor actual). PX4 rep el missatge (es veu amb
`px4-listener vehicle_visual_odometry`), però l'EKF2 només el fusiona amb els bits de
EKF2_EV_CTRL (0 posició horitzontal, 1 vertical, 2 velocitat, 3 yaw): Fase 25.
Requisits de l'EKF2 (llegits a PX4 1.18): mostres a < 200 ms entre elles per començar
(EV_MAX_INTERVAL), parada si passen 400 ms sense mostres, i una mostra s'ha de poder
col·locar dins dels darrers ~200 ms (EKF2_DELAY_MAX) o es descarta.

Porta EV (hot-standby, Fita 5b): cada missatge es publica SEMPRE també a `shadow_topic`
(l'ombra, mateix QoS que el tòpic de PX4), però a TOPIC_EV només si la porta EvGate és
oberta. La porta es controla amb `ev_gate_open` (estat inicial) i `gate_topic` (std_msgs/
Bool latched; '' = sense subscripció: la porta queda com diu ev_gate_open, exactament com
a la Fita 5a). Amb la porta tancada l'EKF2 no rep res però l'ombra deixa mesurar el que
s'hauria enviat.

Ús (només amb argument explícit al launch: fita5.launch.py ev:=true):
  ros2 run drone_slam_nav ev_publisher --ros-args -p pos_std:=0.1 -p yaw_std_deg:=2.0
"""
import time

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_sensor_data)

from nav_msgs.msg import Odometry
from px4_msgs.msg import VehicleOdometry
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool

from .ev_check import interp_at, percentile
from .lidar_odom import odom_to_body, pose_to_transform, rot_to_quat
from .px4_ev import (NAN3, ArrivalClock, EvGate, anchor_offset, local_position_ned_to_enu,
                     position_enu_to_ned, px4_variances, quat_enu_flu_to_px4, stamp_key)

TOPIC_EV = '/fmu/in/vehicle_visual_odometry'
TOPIC_PX4_ODOM = '/fmu/out/vehicle_odometry'


class EvPublisher(Node):

    def __init__(self):
        super().__init__('ev_publisher')
        self.declare_parameter('odom_topic', '/lidar_odom/odometry')
        self.declare_parameter('cloud_topic', '/lidar3d/points')   # núvol CRU: hora d'arribada
        self.declare_parameter('pos_std', 0.1)        # m, σ horitzontal
        self.declare_parameter('z_std', 1.0)          # m, σ vertical (la z de KISS no és fiable)
        self.declare_parameter('yaw_std_deg', 2.0)    # graus, σ del yaw
        self.declare_parameter('max_age', 0.3)        # s: mostra més vella -> no s'envia
        self.declare_parameter('anchor', True)        # ancorar a la posició de l'EKF2
        self.declare_parameter('log_period', 10.0)
        self.declare_parameter('ev_gate_open', True)   # porta EV: True = com a la Fita 5a
        self.declare_parameter('gate_topic', '')       # '' = sense subscripció (porta fixa)
        self.declare_parameter('shadow_topic', '/ev/shadow_odometry')
        g = self.get_parameter
        self.pos_var, self.ori_var = px4_variances(
            g('pos_std').value, np.radians(g('yaw_std_deg').value), z_std=g('z_std').value)
        self.max_age_us = int(g('max_age').value * 1e6)
        self.use_anchor = g('anchor').value

        self.clock_sync = ArrivalClock()
        self.offset_enu = None if self.use_anchor else [0.0, 0.0, 0.0]
        self.ekf_t, self.ekf_p = [], []               # EKF2: timestamp_sample (µs), pos. ENU
        self.st = self._stats_buides()

        self.gate = EvGate(bool(g('ev_gate_open').value))
        gate_topic = str(g('gate_topic').value)

        qos_px4 = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             history=HistoryPolicy.KEEP_LAST, depth=1)
        self.pub = self.create_publisher(VehicleOdometry, TOPIC_EV, qos_px4)
        self.pub_ombra = self.create_publisher(VehicleOdometry,
                                               g('shadow_topic').value, qos_px4)
        if gate_topic:
            qos_latched = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                                     durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                     history=HistoryPolicy.KEEP_LAST, depth=1)
            self.create_subscription(Bool, gate_topic, self._on_gate, qos_latched)
        self.create_subscription(PointCloud2, g('cloud_topic').value, self._on_cloud,
                                 qos_profile_sensor_data)
        self.create_subscription(Odometry, g('odom_topic').value, self._on_odom, 10)
        self.create_subscription(VehicleOdometry, TOPIC_PX4_ODOM, self._on_px4_odom, qos_px4)
        self.create_timer(g('log_period').value, self._log)
        self.get_logger().info(
            f"{g('odom_topic').value} -> {TOPIC_EV} (NED); σ xy {g('pos_std').value} m, "
            f"σ yaw {g('yaw_std_deg').value}°, ancoratge {'EKF2' if self.use_anchor else 'cap'}; "
            f"porta EV {'OBERTA' if self.gate.oberta else 'TANCADA'} "
            f"(gate_topic {gate_topic or 'cap'}, ombra {g('shadow_topic').value})")

    def _on_gate(self, msg):
        if self.gate.posa(msg.data):
            self.get_logger().info(f"porta EV {'OBERTA' if self.gate.oberta else 'TANCADA'} "
                                   f"(canvi {self.gate.canvis})")

    @staticmethod
    def _stats_buides():
        return {'n': 0, 'n_ombra': 0, 'vell': 0, 'sense_hora': 0, 'sense_ancora': 0,
                'lat_ms': [], 't0': time.monotonic()}

    def _now_us(self):
        return self.get_clock().now().nanoseconds // 1000

    def _on_cloud(self, msg):
        self.clock_sync.record(stamp_key(msg.header.stamp), self._now_us())

    def _on_px4_odom(self, msg):
        # només per ancorar: la posició de l'EKF2 (NED -> ENU) amb el seu instant de mostra
        self.ekf_t.append(int(msg.timestamp_sample))
        self.ekf_p.append(local_position_ned_to_enu(*msg.position))
        if len(self.ekf_t) > 300:                    # 3 s a 100 Hz
            del self.ekf_t[:100], self.ekf_p[:100]

    def _anchor(self, t_us, p_body):
        p_ekf = interp_at(self.ekf_t, self.ekf_p, t_us)
        if p_ekf is None and self.ekf_t and abs(t_us - self.ekf_t[-1]) < 50_000:
            p_ekf = self.ekf_p[-1]                    # l'EKF2 encara no ha arribat a t_us
        if p_ekf is None:
            return False
        self.offset_enu = anchor_offset(p_body, p_ekf)
        self.get_logger().info(
            'Ancorat a l\'EKF2: posició ENU ({:.3f}, {:.3f}, {:.3f}) m, desplaçament '
            '({:.3f}, {:.3f}, {:.3f}) m'.format(*p_ekf, *self.offset_enu))
        return True

    def _on_odom(self, msg):
        now = self._now_us()
        t_us = self.clock_sync.sample_time_us(stamp_key(msg.header.stamp))
        if t_us is None:
            self.st['sense_hora'] += 1
            return
        if now - t_us > self.max_age_us:
            self.st['vell'] += 1
            return
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        T_body = odom_to_body(np.eye(4), pose_to_transform([p.x, p.y, p.z], [q.x, q.y, q.z, q.w]))
        p_body = T_body[:3, 3]
        if self.offset_enu is None and not self._anchor(t_us, p_body):
            self.st['sense_ancora'] += 1
            return

        out = VehicleOdometry()
        out.timestamp = now
        out.timestamp_sample = t_us
        out.pose_frame = VehicleOdometry.POSE_FRAME_NED
        out.position = [float(v) for v in position_enu_to_ned(p_body + self.offset_enu)]
        out.q = [float(v) for v in quat_enu_flu_to_px4(rot_to_quat(T_body[:3, :3]))]
        out.velocity_frame = VehicleOdometry.VELOCITY_FRAME_NED
        out.velocity = NAN3
        out.angular_velocity = NAN3
        out.position_variance = self.pos_var
        out.orientation_variance = self.ori_var
        out.velocity_variance = NAN3
        out.reset_counter = 0
        out.quality = 0
        self.pub_ombra.publish(out)              # l'ombra rep SEMPRE el mateix missatge
        self.st['n_ombra'] += 1
        if self.gate.oberta:                     # a PX4 només amb la porta oberta
            self.pub.publish(out)
            self.st['n'] += 1
        self.st['lat_ms'].append((now - t_us) / 1000.0)

    def _log(self):
        s = self.st
        dt = time.monotonic() - s['t0']
        if s['n'] == 0 and not self.gate.oberta and s['n_ombra'] > 0:
            self.get_logger().info(f"porta TANCADA: ombra {s['n_ombra'] / dt:.1f} Hz, "
                                   f"res a PX4 en {dt:.0f} s")
        elif s['n'] == 0:
            self.get_logger().warn(
                f"Res enviat a PX4 en {dt:.0f} s (sense hora {s['sense_hora']}, vells "
                f"{s['vell']}, sense ancoratge {s['sense_ancora']})")
        else:
            lat = s['lat_ms']
            self.get_logger().info(
                f"a PX4: {s['n'] / dt:.1f} Hz | retard mostra->enviament p50 "
                f"{percentile(lat, 50):.0f} ms, p95 {percentile(lat, 95):.0f} ms, màx "
                f"{max(lat):.0f} ms | descartats: vells {s['vell']}, sense hora "
                f"{s['sense_hora']} | rellotge: encerts {self.clock_sync.hits}, "
                f"aproximats {self.clock_sync.misses}")
        self.st = self._stats_buides()


def main(args=None):
    rclpy.init(args=args)
    node = EvPublisher()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
