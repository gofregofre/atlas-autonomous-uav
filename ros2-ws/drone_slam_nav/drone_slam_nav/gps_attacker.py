"""Node gps_attacker (Fase 5b): l'únic camí del GPS de Gazebo cap a PX4.

Amb el model `x500_lidar3d_fdir`, el sensor navsat publica a /navsat_raw en comptes del
topic que escolta el gz_bridge de PX4. Aquest node el llegeix, hi aplica l'atac
(gps_attack_core.GpsAttackModel) i el reenvia al topic original de PX4:

  /navsat_raw  (gz NavSat, el sensor) -> [GpsAttackModel] -> out_topic (gz NavSat, PX4)

Modes (gps_attack_core.py): none (transparent), jamming (els paquets es PERDEN: simplement
no es reenvien), step N E (salt constant en metres), drift N E (deriva en m/s, afegida
també a la velocitat). Altura i velocitat vertical mai no es toquen.

Tòpics ROS 2:
  /gps_attack/cmd     (std_msgs/String, entrada): "none" | "jamming" | "step N E" |
                      "drift N E" = atac IMMEDIAT, pensat per a proves A TERRA.
                      "after_arm S <atac>" = PROGRAMA el disparador intern (l'atac
                      començarà quan el dron faci S segons armat). En vol l'atac només el
                      pot disparar el disparador intern, mai un `ros2 topic pub` (DIARI
                      §25/§28: cap procés nou des d'abans d'armar): el programa s'envia
                      amb el dron a terra, en engegar la pila. "none" també anul·la el
                      programa pendent.
  /gps_attack/status  (std_msgs/String, sortida, QoS 10): JSON a status_rate Hz:
                      {"mode", "dn", "de", "drop", "t_attack", "t_sim", "n_fwd",
                       "n_drop", "armed", "prog", "after_arm_s", "fired"}.
  /fmu/out/vehicle_status_v4 (entrada): arming_state per al disparador intern.

Paràmetres: in_topic ('/navsat_raw'), out_topic (topic navsat original de PX4),
attack_mode ('none'), attack_param_n/e (0.0; metres o m/s segons el mode),
attack_after_arm_s (-1.0; >= 0: quan el dron fa aquests segons armat de seguida,
s'activa l'atac dels paràmetres UN sol cop), status_rate (10.0 Hz).

Qui l'engega: scripts/start_px4_lidar3d.sh (amb PX4_GZ_MODEL_SDF=x500_lidar3d_fdir), ABANS
de PX4: el gz_bridge necessita la primera mostra de GPS per fixar la seva referència i el
magnetòmetre simulat. Viu tant com el simulador (és el "canal de ràdio", no la defensa).

Ús:
  ros2 run drone_slam_nav gps_attacker --ros-args -p attack_mode:=drift \
      -p attack_param_n:=0.4 -p attack_after_arm_s:=15.0
  # prova a terra:  ros2 topic pub --once /gps_attack/cmd std_msgs/msg/String "{data: 'step 10 0'}"

Aquest node NO crea processos (ni subprocess, ni px4-param): tot l'efecte és dins el propi
missatge navsat.
"""
import json
import os
import threading
import time

# Gazebo corre amb GZ_IP=127.0.0.1; s'ha de fixar ABANS d'importar gz.transport13.
os.environ.setdefault('GZ_IP', '127.0.0.1')

import rclpy  # noqa: E402
from rclpy.executors import ExternalShutdownException  # noqa: E402
from rclpy.node import Node  # noqa: E402
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy  # noqa: E402

from px4_msgs.msg import VehicleStatus  # noqa: E402
from std_msgs.msg import String  # noqa: E402

from gz.msgs10.navsat_pb2 import NavSat  # noqa: E402
from gz.transport13 import Node as GzNode  # noqa: E402

from .gps_attack_core import (ArmTrigger, GpsAttackModel, is_program,  # noqa: E402
                              parse_command, parse_program)

TOPIC_CMD = '/gps_attack/cmd'
TOPIC_STATUS = '/gps_attack/status'
TOPIC_VEHICLE_STATUS = '/fmu/out/vehicle_status_v4'
ARMING_ARMED = 2          # VehicleStatus.ARMING_STATE_ARMED


class GpsAttacker(Node):

    def __init__(self):
        super().__init__('gps_attacker')
        self.declare_parameter('in_topic', '/navsat_raw')
        self.declare_parameter(
            'out_topic', '/world/baylands/model/x500_lidar3d_0/link/base_link/'
                         'sensor/navsat_sensor/navsat')
        self.declare_parameter('attack_mode', 'none')
        self.declare_parameter('attack_param_n', 0.0)
        self.declare_parameter('attack_param_e', 0.0)
        self.declare_parameter('attack_after_arm_s', -1.0)
        self.declare_parameter('status_rate', 10.0)
        g = self.get_parameter
        self._mode = str(g('attack_mode').value).upper()
        self._param_n = float(g('attack_param_n').value)
        self._param_e = float(g('attack_param_e').value)

        # Estat compartit amb el fil del callback de gz-transport: sempre sota _lock.
        self._lock = threading.Lock()
        self._model = GpsAttackModel()
        self._pending = None              # (mode, n, e) d'una ordre per aplicar a la propera mostra
        self._trigger = ArmTrigger(float(g('attack_after_arm_s').value))
        self._armed = False
        self._t_sim = None                # últim temps de simulació vist (s)
        self._n_in = 0                    # paquets d'entrada (acumulats)
        self._n_fwd = 0                   # paquets reenviats (acumulats)
        self._n_drop = 0                  # paquets descartats, jamming (acumulats)
        self._ultims = (0, 0, 0)          # comptadors a l'últim log periòdic
        self._mode_log = 'NONE'           # últim mode anunciat al log (el model neix en NONE)
        self._t_log = time.monotonic()

        qos_px4 = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             history=HistoryPolicy.KEEP_LAST, depth=1)
        self.create_subscription(String, TOPIC_CMD, self._on_cmd, 10)
        self.create_subscription(VehicleStatus, TOPIC_VEHICLE_STATUS,
                                 self._on_status, qos_px4)
        self.pub_status = self.create_publisher(String, TOPIC_STATUS, 10)

        self._gz = GzNode()
        self._pub = self._gz.advertise(g('out_topic').value, NavSat)
        self._gz.subscribe(NavSat, g('in_topic').value, self._on_navsat)

        self.create_timer(1.0 / float(g('status_rate').value), self._tick)
        disp = ('desactivat' if self._trigger.after_arm_s < 0
                else f"{self._trigger.after_arm_s:.1f} s després d'armar")
        self.get_logger().info(
            f"gps_attacker: {g('in_topic').value} -> {g('out_topic').value} | mode "
            f"'{self._mode}' ({self._param_n}, {self._param_e}) | disparador {disp}")

    # ------------------------------------------------------------ entrades ROS 2

    def _on_cmd(self, msg):
        """Ordre de text (proves a terra). Invàlida: avís i s'ignora."""
        try:
            if is_program(msg.data):               # programa del disparador intern
                after_s, mode, n, e = parse_program(msg.data)
                with self._lock:
                    self._mode, self._param_n, self._param_e = mode, n, e
                    self._trigger = ArmTrigger(after_s)
                self.get_logger().info(f"atac PROGRAMAT: {mode} ({n}, {e}) quan el dron "
                                       f'faci {after_s:.1f} s armat')
                return
            mode, n, e = parse_command(msg.data)
        except ValueError as ex:
            self.get_logger().warn(f'ordre ignorada: {ex}')
            return
        with self._lock:
            self._pending = (mode, n, e)
            if mode == 'NONE':                     # "none" també anul·la el programa pendent
                self._trigger = ArmTrigger(-1.0)
        self.get_logger().info(f"ordre rebuda: {mode} ({n}, {e}); s'aplicarà a la "
                               'propera mostra /navsat_raw')

    def _on_status(self, msg):
        with self._lock:
            self._armed = msg.arming_state == ARMING_ARMED

    # ------------------------------------------------------------ fil de gz-transport

    def _on_navsat(self, msg):
        """Callback de Gazebo (fil propi de gz-transport): transforma i reenvia o descarta."""
        t_s = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
        with self._lock:
            self._n_in += 1
            self._t_sim = t_s
            if self._pending is not None:          # ordre: comença a AQUESTA mostra
                mode, n, e = self._pending
                self._pending = None
                self._model.set_attack(mode, n, e, t_s=None)
                self._mode_log = None              # força el log del canvi al timer
            if self._trigger.update(t_s, self._armed) and self._mode != 'NONE':
                self._model.set_attack(self._mode, self._param_n, self._param_e, t_s)
            r = self._model.apply(t_s, msg.latitude_deg, msg.longitude_deg,
                                  msg.altitude, msg.velocity_north,
                                  msg.velocity_east, msg.velocity_up)
            if r.drop_packet:
                self._n_drop += 1
                return
            out = NavSat()
            out.CopyFrom(msg)                      # preserva header (seguell) i frame_id
            out.latitude_deg = r.lat
            out.longitude_deg = r.lon
            out.altitude = r.alt
            out.velocity_north = r.vn
            out.velocity_east = r.ve
            out.velocity_up = r.vu
            self._n_fwd += 1
        self._pub.publish(out)

    # ------------------------------------------------------------ timer: estat + logs

    def _tick(self):
        with self._lock:
            m = self._model
            mode, offset, drop = m.mode, m.offset, m.drop_packet
            estat = {'mode': mode, 'dn': round(offset[0], 3),
                     'de': round(offset[1], 3), 'drop': drop,
                     't_attack': m.t_attack, 't_sim': self._t_sim,
                     'n_fwd': self._n_fwd, 'n_drop': self._n_drop,
                     'armed': self._armed,
                     'prog': (f'{self._mode} {self._param_n:g} {self._param_e:g}'
                              if self._trigger.after_arm_s >= 0 else ''),
                     'after_arm_s': self._trigger.after_arm_s,
                     'fired': self._trigger.disparat}
            n_in, n_fwd, n_drop = self._n_in, self._n_fwd, self._n_drop
        self.pub_status.publish(String(data=json.dumps(estat)))

        if mode != self._mode_log:
            self.get_logger().info(f"mode d'atac: {mode} (offset {offset[0]:.2f}, "
                                   f"{offset[1]:.2f} m, drop {drop})")
            self._mode_log = mode
        ara = time.monotonic()
        if ara - self._t_log >= 10.0:
            dt = ara - self._t_log
            self._t_log = ara
            di, df, dd = n_in - self._ultims[0], n_fwd - self._ultims[1], n_drop - self._ultims[2]
            self._ultims = (n_in, n_fwd, n_drop)
            if di == 0:
                self.get_logger().warn('No arriba cap /navsat_raw (model '
                                       'x500_lidar3d_fdir engegat? el GPS de PX4 està mut)')
            else:
                self.get_logger().info(f"navsat: {di / dt:.1f} Hz d'entrada | "
                                       f'reenviats {df}, descartats {dd}')


def main(args=None):
    rclpy.init(args=args)
    node = GpsAttacker()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
