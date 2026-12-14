"""VIGILANT de seguretat per als vols sense GPS (Fita 5a, Fase 27). Substitueix scripts/vigilant.py.

Escolta:
  /ground_truth/pose                       (PoseStamped, ENU, la REALITAT; ve de ground_truth)
  /fmu/out/vehicle_local_position_v1       (el que creu PX4, NED -> ENU, + xy_valid)
  /fmu/out/vehicle_status_v4               (armat? mode?)
  /fmu/out/estimator_status_flags          (cs_ev_pos, cs_ev_yaw, cs_gnss_pos)
Publica:
  /vigilant/estat   (std_msgs/String, latched: ESPERANT | PREPARAT | VIGILANT | ALARMA), 1 Hz i a
                    cada canvi. L'eina de vol NO s'enlaira si no hi llegeix PREPARAT (DIARI §20).
  /fmu/in/vehicle_command  (VEHICLE_CMD_NAV_LAND cada 2 s mentre hi ha ALARMA i el dron és armat)
Quan salta l'ALARMA (regles a vigilant_core.py): mata offboard_test (SIGTERM), crea el fitxer ALARMA a
la carpeta del csv i demana LAND. Registra l'error PX4-realitat a un csv (a 20 Hz).

Paràmetres: limit_m (1.0, horitzontal), limit_z_m (0.5, alçada; DIARI §26),
csv ('/workspace/vols_fita5/vigilant.csv'; '' = sense csv),
fdir_mode (False; Fita 5b: la regla de visió escolta l'estat del detector de GPS),
fdir_topic ('/fdir/state'; std_msgs/String latched: si fa > 2 s que no arriba, el FDIR
compta com a mut i un GPS fusionat NO és vàlid — vigilant cec, DIARI §20).
"""
import math
import os
import subprocess
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from geometry_msgs.msg import PoseStamped
from px4_msgs.msg import EstimatorStatusFlags, VehicleCommand, VehicleLocalPosition, VehicleStatus
from std_msgs.msg import String

from .frames import ned_to_enu
from .vigilant_core import ARMING_ARMED, ESPERANT, PREPARAT, Vigilant, cal_enviar_land

TOPIC_GROUND_TRUTH = '/ground_truth/pose'
TOPIC_LOCAL_POSITION = '/fmu/out/vehicle_local_position_v1'
TOPIC_STATUS = '/fmu/out/vehicle_status_v4'
TOPIC_FLAGS = '/fmu/out/estimator_status_flags'
TOPIC_COMMAND = '/fmu/in/vehicle_command'
TOPIC_ESTAT = '/vigilant/estat'
PERIODE = 0.05                                    # s (20 Hz)
# [o]: el patró no es troba a si mateix dins de la línia d'ordres de pkill (DIARI §17)
PATRO_OFFBOARD = 'drone_slam_nav/[o]ffboard_test'


class VigilantNode(Node):

    def __init__(self):
        super().__init__('vigilant')
        self.declare_parameter('limit_m', 1.0)
        self.declare_parameter('limit_z_m', 0.5)
        self.declare_parameter('csv', '/workspace/vols_fita5/vigilant.csv')
        self.declare_parameter('fdir_mode', False)
        self.declare_parameter('fdir_topic', '/fdir/state')
        limit = float(self.get_parameter('limit_m').value)
        limit_z = float(self.get_parameter('limit_z_m').value)
        csv = str(self.get_parameter('csv').value)
        fdir_mode = bool(self.get_parameter('fdir_mode').value)
        self.v = Vigilant(limit_m=limit, limit_z_m=limit_z, fdir_mode=fdir_mode)

        qos_px4 = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             history=HistoryPolicy.KEEP_LAST, depth=1)
        qos_latched = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                 history=HistoryPolicy.KEEP_LAST, depth=1)
        self.pub_cmd = self.create_publisher(VehicleCommand, TOPIC_COMMAND, qos_px4)
        self.pub_estat = self.create_publisher(String, TOPIC_ESTAT, qos_latched)
        self.create_subscription(PoseStamped, TOPIC_GROUND_TRUTH, self._on_gt, 10)
        self.create_subscription(VehicleLocalPosition, TOPIC_LOCAL_POSITION, self._on_pos, qos_px4)
        self.create_subscription(VehicleStatus, TOPIC_STATUS, self._on_status, qos_px4)
        self.create_subscription(EstimatorStatusFlags, TOPIC_FLAGS, self._on_flags, qos_px4)
        self.fdir_estat = None
        self.t_fdir = None
        if fdir_mode:
            self.create_subscription(String, self.get_parameter('fdir_topic').value,
                                     self._on_fdir, qos_latched)

        self.gt = None
        self.gt_z = None
        self.t_gt = None
        self.px4 = None
        self.px4_z = None
        self.xy_valid = False
        self.t_px4 = None
        self.arm = None
        self.nav = None
        self.ev = None
        self.t_land = None
        self.t_estat = 0.0
        self.t_log = 0.0
        self.estat_publicat = None
        self.t0 = time.monotonic()

        self.alarma_path = None
        self.csv = None
        if csv:
            self.alarma_path = os.path.join(os.path.dirname(os.path.abspath(csv)), 'ALARMA')
            self.csv = open(csv, 'w', buffering=1)
            self.csv.write('t,gt_x,gt_y,px4_x,px4_y,err,armat,gt_z,px4_z,err_z\n')
        self.create_timer(PERIODE, self._tick)
        self.get_logger().info(
            f'Vigilant engegat: límit {limit} m (alçada {limit_z} m), csv {csv or "cap"}'
            + (f', mode FDIR (estat a {self.get_parameter("fdir_topic").value})' if fdir_mode
               else '')
            + '. Espero dades amb el dron DESARMAT per fixar el desplaçament.')

    # ------------------------------------------------------------ entrades

    def _on_gt(self, msg):
        self.gt = (msg.pose.position.x, msg.pose.position.y)
        self.gt_z = msg.pose.position.z
        self.t_gt = time.monotonic()

    def _on_pos(self, msg):
        x, y, z = ned_to_enu(msg.x, msg.y, msg.z)
        self.px4 = (x, y)
        self.px4_z = z
        self.xy_valid = bool(msg.xy_valid)
        self.t_px4 = time.monotonic()

    def _on_status(self, msg):
        self.arm = msg.arming_state
        self.nav = msg.nav_state

    def _on_flags(self, msg):
        self.ev = (bool(msg.cs_ev_pos), bool(msg.cs_ev_yaw), bool(msg.cs_gnss_pos))

    def _on_fdir(self, msg):
        self.fdir_estat = msg.data
        self.t_fdir = time.monotonic()

    # ------------------------------------------------------------ volta

    def _tick(self):
        ara = time.monotonic()
        estat_abans = self.v.estat
        # Un FDIR mut (> 2 s sense estat) no ha de semblar un FDIR tranquil: passem None.
        fdir_estat = (self.fdir_estat if self.t_fdir is not None and ara - self.t_fdir < 2.0
                      else None)
        e, motiu = self.v.actualitza(ara, self.gt, self.t_gt, self.px4, self.xy_valid, self.t_px4,
                                     self.arm, self.ev, self.gt_z, self.px4_z,
                                     fdir_estat=fdir_estat)
        if self.v.estat != estat_abans:
            extra = ''
            if self.v.estat == PREPARAT and estat_abans == ESPERANT:
                ox, oy = self.v.offset
                oz = self.v.offset_z if self.v.offset_z is not None else math.nan
                extra = f': desplaçament real-PX4 a terra ({ox:.2f}, {oy:.2f}, z {oz:.2f}) m'
            self.get_logger().info(f'{estat_abans} -> {self.v.estat}{extra}')
        if motiu is not None:
            self._alarma(motiu)

        if self.v.estat != self.estat_publicat or ara - self.t_estat > 1.0:
            self.pub_estat.publish(String(data=self.v.estat))
            self.estat_publicat = self.v.estat
            self.t_estat = ara

        armat = self.arm == ARMING_ARMED
        if e is not None and self.csv:
            ox, oy = self.v.offset
            oz = self.v.offset_z if self.v.offset_z is not None else math.nan
            ez = self.v.ez if self.v.ez is not None else math.nan
            self.csv.write(f'{ara - self.t0:.2f},{self.gt[0]:.3f},{self.gt[1]:.3f},'
                           f'{self.px4[0] + ox:.3f},{self.px4[1] + oy:.3f},{e:.3f},{int(armat)},'
                           f'{self.gt_z:.3f},{self.px4_z + oz:.3f},{ez:.3f}\n')
        if armat and e is not None and ara - self.t_log > 10.0:
            extra = f' | FDIR {fdir_estat}' if self.v.fdir_mode else ''
            self.get_logger().info(f'error PX4-real {e:.2f} m (màx {self.v.emax:.2f}, '
                                   f'RMS {self.v.rms:.2f}) | alçada màx {self.v.ezmax:.2f} m '
                                   f'| ev_pos/ev_yaw/gnss_pos {self.ev}{extra}')
            self.t_log = ara

        if cal_enviar_land(self.v.estat, self.arm, self.nav, ara, self.t_land):
            m = VehicleCommand(command=VehicleCommand.VEHICLE_CMD_NAV_LAND, target_system=1,
                               target_component=1, source_system=1, source_component=1,
                               from_external=True)
            m.timestamp = self.get_clock().now().nanoseconds // 1000
            self.pub_cmd.publish(m)
            self.t_land = ara
            self.get_logger().warn(f'LAND enviat (nav_state {self.nav})')

    def _alarma(self, motiu):
        self.get_logger().error(f'ALARMA: {motiu} -> aturo offboard_test i ATERRO')
        subprocess.run(['pkill', '-TERM', '-f', PATRO_OFFBOARD], check=False)
        if self.alarma_path:
            with open(self.alarma_path, 'w') as f:
                f.write(f'{time.ctime()} {motiu}\n')

    def resum(self):
        return (f'Vigilant: estat final {self.v.estat}; error PX4-real amb el dron armat: '
                f'màx {self.v.emax:.3f} m, RMS {self.v.rms:.3f} m ({self.v.n} mostres); '
                f'alçada màx {self.v.ezmax:.3f} m, RMS {self.v.rms_z:.3f} m ({self.v.nz} mostres)'
                + (f"; última alarma: {self.v.motiu}" if self.v.motiu else ''))


def main(args=None):
    rclpy.init(args=args)
    node = VigilantNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        print(node.resum(), flush=True)
        if node.csv:
            node.csv.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
