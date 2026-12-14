"""Node mínim Offboard: enlaira el dron a `altitude` metres i el porta a (target_x, target_y) ENU.

L'origen és el punt on PX4 ha inicialitzat la posició local (el punt d'enlairament).
Ús:
  ros2 run drone_slam_nav offboard_test --ros-args -p target_x:=3.0 -p target_y:=2.0
  ros2 run drone_slam_nav offboard_test --ros-args -p target_x:=2.0 -p target_y:=2.0 -p yaw_deg:=45.0
  ros2 run drone_slam_nav offboard_test --ros-args -p target_x:=3.0 -p target_y:=2.0 -p speed:=1.0

yaw_deg (opcional): cap on mira el dron, en ENU (0 = Est, 90 = Nord). Per defecte (nan) manté
el yaw que tenia en engegar el node. Ull: és el yaw de PX4, que té uns graus de biaix.

speed (opcional, m/s): la consigna avança cap a l'objectiu a aquesta velocitat.
Per defecte (0) la consigna és l'objectiu de cop i PX4 va tan ràpid com pot (uns quants m/s).

yaw_rate_deg (per defecte 30 °/s): el yaw de la consigna gira cap a `yaw_deg` a aquesta velocitat
(pel camí més curt), a partir del moment que el dron surt cap al punt; durant l'enlairament es
manté el yaw inicial. 0 = de cop (PX4 gira fins a 185 °/s: massa per a l'odometria LiDAR,
docs/DIARI_ERRORS.md §11).
"""
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from px4_msgs.msg import (OffboardControlMode, TrajectorySetpoint, VehicleCommand,
                          VehicleLocalPosition, VehicleStatus)

from .frames import enu_to_ned, ned_to_enu, yaw_enu_to_ned
from .path_utils import ramp_angle, ramp_point

TOPIC_LOCAL_POSITION = '/fmu/out/vehicle_local_position_v1'
TOPIC_STATUS = '/fmu/out/vehicle_status_v4'
TOPIC_OFFBOARD_MODE = '/fmu/in/offboard_control_mode'
TOPIC_SETPOINT = '/fmu/in/trajectory_setpoint'
TOPIC_COMMAND = '/fmu/in/vehicle_command'

PERIODE = 0.1            # s -> 10 Hz
CICLES_ESCALFAMENT = 10  # ~1 s de setpoints abans de demanar Offboard
CICLES_REINTENT = 10     # reenvia mode+armat cada ~1 s
TOL_XY = 0.2             # m
TOL_Z = 0.15             # m

NAN3 = [math.nan] * 3


class OffboardTest(Node):

    def __init__(self):
        super().__init__('offboard_test')

        self.declare_parameter('target_x', 3.0)
        self.declare_parameter('target_y', 2.0)
        self.declare_parameter('altitude', 2.0)
        self.declare_parameter('max_distance', 20.0)
        self.declare_parameter('yaw_deg', math.nan)
        self.declare_parameter('speed', 0.0)
        self.declare_parameter('yaw_rate_deg', 30.0)

        tx = self.get_parameter('target_x').value
        ty = self.get_parameter('target_y').value
        self.altitude = self.get_parameter('altitude').value
        max_dist = self.get_parameter('max_distance').value
        yaw_deg = self.get_parameter('yaw_deg').value
        self.speed = self.get_parameter('speed').value
        self.yaw_rate = math.radians(self.get_parameter('yaw_rate_deg').value)
        self.yaw_objectiu_ned = (None if math.isnan(yaw_deg)
                                 else yaw_enu_to_ned(math.radians(yaw_deg)))

        if (math.hypot(tx, ty) > max_dist or not 0.5 <= self.altitude <= 10.0 or self.speed < 0.0
                or self.yaw_rate < 0.0):
            raise ValueError(f'Objectiu rebutjat: distància {math.hypot(tx, ty):.1f} m '
                             f'(màx {max_dist}), altitud {self.altitude} m fora de [0.5, 10] '
                             f'o velocitat {self.speed} m/s negativa')

        self.target_ned = enu_to_ned(tx, ty, self.altitude)

        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         history=HistoryPolicy.KEEP_LAST,
                         depth=1)

        self.pub_mode = self.create_publisher(OffboardControlMode, TOPIC_OFFBOARD_MODE, qos)
        self.pub_setpoint = self.create_publisher(TrajectorySetpoint, TOPIC_SETPOINT, qos)
        self.pub_command = self.create_publisher(VehicleCommand, TOPIC_COMMAND, qos)
        self.create_subscription(VehicleLocalPosition, TOPIC_LOCAL_POSITION, self._on_position, qos)
        self.create_subscription(VehicleStatus, TOPIC_STATUS, self._on_status, qos)

        self.position = None
        self.status = None
        self.estat = 'ESPERA_POSICIO'
        self.cicles = 0
        self.inici_ned = None
        self.yaw_ned = 0.0          # yaw de la consigna (NED), el que s'envia a PX4
        self.yaw_inici_ned = 0.0
        self.yaw_final_ned = 0.0
        self.t_inici_ramp = None

        self.create_timer(PERIODE, self._tick)
        extra = f', speed {self.speed:.1f} m/s' if self.speed > 0.0 else ''
        extra += f', gir màx {math.degrees(self.yaw_rate):.0f} °/s' if self.yaw_rate > 0.0 else ''
        self.get_logger().info(f'Objectiu ENU ({tx:.2f}, {ty:.2f}, {self.altitude:.2f}){extra} -> '
                               f'NED {tuple(round(v, 2) for v in self.target_ned)}')

    # ------------------------------------------------------------ callbacks

    def _on_position(self, msg):
        self.position = msg

    def _on_status(self, msg):
        self.status = msg

    # ------------------------------------------------------------ publicació

    def _now_us(self):
        return self.get_clock().now().nanoseconds // 1000

    def _publish_heartbeat(self):
        msg = OffboardControlMode()
        msg.position = True
        msg.timestamp = self._now_us()
        self.pub_mode.publish(msg)

    def _publish_setpoint(self, x, y, z):
        msg = TrajectorySetpoint()
        msg.position = [float(x), float(y), float(z)]
        msg.velocity = NAN3
        msg.acceleration = NAN3
        msg.jerk = NAN3
        msg.yaw = float(self.yaw_ned)
        msg.yawspeed = math.nan
        msg.timestamp = self._now_us()
        self.pub_setpoint.publish(msg)

    def _publish_command(self, command, param1=0.0, param2=0.0):
        msg = VehicleCommand()
        msg.command = command
        msg.param1 = float(param1)
        msg.param2 = float(param2)
        msg.target_system = 1
        msg.target_component = 1
        msg.source_system = 1
        msg.source_component = 1
        msg.from_external = True
        msg.timestamp = self._now_us()
        self.pub_command.publish(msg)

    # ------------------------------------------------------------ màquina d'estats

    def _canvia_estat(self, nou):
        self.get_logger().info(f'{self.estat} -> {nou}')
        self.estat = nou
        self.cicles = 0

    def _armat_i_offboard(self):
        return (self.status is not None
                and self.status.arming_state == VehicleStatus.ARMING_STATE_ARMED
                and self.status.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD)

    def _error_fins(self, x, y, z):
        p = self.position
        return math.hypot(p.x - x, p.y - y), abs(p.z - z)

    def _tick(self):
        if self.estat == 'INTERROMPUT':
            return

        if self.estat == 'ESPERA_POSICIO':
            p = self.position
            if p is not None and p.xy_valid and p.z_valid and self.status is not None:
                self.inici_ned = (p.x, p.y, p.z)
                self.yaw_inici_ned = p.heading
                self.yaw_final_ned = p.heading if self.yaw_objectiu_ned is None else self.yaw_objectiu_ned
                # rampa: es manté el yaw inicial fins a sortir cap al punt; 0 = de cop (com abans)
                self.yaw_ned = self.yaw_inici_ned if self.yaw_rate > 0.0 else self.yaw_final_ned
                self.get_logger().info(f'Posició inicial NED ({p.x:.2f}, {p.y:.2f}, {p.z:.2f}), '
                                       f'yaw NED {math.degrees(p.heading):.1f} deg')
                self._canvia_estat('ESCALFAMENT')
            return

        if self.estat in ('ENLAIRAR', 'ANAR_A_PUNT', 'MANTENIR') and not self._armat_i_offboard():
            self.get_logger().warn('El dron ja no està armat en Offboard (canvi manual o failsafe). '
                                   'Deixo d\'enviar ordres.')
            self._canvia_estat('INTERROMPUT')
            return

        self._publish_heartbeat()
        self.cicles += 1
        x0, y0, z0 = self.inici_ned
        xt, yt, zt = self.target_ned

        if self.estat == 'ESCALFAMENT':
            self._publish_setpoint(x0, y0, z0)
            if self.cicles >= CICLES_ESCALFAMENT:
                self._canvia_estat('ACTIVAR')

        elif self.estat == 'ACTIVAR':
            self._publish_setpoint(x0, y0, z0)
            if self._armat_i_offboard():
                self._canvia_estat('ENLAIRAR')
            elif self.cicles % CICLES_REINTENT == 1:
                self._publish_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)
                self._publish_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)
                self.get_logger().info('Demanant mode Offboard i armat...')

        elif self.estat == 'ENLAIRAR':
            self._publish_setpoint(x0, y0, zt)
            _, ez = self._error_fins(x0, y0, zt)
            if ez < TOL_Z:
                self.t_inici_ramp = self.get_clock().now()
                self._canvia_estat('ANAR_A_PUNT')

        elif self.estat in ('ANAR_A_PUNT', 'MANTENIR'):
            t = (self.get_clock().now() - self.t_inici_ramp).nanoseconds * 1e-9
            if self.speed > 0.0:
                xs, ys = ramp_point((x0, y0), (xt, yt), self.speed, t)
            else:
                xs, ys = xt, yt
            self.yaw_ned = ramp_angle(self.yaw_inici_ned, self.yaw_final_ned, self.yaw_rate, t)
            self._publish_setpoint(xs, ys, zt)
            exy, ez = self._error_fins(xt, yt, zt)
            if self.estat == 'ANAR_A_PUNT' and exy < TOL_XY and ez < TOL_Z:
                p = self.position
                ex, ey, ez_enu = ned_to_enu(p.x, p.y, p.z)
                self.get_logger().info(f'Objectiu assolit. Posició ENU ({ex:.2f}, {ey:.2f}, {ez_enu:.2f}). '
                                       'Mantinc la posició (Ctrl+C per sortir; aterra amb QGC).')
                self._canvia_estat('MANTENIR')


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = OffboardTest()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except ValueError as e:
        print(f'[offboard_test] ERROR: {e}')
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
