"""Node waypoint_flyer: vola una ruta de punts en un sol procés Offboard i aterra ell mateix.

Resol DIARI §24, §25 i §28 per als vols per punts sense GPS: en lloc d'engegar un procés
`offboard_test` per cada punt i `aterra.py` al final, aquest node neix amb la pila, espera
`start_delay` s (§22) i `/vigilant/estat == PREPARAT` (§20), enlaira, recorre tots els punts
amb `RouteTracker` a 20 Hz i demana LAND ell mateix mantenint setpoints fins que PX4 confirma
el mode Land.

Paràmetres principals:
  route          (str, obligatori): 'x,y[,yaw_deg];x,y[,yaw_deg];...' en ENU (m, graus).
  altitude       (2.0 m PER SOBRE del punt d'enlairament, DIARI §37), speed (1.0 m/s),
                 yaw_rate_deg (30.0 °/s)
  pause          (3.0 s als punts intermedis), hold (8.0 s a l'últim abans d'aterrar)
  max_distance   (20.0 m des de l'origen)
  start_delay    (0.0 s; al launch s'hi posa 45.0)
  vigilant_topic ('' per defecte; al launch s'hi posa '/vigilant/estat')
"""
import math
import sys

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from std_msgs.msg import String
from px4_msgs.msg import (OffboardControlMode, TrajectorySetpoint, VehicleCommand,
                          VehicleLocalPosition, VehicleStatus)

from .frames import enu_to_ned, ned_to_enu, yaw_enu_to_ned
from .waypoints import RouteTracker, check_waypoints, consigna_z_relativa, parse_waypoints

TOPIC_LOCAL_POSITION = '/fmu/out/vehicle_local_position_v1'
TOPIC_STATUS = '/fmu/out/vehicle_status_v4'
TOPIC_OFFBOARD_MODE = '/fmu/in/offboard_control_mode'
TOPIC_SETPOINT = '/fmu/in/trajectory_setpoint'
TOPIC_COMMAND = '/fmu/in/vehicle_command'
VIGILANT_PREPARAT = 'PREPARAT'

PERIODE = 0.05           # s -> 20 Hz
CICLES_ESCALFAMENT = 20  # ~1 s de setpoints abans de demanar Offboard
CICLES_REINTENT = 20     # reenvia mode+armat o LAND cada ~1 s
TOL_XY = 0.2             # m
TOL_Z = 0.15             # m

NAN3 = [math.nan] * 3


def _fmt_punt(p):
    x, y, yaw = p
    if yaw is None:
        return f'({x:.2f}, {y:.2f})'
    return f'({x:.2f}, {y:.2f}, {yaw:.0f}°)'


class WaypointFlyer(Node):

    def __init__(self):
        super().__init__('waypoint_flyer')

        self.declare_parameter('route', '')
        self.declare_parameter('altitude', 2.0)
        self.declare_parameter('speed', 1.0)
        self.declare_parameter('yaw_rate_deg', 30.0)
        self.declare_parameter('pause', 3.0)
        self.declare_parameter('hold', 8.0)
        self.declare_parameter('max_distance', 20.0)
        self.declare_parameter('start_delay', 0.0)
        self.declare_parameter('vigilant_topic', '')

        route_text = str(self.get_parameter('route').value)
        self.altitude = float(self.get_parameter('altitude').value)
        self.speed = float(self.get_parameter('speed').value)
        yaw_rate_deg = float(self.get_parameter('yaw_rate_deg').value)
        self.pause = float(self.get_parameter('pause').value)
        self.hold = float(self.get_parameter('hold').value)
        max_distance = float(self.get_parameter('max_distance').value)
        self.start_delay = float(self.get_parameter('start_delay').value)
        self.vigilant_topic = str(self.get_parameter('vigilant_topic').value)

        if not 0.5 <= self.altitude <= 10.0:
            raise ValueError(f'Altitud {self.altitude} m fora de [0.5, 10.0]')
        if self.speed < 0.0 or yaw_rate_deg < 0.0 or self.pause < 0.0 or self.hold < 0.0:
            raise ValueError('speed, yaw_rate_deg, pause i hold no poden ser negatius')
        if self.start_delay < 0.0:
            raise ValueError(f'start_delay negatiu: {self.start_delay}')

        self.punts_enu = parse_waypoints(route_text)
        check_waypoints(self.punts_enu, max_distance)
        self.n_punts = len(self.punts_enu)
        self.z_ned = None    # es fixa en prendre el control: z de terra - altitude (§37)
        self.yaw_rate = math.radians(yaw_rate_deg)

        # Conversió ENU -> NED un sol cop en arrencar (el mòdul pur treballa només en NED).
        self.punts_ned = []
        for xe, ye, yaw_deg in self.punts_enu:
            xn, yn, _ = enu_to_ned(xe, ye, self.altitude)
            yaw_ned = None if yaw_deg is None else yaw_enu_to_ned(math.radians(yaw_deg))
            self.punts_ned.append((xn, yn, yaw_ned))

        qos_px4 = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             history=HistoryPolicy.KEEP_LAST, depth=1)
        qos_latched = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                 history=HistoryPolicy.KEEP_LAST, depth=1)
        self.pub_mode = self.create_publisher(OffboardControlMode, TOPIC_OFFBOARD_MODE, qos_px4)
        self.pub_setpoint = self.create_publisher(TrajectorySetpoint, TOPIC_SETPOINT, qos_px4)
        self.pub_command = self.create_publisher(VehicleCommand, TOPIC_COMMAND, qos_px4)
        self.create_subscription(VehicleLocalPosition, TOPIC_LOCAL_POSITION, self._on_position,
                                 qos_px4)
        self.create_subscription(VehicleStatus, TOPIC_STATUS, self._on_status, qos_px4)
        if self.vigilant_topic:
            self.create_subscription(String, self.vigilant_topic, self._on_vigilant, qos_latched)

        self.t_node = self._now_s()
        self.position = None
        self.status = None
        self.vigilant_estat = None
        self.motiu_espera = None

        self.estat = 'ESPERA'
        self.cicles = 0
        self.inici_ned = None     # (x, y, z, yaw) en començar l'escalfament
        self.tracker = None
        self.land_ned = None      # (x, y, z, yaw) mantingut fins que PX4 confirma Land

        resum = ', '.join(_fmt_punt(p) for p in self.punts_enu)
        self.get_logger().info(
            f'Ruta de {self.n_punts} punts: {resum} '
            f'(altitud {self.altitude:.1f} m sobre el terra, speed {self.speed:.1f} m/s, '
            f'gir {yaw_rate_deg:.0f} °/s, pause {self.pause:.1f} s, hold {self.hold:.1f} s)'
        )
        self.create_timer(PERIODE, self._tick)

    # ------------------------------------------------------------ callbacks

    def _now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _now_us(self):
        return self.get_clock().now().nanoseconds // 1000

    def _on_position(self, msg):
        self.position = msg

    def _on_status(self, msg):
        self.status = msg

    def _on_vigilant(self, msg):
        self.vigilant_estat = msg.data

    # ------------------------------------------------------------ publicació

    def _publish_heartbeat(self):
        msg = OffboardControlMode()
        msg.position = True
        msg.timestamp = self._now_us()
        self.pub_mode.publish(msg)

    def _publish_setpoint(self, x, y, z, yaw):
        msg = TrajectorySetpoint()
        msg.position = [float(x), float(y), float(z)]
        msg.velocity = NAN3
        msg.acceleration = NAN3
        msg.jerk = NAN3
        msg.yaw = float(yaw)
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

    # ------------------------------------------------------------ comprovacions

    def _canvia_estat(self, nou):
        self.get_logger().info(f'{self.estat} -> {nou}')
        self.estat = nou
        self.cicles = 0

    def _armat_i_offboard(self):
        return (self.status is not None
                and self.status.arming_state == VehicleStatus.ARMING_STATE_ARMED
                and self.status.nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD)

    def _log_tram(self, idx):
        xe, ye, yaw_deg = self.punts_enu[idx]
        extra = f', yaw {yaw_deg:.0f}°' if yaw_deg is not None else ''
        self.get_logger().info(f'Tram {idx + 1}/{self.n_punts} cap a ENU ({xe:.2f}, {ye:.2f}){extra}')

    # ------------------------------------------------------------ màquina d'estats

    def _tick(self):
        if self.estat in ('INTERROMPUT', 'ATERRAT'):
            return
        p = self.position

        if self.estat == 'ATERRANT':
            if self.status.arming_state != VehicleStatus.ARMING_STATE_ARMED:
                ex, ey, ez = ned_to_enu(p.x, p.y, p.z)
                self.get_logger().info(f'Aterrat i desarmat a ENU ({ex:.2f}, {ey:.2f}, {ez:.2f})')
                self._canvia_estat('ATERRAT')
            return
        if (self.estat == 'ATERRAR'
                and self.status.nav_state == VehicleStatus.NAVIGATION_STATE_AUTO_LAND):
            self._canvia_estat('ATERRANT')
            return

        if self.estat == 'ESPERA':
            falta = self.start_delay - (self._now_s() - self.t_node)
            if falta > 0.0:
                if self.motiu_espera != 'start_delay':
                    self.get_logger().info(
                        f"No prenc el control fins d'aquí a {falta:.0f} s (start_delay)"
                    )
                    self.motiu_espera = 'start_delay'
                return
            if self.vigilant_topic and self.vigilant_estat != VIGILANT_PREPARAT:
                motiu = (f'espero {self.vigilant_topic} == {VIGILANT_PREPARAT} '
                         f"(ara: {self.vigilant_estat or 'cap missatge'})")
                if motiu != self.motiu_espera:
                    self.get_logger().info(f'No prenc el control: {motiu}')
                    self.motiu_espera = motiu
                return
            if p is not None and p.xy_valid and p.z_valid and self.status is not None:
                try:
                    self.z_ned = consigna_z_relativa(p.z, self.altitude)
                except ValueError as e:
                    self.get_logger().error(f'ERROR: no enlairo: {e}')
                    self._canvia_estat('INTERROMPUT')
                    return
                self.inici_ned = (p.x, p.y, p.z, p.heading)
                ex, ey, ez = ned_to_enu(p.x, p.y, p.z)
                self.get_logger().info(
                    f'Prenc el control des de ENU ({ex:.2f}, {ey:.2f}, {ez:.2f}); '
                    f'consigna z NED {self.z_ned:+.2f} ({self.altitude:.1f} m sobre el terra)'
                )
                self._canvia_estat('ESCALFAMENT')
            return

        if self.estat in ('ENLAIRAR', 'RUTA', 'ATERRAR') and not self._armat_i_offboard():
            self.get_logger().warn(
                'El dron ja no està armat en Offboard (canvi manual o failsafe). '
                'Deixo d\'enviar ordres.'
            )
            self._canvia_estat('INTERROMPUT')
            return

        self._publish_heartbeat()
        self.cicles += 1
        x0, y0, z0, yaw0 = self.inici_ned

        if self.estat == 'ESCALFAMENT':
            self._publish_setpoint(x0, y0, z0, yaw0)
            if self.cicles >= CICLES_ESCALFAMENT:
                self._canvia_estat('ACTIVAR')

        elif self.estat == 'ACTIVAR':
            self._publish_setpoint(x0, y0, z0, yaw0)
            if self._armat_i_offboard():
                self._canvia_estat('ENLAIRAR')
            elif self.cicles % CICLES_REINTENT == 1:
                self._publish_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)
                self._publish_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)
                self.get_logger().info('Demanant mode Offboard i armat...')

        elif self.estat == 'ENLAIRAR':
            self._publish_setpoint(x0, y0, self.z_ned, yaw0)
            if abs(p.z - self.z_ned) < TOL_Z:
                self.tracker = RouteTracker(
                    self.punts_ned, (x0, y0), yaw0, self.speed, self.yaw_rate,
                    TOL_XY, self.pause, self.hold
                )
                self._log_tram(0)
                self._canvia_estat('RUTA')

        elif self.estat == 'RUTA':
            sx, sy, syaw, ev = self.tracker.update(
                self._now_s(), (p.x, p.y), abs(p.z - self.z_ned) < TOL_Z
            )
            self._publish_setpoint(sx, sy, self.z_ned, syaw)
            if ev is not None:
                if ev[0] == 'ASSOLIT':
                    k = ev[1]
                    ex, ey, ez = ned_to_enu(p.x, p.y, p.z)
                    self.get_logger().info(
                        f'Punt {k + 1}/{self.n_punts} assolit: ENU ({ex:.2f}, {ey:.2f}, {ez:.2f})'
                    )
                elif ev[0] == 'TRAM':
                    self._log_tram(ev[1])
                elif ev[0] == 'FI':
                    self.land_ned = (sx, sy, self.z_ned, syaw)
                    self._canvia_estat('ATERRAR')

        elif self.estat == 'ATERRAR':
            self._publish_setpoint(*self.land_ned)
            if self.cicles % CICLES_REINTENT == 1:
                self._publish_command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
                self.get_logger().info('Demanant aterratge (LAND) a PX4...')


def main(args=None):
    rclpy.init(args=args)
    node = None
    error = False
    try:
        node = WaypointFlyer()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except ValueError as e:
        print(f'[waypoint_flyer] ERROR: {e}', file=sys.stderr)
        error = True
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    if error:
        sys.exit(1)


if __name__ == '__main__':
    main()
