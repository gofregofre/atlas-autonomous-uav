"""Node path_follower: segueix /plan amb PX4 en mode Offboard a altitud constant.

Patró d'offboard_test (escalfament -> Offboard + armat -> enlairar) i després "pastanaga":
el setpoint de posició és un punt del tram actual `lookahead` m per davant del dron
(path_utils.carrot_point). El controlador de PX4 fa v ≈ MPC_XY_P · error ≈ 0.95 · lookahead,
així que lookahead = 1 m limita la velocitat a ~1 m/s sense tocar paràmetres de PX4.

Yaw: el dron mira en la direcció del tram (la càmera veu per on va). Si cal girar més de
`turn_in_place_deg`, primer gira quiet i després avança. Durant el gir quiet la consigna de yaw
gira a `yaw_rate_deg` (30 °/s per defecte; 0 = de cop): l'odometria LiDAR no segueix els girs
ràpids (DIARI §11 i §27: a ~95 °/s la visió va quedar a 0,86 del llindar de rebuig de l'EKF2).

Seguretat: es queda quiet (manté la posició on era) si
  - /plan és buit (no hi ha camí) o fa més de `plan_timeout` s que no arriba,
  - /ekf/pose fa més de `ekf_timeout` s que no arriba, o l'EKF dubta (σxy, σyaw massa grans),
  - MIRAR ABANS D'AVANÇAR: als `clear_ahead` m següents del camí hi ha alguna cel·la de /map
    desconeguda o ocupada. Es queda quiet mirant endavant fins que el mapper la veu lliure i el
    planificador (si cal) fa un pla nou. Motiu: veure un obstacle costa fins a ~2.5 s
    (mapper 2 Hz + /map 1 Hz + planner 1 Hz); a 1 m/s són 2.5 m. Sense aquesta regla el dron
    va xocar (2026-12-05) amb una columna que tenia a 1.65 m però encara no havia vist.
Si algú canvia de mode (QGC) o hi ha un failsafe, deixa d'enviar ordres.
Sense GPS (Fase 27, B7): si `vigilant_topic` no és buit, NO pren el control (no arma) fins que
l'últim missatge d'aquest tòpic diu PREPARAT (DIARI §20: un vigilant cec dona falsa confiança).
`start_delay` (s, per defecte 0): temps des que neix el node fins que pot prendre el control. Sense
GPS es llança AMB la pila (fita5_nav follower:=true, 45 s): així no neix cap procés DDS nou just
abans d'enlairar-se ni en vol (DIARI §22 i §25).
Aterratge (Fase 27, B7): amb `land_after` >= 0, aquest mateix node demana LAND a PX4 quan fa
`land_after` s que és a l'objectiu, i continua enviant setpoints fins que PX4 és en mode Land.
Així no cal engegar cap procés nou en ple vol (DIARI §24 i §25). Per defecte (-1) no aterra.

Marcs: /plan és ENU 'map' (= origen local de PX4, veure la documentació d'arquitectura), PX4 vol NED.
La posició del dron per seguir el camí és la de PX4 (la que fa servir el seu controlador).

Ús:
  ros2 run drone_slam_nav path_follower
"""
import math

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Path
from std_msgs.msg import String
from px4_msgs.msg import (OffboardControlMode, TrajectorySetpoint, VehicleCommand,
                          VehicleLocalPosition, VehicleStatus)

from .ekf import angle_wrap
from .frames import enu_to_ned, ned_to_enu, yaw_enu_to_ned
from .path_utils import carrot_point, landing_due, ramp_angle, segment_yaws, unseen_ahead

TOPIC_LOCAL_POSITION = '/fmu/out/vehicle_local_position_v1'
TOPIC_STATUS = '/fmu/out/vehicle_status_v4'
TOPIC_OFFBOARD_MODE = '/fmu/in/offboard_control_mode'
TOPIC_SETPOINT = '/fmu/in/trajectory_setpoint'
TOPIC_COMMAND = '/fmu/in/vehicle_command'
TOPIC_PLAN = '/plan'
TOPIC_EKF_POSE = '/ekf/pose'
TOPIC_MAP = '/map'
VIGILANT_PREPARAT = 'PREPARAT'   # valor de /vigilant/estat que permet armar (= vigilant_core)

PERIODE = 0.05           # s -> 20 Hz
CICLES_ESCALFAMENT = 20  # ~1 s de setpoints abans de demanar Offboard
CICLES_REINTENT = 20     # reenvia mode+armat cada ~1 s
TOL_Z = 0.15             # m
DIST_YAW_FIX = 0.5       # m: a menys d'aquesta distància del final del tram, el yaw no canvia

NAN3 = [math.nan] * 3


class PathFollower(Node):

    def __init__(self):
        super().__init__('path_follower')

        self.declare_parameter('altitude', 2.0)           # m sobre el punt d'enlairament
        self.declare_parameter('lookahead', 1.0)          # m -> ~1 m/s
        self.declare_parameter('tol_vertex', 0.3)         # m per donar un vèrtex per assolit
        self.declare_parameter('tol_goal', 0.2)           # m per donar l'objectiu per assolit
        self.declare_parameter('turn_in_place_deg', 30.0)
        self.declare_parameter('yaw_rate_deg', 30.0)      # °/s de la consigna en un gir quiet
        self.declare_parameter('plan_timeout', 3.0)       # s
        self.declare_parameter('ekf_timeout', 1.0)        # s
        self.declare_parameter('max_sigma_xy', 0.5)       # m
        self.declare_parameter('max_sigma_theta_deg', 10.0)
        self.declare_parameter('clear_ahead', 2.0)        # m de camí que cal haver vist lliures

        # Fase 27: d'on ve la pose estimada (/px4/pose sense GPS ni balises)
        self.declare_parameter('pose_topic', TOPIC_EKF_POSE)
        p = {n: self.get_parameter(n).value for n in [
            'altitude', 'lookahead', 'tol_vertex', 'tol_goal', 'turn_in_place_deg',
            'plan_timeout', 'ekf_timeout', 'max_sigma_xy', 'max_sigma_theta_deg', 'clear_ahead']}
        if not 0.5 <= p['altitude'] <= 10.0 or not 0.2 <= p['lookahead'] <= 3.0:
            raise ValueError(f"altitude {p['altitude']} fora de [0.5, 10] o lookahead "
                             f"{p['lookahead']} fora de [0.2, 3]")
        self.p = p
        self.pose_topic = str(self.get_parameter('pose_topic').value)
        # Fase 27 (B7): '' = no espera cap vigilant (Fita 4 amb GPS); '/vigilant/estat' sense GPS
        self.declare_parameter('vigilant_topic', '')
        self.vigilant_topic = str(self.get_parameter('vigilant_topic').value)
        self.declare_parameter('start_delay', 0.0)   # s de vida del node abans de prendre el control
        self.start_delay = float(self.get_parameter('start_delay').value)
        self.t_node = self._now_s()
        # Fase 27 (B7): s a l'objectiu abans que aquest node demani LAND; < 0 = no aterra mai
        self.declare_parameter('land_after', -1.0)
        self.land_after = float(self.get_parameter('land_after').value)
        self.z_ned = -p['altitude']
        self.gir_max = math.radians(p['turn_in_place_deg'])
        self.yaw_rate = math.radians(float(self.get_parameter('yaw_rate_deg').value))
        self.gir_inici = (0.0, 0.0)   # (yaw NED, s) en començar l'últim gir quiet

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
        self.create_subscription(Path, TOPIC_PLAN, self._on_plan, qos_latched)
        self.create_subscription(PoseWithCovarianceStamped, self.pose_topic, self._on_ekf, 10)
        self.create_subscription(OccupancyGrid, TOPIC_MAP, self._on_map, qos_latched)
        if self.vigilant_topic:
            self.create_subscription(String, self.vigilant_topic, self._on_vigilant, qos_latched)

        self.position = None
        self.status = None
        self.plan = None          # llista de (x, y) ENU
        self.t_plan = None
        self.t_ekf = None
        self.ekf_sigmas = (math.inf, math.inf)
        self.estat = 'ESPERA'
        self.cicles = 0
        self.hold_ned = None      # (x, y, yaw) on es queda quiet el dron
        self.girant = False
        self.motiu_espera = None
        self.objectiu_assolit = None
        self.t_assolit = None     # s (rellotge del node) en què s'ha assolit l'objectiu actual
        self.land_ned = None      # (x, y, z, yaw) que es manté mentre PX4 no és en mode Land
        self.yaw_sp = None        # últim yaw NED demanat
        self.hold_z = None
        self.mapa = None          # (valors [cy, cx], origen (x, y), resolució) de /map
        self.vigilant_estat = None  # últim text de vigilant_topic
        self.motiu_espera_vig = None

        self.create_timer(PERIODE, self._tick)
        vig = f' i {self.vigilant_topic} == {VIGILANT_PREPARAT}' if self.vigilant_topic else ''
        if self.land_after >= 0.0:
            self.get_logger().info(f"Aterraré jo mateix {self.land_after:.1f} s després d'assolir "
                                   "l'objectiu (land_after)")
        self.get_logger().info(f"Altitud {p['altitude']} m, lookahead {p['lookahead']} m. "
                               f'Esperant {TOPIC_PLAN}, {self.pose_topic}, PX4{vig}...')

    # ------------------------------------------------------------ callbacks

    def _now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_position(self, msg):
        self.position = msg

    def _on_status(self, msg):
        self.status = msg

    def _on_plan(self, msg):
        self.plan = [(ps.pose.position.x, ps.pose.position.y) for ps in msg.poses]
        self.t_plan = self._now_s()

    def _on_map(self, msg):
        valors = np.asarray(msg.data, dtype=np.int8).reshape(msg.info.height, msg.info.width)
        self.mapa = (valors, (msg.info.origin.position.x, msg.info.origin.position.y),
                     msg.info.resolution)

    def _on_vigilant(self, msg):
        self.vigilant_estat = msg.data

    def _on_ekf(self, msg):
        c = msg.pose.covariance
        self.ekf_sigmas = (math.sqrt(max(c[0], c[7], 0.0)), math.sqrt(max(c[35], 0.0)))
        self.t_ekf = self._now_s()

    # ------------------------------------------------------------ publicació

    def _now_us(self):
        return self.get_clock().now().nanoseconds // 1000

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

    def _motiu_per_aturar(self):
        """None si es pot seguir el pla; si no, el motiu (text) per quedar-se quiet."""
        ara = self._now_s()
        if self.t_plan is None or ara - self.t_plan > self.p['plan_timeout']:
            return f"/plan no arriba (>{self.p['plan_timeout']} s)"
        if not self.plan:
            return 'el planificador no troba camí (/plan buit)'
        if self.t_ekf is None or ara - self.t_ekf > self.p['ekf_timeout']:
            return f"{self.pose_topic} no arriba (>{self.p['ekf_timeout']} s)"
        s_xy, s_th = self.ekf_sigmas
        if s_xy > self.p['max_sigma_xy'] or s_th > math.radians(self.p['max_sigma_theta_deg']):
            return f'l\'EKF dubta (σxy={s_xy:.2f} m, σyaw={math.degrees(s_th):.1f}°)'
        return None

    # ------------------------------------------------------------ màquina d'estats

    def _tick(self):
        if self.estat in ('INTERROMPUT', 'ATERRAT'):
            return
        p = self.position

        if self.estat == 'ATERRANT':      # PX4 ja és en mode Land: només esperar que desarmi
            if self.status.arming_state != VehicleStatus.ARMING_STATE_ARMED:
                self.get_logger().info(f'Aterrat i desarmat a NED ({p.x:.2f}, {p.y:.2f}, {p.z:.2f})')
                self._canvia_estat('ATERRAT')
            return
        if (self.estat == 'ATERRAR'
                and self.status.nav_state == VehicleStatus.NAVIGATION_STATE_AUTO_LAND):
            self._canvia_estat('ATERRANT')    # PX4 ha pres el relleu: ja no calen setpoints
            return

        if self.estat == 'ESPERA':
            falta = self.start_delay - (self._now_s() - self.t_node)
            if falta > 0.0:
                if self.motiu_espera_vig != 'start_delay':
                    self.get_logger().info(f"No prenc el control fins d'aquí a {falta:.0f} s "
                                           '(start_delay)')
                    self.motiu_espera_vig = 'start_delay'
                return
            if self.vigilant_topic and self.vigilant_estat != VIGILANT_PREPARAT:
                motiu = f'espero {self.vigilant_topic} == {VIGILANT_PREPARAT} (ara: ' \
                        f"{self.vigilant_estat or 'cap missatge'})"
                if motiu != self.motiu_espera_vig:
                    self.get_logger().info(f'No prenc el control: {motiu}')
                    self.motiu_espera_vig = motiu
                return
            if (p is not None and p.xy_valid and p.z_valid and self.status is not None
                    and self._motiu_per_aturar() is None):
                self.hold_ned = (p.x, p.y, p.heading)
                self.hold_z = p.z
                self.get_logger().info(f'Pla rebut ({len(self.plan)} punts). Prenc el control des de '
                                       f'NED ({p.x:.2f}, {p.y:.2f}, {p.z:.2f})')
                self._canvia_estat('ESCALFAMENT')
            return

        if self.estat in ('ENLAIRAR', 'SEGUIR', 'ATERRAR') and not self._armat_i_offboard():
            self.get_logger().warn('El dron ja no està armat en Offboard (canvi manual o failsafe). '
                                   'Deixo d\'enviar ordres.')
            self._canvia_estat('INTERROMPUT')
            return

        self._publish_heartbeat()
        self.cicles += 1
        hx, hy, hyaw = self.hold_ned

        if self.estat == 'ESCALFAMENT':
            self._publish_setpoint(hx, hy, self.hold_z, hyaw)
            if self.cicles >= CICLES_ESCALFAMENT:
                self._canvia_estat('ACTIVAR')

        elif self.estat == 'ACTIVAR':
            self._publish_setpoint(hx, hy, self.hold_z, hyaw)
            if self._armat_i_offboard():
                self._canvia_estat('ENLAIRAR')
            elif self.cicles % CICLES_REINTENT == 1:
                self._publish_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)
                self._publish_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)
                self.get_logger().info('Demanant mode Offboard i armat...')

        elif self.estat == 'ENLAIRAR':
            self._publish_setpoint(hx, hy, self.z_ned, hyaw)
            if abs(p.z - self.z_ned) < TOL_Z:
                self._canvia_estat('SEGUIR')

        elif self.estat == 'SEGUIR':
            self._seguir(p)

        elif self.estat == 'ATERRAR':
            # Continua manant (heartbeat + setpoint fix) fins que PX4 confirma el mode Land
            self._publish_setpoint(*self.land_ned)
            if self.cicles % CICLES_REINTENT == 1:
                self._publish_command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
                self.get_logger().info('Demanant aterratge (LAND) a PX4...')

    def _quiet(self, p, motiu, yaw=None):
        """Manté la posició on era el dron en començar a aturar-se."""
        if self.motiu_espera != motiu:
            self.get_logger().warn(f'Aturat: {motiu}')
            self.motiu_espera = motiu
            self.hold_ned = (p.x, p.y, p.heading)
        hx, hy, hyaw = self.hold_ned
        # posició fixa; el yaw, si es dona, segueix el pla (la càmera ha de mirar per on anirà)
        self._publish_setpoint(hx, hy, self.z_ned, hyaw if yaw is None else yaw)

    def _seguir(self, p):
        motiu = self._motiu_per_aturar()
        if motiu is not None:
            self._quiet(p, motiu)
            return
        if self.motiu_espera is not None and not self.motiu_espera.startswith(('cel·la', 'encara')):
            self.get_logger().info('Reprenc el seguiment del pla')
            self.motiu_espera = None

        dron_enu = ned_to_enu(p.x, p.y, p.z)[:2]
        cx, cy, i, d_final = carrot_point(dron_enu, self.plan, self.p['lookahead'],
                                          self.p['tol_vertex'])
        # Yaw del tram actual. Prop del final del tram la direcció "dron -> punt" és sorollosa
        # (10 cm de desviació a 30 cm del punt = 18°): es manté l'últim yaw demanat.
        yaws = segment_yaws(self.plan)
        fi_tram = self.plan[min(i + 1, len(self.plan) - 1)]
        if yaws and (self.yaw_sp is None or math.hypot(fi_tram[0] - dron_enu[0],
                                                       fi_tram[1] - dron_enu[1]) > DIST_YAW_FIX):
            self.yaw_sp = yaw_enu_to_ned(yaws[i])
        yaw_ned = self.yaw_sp if self.yaw_sp is not None else p.heading

        if d_final < self.p['tol_goal']:
            # Objectiu assolit: es queda a sobre amb el yaw de l'últim tram.
            final = self.plan[-1]
            if self.objectiu_assolit != final:
                self.objectiu_assolit = final
                self.t_assolit = self._now_s()
                self.get_logger().info(f'Objectiu assolit: ENU ({dron_enu[0]:.2f}, '
                                       f'{dron_enu[1]:.2f}), a {d_final:.2f} m de '
                                       f'({final[0]:.2f}, {final[1]:.2f}). Mantinc la posició.')
            nx, ny, nz = enu_to_ned(final[0], final[1], self.p['altitude'])
            self._publish_setpoint(nx, ny, nz, yaw_ned)
            if landing_due(self.t_assolit, self._now_s(), self.land_after):
                self.land_ned = (nx, ny, nz, yaw_ned)
                self._canvia_estat('ATERRAR')
            return

        # Cal girar molt? Primer girar quiet (histèresi: comença > gir_max, acaba < gir_max / 3).
        error_yaw = abs(float(angle_wrap(yaw_ned - p.heading)))
        if not self.girant and error_yaw > self.gir_max:
            self.girant = True
            self.hold_ned = (p.x, p.y, yaw_ned)
            self.gir_inici = (p.heading, self._now_s())
            self.get_logger().info(f'Giro quiet {math.degrees(error_yaw):.0f}° abans d\'avançar')
        elif self.girant and error_yaw < self.gir_max / 3.0:
            self.girant = False
        if self.girant:
            hx, hy, _ = self.hold_ned
            yaw0, t0 = self.gir_inici
            self._publish_setpoint(hx, hy, self.z_ned,
                                   ramp_angle(yaw0, yaw_ned, self.yaw_rate, self._now_s() - t0))
            return

        # Mirar abans d'avançar: els propers clear_ahead m del camí han d'estar vistos i lliures.
        if self.mapa is None:
            self._quiet(p, f'encara no ha arribat {TOPIC_MAP}', yaw_ned)
            return
        valors, origen, res = self.mapa
        davant = unseen_ahead(valors, origen, res, dron_enu, self.plan, i, self.p['clear_ahead'])
        if davant is not None:
            self._quiet(p, f"cel·la {davant[1]} a menys de {self.p['clear_ahead']} m pel camí: "
                           'espero que el mapa la vegi lliure o un pla nou', yaw_ned)
            return
        if self.motiu_espera is not None:
            self.get_logger().info('Camí vist i lliure: reprenc el seguiment')
            self.motiu_espera = None

        nx, ny, nz = enu_to_ned(cx, cy, self.p['altitude'])
        self._publish_setpoint(nx, ny, nz, yaw_ned)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = PathFollower()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except ValueError as e:
        print(f'[path_follower] ERROR: {e}')
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
