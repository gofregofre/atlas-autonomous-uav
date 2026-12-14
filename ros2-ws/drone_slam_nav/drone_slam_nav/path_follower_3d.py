"""Node path_follower_3d (Fita 5c, Fase 35): segueix el /plan 3D amb PX4 en mode Offboard.

Evolució de path_follower.py (mateix esquelet validat en vol): 20 Hz continus a tots els estats
actius, `start_delay` (45 s amb el launch), espera `/vigilant/estat == PREPARAT`, gir quiet a
`yaw_rate_deg` (30 °/s, DIARI §27) i `land_after` (aterra ell mateix: cap procés nou en vol,
§24/§25).

Estats: ESPERA -> ESCALFAMENT -> ACTIVAR -> ENLAIRAR -> REPLANIFICAR -> SEGUIR -> ATERRAR
        -> ATERRANT -> ATERRAT (o INTERROMPUT si algú canvia de mode o hi ha un failsafe).

Diferències amb el 2D (decisions tancades, LEDGER §0):
  - ENLAIRAR: puja en vertical a `altitude` m per sobre del punt d'enlairament (consigna RELATIVA,
    waypoints.consigna_z_relativa, DIARI §37/§41). Es registra al log la z que PX4 creu tenir a
    terra.
  - REPLANIFICAR (DIARI §46): el /plan s'ha calculat amb el dron a terra (comença a z 1,12 m). En
    arribar a l'alçada, publica 1 cop /goal_pose (goal_x/y/z, o l'últim punt del /plan) i espera el
    2n /plan que arriba després (el 1r podria ser el vell, publicat pel temporitzador d'1 Hz).
  - SEGUIR: pastanaga 3D (path_utils_3d.carrot_point_3d: avança pel camí, |dz| <= max_dz_step 0,6 m
    ≈ v_z 0,6 m/s amb MPC_Z_P 1,0, no talla cantonades, z dins de [z_min, z_max]) sobre el /plan,
    que és al marc de l'EKF2 (el mateix que el mapa i el planificador).
  - MAI VOLAR A CEGUES (unseen_ahead_3d sobre /map3d/grid_bytes, els `clear_ahead` m del camí):
      'ocupat' -> parada immediata; 'desconegut' a d -> lookahead efectiu
      min(lookahead, max(0, d - stop_unseen)) (frenada suau fins a 1,0 m de la frontera); d <= 1,0 m
      -> parada.
  - Encallament: qualsevol parada a SEGUIR (unseen, frontera a <= stop_unseen + 1 vòxel, /plan buit
    o que no arriba, pose que no arriba o EKF que dubta). Avís (WARN) als `unseen_timeout` s; si
    land_after >= 0, LAND net als `stuck_land` s en lloc de quedar-se penjat. El rellotge torna a
    zero quan el dron torna a avançar de debò.
  - Sota el dron el LiDAR no hi veu (±15°): si el camí troba un desconegut, la columna del dron fins
    a 0,30 m del terra que mesura el làser 1D cap avall (dist_bottom de PX4) compta com a vista i
    lliure (DIARI §50; path_utils_3d.clear_column_below).
  - Yaw: el del tram on és la pastanaga nominal (mira cap on anirà); el /plan té un punt cada
    0,4 m, i la regla del 2D (congelar-lo a < 0,5 m del final del tram) no el deixaria girar mai.

CPU (DIARI §42): /map3d/grid_bytes (663 KB, 1 Hz) amb raw=True; només es descodifica quan canvia.
Executor per defecte (el validat en vol amb path_follower / waypoint_flyer).

Marcs: /plan i /px4/pose en ENU 'map' (= origen local de PX4); PX4 vol NED (frames.py).

Ús (normalment des de fita5c_nav3d.launch.py follower:=true):
  ros2 run drone_slam_nav path_follower_3d --ros-args -p goal_x:=-10.0 -p goal_y:=-1.5
"""
import math

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.serialization import deserialize_message

from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Path
from rcl_interfaces.msg import ParameterDescriptor
from std_msgs.msg import String, UInt8MultiArray
from px4_msgs.msg import (OffboardControlMode, TrajectorySetpoint, VehicleCommand,
                          VehicleLocalPosition, VehicleStatus)

from .ekf import angle_wrap
from .frames import enu_to_ned, ned_to_enu, yaw_enu_to_ned
from .path_utils import landing_due
from .path_utils_3d import (STOP_UNSEEN, carrot_point_3d, clear_column_below, closest_segment_3d,
                            lookahead_unseen, stall_action, stall_since, turn_yaw_step,
                            unseen_ahead_3d, unseen_progressa)
from .planner_3d import horizontal_mask_3d, path_yaws_3d
from .voxel_map_3d import decode_grid_meta
from .waypoints import consigna_z_relativa

TOPIC_LOCAL_POSITION = '/fmu/out/vehicle_local_position_v1'
TOPIC_STATUS = '/fmu/out/vehicle_status_v4'
TOPIC_OFFBOARD_MODE = '/fmu/in/offboard_control_mode'
TOPIC_SETPOINT = '/fmu/in/trajectory_setpoint'
TOPIC_COMMAND = '/fmu/in/vehicle_command'
TOPIC_PLAN = '/plan'
TOPIC_POSE = '/px4/pose'
TOPIC_GRID = '/map3d/grid_bytes'
TOPIC_GOAL = '/goal_pose'
VIGILANT_PREPARAT = 'PREPARAT'   # valor de /vigilant/estat que permet armar (= vigilant_core)

PERIODE = 0.05           # s -> 20 Hz
CICLES_ESCALFAMENT = 20  # ~1 s de setpoints abans de demanar Offboard
CICLES_REINTENT = 20     # reenvia mode+armat cada ~1 s
TOL_Z = 0.15             # m (ENLAIRAR)
PLANS_NOUS = 2           # REPLANIFICAR: el 2n /plan després de la petició és segur que és el nou

NAN3 = [math.nan] * 3


class PathFollower3D(Node):

    def __init__(self):
        super().__init__('path_follower_3d')
        lliure = ParameterDescriptor(dynamic_typing=True)    # 9, 9.0 o 'nan' des d'un launch

        self.declare_parameter('altitude', 2.0)           # m sobre el punt d'enlairament (ENLAIRAR)
        self.declare_parameter('lookahead', 0.75)         # m -> v ≈ 0,95 · 0,75 ≈ 0,71 m/s
        self.declare_parameter('max_dz_step', 0.6)        # m -> v_z ≈ 0,6 m/s (MPC_Z_P 1,0)
        self.declare_parameter('z_min', 1.0)              # m, capes on planifica el P34
        self.declare_parameter('z_max', 5.5)
        self.declare_parameter('tol_goal', 0.2)           # m (3D) per donar l'objectiu per assolit
        self.declare_parameter('turn_in_place_deg', 30.0)
        self.declare_parameter('yaw_rate_deg', 30.0)      # °/s de la consigna en un gir quiet
        self.declare_parameter('plan_timeout', 3.0)       # s
        self.declare_parameter('ekf_timeout', 1.0)        # s
        self.declare_parameter('max_sigma_xy', 0.5)       # m
        self.declare_parameter('max_sigma_theta_deg', 10.0)
        self.declare_parameter('clear_ahead', 2.0)        # m de camí que cal haver vist lliures
        self.declare_parameter('stop_unseen', STOP_UNSEEN)  # m fins a la frontera desconeguda
        self.declare_parameter('unseen_timeout', 8.0)     # s encallat -> WARN
        self.declare_parameter('stuck_land', 25.0)        # s encallat -> LAND (si land_after >= 0)
        self.declare_parameter('goal_x', math.nan, lliure)  # objectiu per reenviar des de l'aire
        self.declare_parameter('goal_y', math.nan, lliure)
        self.declare_parameter('goal_z', 2.0, lliure)
        self.declare_parameter('pose_topic', TOPIC_POSE)
        self.declare_parameter('vigilant_topic', '')      # '/vigilant/estat' sense GPS
        self.declare_parameter('start_delay', 0.0)        # s de vida del node abans del control
        self.declare_parameter('land_after', -1.0)        # s a l'objectiu abans del LAND; < 0 = mai
        p = {n: self.get_parameter(n).value for n in [
            'altitude', 'lookahead', 'max_dz_step', 'z_min', 'z_max', 'tol_goal',
            'turn_in_place_deg', 'yaw_rate_deg', 'plan_timeout', 'ekf_timeout', 'max_sigma_xy',
            'max_sigma_theta_deg', 'clear_ahead', 'stop_unseen', 'unseen_timeout', 'stuck_land',
            'goal_x', 'goal_y', 'goal_z', 'start_delay', 'land_after']}
        p = {n: float(v) for n, v in p.items()}
        if not 0.5 <= p['altitude'] <= 10.0 or not 0.2 <= p['lookahead'] <= 3.0:
            raise ValueError(f"altitude {p['altitude']} fora de [0.5, 10] o lookahead "
                             f"{p['lookahead']} fora de [0.2, 3]")
        if not 0.0 < p['max_dz_step'] <= 1.0 or not 0.0 < p['z_min'] < p['z_max']:
            raise ValueError(f"max_dz_step {p['max_dz_step']} fora de (0, 1] o z [{p['z_min']}, "
                             f"{p['z_max']}] no vàlid")
        if not 0.0 < p['stop_unseen'] < p['clear_ahead']:
            raise ValueError(f"cal 0 < stop_unseen ({p['stop_unseen']}) < clear_ahead "
                             f"({p['clear_ahead']})")
        if not 0.0 < p['unseen_timeout'] < p['stuck_land'] or p['start_delay'] < 0.0:
            raise ValueError(f"cal 0 < unseen_timeout ({p['unseen_timeout']}) < stuck_land "
                             f"({p['stuck_land']}) i start_delay >= 0")
        self.p = p
        self.pose_topic = str(self.get_parameter('pose_topic').value)
        self.vigilant_topic = str(self.get_parameter('vigilant_topic').value)
        self.start_delay = p['start_delay']
        self.land_after = p['land_after']
        self.gir_max = math.radians(p['turn_in_place_deg'])
        self.yaw_rate = math.radians(p['yaw_rate_deg'])
        self.t_node = self._now_s()

        qos_px4 = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             history=HistoryPolicy.KEEP_LAST, depth=1)
        qos_latched = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                 history=HistoryPolicy.KEEP_LAST, depth=1)
        self.pub_mode = self.create_publisher(OffboardControlMode, TOPIC_OFFBOARD_MODE, qos_px4)
        self.pub_setpoint = self.create_publisher(TrajectorySetpoint, TOPIC_SETPOINT, qos_px4)
        self.pub_command = self.create_publisher(VehicleCommand, TOPIC_COMMAND, qos_px4)
        # Creat ARA (no en vol): cap entitat DDS nova amb el dron a l'aire (DIARI §25)
        self.pub_goal = self.create_publisher(PoseStamped, TOPIC_GOAL, 10)
        self.create_subscription(VehicleLocalPosition, TOPIC_LOCAL_POSITION, self._on_position,
                                 qos_px4)
        self.create_subscription(VehicleStatus, TOPIC_STATUS, self._on_status, qos_px4)
        self.create_subscription(Path, TOPIC_PLAN, self._on_plan, qos_latched)
        self.create_subscription(PoseWithCovarianceStamped, self.pose_topic, self._on_pose, 10)
        self.create_subscription(UInt8MultiArray, TOPIC_GRID, self._on_grid, qos_latched, raw=True)
        if self.vigilant_topic:
            self.create_subscription(String, self.vigilant_topic, self._on_vigilant, qos_latched)

        self.position = None
        self.status = None
        self.plan = None          # ndarray (N, 3) ENU; (0, 3) = /plan buit
        self.t_plan = None
        self.n_plans = 0          # /plan rebuts (per a REPLANIFICAR)
        self.t_pose = None
        self.pose_sigmas = (math.inf, math.inf)
        self.raw_grid = None      # bytes serialitzats de l'últim /map3d/grid_bytes
        self.raw_grid_usat = None
        self.mapa = None          # (grid uint8 (nz, ny, nx), origen (x, y, z), resolució)
        self.vigilant_estat = None
        self.estat = 'ESPERA'
        self.cicles = 0
        self.hold = None          # (x, y, z, yaw) NED on es queda quiet el dron
        self.z_enlairar = None    # z NED de la consigna d'enlairament (relativa, §37)
        self.girant = False
        self.gir = (0.0, 0, 0.0)  # gir quiet: (consigna yaw NED, sentit +1/-1/0, s de l'últim pas)
        self.motiu_espera = None  # clau de l'última parada (None = avançant)
        self.motiu_espera_vig = None
        self.objectiu_assolit = None
        self.t_assolit = None
        self.land_ned = None      # (x, y, z, yaw) que es manté mentre PX4 no és en mode Land
        self.yaw_sp = None        # últim yaw NED demanat
        self.peticio = None       # (s, n_plans) en publicar /goal_pose des de l'aire
        self.t_encallat = None    # rellotge d'encallament (s) o None
        self.avisat = False

        self.create_timer(PERIODE, self._tick)
        vig = f' i {self.vigilant_topic} == {VIGILANT_PREPARAT}' if self.vigilant_topic else ''
        if self.land_after >= 0.0:
            self.get_logger().info(f"Aterraré jo mateix {self.land_after:.1f} s després d'assolir "
                                   f"l'objectiu (land_after), o als {p['stuck_land']:.0f} s "
                                   'encallat (stuck_land)')
        self.get_logger().info(
            f"Altitud d'enlairament {p['altitude']} m (relativa), lookahead {p['lookahead']} m, "
            f"max_dz_step {p['max_dz_step']} m, z [{p['z_min']}, {p['z_max']}] m, clear_ahead "
            f"{p['clear_ahead']} m, stop_unseen {p['stop_unseen']} m, "
            f"avís {p['unseen_timeout']} s. "
            f'Esperant {TOPIC_PLAN}, {TOPIC_GRID}, {self.pose_topic}, PX4{vig}...')

    # ------------------------------------------------------------ callbacks

    def _now_s(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_position(self, msg):
        self.position = msg

    def _on_status(self, msg):
        self.status = msg

    def _on_plan(self, msg):
        self.plan = np.array([(ps.pose.position.x, ps.pose.position.y, ps.pose.position.z)
                              for ps in msg.poses], dtype=float).reshape(-1, 3)
        self.t_plan = self._now_s()
        self.n_plans += 1

    def _on_grid(self, raw):
        self.raw_grid = raw

    def _on_vigilant(self, msg):
        self.vigilant_estat = msg.data

    def _on_pose(self, msg):
        c = msg.pose.covariance
        self.pose_sigmas = (math.sqrt(max(c[0], c[7], 0.0)), math.sqrt(max(c[35], 0.0)))
        self.t_pose = self._now_s()

    def _mapa_actual(self):
        """Descodifica /map3d/grid_bytes només si ha canviat (1 Hz com a màxim)."""
        raw = self.raw_grid
        if raw is not None and raw is not self.raw_grid_usat:
            msg = deserialize_message(raw, UInt8MultiArray)
            shape, origin, res = decode_grid_meta([(d.label, d.size, d.stride)
                                                   for d in msg.layout.dim])
            self.mapa = (np.frombuffer(msg.data, dtype=np.uint8).reshape(shape), origin, res)
            self.raw_grid_usat = raw
        return self.mapa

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

    def _demana_pla_des_de_l_aire(self):
        """Publica 1 cop /goal_pose (DIARI §46). False si no hi ha cap objectiu per reenviar."""
        gx, gy, gz = self.p['goal_x'], self.p['goal_y'], self.p['goal_z']
        if math.isnan(gx) or math.isnan(gy):
            if self.plan is None or len(self.plan) == 0:
                return False
            gx, gy, gz = (float(v) for v in self.plan[-1])
        msg = PoseStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'map'
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = gx, gy, gz
        msg.pose.orientation.w = 1.0
        self.pub_goal.publish(msg)
        self.peticio = (self._now_s(), self.n_plans)
        self.get_logger().info(f'Demano un pla nou des de l\'aire: objectiu ENU ({gx:.2f}, '
                               f'{gy:.2f}, {gz:.2f})')
        return True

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
        """None si es pot seguir el pla; si no, (clau, text) per quedar-se quiet."""
        ara = self._now_s()
        if self.t_plan is None or ara - self.t_plan > self.p['plan_timeout']:
            return 'plan_timeout', f"/plan no arriba (>{self.p['plan_timeout']} s)"
        if len(self.plan) == 0:
            return 'plan_buit', 'el planificador no troba camí (/plan buit)'
        if self.t_pose is None or ara - self.t_pose > self.p['ekf_timeout']:
            return 'pose', f"{self.pose_topic} no arriba (>{self.p['ekf_timeout']} s)"
        s_xy, s_th = self.pose_sigmas
        if s_xy > self.p['max_sigma_xy'] or s_th > math.radians(self.p['max_sigma_theta_deg']):
            return 'ekf', f'l\'EKF dubta (σxy={s_xy:.2f} m, σyaw={math.degrees(s_th):.1f}°)'
        return None

    # ------------------------------------------------------------ màquina d'estats

    def _tick(self):
        if self.estat in ('INTERROMPUT', 'ATERRAT'):
            return
        p = self.position

        if self.estat == 'ATERRANT':      # PX4 ja és en mode Land: només esperar que desarmi
            if self.status.arming_state != VehicleStatus.ARMING_STATE_ARMED:
                self.get_logger().info(f'Aterrat i desarmat a NED ({p.x:.2f}, {p.y:.2f}, '
                                       f'{p.z:.2f})')
                self._canvia_estat('ATERRAT')
            return
        if (self.estat == 'ATERRAR'
                and self.status.nav_state == VehicleStatus.NAVIGATION_STATE_AUTO_LAND):
            self._canvia_estat('ATERRANT')    # PX4 ha pres el relleu: ja no calen setpoints
            return

        if self.estat == 'ESPERA':
            self._espera(p)
            return

        if (self.estat in ('ENLAIRAR', 'REPLANIFICAR', 'SEGUIR', 'ATERRAR')
                and not self._armat_i_offboard()):
            self.get_logger().warn('El dron ja no està armat en Offboard (canvi manual o '
                                   'failsafe). Deixo d\'enviar ordres.')
            self._canvia_estat('INTERROMPUT')
            return

        self._publish_heartbeat()
        self.cicles += 1
        hx, hy, hz, hyaw = self.hold

        if self.estat == 'ESCALFAMENT':
            self._publish_setpoint(hx, hy, hz, hyaw)
            if self.cicles >= CICLES_ESCALFAMENT:
                self._canvia_estat('ACTIVAR')

        elif self.estat == 'ACTIVAR':
            self._publish_setpoint(hx, hy, hz, hyaw)
            if self._armat_i_offboard():
                self._canvia_estat('ENLAIRAR')
            elif self.cicles % CICLES_REINTENT == 1:
                self._publish_command(VehicleCommand.VEHICLE_CMD_DO_SET_MODE, 1.0, 6.0)
                self._publish_command(VehicleCommand.VEHICLE_CMD_COMPONENT_ARM_DISARM, 1.0)
                self.get_logger().info('Demanant mode Offboard i armat...')

        elif self.estat == 'ENLAIRAR':
            self._publish_setpoint(hx, hy, self.z_enlairar, hyaw)
            if abs(p.z - self.z_enlairar) < TOL_Z:
                ex, ey, ez = ned_to_enu(p.x, p.y, p.z)
                self.get_logger().info(f'Enlairat: ENU ({ex:.2f}, {ey:.2f}, {ez:.2f})')
                self.hold = (hx, hy, self.z_enlairar, hyaw)
                if self._demana_pla_des_de_l_aire():
                    self._canvia_estat('REPLANIFICAR')
                else:
                    self.get_logger().warn('No hi ha cap objectiu per reenviar: segueixo el pla '
                                           'que hi ha')
                    self._canvia_estat('SEGUIR')

        elif self.estat == 'REPLANIFICAR':
            self._publish_setpoint(hx, hy, hz, hyaw)
            t_pet, n_pet = self.peticio
            if self.n_plans - n_pet >= PLANS_NOUS:
                n = 0 if self.plan is None else len(self.plan)
                zs = (f', z {self.plan[:, 2].min():.2f}..{self.plan[:, 2].max():.2f} m'
                      if n else '')
                self.get_logger().info(f'Pla nou des de l\'aire: {n} punts{zs}')
                self._canvia_estat('SEGUIR')
            elif self._now_s() - t_pet > self.p['plan_timeout']:
                self.get_logger().warn(f"Cap pla nou en {self.p['plan_timeout']} s: passo a "
                                       'SEGUIR (si el pla no arriba, s\'aturarà)')
                self._canvia_estat('SEGUIR')

        elif self.estat == 'SEGUIR':
            self._seguir(p)

        elif self.estat == 'ATERRAR':
            # Continua manant (heartbeat + setpoint fix) fins que PX4 confirma el mode Land
            self._publish_setpoint(*self.land_ned)
            if self.cicles % CICLES_REINTENT == 1:
                self._publish_command(VehicleCommand.VEHICLE_CMD_NAV_LAND)
                self.get_logger().info('Demanant aterratge (LAND) a PX4...')

    def _espera(self, p):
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
        if (p is None or not p.xy_valid or not p.z_valid or self.status is None
                or self._motiu_per_aturar() is not None or self._mapa_actual() is None):
            return
        try:
            self.z_enlairar = consigna_z_relativa(p.z, self.p['altitude'])
        except ValueError as e:
            self.get_logger().error(f'ERROR: no enlairo: {e}')
            self._canvia_estat('INTERROMPUT')
            return
        self.hold = (p.x, p.y, p.z, p.heading)
        ex, ey, ez = ned_to_enu(p.x, p.y, p.z)
        self.get_logger().info(
            f'Pla rebut ({len(self.plan)} punts, z {self.plan[:, 2].min():.2f}..'
            f'{self.plan[:, 2].max():.2f} m). Prenc el control des de ENU ({ex:.2f}, {ey:.2f}, '
            f'{ez:.2f}); z a terra NED {p.z:+.2f} -> consigna d\'enlairament z NED '
            f"{self.z_enlairar:+.2f} ({self.p['altitude']:.1f} m sobre el terra)")
        self._canvia_estat('ESCALFAMENT')

    # ------------------------------------------------------------ SEGUIR

    def _parat(self, p, clau, text, yaw=None):
        """Es queda quiet (x, y, z) on era el dron en començar a aturar-se. `clau` estable (sense
        xifres que canviïn): si no, el punt de parada es mouria a cada cicle."""
        if self.motiu_espera != clau:
            self.get_logger().warn(f'Aturat: {text}')
            self.motiu_espera = clau
            self.hold = (p.x, p.y, p.z, p.heading)
        hx, hy, hz, hyaw = self.hold
        # posició fixa; el yaw, si es dona, segueix el pla (mira per on anirà)
        self._publish_setpoint(hx, hy, hz, hyaw if yaw is None else yaw)

    def _encallament(self, p, parat, text):
        """Rellotge d'encallament: avís als unseen_timeout s; LAND als stuck_land s (si
        land_after >= 0). Retorna True si ha demanat LAND."""
        ara = self._now_s()
        self.t_encallat = stall_since(self.t_encallat, ara, parat)
        if self.t_encallat is None:
            self.avisat = False
            return False
        accio = stall_action(self.t_encallat, ara, self.p['unseen_timeout'], self.p['stuck_land'],
                             self.land_after >= 0.0)
        t = ara - self.t_encallat
        if accio == 'avis' and not self.avisat:
            land = (f" (LAND als {self.p['stuck_land']:.0f} s)" if self.land_after >= 0.0 else '')
            self.get_logger().warn(f'ENCALLAT {t:.1f} s ({text}): NO avanço a cegues; espero el '
                                   f'mapa o un pla nou{land}')
            self.avisat = True
        elif accio == 'land':
            hx, hy, hz, hyaw = self.hold if self.motiu_espera is not None else (
                p.x, p.y, p.z, p.heading)
            self.land_ned = (hx, hy, hz, hyaw)
            self.get_logger().warn(f'ENCALLAT {t:.1f} s ({text}): demano LAND aquí. L\'objectiu NO '
                                   's\'ha assolit')
            self._canvia_estat('ATERRAR')
            return True
        return False

    def _seguir(self, p):
        motiu = self._motiu_per_aturar()
        if motiu is not None:
            self.girant = False     # en reprendre, el gir quiet torna a començar des del rumb real
            if not self._encallament(p, True, motiu[1]):
                self._parat(p, *motiu)
            return

        pos = np.array(ned_to_enu(p.x, p.y, p.z), dtype=float)
        plan, pp = self.plan, self.p
        d_final = float(np.linalg.norm(plan[-1] - pos))
        yaws = path_yaws_3d(plan)

        if d_final < pp['tol_goal']:
            # Objectiu assolit: es queda a sobre amb el yaw de l'últim tram.
            self.girant = False     # un objectiu nou ha de començar el gir quiet des del rumb real
            self._encallament(p, False, '')
            final = plan[-1]
            if self.objectiu_assolit is None or not np.allclose(self.objectiu_assolit, final):
                self.objectiu_assolit = final.copy()
                self.t_assolit = self._now_s()
                self.get_logger().info(f'Objectiu assolit: ENU ({pos[0]:.2f}, {pos[1]:.2f}, '
                                       f'{pos[2]:.2f}), a {d_final:.2f} m de ({final[0]:.2f}, '
                                       f'{final[1]:.2f}, {final[2]:.2f}). Mantinc la posició.')
            yaw_ned = self.yaw_sp if self.yaw_sp is not None else p.heading
            nx, ny, nz = enu_to_ned(final[0], final[1],
                                    min(max(final[2], pp['z_min']), pp['z_max']))
            self._publish_setpoint(nx, ny, nz, yaw_ned)
            if landing_due(self.t_assolit, self._now_s(), self.land_after):
                self.land_ned = (nx, ny, nz, yaw_ned)
                self._canvia_estat('ATERRAR')
            return

        # Yaw: el del tram on és la pastanaga nominal (mira cap on anirà). Si el pla no té cap tram
        # horitzontal (1 sol punt quan el planificador el retalla prop de l'objectiu, o un tram
        # vertical; criteri de horizontal_mask_3d, DIARI §59), path_yaws_3d dona 0 (est): es
        # manté l'últim yaw.
        if len(plan) >= 2 and horizontal_mask_3d(plan).any():
            c_nom, _, _ = carrot_point_3d(plan, pos, pp['lookahead'], pp['max_dz_step'],
                                          pp['z_min'], pp['z_max'])
            self.yaw_sp = yaw_enu_to_ned(yaws[closest_segment_3d(plan, c_nom)[0]])
        elif self.yaw_sp is None:
            self.yaw_sp = p.heading
        yaw_ned = self.yaw_sp

        # Cal girar molt? Primer girar quiet (histèresi: comença > gir_max, acaba < gir_max / 3).
        # La consigna avança pas a pas des de l'última (turn_yaw_step, DIARI §48): si un pla nou
        # canvia yaw_ned a mig gir, continua des d'on és i no inverteix el sentit prop de ±180°.
        error_yaw = abs(float(angle_wrap(yaw_ned - p.heading)))
        if not self.girant and error_yaw > self.gir_max:
            self.girant = True
            self.hold = (p.x, p.y, p.z, yaw_ned)
            self.gir = (p.heading, 0, self._now_s())
            self.get_logger().info(f'Giro quiet {math.degrees(error_yaw):.0f}° abans d\'avançar')
        elif self.girant and error_yaw < self.gir_max / 3.0:
            self.girant = False
        if self.girant:
            self._encallament(p, False, '')      # girar quiet és part del pla, no un encallament
            hx, hy, hz, _ = self.hold
            yaw_c, sentit, t_c = self.gir
            ara = self._now_s()
            yaw_c, sentit = turn_yaw_step(yaw_c, yaw_ned, self.yaw_rate, ara - t_c, sentit)
            self.gir = (yaw_c, sentit, ara)
            self._publish_setpoint(hx, hy, hz, yaw_c)
            return

        # MAI VOLAR A CEGUES: els propers clear_ahead m del camí han d'estar vistos i lliures.
        mapa = self._mapa_actual()
        if mapa is None:
            if not self._encallament(p, True, f'encara no ha arribat {TOPIC_GRID}'):
                self._parat(p, 'mapa', f'encara no ha arribat {TOPIC_GRID}', yaw_ned)
            return
        grid, origin, res = mapa
        davant = unseen_ahead_3d(grid, origin, res, plan, pos, pp['clear_ahead'])
        # Sota el dron el LiDAR és cec (±15°); el làser 1D cap avall (dist_bottom de PX4) hi veu:
        # la columna del dron fins a 0,30 m del terra que mesura és vista i lliure (DIARI §50).
        if (davant is not None and davant[1] == 'desconegut' and p.dist_bottom_valid
                and p.dist_bottom_sensor_bitfield & VehicleLocalPosition.DIST_BOTTOM_SENSOR_RANGE):
            grid_l, n_col = clear_column_below(grid, origin, res, pos, float(p.dist_bottom))
            if n_col > 0:
                davant_l = unseen_ahead_3d(grid_l, origin, res, plan, pos, pp['clear_ahead'])
                if davant_l is None or davant_l[0] > davant[0] + 1e-6:
                    self.get_logger().info(
                        f'Làser cap avall ({float(p.dist_bottom):.2f} m): {n_col} vòxels de sota '
                        'vistos lliures', throttle_duration_sec=2.0)
                    davant = davant_l
        la = lookahead_unseen(davant, pp['lookahead'], pp['stop_unseen'])
        avança = unseen_progressa(davant, pp['stop_unseen'], res)
        text = ('' if davant is None else
                f"vòxel {davant[1]} a {davant[0]:.2f} m pel camí, a ENU ({davant[2][0]:.2f}, "
                f'{davant[2][1]:.2f}, {davant[2][2]:.2f})')
        if self._encallament(p, not avança, text):
            return
        if la <= 0.0:
            self._parat(p, f'unseen_{davant[1]}', f'{text}: espero que el mapa el vegi lliure o '
                        'un pla nou', yaw_ned)
            return
        if self.motiu_espera is not None:
            self.get_logger().info('Camí vist i lliure: reprenc el seguiment')
            self.motiu_espera = None
        if la < pp['lookahead']:
            self.get_logger().info(f'Frenada suau: {text}; lookahead {la:.2f} m',
                                   throttle_duration_sec=2.0)

        c, _, _ = carrot_point_3d(plan, pos, la, pp['max_dz_step'], pp['z_min'], pp['z_max'])
        nx, ny, nz = enu_to_ned(c[0], c[1], c[2])
        self._publish_setpoint(nx, ny, nz, yaw_ned)


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = PathFollower3D()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except ValueError as e:
        print(f'[path_follower_3d] ERROR: {e}')
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
