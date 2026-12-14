"""Node fdir_node (Fase 5b): detecta un GPS atacat, l'aïlla i passa l'EKF2 a la visió LiDAR.

Connecta el nucli pur (fdir_core.py) amb els tòpics reals:

  /fmu/out/vehicle_gps_position (~31 Hz) --+
  /fmu/out/vehicle_local_position_v1       |  ref_lat/ref_lon (quan xy_global): GPS -> NED local
  /ev/shadow_odometry (10 Hz, LiDAR ombra) +-> residu = GPS interpolat al segell LiDAR - LiDAR
                                               -> fdir_core.Fdir (NIS, regles R1-R3, estats)
  /fmu/out/estimator_status_flags (5 Hz)   -> ISOLAT -> RECUPERAT_SENSE_GPS
  /fmu/out/vehicle_command_ack_v1          -> ACK de l'ordre 43006

Publica:
  /fdir/state    std_msgs/String latched: ARRENCANT | NOMINAL | SOSPITA | ALARMA_GPS | ISOLAT |
                 RECUPERAT_SENSE_GPS. A cada canvi i cada state_period_s (0,5 s).
  /fdir/ev_gate  std_msgs/Bool latched: False fins que l'aïllament és confirmat (porta de la
                 visió d'ev_publisher cap a l'EKF2).
  /fdir/info     std_msgs/String (JSON, 10 Hz): xifres per als jutges i els logs.
  /fmu/in/vehicle_command: VEHICLE_CMD_ESTIMATOR_SENSOR_ENABLE (43006), param1 = 0 (GPS),
                 param2 = 0 (instància), param3 = 0 (apagar).

SEQÜÈNCIA D'AÏLLAMENT (PRE_AUDITORIA C1, fdir_core.SequenciaAillament): en ALARMA_GPS s'envia
l'ordre 43006 cada cmd_period_s amb la porta EV TANCADA; només quan arriba l'ACK ACCEPTED i
passen ack_margin_s més, s'obre la porta. Mai alhora: una sola mostra de visió fusionada amb
el GPS atacat encara actiu contaminaria per sempre el biaix de visió de l'EKF2.

RELLOTGES: tot en segons del rellotge de ROS des que neix el node. El GPS es data amb el seu
`timestamp` - gps_delay_s (a Gazebo la posició és de l'instant `timestamp`; PX4 hi posa
timestamp_sample = timestamp - 110 ms, el retard que suposa a un receptor real: en un dron real
gps_delay_s = 0.11). El LiDAR, amb el timestamp_sample de l'ombra (arribada del núvol cru).
El silenci del GPS es mesura amb l'hora d'ARRIBADA dels missatges.

ARRENCADA: el node publica ARRENCANT i NO vigila fins que han passat warmup_s (10 s) i ha
pogut calcular un residu fresc. En engegar la pila, els participants DDS nous encallen els
tòpics 260-430 ms (DIARI §25): vigilant des del primer instant, la regla del silenci (0,30 s)
donaria alarmes falses. ARRENCANT no és un estat "amb GPS vàlid" per al vigilant.

RESIDU SENSE TENDÈNCIA (detrend_from_s / detrend_to_s) i límit absolut (abs_limit_m): vegeu
fdir_core.py. Els logs i /fdir/info donen el residu CRU; el NIS és el del residu net.

PERSISTÈNCIA de R1 (salut) i R2 (salt): persist_s = 0,25 s, no els 0,30 s per defecte del nucli.
Amb mostres LiDAR a 10 Hz "0,30 s" vol dir 3 intervals, però amb el jitter real 3 intervals
poden fer 0,298 s i llavors cal esperar una 5a mostra (MESURAT al vol atac_step_v1: alarma
als 467 ms). Amb 0,25 s l'alarma salta sempre a la 4a mostra alta seguida i mai a la 3a.

La reintegració del GPS (tornar-lo a fer servir en el mateix vol) NO es fa (PRE_AUDITORIA C8).

Ús:  ros2 run drone_slam_nav fdir_node        (normalment dins fita5b.launch.py)
"""
import json
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from px4_msgs.msg import (EstimatorStatusFlags, SensorGps, VehicleCommand, VehicleCommandAck,
                          VehicleLocalPosition, VehicleOdometry)
from std_msgs.msg import Bool, String

from .fdir_core import (ALARMA_GPS, INTERP_ESPERA, INTERP_OK, NOMINAL, SIGMA_R, SOSPITA,
                        BufferGps, Fdir, SequenciaAillament, residu_ne)
from .gps_attack_core import latlon_to_ned

TOPIC_GPS = '/fmu/out/vehicle_gps_position'
TOPIC_LOCAL_POSITION = '/fmu/out/vehicle_local_position_v1'
TOPIC_FLAGS = '/fmu/out/estimator_status_flags'
TOPIC_ACK = '/fmu/out/vehicle_command_ack_v1'
TOPIC_COMMAND = '/fmu/in/vehicle_command'
TOPIC_STATE = '/fdir/state'
TOPIC_GATE = '/fdir/ev_gate'
TOPIC_INFO = '/fdir/info'

CMD_SENSOR_ENABLE = 43006        # VehicleCommand.VEHICLE_CMD_ESTIMATOR_SENSOR_ENABLE
FUSION_SOURCE_GPS = 0.0
ACK_ACCEPTED = 0                 # VehicleCommandAck.VEHICLE_CMD_RESULT_ACCEPTED
ARRENCANT = 'ARRENCANT'
PERIODE = 0.01                   # s (100 Hz): resolució del silenci i del marge de 30 ms
MAX_ESPERA_GPS_S = 0.5           # un residu pendent que no troba GPS en aquest temps es llença


class FdirNode(Node):

    def __init__(self):
        super().__init__('fdir_node')
        self.declare_parameter('shadow_topic', '/ev/shadow_odometry')
        self.declare_parameter('sigma_r', SIGMA_R)
        self.declare_parameter('detrend_from_s', 6.0)     # línia de base: [t-6, t-1,5] s
        self.declare_parameter('detrend_to_s', 1.5)       # (detrend_from_s = 0: residu cru)
        self.declare_parameter('abs_limit_m', 0.75)       # regla R4, 1 s (<= 0: desactivada)
        self.declare_parameter('persist_s', 0.25)         # R1 salut i R2 (vegeu més avall)
        self.declare_parameter('warmup_s', 10.0)
        self.declare_parameter('cmd_period_s', 0.05)
        self.declare_parameter('ack_margin_s', 0.03)
        self.declare_parameter('gps_delay_s', 0.0)
        self.declare_parameter('shadow_timeout_s', 0.5)
        self.declare_parameter('state_period_s', 0.5)
        self.declare_parameter('log_period', 10.0)
        g = self.get_parameter
        self.warmup_s = float(g('warmup_s').value)
        self.gps_delay_s = float(g('gps_delay_s').value)
        self.shadow_timeout_s = float(g('shadow_timeout_s').value)
        self.state_period_s = float(g('state_period_s').value)

        r_abs = float(g('abs_limit_m').value)
        self.core = Fdir(sigma_r=float(g('sigma_r').value), allow_reintegration=False,
                         t_persist_s=float(g('persist_s').value),
                         t_base_s=float(g('detrend_from_s').value),
                         t_base_marge_s=float(g('detrend_to_s').value),
                         r_abs_m=r_abs if r_abs > 0.0 else None)
        self.seq = SequenciaAillament(float(g('cmd_period_s').value),
                                      float(g('ack_margin_s').value))
        self.buffer = BufferGps()
        self.t0_us = self.get_clock().now().nanoseconds // 1000
        self.actiu = False                # False = ARRENCANT (encara no vigila)
        self.ref = None                   # (ref_lat, ref_lon) de l'EKF2
        self.pendents = []                # [(t, n, e)] mostres LiDAR esperant el GPS següent
        self.residu = None                # últim (rn, re)
        self.t_residu = None              # hora d'ARRIBADA de la mostra LiDAR de l'últim residu
        self.t_gps = None                 # hora d'arribada de l'últim GPS
        self.flags = None                 # (cs_gnss_pos, cs_ev_pos)
        self.ombra_muda = False
        self.estat_pub = None
        self.t_estat = -1e9
        self.t_porta_pub = -1e9
        self.t_sense_ack = None
        self.st = self._stats_buides()

        qos_px4 = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             history=HistoryPolicy.KEEP_LAST, depth=10)
        qos_latched = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                 history=HistoryPolicy.KEEP_LAST, depth=1)
        self.pub_cmd = self.create_publisher(VehicleCommand, TOPIC_COMMAND, qos_px4)
        self.pub_state = self.create_publisher(String, TOPIC_STATE, qos_latched)
        self.pub_gate = self.create_publisher(Bool, TOPIC_GATE, qos_latched)
        self.pub_info = self.create_publisher(String, TOPIC_INFO, 10)
        self.create_subscription(SensorGps, TOPIC_GPS, self._on_gps, qos_px4)
        self.create_subscription(VehicleLocalPosition, TOPIC_LOCAL_POSITION, self._on_lpos,
                                 qos_px4)
        self.create_subscription(EstimatorStatusFlags, TOPIC_FLAGS, self._on_flags, qos_px4)
        self.create_subscription(VehicleCommandAck, TOPIC_ACK, self._on_ack, qos_px4)
        self.create_subscription(VehicleOdometry, g('shadow_topic').value, self._on_shadow,
                                 qos_px4)
        self.pub_gate.publish(Bool(data=False))          # la porta neix TANCADA
        self.create_timer(PERIODE, self._tick)
        self.create_timer(0.1, self._info)
        self.create_timer(float(g('log_period').value), self._log)
        self.get_logger().info(
            f"FDIR engegat: sigma_r {self.core.sigma_r} m, residu sense tendència "
            f"[t-{self.core.t_base_s:g}, t-{self.core.t_base_marge_s:g}] s, límit absolut "
            f"{self.core.r_abs_m} m, escalfament {self.warmup_s:.0f} s, "
            f"ordre 43006 cada {self.seq.periode_cmd_s * 1e3:.0f} ms, marge després de l'ACK "
            f"{self.seq.marge_ack_s * 1e3:.0f} ms, porta EV TANCADA")

    @staticmethod
    def _stats_buides():
        return {'n_res': 0, 'r2': 0.0, 'r_max': 0.0, 'nis_max': 0.0, 'gap_gps_max': 0.0,
                'perduts': 0}

    def _t(self):
        """Segons del rellotge de ROS des que ha nascut el node."""
        return (self.get_clock().now().nanoseconds // 1000 - self.t0_us) * 1e-6

    def _t_de(self, us):
        return (int(us) - self.t0_us) * 1e-6

    # ------------------------------------------------------------ entrades

    def _on_lpos(self, msg):
        if not (msg.xy_global and math.isfinite(msg.ref_lat) and math.isfinite(msg.ref_lon)):
            return
        ref = (msg.ref_lat, msg.ref_lon)
        if ref != self.ref:
            if self.ref is not None:
                self.get_logger().warn(f"l'EKF2 ha canviat l'origen global: {self.ref} -> {ref}")
            self.ref = ref
            self.buffer.buida()            # les posicions velles eren respecte d'un altre origen

    def _on_gps(self, msg):
        ara = self._t()
        if self.t_gps is not None:
            self.st['gap_gps_max'] = max(self.st['gap_gps_max'], ara - self.t_gps)
        self.t_gps = ara
        if self.ref is not None:
            n, e = latlon_to_ned(msg.latitude_deg, msg.longitude_deg, *self.ref)
            self.buffer.afegeix(self._t_de(msg.timestamp) - self.gps_delay_s, n, e)
        if self.actiu:
            self.core.mostra_gps(ara, int(msg.fix_type), int(msg.satellites_used),
                                 float(msg.eph))
        self._processa_pendents(ara)
        self._actua(ara)

    def _on_shadow(self, msg):
        ara = self._t()
        self.pendents.append((self._t_de(msg.timestamp_sample), float(msg.position[0]),
                              float(msg.position[1]), ara))
        self._processa_pendents(ara)
        self._actua(ara)

    def _processa_pendents(self, ara):
        """Residu de cada mostra LiDAR quan ja hi ha GPS a banda i banda del seu instant."""
        resta = []
        for t, n, e, t_arr in self.pendents:
            estat, gps = self.buffer.interpola(t)
            if estat == INTERP_ESPERA:
                if ara - t_arr < MAX_ESPERA_GPS_S:
                    resta.append((t, n, e, t_arr))       # encara pot arribar el GPS següent
                else:
                    self.st['perduts'] += 1
                continue
            if estat != INTERP_OK:
                self.st['perduts'] += 1
                continue
            rn, re = residu_ne(gps, (n, e))
            self.residu = (rn, re)
            self.t_residu = t_arr
            r = math.hypot(rn, re)
            s = self.st
            s['n_res'] += 1
            s['r2'] += r * r
            s['r_max'] = max(s['r_max'], r)
            if self.actiu:
                self.core.mostra_residu(t, rn, re)
                s['nis_max'] = max(s['nis_max'], self.core.nis)
        self.pendents = resta

    def _on_flags(self, msg):
        self.flags = (bool(msg.cs_gnss_pos), bool(msg.cs_ev_pos))
        if self.actiu:
            ara = self._t()
            self.core.actualitza_flags(ara, *self.flags)
            self._actua(ara)

    def _on_ack(self, msg):
        if msg.command != CMD_SENSOR_ENABLE:
            return
        ara = self._t()
        if self.seq.ack(ara, msg.result == ACK_ACCEPTED):
            self.get_logger().warn(
                f"ACK ACCEPTED de l'ordre 43006 als {(ara - self.seq.t_inici) * 1e3:.0f} ms de "
                f"l'alarma ({self.seq.n_cmd} ordres enviades): l'EKF2 deixa el GPS; obro la "
                f'porta EV en {self.seq.marge_ack_s * 1e3:.0f} ms')

    # ------------------------------------------------------------ volta (100 Hz) i accions

    def _tick(self):
        ara = self._t()
        if not self.actiu:
            fresc = self.t_residu is not None and ara - self.t_residu < self.shadow_timeout_s
            gps_viu = self.t_gps is not None and ara - self.t_gps < 0.2
            if ara >= self.warmup_s and fresc and gps_viu:
                self.actiu = True
                self.st = self._stats_buides()
                r = math.hypot(*self.residu)
                self.get_logger().info(
                    f'FDIR vigilant (residu GPS-LiDAR ara {r:.3f} m, origen {self.ref})')
        else:
            self.core.tick(ara)
            muda = (self.t_residu is None or ara - self.t_residu > self.shadow_timeout_s)
            if muda != self.ombra_muda and self.core.estat in (NOMINAL, SOSPITA):
                self.ombra_muda = muda
                if muda:
                    self.get_logger().error(
                        f'fa > {self.shadow_timeout_s} s que no puc comparar GPS i LiDAR '
                        '(/ev/shadow_odometry calla?): el FDIR NO veu salts ni derives, només '
                        'silenci i salut del GPS')
                else:
                    self.get_logger().info('torno a comparar GPS i LiDAR')
        self._actua(ara)
        if ara - self.t_estat >= self.state_period_s:
            self._publica_estat(ara)
        if ara - self.t_porta_pub >= 1.0:
            self._publica_porta(ara)

    def _estat(self):
        return self.core.estat if self.actiu else ARRENCANT

    def _actua(self, ara):
        """Després de cada dada: seqüència d'aïllament i anunci dels canvis d'estat."""
        if self.actiu:
            if self.core.estat == ALARMA_GPS:
                self.seq.inicia(ara)
            envia, obre = self.seq.tick(ara)
            if envia:
                self._envia_ordre(apaga_gps=True)
                if self.seq.n_cmd > 1 and (self.t_sense_ack is None
                                           or ara - self.t_sense_ack > 1.0):
                    self.t_sense_ack = ara
                    self.get_logger().warn(f"encara sense ACK de l'ordre 43006 "
                                           f'({self.seq.n_cmd} enviades): porta EV TANCADA')
            if obre:
                self._publica_porta(ara)
                self.core.confirma_aillament(ara)
                self.get_logger().warn(
                    f"porta EV OBERTA als {(ara - self.seq.t_inici) * 1e3:.0f} ms de l'alarma "
                    f'({(ara - self.seq.t_ack) * 1e3:.0f} ms després de l\'ACK)')
        if self._estat() != self.estat_pub:
            self._publica_estat(ara)

    def _publica_estat(self, ara):
        estat = self._estat()
        if estat != self.estat_pub:
            c = self.core
            nis = 'cap' if c.nis is None else f'{c.nis:.1f}'
            mitja = 'cap' if c.nis_mitja is None else f'{c.nis_mitja:.1f}'
            r = 'cap' if self.residu is None else f'{math.hypot(*self.residu):.3f} m'
            gap = 'cap' if self.t_gps is None else f'{(ara - self.t_gps) * 1e3:.0f} ms'
            text = (f'{self.estat_pub} -> {estat} | motiu {c.motiu or "-"} | residu cru {r} '
                    f'(base {math.hypot(*c.base):.3f} m), NIS '
                    f'{nis}, NIS mitjà {mitja}, últim GPS fa {gap}, flags (gnss_pos, ev_pos) '
                    f'{self.flags}')
            if estat in (NOMINAL, ARRENCANT):
                self.get_logger().info(text)
            else:
                self.get_logger().warn(text)
            self.estat_pub = estat
        self.pub_state.publish(String(data=estat))
        self.t_estat = ara

    def _publica_porta(self, ara):
        self.pub_gate.publish(Bool(data=self.seq.porta_oberta))
        self.t_porta_pub = ara

    def _envia_ordre(self, apaga_gps):
        m = VehicleCommand()
        m.command = CMD_SENSOR_ENABLE
        m.param1 = FUSION_SOURCE_GPS
        m.param2 = 0.0
        m.param3 = 0.0 if apaga_gps else 1.0
        m.target_system = 1
        m.target_component = 1
        m.source_system = 1
        m.source_component = 1
        m.from_external = True
        m.timestamp = self.get_clock().now().nanoseconds // 1000
        self.pub_cmd.publish(m)

    # ------------------------------------------------------------ xifres

    def _info(self):
        ara = self._t()
        c, q = self.core, self.seq

        def ms(a, b):
            return None if a is None or b is None else round((a - b) * 1e3, 1)

        d = {'estat': self._estat(), 'motiu': c.motiu,
             'nis': None if c.nis is None else round(c.nis, 2),
             'nis_mitja': None if c.nis_mitja is None else round(c.nis_mitja, 2),
             'rn': None if self.residu is None else round(self.residu[0], 3),
             're': None if self.residu is None else round(self.residu[1], 3),
             'base_n': round(c.base[0], 3), 'base_e': round(c.base[1], 3),
             'gap_gps_ms': ms(ara, self.t_gps), 'ombra_muda': self.ombra_muda,
             'porta': q.porta_oberta, 'n_cmd': q.n_cmd, 'seq': q.estat,
             'ack_ms': ms(q.t_ack, q.t_inici), 'porta_ms': ms(q.t_porta, q.t_inici)}
        self.pub_info.publish(String(data=json.dumps(d)))

    def _log(self):
        s = self.st
        rms = math.sqrt(s['r2'] / s['n_res']) if s['n_res'] else float('nan')
        self.get_logger().info(
            f"{self._estat()} | residu GPS-LiDAR: {s['n_res']} mostres, RMS {rms:.3f} m, màx "
            f"{s['r_max']:.3f} m (NIS màx {s['nis_max']:.1f}; sospita > 5,99) | silenci GPS "
            f"màx {s['gap_gps_max'] * 1e3:.0f} ms (alarma >= 300) | mostres LiDAR sense GPS "
            f"{s['perduts']} | porta EV {'OBERTA' if self.seq.porta_oberta else 'TANCADA'}")
        self.st = self._stats_buides()


def main(args=None):
    rclpy.init(args=args)
    node = FdirNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        h = node.core.historial
        print('FDIR: transicions: ' + ('cap' if not h else '; '.join(
            f'{t:.2f} s {a}->{b} ({m})' for t, a, b, m in h)), flush=True)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
