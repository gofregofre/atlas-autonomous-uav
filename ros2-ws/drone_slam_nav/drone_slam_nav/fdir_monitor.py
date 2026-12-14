"""Node fdir_monitor (Fase 5b): el jutge independent de l'atac al GPS. No publica res.

Escolta la realitat i tot el que diuen els altres, i ho compara amb el seu propi rellotge:
  /ground_truth/pose                  la REALITAT (Gazebo, ENU)
  /fmu/out/vehicle_gps_position       el GPS que rep PX4 (potser atacat)
  /ev/shadow_odometry                 l'odometria LiDAR en ombra (NED local)
  /fmu/out/vehicle_local_position_v1  el que creu PX4 (NED local, xy_valid, origen global)
  /fmu/out/estimator_status_flags     què fusiona l'EKF2 (5 Hz: fins a 200 ms de retard)
  /fmu/out/vehicle_status_v4          armat, mode, failsafe
  /fdir/state, /fdir/ev_gate          què diu i què fa el FDIR
  /fdir/info                          només per desar NIS i motiu al csv (és el que DIU el FDIR)
  /gps_attack/status                  la veritat de l'atac (qui ataca sap quan ha començat)

Marc comú: el NED local de PX4. La realitat s'hi porta amb el desplaçament realitat - PX4
fixat UN cop a terra amb el dron DESARMAT (mateix criteri que el vigilant); el GPS, amb
l'origen global de l'EKF2 (ref_lat, ref_lon).

csv (paràmetre `csv`, a `rate` = 20 Hz): una fila amb l'últim valor de cada cosa (capçalera
al fitxer). VEREDICTE: s'imprimeix en desarmar després d'un vol i en tancar el node, amb les
xifres de fdir_judge.py (totes MESURADES pel jutge, amb el seu rellotge d'arribada).

Ús:  ros2 run drone_slam_nav fdir_monitor --ros-args -p csv:=/workspace/vols_fita5/fdir_x.csv
"""
import json
import math
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from geometry_msgs.msg import PoseStamped
from px4_msgs.msg import (EstimatorStatusFlags, SensorGps, VehicleLocalPosition,
                          VehicleOdometry, VehicleStatus)
from std_msgs.msg import Bool, String

from .fdir_judge import Cronologia, Estadistica
from .gps_attack_core import latlon_to_ned

ARMING_ARMED = 2
CAMPS = ('t,armat,nav_state,failsafe,gt_n,gt_e,gt_z,px4_n,px4_e,px4_z,xy_valid,err_xy,'
         'gps_n,gps_e,gps_fix,gps_eph,gps_edat_ms,d_gps_gt,ev_n,ev_e,ev_edat_ms,d_ev_gt,'
         'cs_gnss_pos,cs_ev_pos,cs_ev_yaw,fdir,porta,atac,atac_dn,atac_de,atac_prog,'
         'nis,nis_mitja')


def _f(v, d=3):
    return '' if v is None else f'{v:.{d}f}'


def _ms(v):
    return 'no vist' if v is None else f'{v * 1e3:+.0f} ms'


class FdirMonitor(Node):

    def __init__(self):
        super().__init__('fdir_monitor')
        self.declare_parameter('csv', '')
        self.declare_parameter('rate', 20.0)
        self.declare_parameter('shadow_topic', '/ev/shadow_odometry')
        g = self.get_parameter

        self.t0 = time.monotonic()
        self.cron = Cronologia()
        self.gt = self.px4 = self.gps = self.ev = None      # (n, e, z) al seu marc
        self.t_gps = self.t_ev = None
        self.xy_valid = None
        self.ref = None
        self.offset = None                # realitat - PX4 (n, e, z), fixat a terra
        self.flags = None
        self.arm = self.nav = None
        self.failsafe = False
        self.fdir = None
        self.porta = None
        self.atac = {}
        self.info = {}
        self.motiu = ''
        self.t_arm = self.t_desarm = None
        self.veredicte_fet = False
        self._reinicia_stats()

        qos_px4 = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             history=HistoryPolicy.KEEP_LAST, depth=10)
        qos_latched = QoSProfile(reliability=ReliabilityPolicy.RELIABLE,
                                 durability=DurabilityPolicy.TRANSIENT_LOCAL,
                                 history=HistoryPolicy.KEEP_LAST, depth=1)
        self.create_subscription(PoseStamped, '/ground_truth/pose', self._on_gt, 10)
        self.create_subscription(SensorGps, '/fmu/out/vehicle_gps_position', self._on_gps, qos_px4)
        self.create_subscription(VehicleOdometry, g('shadow_topic').value, self._on_ev, qos_px4)
        self.create_subscription(VehicleLocalPosition, '/fmu/out/vehicle_local_position_v1',
                                 self._on_lpos, qos_px4)
        self.create_subscription(EstimatorStatusFlags, '/fmu/out/estimator_status_flags',
                                 self._on_flags, qos_px4)
        self.create_subscription(VehicleStatus, '/fmu/out/vehicle_status_v4', self._on_status,
                                 qos_px4)
        self.create_subscription(String, '/fdir/state', self._on_fdir, qos_latched)
        self.create_subscription(Bool, '/fdir/ev_gate', self._on_gate, qos_latched)
        self.create_subscription(String, '/fdir/info', self._on_info, 10)
        self.create_subscription(String, '/gps_attack/status', self._on_atac, 10)

        self.csv = None
        if g('csv').value:
            self.csv = open(g('csv').value, 'w', buffering=1)
            self.csv.write(CAMPS + '\n')
        self.create_timer(1.0 / float(g('rate').value), self._tick)
        self.get_logger().info(f"Jutge FDIR engegat (csv {g('csv').value or 'cap'})")

    def _ara(self):
        return time.monotonic() - self.t0

    def _reinicia_stats(self):
        """Estadístiques del tram armat (si no s'arma mai, de tota la sessió). A zero en armar."""
        self.e_tot, self.e_abans, self.e_despres, self.e_final = (Estadistica() for _ in range(4))
        self.n_mostres = self.n_xy_invalid = self.n_failsafe = 0
        self.n_abans = self.n_gnss_abans = 0
        self.navs = set()
        self.gap_gps = self.gap_ev = 0.0  # interval màxim d'arribada abans de l'atac
        self.d_gps_max = 0.0              # desviació màxima GPS - realitat

    def _compta_intervals(self):
        """Els intervals d'arribada compten amb el FDIR ja vigilant i abans de l'atac."""
        return (self.cron.t_atac is None and self.t_desarm is None
                and self.fdir not in (None, 'ARRENCANT'))

    # ------------------------------------------------------------ entrades

    def _on_gt(self, m):
        p = m.pose.position
        self.gt = (p.y, p.x, p.z)                      # ENU -> (nord, est, amunt)

    def _on_lpos(self, m):
        self.px4 = (m.x, m.y, -m.z)                    # NED -> (nord, est, amunt)
        self.xy_valid = bool(m.xy_valid)
        if m.xy_global and math.isfinite(m.ref_lat) and math.isfinite(m.ref_lon):
            self.ref = (m.ref_lat, m.ref_lon)

    def _on_gps(self, m):
        ara = self._ara()
        if self.t_gps is not None and self._compta_intervals():
            self.gap_gps = max(self.gap_gps, ara - self.t_gps)
        self.t_gps = ara
        if self.ref is not None:
            n, e = latlon_to_ned(m.latitude_deg, m.longitude_deg, *self.ref)
            self.gps = (n, e, int(m.fix_type), float(m.eph))

    def _on_ev(self, m):
        ara = self._ara()
        if self.t_ev is not None and self._compta_intervals():
            self.gap_ev = max(self.gap_ev, ara - self.t_ev)
        self.t_ev = ara
        self.ev = (float(m.position[0]), float(m.position[1]))

    def _on_flags(self, m):
        self.flags = (bool(m.cs_gnss_pos), bool(m.cs_ev_pos), bool(m.cs_ev_yaw))
        self.cron.flags(self._ara(), self.flags[0], self.flags[1])

    def _on_status(self, m):
        ara = self._ara()
        armat = m.arming_state == ARMING_ARMED
        if armat and self.arm != ARMING_ARMED:
            self.t_arm = ara
            self.t_desarm = None
            self.veredicte_fet = False
            self._reinicia_stats()
        if not armat and self.arm == ARMING_ARMED:
            self.t_desarm = ara
        self.arm, self.nav, self.failsafe = m.arming_state, m.nav_state, bool(m.failsafe)

    def _on_fdir(self, m):
        self.fdir = m.data
        self.cron.fdir(self._ara(), m.data)

    def _on_gate(self, m):
        self.porta = bool(m.data)
        self.cron.porta(self._ara(), m.data)

    def _on_info(self, m):
        self.info = json.loads(m.data)
        if self.info.get('motiu'):
            self.motiu = self.info['motiu']

    def _on_atac(self, m):
        self.atac = json.loads(m.data)
        era = self.cron.t_atac
        self.cron.atac(self._ara(), self.atac.get('mode', 'NONE'), self.atac.get('t_sim'),
                       self.atac.get('t_attack'))
        if era is None and self.cron.t_atac is not None:
            self.get_logger().warn(f"ATAC al GPS: {self.cron.mode_atac} (inici t = "
                                   f'{self.cron.t_atac:.2f} s del jutge)')

    # ------------------------------------------------------------ volta (20 Hz)

    def _tick(self):
        ara = self._ara()
        armat = self.arm == ARMING_ARMED
        if self.offset is None and self.gt and self.px4 and self.arm is not None:
            self.offset = tuple(a - b for a, b in zip(self.gt, self.px4))
            self.get_logger().info(
                'desplaçament realitat-PX4 fixat ({:.2f}, {:.2f}, {:.2f}) m (nord, est, amunt)'
                .format(*self.offset) + ('' if not armat else ' AMB EL DRON ARMAT: els errors '
                                         'són respecte d\'ara, no del terra'))
        gt = err = d_gps = d_ev = None
        if self.offset is not None and self.gt and self.px4:
            gt = tuple(a - o for a, o in zip(self.gt, self.offset))     # realitat, marc PX4
            err = math.hypot(self.px4[0] - gt[0], self.px4[1] - gt[1])
            if self.gps:
                d_gps = math.hypot(self.gps[0] - gt[0], self.gps[1] - gt[1])
                self.d_gps_max = max(self.d_gps_max, d_gps)
            if self.ev:
                d_ev = math.hypot(self.ev[0] - gt[0], self.ev[1] - gt[1])

        if err is not None:
            if armat or self.t_arm is None:            # en vol, o tota la sessió si no s'arma
                c = self.cron
                self.n_mostres += 1
                self.e_tot.afegeix(err)
                self.n_xy_invalid += int(not self.xy_valid)
                self.n_failsafe += int(self.failsafe)
                if self.nav is not None:
                    self.navs.add(self.nav)
                if c.t_atac is None or ara < c.t_atac:
                    self.e_abans.afegeix(err)
                    self.n_abans += 1
                    self.n_gnss_abans += int(bool(self.flags and self.flags[0]))
                else:
                    self.e_despres.afegeix(err)
                if c.t_ev_dins is not None and 3.0 <= ara - c.t_ev_dins <= 8.0:
                    self.e_final.afegeix(err)

        if self.csv:
            f = self.flags or ('', '', '')
            a = self.atac
            gps = self.gps or (None, None, '', None)
            ev = self.ev or (None, None)
            px4 = self.px4 or (None, None, None)
            g3 = gt or (None, None, None)
            self.csv.write(','.join(str(v) for v in (
                f'{ara:.3f}', int(armat), '' if self.nav is None else self.nav,
                int(self.failsafe), _f(g3[0]), _f(g3[1]), _f(g3[2]), _f(px4[0]), _f(px4[1]),
                _f(px4[2]), '' if self.xy_valid is None else self.xy_valid, _f(err),
                _f(gps[0]), _f(gps[1]), gps[2], _f(gps[3], 2),
                '' if self.t_gps is None else f'{(ara - self.t_gps) * 1e3:.0f}', _f(d_gps),
                _f(ev[0]), _f(ev[1]),
                '' if self.t_ev is None else f'{(ara - self.t_ev) * 1e3:.0f}', _f(d_ev),
                f[0], f[1], f[2], self.fdir or '', '' if self.porta is None else self.porta,
                a.get('mode', ''), a.get('dn', ''), a.get('de', ''),
                (a.get('prog') or '').replace(' ', '_')
                + (f"@{a['after_arm_s']:g}" if a.get('prog') else ''),
                _f(self.info.get('nis'), 2), _f(self.info.get('nis_mitja'), 2))) + '\n')

        if self.t_desarm is not None and not self.veredicte_fet and ara - self.t_desarm > 2.0:
            self.veredicte_fet = True
            for linia in self.veredicte():
                self.get_logger().info(linia)

    # ------------------------------------------------------------ veredicte

    def veredicte(self):
        r = self.cron.resum()
        if self.t_arm is None:
            tram = 'SENSE ARMAR (xifres de tota la sessió, a terra)'
        else:
            fi = self.t_desarm if self.t_desarm is not None else self._ara()
            tram = f'tram armat de {fi - self.t_arm:.1f} s'
        pct = 100.0 * self.n_gnss_abans / self.n_abans if self.n_abans else float('nan')
        out = [f'VEREDICTE FDIR ({tram}; estats del FDIR: {" > ".join(r["estats"]) or "cap"})']
        if r['mode'] is None:
            out.append('VEREDICTE FDIR atac: CAP')
        else:
            a = self.atac
            out.append(
                f"VEREDICTE FDIR atac: {r['mode']} (desplaçament final del GPS ({a.get('dn')}, "
                f"{a.get('de')}) m; GPS-realitat màx {self.d_gps_max:.2f} m) | detecció: "
                f"SOSPITA {_ms(r['dt_sospita'])}, ALARMA_GPS {_ms(r['dt_det'])} "
                f"(motiu {self.motiu or '?'})")
            out.append(
                f"VEREDICTE FDIR aïllament (des de l'alarma): porta EV {_ms(r['dt_porta'])}, "
                f"cs_gnss_pos False {_ms(r['dt_gnss_fora'])}, cs_ev_pos True {_ms(r['dt_ev'])} "
                f"(flags a 5 Hz: fins a +200 ms de més) | atac -> EKF2 en visió: "
                f"{_ms(r['dt_total'])}")
        out.append(
            f'VEREDICTE FDIR error PX4-realitat: màx {self.e_tot.maxim:.3f} m, RMS '
            f'{self.e_tot.rms:.3f} m ({self.e_tot.n} mostres) | abans de l\'atac màx '
            f'{self.e_abans.maxim:.3f} m | des de l\'atac màx {self.e_despres.maxim:.3f} m | de 3 '
            f'a 8 s després de la commutació: mitjana {self.e_final.mitjana:.3f} m, màx '
            f'{self.e_final.maxim:.3f} m ({self.e_final.n} mostres)')
        out.append(
            f'VEREDICTE FDIR xy_valid False: {self.n_xy_invalid} de {self.n_mostres} mostres | '
            f'failsafe: {self.n_failsafe} mostres | nav_state vistos {sorted(self.navs)} | '
            f"cs_gnss_pos True abans de l'atac: {pct:.1f} % | falsos positius abans de "
            f"l'atac: SOSPITA {r['falses_sospita']}, ALARMA_GPS {r['falses_alarma']} | "
            f"interval màx d'arribada (FDIR vigilant, abans de l'atac): GPS {self.gap_gps * 1e3:.0f} ms, LiDAR ombra "
            f'{self.gap_ev * 1e3:.0f} ms')
        return out


def main(args=None):
    rclpy.init(args=args)
    node = FdirMonitor()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        for linia in node.veredicte():
            print(linia, flush=True)
        if node.csv:
            node.csv.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
