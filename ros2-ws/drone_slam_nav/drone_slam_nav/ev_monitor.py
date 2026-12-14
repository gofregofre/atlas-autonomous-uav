"""Node ev_monitor (Fita 5a, Fase 24): el jutge de la visió externa que enviem a PX4.

Escolta (no publica res cap a PX4):
  /fmu/in/vehicle_visual_odometry   el que enviem (ev_publisher), NED
  /fmu/out/vehicle_odometry         l'estat de l'EKF2 (100 Hz), NED, timestamps en µs de ROS
  /fmu/out/estimator_status_flags   cs_ev_pos / cs_ev_yaw: l'EKF2 fusiona la visió o no?

Per a cada mesura, quan l'EKF2 ja ha publicat l'instant timestamp_sample:
  innovació Nord, Est = posició mesurada − posició EKF2 (interpolada a timestamp_sample)
  innovació yaw       = yaw mesurat − yaw EKF2 (instant més proper)
  test ratio          = ν² / (porta² · (var_mesura_efectiva + var_estat))   (ev_check.py)
amb les portes i sorolls de PX4 com a paràmetres (EKF2_EVP_GATE 5, EKF2_HDG_GATE 2,6,
EKF2_EVP_NOISE 0,1 m, EKF2_EVA_NOISE 0,1 rad). Ratio > 1 = l'EKF2 la REBUTJARIA.
També: freqüència, interval màxim entre mostres (l'EKF2 exigeix < 200 ms) i retard
(arribada − timestamp_sample).
INTERVAL D'ENVIAMENT (Fase 27, DIARI §22): PX4 retalla timestamp_sample a la seva hora d'arribada
quan l'error de timesync supera el retard (88 % de les mesures, mesurat), i l'EKF2 deixa la visió a
400 ms. El forat que compta és, doncs, el d'ARRIBADA a PX4 ≈ el d'enviament (camp timestamp que posa
ev_publisher), que inclou el retard variable de KISS-ICP. Es dona entre parèntesis.

GIR DEL MARC: amb tots els parells (mesura, EKF2) del vol s'ajusta el gir que millor porta la
trajectòria mesurada sobre la de l'EKF2 (ev_check.fit_rotation_2d). Si el marc de la visió
està girat (p. ex. pel biaix de heading de PX4 en ancorar), la innovació creix amb la
distància i aquí surt l'angle i l'error que quedaria un cop girat.

Nota: amb el GPS actiu l'EKF2 té un estimador de biaix per a la posició de visió (absorbeix un
desplaçament constant); per això es donen la mitjana (biaix) i la desviació de la innovació.

Ús:
  ros2 run drone_slam_nav ev_monitor --ros-args -p csv:=/tmp/ev.csv
"""
import math
import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from px4_msgs.msg import EstimatorStatusFlags, VehicleOdometry

from .ev_check import (angle_diff, effective_variance, fit_rotation_2d, innovation_test_ratio,
                       interp_at, nearest_index, percentile)
from .px4_ev import yaw_ned_from_px4_quat

TOPIC_EV = '/fmu/in/vehicle_visual_odometry'
TOPIC_PX4_ODOM = '/fmu/out/vehicle_odometry'
TOPIC_FLAGS = '/fmu/out/estimator_status_flags'


def _rms(v):
    return math.sqrt(sum(x * x for x in v) / len(v)) if v else float('nan')


def _mean(v):
    return sum(v) / len(v) if v else float('nan')


def _std(v):
    m = _mean(v)
    return math.sqrt(sum((x - m) ** 2 for x in v) / len(v)) if v else float('nan')


class EvMonitor(Node):

    def __init__(self):
        super().__init__('ev_monitor')
        self.declare_parameter('evp_gate', 5.0)
        self.declare_parameter('hdg_gate', 2.6)
        self.declare_parameter('evp_noise', 0.1)
        self.declare_parameter('eva_noise', 0.1)
        self.declare_parameter('log_period', 10.0)
        self.declare_parameter('csv', '')
        g = self.get_parameter
        self.gate_p, self.gate_y = g('evp_gate').value, g('hdg_gate').value
        self.noise_p, self.noise_a = g('evp_noise').value, g('eva_noise').value

        self.ekf_t, self.ekf_p, self.ekf_var, self.ekf_yaw, self.ekf_yvar = [], [], [], [], []
        self.pendents = []
        self.parells_ev, self.parells_ekf = [], []      # per al gir del marc (tot el vol)
        self.flags = None
        self.t_ev_ant = None
        self.t_env_ant = None             # timestamp (enviament) de la mesura anterior
        self.total = self._stats_buides()
        self.st = self._stats_buides()
        self.csv = None
        if g('csv').value:
            self.csv = open(g('csv').value, 'w')
            self.csv.write('t_sample_us,arribada_us,ev_n,ev_e,ev_yaw,ekf_n,ekf_e,ekf_yaw,'
                           'innov_n,innov_e,innov_yaw,ratio_n,ratio_e,ratio_yaw,cs_ev_pos,'
                           'cs_ev_yaw,cs_gnss_pos\n')

        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         history=HistoryPolicy.KEEP_LAST, depth=10)
        self.create_subscription(VehicleOdometry, TOPIC_EV, self._on_ev, qos)
        self.create_subscription(VehicleOdometry, TOPIC_PX4_ODOM, self._on_ekf, qos)
        self.create_subscription(EstimatorStatusFlags, TOPIC_FLAGS, self._on_flags, qos)
        self.create_timer(0.05, self._processa)
        self.create_timer(g('log_period').value, self._log)
        self.get_logger().info(f'Jutge de {TOPIC_EV} contra {TOPIC_PX4_ODOM} '
                               f'(porta posició {self.gate_p}σ, yaw {self.gate_y}σ)')

    @staticmethod
    def _stats_buides():
        return {'n': 0, 'in_n': [], 'in_e': [], 'in_y': [], 'r_p': [], 'r_y': [], 'lat': [],
                'gap_max': 0.0, 'gap_env_max': 0.0, 'rebutj_p': 0, 'rebutj_y': 0, 'sense_ekf': 0,
                't0': time.monotonic()}

    def _now_us(self):
        return self.get_clock().now().nanoseconds // 1000

    def _on_flags(self, msg):
        self.flags = (bool(msg.cs_ev_pos), bool(msg.cs_ev_yaw), bool(msg.cs_gnss_pos))

    def _on_ekf(self, msg):
        t = int(msg.timestamp_sample)
        if self.ekf_t and t <= self.ekf_t[-1]:
            return
        self.ekf_t.append(t)
        self.ekf_p.append([float(msg.position[0]), float(msg.position[1])])
        self.ekf_var.append([float(msg.position_variance[0]), float(msg.position_variance[1])])
        self.ekf_yaw.append(yaw_ned_from_px4_quat(msg.q))
        self.ekf_yvar.append(float(msg.orientation_variance[2]))
        if len(self.ekf_t) > 500:                    # 5 s a 100 Hz
            for llista in (self.ekf_t, self.ekf_p, self.ekf_var, self.ekf_yaw, self.ekf_yvar):
                del llista[:100]

    def _on_ev(self, msg):
        ara = self._now_us()
        t = int(msg.timestamp_sample)
        t_env = int(msg.timestamp)
        for st in (self.st, self.total):
            st['lat'].append((ara - t) / 1000.0)
            if self.t_ev_ant is not None:
                st['gap_max'] = max(st['gap_max'], (t - self.t_ev_ant) / 1000.0)
            if self.t_env_ant is not None:
                st['gap_env_max'] = max(st['gap_env_max'], (t_env - self.t_env_ant) / 1000.0)
        self.t_ev_ant = t
        self.t_env_ant = t_env
        self.pendents.append((t, ara, [float(v) for v in msg.position[:2]],
                              yaw_ned_from_px4_quat(msg.q), float(msg.position_variance[0]),
                              float(msg.position_variance[1]), float(msg.orientation_variance[2])))

    def _processa(self):
        if not self.ekf_t:
            return
        resta = []
        for m in self.pendents:
            t, ara, p_ev, yaw_ev, vn, ve, vy = m
            if t > self.ekf_t[-1]:
                resta.append(m)                    # l'EKF2 encara no hi ha arribat
                continue
            p_ekf = interp_at(self.ekf_t, self.ekf_p, t)
            if p_ekf is None:
                for st in (self.st, self.total):
                    st['sense_ekf'] += 1
                continue
            k = nearest_index(self.ekf_t, t)
            var_ekf = self.ekf_var[k]
            inn = [p_ev[0] - p_ekf[0], p_ev[1] - p_ekf[1]]
            inn_y = angle_diff(yaw_ev, self.ekf_yaw[k])
            r_n = innovation_test_ratio(inn[0], effective_variance(vn, self.noise_p), var_ekf[0],
                                        self.gate_p)
            r_e = innovation_test_ratio(inn[1], effective_variance(ve, self.noise_p), var_ekf[1],
                                        self.gate_p)
            r_y = innovation_test_ratio(inn_y, effective_variance(vy, self.noise_a, floor=0.0),
                                        self.ekf_yvar[k], self.gate_y)
            if len(self.parells_ev) < 20000:
                self.parells_ev.append(tuple(p_ev))
                self.parells_ekf.append(tuple(p_ekf))
            for st in (self.st, self.total):
                st['n'] += 1
                st['in_n'].append(inn[0])
                st['in_e'].append(inn[1])
                st['in_y'].append(math.degrees(inn_y))
                st['r_p'].append(max(r_n, r_e))
                st['r_y'].append(r_y)
                st['rebutj_p'] += int(max(r_n, r_e) > 1.0)
                st['rebutj_y'] += int(r_y > 1.0)
            if self.csv:
                f = self.flags or (None, None, None)
                self.csv.write(
                    f'{t},{ara},{p_ev[0]:.4f},{p_ev[1]:.4f},{yaw_ev:.5f},{p_ekf[0]:.4f},'
                    f'{p_ekf[1]:.4f},{self.ekf_yaw[k]:.5f},{inn[0]:.4f},{inn[1]:.4f},'
                    f'{inn_y:.5f},{r_n:.4f},{r_e:.4f},{r_y:.4f},{f[0]},{f[1]},{f[2]}\n')
        self.pendents = resta[-50:]

    def _text(self, s, dt):
        if s['n'] == 0:
            return f"cap mesura avaluada en {dt:.0f} s (sense EKF2 {s['sense_ekf']})"
        return (
            f"{s['n']} mesures ({s['n'] / dt:.1f} Hz), interval màx {s['gap_max']:.0f} ms (enviament {s['gap_env_max']:.0f} ms), "
            f"retard p50 {percentile(s['lat'], 50):.0f} / p95 {percentile(s['lat'], 95):.0f} ms | "
            f"innovació N mitjana {_mean(s['in_n']):+.3f} σ {_std(s['in_n']):.3f} m, "
            f"E {_mean(s['in_e']):+.3f} σ {_std(s['in_e']):.3f} m, "
            f"|màx| {max(max(map(abs, s['in_n'])), max(map(abs, s['in_e']))):.3f} m; "
            f"yaw RMS {_rms(s['in_y']):.2f}° màx {max(map(abs, s['in_y'])):.2f}° | "
            f"ratio posició p95 {percentile(s['r_p'], 95):.3f} màx {max(s['r_p']):.3f} "
            f"(>1: {s['rebutj_p']}), yaw p95 {percentile(s['r_y'], 95):.3f} "
            f"(>1: {s['rebutj_y']})")

    def _log(self):
        dt = time.monotonic() - self.st['t0']
        f = self.flags
        flags = ('?' if f is None else
                 f'cs_ev_pos {f[0]}, cs_ev_yaw {f[1]}, cs_gnss_pos {f[2]}')
        self.get_logger().info(f'[{flags}] ' + self._text(self.st, dt) + ' | ' + self._gir())
        self.st = self._stats_buides()

    def _gir(self):
        g = fit_rotation_2d(self.parells_ev, self.parells_ekf)
        if g is None:
            return 'gir del marc: no observable (< 1 m recorregut)'
        return (f'gir del marc EV->EKF2 {math.degrees(g[0]):+.1f}° (error {g[1]:.3f} m -> '
                f'{g[2]:.3f} m un cop girat)')

    def resum(self):
        dt = time.monotonic() - self.total['t0']
        return 'RESUM TOTAL: ' + self._text(self.total, dt) + ' | ' + self._gir()


def main(args=None):
    rclpy.init(args=args)
    node = EvMonitor()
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
