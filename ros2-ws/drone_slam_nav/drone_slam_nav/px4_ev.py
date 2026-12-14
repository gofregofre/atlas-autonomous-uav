"""Visió externa per a PX4 (Fita 5a, Fase 23): de la nostra odometria a VehicleOdometry.

Funcions pures (sense ROS) per omplir /fmu/in/vehicle_visual_odometry:

1. MARCS. La nostra cadena treballa en ENU (x Est, y Nord, z Amunt) amb el cos en FLU
   (x Endavant, y Esquerra, z Amunt). PX4 vol el món en NED (x Nord, y Est, z Avall) i el cos
   en FRD (x Endavant, y Dreta, z Avall). Els dos canvis són permutacions/inversions d'eixos:
       P_NED_ENU = [[0,1,0],[1,0,0],[0,0,-1]]   (és la seva pròpia inversa)
       P_FLU_FRD = diag(1,-1,-1)               (també)
   Posició:  p_NED = P_NED_ENU · p_ENU
   Rotació:  R_NED_FRD = P_NED_ENU · R_ENU_FLU · P_FLU_FRD
   Quaternió PX4: [w, x, y, z] = rotació del cos FRD al món NED (yaw 0 = Nord, horari +).

2. COVARIÀNCIES. Si una variable aleatòria v canvia de marc amb v' = P·v, la covariància
   passa a C' = P·C·Pᵀ. Amb una permutació/inversió d'eixos, això només reordena la
   diagonal (i canvia el signe d'alguns termes creuats). PX4 només accepta la diagonal
   (position_variance[3], orientation_variance[3], velocity_variance[3]).

3. RELLOTGE. Els missatges de PX4 que veiem a ROS 2 porten `timestamp` en µs del rellotge de
   ROS (temps Unix: l'agent XRCE i el client de PX4 sincronitzen; mesurat arribada − timestamp
   ≈ 37 ms a /fmu/out/vehicle_attitude). El núvol del LiDAR, en canvi, porta el segell del
   rellotge de SIMULACIÓ de Gazebo (segons des que s'ha obert el món): són rellotges diferents
   i el de simulació a més pot anar més lent (factor de temps real 0,99 → 10 ms/s de deriva).
   Solució: anotar l'hora de ROS en què ARRIBA cada núvol cru (/lidar3d/points) i, quan surt
   l'odometria amb el mateix segell, fer servir aquella hora com a `timestamp_sample`.
   Així no cal suposar cap desfasament fix i la deriva no s'acumula.
"""
from collections import OrderedDict
import math

import numpy as np

from .lidar_odom import quat_to_rot, rot_to_quat

P_NED_ENU = np.array([[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]])
P_FLU_FRD = np.diag([1.0, -1.0, -1.0])

NAN3 = [float('nan')] * 3


# ---------------------------------------------------------------- marcs (posició i actitud)
def position_enu_to_ned(p_enu):
    """(Est, Nord, Amunt) -> (Nord, Est, Avall)."""
    return [float(v) for v in P_NED_ENU @ np.asarray(p_enu, dtype=float)]


def rot_enu_flu_to_ned_frd(R_enu_flu):
    """Rotació cos FLU -> ENU  ==>  rotació cos FRD -> NED (mateix gir físic)."""
    return P_NED_ENU @ np.asarray(R_enu_flu, dtype=float) @ P_FLU_FRD


def quat_enu_flu_to_px4(q_xyzw):
    """Quaternió ROS (x, y, z, w) cos FLU -> ENU  ==>  quaternió PX4 [w, x, y, z] FRD -> NED.

    Es retorna amb w >= 0 (q i -q són el mateix gir).
    """
    R = rot_enu_flu_to_ned_frd(quat_to_rot(*[float(v) for v in q_xyzw]))
    x, y, z, w = rot_to_quat(R)
    return [w, x, y, z]


def px4_quat_to_rot(q_wxyz):
    """Quaternió PX4 [w, x, y, z] -> matriu de rotació (cos FRD -> NED)."""
    w, x, y, z = (float(v) for v in q_wxyz)
    return quat_to_rot(x, y, z, w)


def yaw_ned_from_px4_quat(q_wxyz):
    """Yaw NED (des del Nord, horari +) d'un quaternió PX4, dins [-pi, pi]."""
    w, x, y, z = (float(v) for v in q_wxyz)
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def velocity_enu_to_ned(v_enu):
    """Velocitat al món: mateixa permutació que la posició."""
    return position_enu_to_ned(v_enu)


def local_position_ned_to_enu(x_ned, y_ned, z_ned):
    """Posició local de PX4 (vehicle_local_position) -> ENU (per ancorar l'odometria)."""
    return [float(v) for v in P_NED_ENU @ np.array([x_ned, y_ned, z_ned], dtype=float)]


# ---------------------------------------------------------------- covariàncies
def cov3_enu_to_ned(C_enu):
    """Covariància 3x3 d'un vector del món: C_NED = P · C_ENU · Pᵀ."""
    C = np.asarray(C_enu, dtype=float).reshape(3, 3)
    return P_NED_ENU @ C @ P_NED_ENU.T


def variances_from_ros_cov(cov36):
    """Covariància ROS 6x6 (fila major: x, y, z, rot x, rot y, rot z; marc ENU)
    -> (position_variance NED [3], orientation_variance NED [3]).

    Les rotacions són al voltant dels eixos del món ENU (conveni de nav_msgs/Odometry);
    en NED, l'eix 1 és el Nord (= y d'ENU), l'eix 2 l'Est (= x d'ENU) i el 3 avall (= z
    d'ENU girat: la variància del yaw no canvia de valor).
    """
    C = np.asarray(cov36, dtype=float).reshape(6, 6)
    pos = np.diag(cov3_enu_to_ned(C[:3, :3]))
    ori = np.diag(cov3_enu_to_ned(C[3:, 3:]))
    return [float(v) for v in pos], [float(v) for v in ori]


def px4_variances(pos_std, yaw_std, z_std=None, tilt_std=None):
    """Variàncies (σ²) per a PX4 a partir de desviacions típiques fixes (paràmetres del node).

    pos_std: σ horitzontal (m); z_std: σ vertical (m, None = igual que pos_std);
    yaw_std: σ del yaw (rad); tilt_std: σ de roll/pitch (rad, None = NaN, PX4 no l'usa).
    KISS-ICP publica sempre la mateixa covariància (0,1 fixa), que no diu res de la qualitat
    real: per això la fixem nosaltres a partir de l'error mesurat pel jutge.
    """
    zs = pos_std if z_std is None else z_std
    pos = [pos_std ** 2, pos_std ** 2, zs ** 2]
    t = float('nan') if tilt_std is None else tilt_std ** 2
    return [float(v) for v in pos], [t, t, float(yaw_std ** 2)]


# ---------------------------------------------------------------- rellotge
def stamp_to_us(sec, nanosec):
    """Segell ROS (sec, nanosec) -> microsegons enters (unitat de PX4)."""
    return int(sec) * 1_000_000 + int(nanosec) // 1000


def stamp_key(stamp):
    """Clau hashable d'un builtin_interfaces/Time."""
    return (int(stamp.sec), int(stamp.nanosec))


class ArrivalClock:
    """Hora de ROS (µs) en què ha arribat cada núvol cru, indexada pel seu segell de simulació.

    record(clau, ara_us) en arribar el núvol; sample_time_us(clau) quan en surt l'odometria.
    Si la clau no hi és (núvol perdut o massa vell), es fa servir l'últim desfasament
    conegut (ara_ros − segell_sim) aplicat al segell: millor que res, i es compta a `misses`.
    """

    def __init__(self, max_entries=100):
        self.max_entries = int(max_entries)
        self._t = OrderedDict()
        self._last_offset_us = None
        self.hits = 0
        self.misses = 0

    def record(self, key, now_us):
        self._t[key] = int(now_us)
        self._last_offset_us = int(now_us) - stamp_to_us(*key)
        while len(self._t) > self.max_entries:
            self._t.popitem(last=False)

    def sample_time_us(self, key):
        """Temps de PX4 (µs) de la mesura amb segell `key`, o None si no se'n sap res."""
        t = self._t.pop(key, None)
        if t is not None:
            self.hits += 1
            return t
        self.misses += 1
        if self._last_offset_us is None:
            return None
        return stamp_to_us(*key) + self._last_offset_us


# ---------------------------------------------------------------- porta EV (hot-standby)
class EvGate:
    """Porta cap a /fmu/in/vehicle_visual_odometry (Fita 5b): la visió en "hot-standby".

    Oberta: l'odometria arriba a PX4 com a la Fita 5a. Tancada: el node continua publicant
    el mateix missatge a l'ombra (shadow_topic) però res no arriba a l'EKF2, fins que el
    FDIR aïlli el GPS i l'obri. `canvis` compta les vegades que ha canviat de debò.
    """

    def __init__(self, oberta=True):
        self.oberta = bool(oberta)
        self.canvis = 0

    def posa(self, oberta):
        """Fixa l'estat de la porta. Retorna True només si ha canviat."""
        oberta = bool(oberta)
        if oberta == self.oberta:
            return False
        self.oberta = oberta
        self.canvis += 1
        return True


# ---------------------------------------------------------------- ancoratge
def anchor_offset(p_body_odom_enu, p_ref_enu):
    """Translació que porta la primera posició de l'odometria sobre la de referència (ENU).

    El marc de l'odometria LiDAR ja té els eixos d'ENU (núvol estabilitzat amb el yaw de PX4)
    i l'origen on era el LiDAR en engegar KISS-ICP. Per comparar-la amb l'EKF2 la desplacem
    UNA vegada perquè comenci on PX4 diu que és el dron (el punt d'enlairament): p' = p + d.
    """
    d = np.asarray(p_ref_enu, dtype=float) - np.asarray(p_body_odom_enu, dtype=float)
    return [float(v) for v in d]
