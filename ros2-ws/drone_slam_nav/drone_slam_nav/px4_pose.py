"""Pose de PX4 en format ROS (Fita 5a, Fase 27): funcions pures.

Sense balises, el mapper, el planificador i el seguidor de la Fita 4 no tenen /ekf/pose. El substitut
és el que creu l'EKF2 de PX4 (IMU + visió LiDAR + baròmetre), que surt per /fmu/out/vehicle_odometry:
  position [3]             NED (Nord, Est, Avall), m, origen = on va arrencar l'EKF2
  q [4]                    [w, x, y, z], gir del cos FRD (Endavant, Dreta, Avall) cap al món NED
  position_variance [3]    σ² per eix NED (m²)
  orientation_variance [3] σ² de roll, pitch, yaw en eixos del cos (rad²)
i es converteix a geometry_msgs/PoseWithCovarianceStamped (ENU, cos FLU), el mateix format que
/ekf/pose. Els nodes de la Fita 4 en fan servir: x, y, yaw, z i les σ de x, y, yaw (cov[0], [7], [35]).

Covariància ROS (6x6 en fila, eixos x, y, z, rot x, rot y, rot z):
  posició: σ²_Est = position_variance[1], σ²_Nord = position_variance[0], σ²_Amunt = [2]
  orientació: roll, pitch, yaw en eixos del cos. El signe d'un eix no canvia la variància, i el yaw
  (l'únic que fem servir) és el mateix gir en NED i en ENU. Roll i pitch són aproximats (eixos del
  cos, no del món): ningú no els fa servir.
SEGURETAT: un σ² desconegut (NaN) o negatiu es converteix en VAR_DESCONEGUDA (1e6 m², σ = 1 km). Si
el deixéssim NaN, la comparació "σ > llindar" donaria False i el seguidor creuria que l'EKF va bé.
"""
import math

import numpy as np

from .lidar_odom import quat_to_rot, rot_to_quat
from .px4_ev import P_FLU_FRD, P_NED_ENU, local_position_ned_to_enu, px4_quat_to_rot

VAR_DESCONEGUDA = 1.0e6


def pose_valida(position_ned, q_wxyz):
    """PX4 marca posició o actitud invàlides amb NaN: llavors no es publica res."""
    return all(math.isfinite(float(v)) for v in list(position_ned) + list(q_wxyz))


def rot_ned_frd_to_enu_flu(R_ned_frd):
    """Rotació cos FRD -> NED  ==>  rotació cos FLU -> ENU (mateix gir físic).

    És la inversa de px4_ev.rot_enu_flu_to_ned_frd: les dues matrius de permutació són la seva
    pròpia inversa (P·P = I).
    """
    return P_NED_ENU @ np.asarray(R_ned_frd, dtype=float) @ P_FLU_FRD


def quat_px4_to_enu_flu(q_wxyz):
    """Quaternió PX4 [w, x, y, z] FRD -> NED  ==>  quaternió ROS (x, y, z, w) FLU -> ENU, w >= 0."""
    x, y, z, w = rot_to_quat(rot_ned_frd_to_enu_flu(px4_quat_to_rot(q_wxyz)))
    if w < 0.0:
        x, y, z, w = -x, -y, -z, -w
    return [float(x), float(y), float(z), float(w)]


def variancia_segura(v):
    v = float(v)
    return v if math.isfinite(v) and v >= 0.0 else VAR_DESCONEGUDA


def cov36_from_px4(position_variance_ned, orientation_variance):
    """Covariància ROS 6x6 (llista de 36, fila major, ENU) a partir de les variàncies de PX4."""
    pn, pe, pd = (variancia_segura(v) for v in position_variance_ned)
    r, p, y = (variancia_segura(v) for v in orientation_variance)
    cov = [0.0] * 36
    for i, v in enumerate((pe, pn, pd, r, p, y)):
        cov[7 * i] = v
    return cov


def odometry_to_pose_enu(position_ned, q_wxyz, position_variance_ned, orientation_variance):
    """vehicle_odometry de PX4 -> (posició ENU [3], quaternió ROS (x, y, z, w), covariància [36])."""
    p = local_position_ned_to_enu(*[float(v) for v in position_ned])
    return p, quat_px4_to_enu_flu(q_wxyz), cov36_from_px4(position_variance_ned, orientation_variance)


def sigmes_de_cov36(cov):
    """(σxy, σyaw) tal com les calculen path_follower i mapper (per comprovar llindars)."""
    return math.sqrt(max(cov[0], cov[7])), math.sqrt(cov[35])


def quat_rot(q_xyzw):
    """Quaternió ROS (x, y, z, w) -> matriu de rotació (per als tests)."""
    return quat_to_rot(*[float(v) for v in q_xyzw])
