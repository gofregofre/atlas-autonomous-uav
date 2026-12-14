"""Núvol estabilitzat (Fita 5a): l'actitud de PX4 fa de punt de partida per a KISS-ICP.

Problema (docs/DIARI_ERRORS.md §11): KISS-ICP preveu cada escombrada suposant velocitat
constant. En un gir sobre si mateix PX4 accelera, frena i es passa de llarg, i l'ICP queda en
encaixos falsos (7–9° de yaw per gir, mesurat).

Idea: abans de passar el núvol a KISS-ICP, girar-lo amb l'actitud de PX4 (giroscopi +
acceleròmetre + magnetòmetre fusionats per EKF2) cap a un marc S anivellat i amb el yaw
"aturat" (eixos d'ENU). Si PX4 encerta, l'escena NO gira en el marc S i KISS-ICP només ha de
trobar la translació i el petit error de l'actitud. Al resultat se li DESFÀ el mateix gir:

    p_S = R_SL · p_L                (R_SL = rotació LiDAR -> ENU segons PX4, en arribar el núvol)
    KISS-ICP dona T_kiss = pose del marc S en el seu marc odom
    T_odom_L = T_kiss · [R_SL | 0]  (pose del LiDAR, que és el que espera la resta de la cadena)

Si l'actitud de PX4 s'equivoca, l'error s'anul·la a la tercera línia: el resultat és l'encaix de
l'ICP, no l'actitud de PX4. Per això, quan enviem la nostra estimació a PX4 (bucle), no la
contamina: l'actitud només ajuda a començar més a prop.

El LiDAR va muntat sense gir respecte de base_link: R_LiDAR->ENU = R_cos->ENU.
"""
import numpy as np

from .lidar_odom import make_transform, quat_to_rot

# NED -> ENU (intercanvia x i y, inverteix z) i FLU -> FRD (inverteix y i z)
_ENU_NED = np.array([[0.0, 1.0, 0.0], [1.0, 0.0, 0.0], [0.0, 0.0, -1.0]])
_FRD_FLU = np.diag([1.0, -1.0, -1.0])


def rot_enu_flu_from_px4_q(q):
    """Rotació cos FLU -> món ENU a partir del quaternió de PX4 [w, x, y, z] (cos FRD -> NED).

    R_ENU_FLU = R_ENU_NED · R_NED_FRD · R_FRD_FLU.
    """
    w, x, y, z = (float(v) for v in q)
    return _ENU_NED @ quat_to_rot(x, y, z, w) @ _FRD_FLU


def rotate_points(xyz, R):
    """Punts (N, 3) girats: p' = R · p (en files: xyz · Rᵀ)."""
    return np.asarray(xyz, dtype=float) @ np.asarray(R, dtype=float).T


def write_xyz(data, point_step, xyz, offsets=(0, 4, 8)):
    """Bytes del núvol amb x, y, z substituïts per `xyz` (float32); la resta de camps intactes."""
    punts = np.frombuffer(data, dtype=np.uint8).reshape(-1, point_step).copy()
    xyz32 = np.asarray(xyz, dtype=np.float32).reshape(-1, 3)
    if len(xyz32) != len(punts):
        raise ValueError(f'{len(xyz32)} punts nous per a un núvol de {len(punts)}')
    for k, o in enumerate(offsets):
        punts[:, o:o + 4] = xyz32[:, k:k + 1].copy().view(np.uint8)
    return punts.tobytes()


def unstabilize(T_kiss, R_SL):
    """Pose del LiDAR en el marc odom: T_odom_L = T_kiss · [R_SL | 0]."""
    return np.asarray(T_kiss, dtype=float) @ make_transform(np.asarray(R_SL, dtype=float),
                                                            np.zeros(3))
