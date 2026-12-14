"""Odometria per a l'EKF a partir de dues poses consecutives (x, y, theta) en ENU.

Model d'odometria de Thrun (Probabilistic Robotics, cap. 5): el moviment entre dues poses
es descompon en  rot1 (girar cap a on anem) -> trans (avançar) -> rot2 (girar al rumb final).

Nota per a drons: un multirrotor es pot moure de costat o enrere sense girar. Aleshores
rot1 és una rotació "virtual" (el dron no gira de debò) i els termes de soroll pensats per a
robots amb rodes (a1·rot², a2·trans²) injecten soroll de yaw que no existeix. Per això:
  - si |rot1| > 90° es tracta com a moviment ENRERE (rot1 - 180°, trans negativa);
  - les alphas per defecte del node EKF són de dron: el yaw ve del giroscopi i el seu soroll
    depèn del temps (soroll de procés R), no de la distància.
Validat al vol (Fase 9-10): amb les alphas de robot amb rodes hi havia pics de 20° de yaw.
"""
import math

import numpy as np

from .ekf import angle_wrap


def odometry_from_poses(prev, curr, min_trans=0.005, allow_backward=True):
    """(rot1, trans, rot2) que porten de `prev` a `curr`. Poses = (x, y, theta) en ENU.

    Compleix motion_model(prev, trans, rot1, rot2) == curr.
    Si el desplaçament és més petit que `min_trans` (soroll de posició amb el dron quiet),
    la direcció del moviment no té sentit: rot1 = 0 i tot el gir va a rot2.
    Amb `allow_backward`, |rot1| <= 90° i trans pot ser negativa (moviment enrere).
    """
    dx = curr[0] - prev[0]
    dy = curr[1] - prev[1]
    trans = math.hypot(dx, dy)
    dtheta = float(angle_wrap(curr[2] - prev[2]))
    if trans < min_trans:
        return 0.0, trans, dtheta
    rot1 = float(angle_wrap(math.atan2(dy, dx) - prev[2]))
    if allow_backward and abs(rot1) > math.pi / 2:
        rot1 = float(angle_wrap(rot1 - math.pi))
        trans = -trans
    rot2 = float(angle_wrap(dtheta - rot1))
    return rot1, trans, rot2


def add_odometry_noise(rot1, trans, rot2, alphas, rng):
    """Odometria amb soroll gaussià segons les alphas (mateix model que la matriu M de l'EKF)."""
    a1, a2, a3, a4 = alphas
    r1 = rot1 + rng.normal(0.0, math.sqrt(a1 * rot1**2 + a2 * trans**2))
    t = trans + rng.normal(0.0, math.sqrt(a3 * trans**2 + a4 * (rot1**2 + rot2**2)))
    r2 = rot2 + rng.normal(0.0, math.sqrt(a1 * rot2**2 + a2 * trans**2))
    return float(angle_wrap(r1)), float(t), float(angle_wrap(r2))


def covariance_3x3_to_ros(sigma, var_z=1e-4, var_roll_pitch=1e-4):
    """Covariància EKF [x, y, theta] -> llista de 36 valors (6x6) de PoseWithCovariance.

    Ordre ROS: (x, y, z, rot_x, rot_y, rot_z). theta = rotació al voltant de Z (rot_z, índex 5).
    z, roll i pitch no els estima l'EKF (navegació 2.5D): variància petita fixa.
    """
    sigma = np.asarray(sigma, dtype=float)
    cov = np.zeros((6, 6))
    idx = [0, 1, 5]
    for i, ri in enumerate(idx):
        for j, rj in enumerate(idx):
            cov[ri, rj] = sigma[i, j]
    cov[2, 2] = var_z
    cov[3, 3] = cov[4, 4] = var_roll_pitch
    return [float(v) for v in cov.flatten()]


def covariance_ros_to_3x3(cov36):
    """Inversa de covariance_3x3_to_ros: 36 valors (6x6) -> covariància [x, y, theta] 3x3."""
    cov = np.asarray(cov36, dtype=float).reshape(6, 6)
    idx = [0, 1, 5]
    return cov[np.ix_(idx, idx)].copy()


def pose_error_nees(est, real, sigma):
    """Error d'una estimació (x, y, theta) respecte de la realitat i el seu NEES.

    NEES = e^T · Sigma^-1 · e  (Normalized Estimation Error Squared). Si l'EKF és coherent
    (la seva Sigma descriu bé l'error de veritat), el NEES segueix una chi² de 3 graus de
    llibertat: mitjana ≈ 3 i el 95 % de les vegades < 7.81.
    Retorna (error_xy [m], error_theta [rad, amb signe], nees).
    """
    e = np.array([est[0] - real[0], est[1] - real[1], float(angle_wrap(est[2] - real[2]))])
    nees = float(e @ np.linalg.solve(np.asarray(sigma, dtype=float), e))
    return float(math.hypot(e[0], e[1])), float(e[2]), nees
