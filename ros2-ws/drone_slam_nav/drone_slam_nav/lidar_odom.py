"""Cadena de poses entre KISS-ICP i el nostre marc `map` (ENU).

KISS-ICP retorna T_kiss(t): pose del LiDAR respecte del LiDAR a la primera
escombrada (marc `odom_lidar`, eixos FLU del sensor). Nosaltres volem la pose
del centre del dron (`base_link`) en `map` (ENU).

La cadena és:

    T_map_body(t) = T_map_odom · T_kiss(t) · T_bl⁻¹

on T_bl = translació pura (0, 0, 0.33) m de `base_link` a `lidar3d_link` i
T_map_odom és una transformació FIXA que s'obté una sola vegada ("ancoratge")
a partir d'una pose coneguda del dron:

    T_map_odom = T_map_body_ref · T_bl · T_kiss_ref⁻¹

Desplaçar el LiDAR del centre importa: quan el dron s'inclina o gira sobre
si mateix, el LiDAR (a 33 cm sobre el centre) es desplaça encara que el
centre no es mogui. Un pitch de 20° mou el LiDAR ~11.5 cm; sense corregir
l'offset, KISS-ICP atribuiria aquest desplaçament al centre del dron.

Matrius 4x4 homogènies (np.ndarray float); quaternions en ordre ROS x,y,z,w.
"""
import numpy as np

from .ekf import angle_wrap

# Posició de `lidar3d_link` respecte de `base_link` (m), sense rotació
# (models/x500_lidar3d/model.sdf).
LIDAR_OFFSET = (0.0, 0.0, 0.33)


def quat_to_rot(x, y, z, w):
    """Quaternió (x, y, z, w) -> matriu de rotació (3, 3)."""
    n = np.sqrt(x * x + y * y + z * z + w * w)
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - z * w), 2.0 * (x * z + y * w)],
        [2.0 * (x * y + z * w), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - x * w)],
        [2.0 * (x * z - y * w), 2.0 * (y * z + x * w), 1.0 - 2.0 * (x * x + y * y)],
    ])


def rot_to_quat(R):
    """Matriu de rotació (3, 3) -> quaternió (x, y, z, w), amb w >= 0."""
    tr = R[0, 0] + R[1, 1] + R[2, 2]
    if tr > 0.0:
        s = np.sqrt(tr + 1.0) * 2.0
        x, y, z = (R[2, 1] - R[1, 2]) / s, (R[0, 2] - R[2, 0]) / s, (R[1, 0] - R[0, 1]) / s
        w = 0.25 * s
    elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
        s = np.sqrt(1.0 + R[0, 0] - R[1, 1] - R[2, 2]) * 2.0
        x, y, z = 0.25 * s, (R[0, 1] + R[1, 0]) / s, (R[0, 2] + R[2, 0]) / s
        w = (R[2, 1] - R[1, 2]) / s
    elif R[1, 1] > R[2, 2]:
        s = np.sqrt(1.0 + R[1, 1] - R[0, 0] - R[2, 2]) * 2.0
        x, y, z = (R[0, 1] + R[1, 0]) / s, 0.25 * s, (R[1, 2] + R[2, 1]) / s
        w = (R[0, 2] - R[2, 0]) / s
    else:
        s = np.sqrt(1.0 + R[2, 2] - R[0, 0] - R[1, 1]) * 2.0
        x, y, z = (R[0, 2] + R[2, 0]) / s, (R[1, 2] + R[2, 1]) / s, 0.25 * s
        w = (R[1, 0] - R[0, 1]) / s
    if w < 0.0:
        x, y, z, w = -x, -y, -z, -w
    return float(x), float(y), float(z), float(w)


def rot_zyx(yaw, pitch, roll):
    """R = Rz(yaw)·Ry(pitch)·Rx(roll) (angles Z-Y-X)."""
    cy, sy = np.cos(yaw), np.sin(yaw)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cr, sr = np.cos(roll), np.sin(roll)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ])


def yaw_from_rot(R):
    """Yaw d'una rotació Z-Y-X: atan2(R[1,0], R[0,0])."""
    return float(np.arctan2(R[1, 0], R[0, 0]))


def make_transform(R, t):
    """Matriu homogènia 4x4 a partir de R (3x3) i t (3,)."""
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = t
    return T


def pose_to_transform(position, quat_xyzw):
    """(posició (3,), quaternió x,y,z,w) -> matriu homogènia 4x4."""
    return make_transform(quat_to_rot(*quat_xyzw), np.asarray(position, dtype=float))


def invert_transform(T):
    """Inversa d'una transformació rígida: R⁻¹ = Rᵀ, t' = -Rᵀt."""
    R = T[:3, :3]
    return make_transform(R.T, -R.T @ T[:3, 3])


def anchor_odom(T_map_body_ref, T_kiss_ref, offset=LIDAR_OFFSET):
    """T_map_odom fix a partir d'una pose coneguda: T_map_body_ref·T_bl·T_kiss_ref⁻¹."""
    T_bl = make_transform(np.eye(3), np.asarray(offset, dtype=float))
    return T_map_body_ref @ T_bl @ invert_transform(T_kiss_ref)


def odom_to_body(T_map_odom, T_kiss, offset=LIDAR_OFFSET):
    """T_map_body(t) = T_map_odom · T_kiss(t) · T_bl⁻¹."""
    T_bl_inv = make_transform(np.eye(3), -np.asarray(offset, dtype=float))
    return T_map_odom @ T_kiss @ T_bl_inv


def with_z(T, z):
    """Còpia de T amb la translació z substituïda (p. ex. alçada del baròmetre de PX4)."""
    T2 = np.array(T, dtype=float)
    T2[2, 3] = float(z)
    return T2


def pose_error(T_est, T_ref):
    """(dxy, dz, dyaw): distància horitzontal, diferència en z i en yaw."""
    t_est, t_ref = T_est[:3, 3], T_ref[:3, 3]
    dxy = float(np.hypot(t_est[0] - t_ref[0], t_est[1] - t_ref[1]))
    dz = float(t_est[2] - t_ref[2])
    dyaw = float(angle_wrap(yaw_from_rot(T_est[:3, :3]) - yaw_from_rot(T_ref[:3, :3])))
    return dxy, dz, dyaw
