"""Tests de les conversions ENU <-> NED."""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))

from drone_slam_nav.ekf import angle_wrap  # noqa: E402
from drone_slam_nav.frames import (enu_to_ned, ned_to_enu, roll_pitch_flu_from_px4_q,  # noqa: E402
                                   yaw_enu_to_ned, yaw_from_quaternion, yaw_ned_to_enu)


def _same_angle(a, b):
    return abs(angle_wrap(a - b)) < 1e-9


def test_position_known_case():
    assert enu_to_ned(3.0, 2.0, 2.0) == (2.0, 3.0, -2.0)
    assert ned_to_enu(2.0, 3.0, -2.0) == (3.0, 2.0, 2.0)


def test_position_round_trip():
    rng = np.random.default_rng(0)
    for p in rng.uniform(-50.0, 50.0, size=(100, 3)):
        assert np.allclose(ned_to_enu(*enu_to_ned(*p)), p)
        assert np.allclose(enu_to_ned(*ned_to_enu(*p)), p)


def test_yaw_known_cases():
    # (yaw ENU, yaw NED): Est, Nord, Oest, Sud
    for yaw_enu, yaw_ned in [(0.0, math.pi / 2), (math.pi / 2, 0.0),
                             (math.pi, -math.pi / 2), (-math.pi / 2, math.pi)]:
        assert _same_angle(yaw_enu_to_ned(yaw_enu), yaw_ned)
        assert _same_angle(yaw_ned_to_enu(yaw_ned), yaw_enu)


def test_yaw_round_trip_and_range():
    for yaw in np.linspace(-3 * math.pi, 3 * math.pi, 101):
        assert _same_angle(yaw_ned_to_enu(yaw_enu_to_ned(yaw)), yaw)
        assert -math.pi <= yaw_enu_to_ned(yaw) < math.pi


def test_forward_step_is_same_physical_motion():
    """Avançar 1 m mirant cap a yaw_enu ha de ser el mateix desplaçament en NED."""
    for yaw_enu in np.linspace(-math.pi, math.pi, 37):
        pas_enu = (math.cos(yaw_enu), math.sin(yaw_enu), 0.0)
        yaw_ned = yaw_enu_to_ned(yaw_enu)
        pas_ned = (math.cos(yaw_ned), math.sin(yaw_ned), 0.0)
        assert np.allclose(enu_to_ned(*pas_enu), pas_ned)


def _quat_from_euler(roll, pitch, yaw):
    """Quaternió (x, y, z, w) a partir d'angles Z-Y-X (només per als tests)."""
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy)


def test_yaw_from_quaternion_known_cases():
    assert _same_angle(yaw_from_quaternion(0.0, 0.0, 0.0, 1.0), 0.0)
    s = math.sqrt(0.5)
    assert _same_angle(yaw_from_quaternion(0.0, 0.0, s, s), math.pi / 2)   # 90° en Z
    assert _same_angle(yaw_from_quaternion(0.0, 0.0, 1.0, 0.0), math.pi)   # 180° en Z


def test_yaw_from_quaternion_with_small_tilt():
    """Una petita inclinació (dron a terra o accelerant) no ha d'alterar el yaw."""
    for yaw in np.linspace(-math.pi + 0.01, math.pi - 0.01, 37):
        q = _quat_from_euler(0.05, -0.03, yaw)
        assert abs(angle_wrap(yaw_from_quaternion(*q) - yaw)) < 1e-9


def test_yaw_from_px4_sample():
    """Mostra real de vehicle_attitude (Fase 6): PX4 reportava Yaw 121.1 deg."""
    yaw = yaw_from_quaternion(0.01536, -0.00678, 0.87054, 0.49181)  # PX4: q = [w, x, y, z]
    assert abs(math.degrees(yaw) - 121.1) < 0.2


# ------------------------------------------------------- actitud PX4 -> roll/pitch FLU

def _rot_x(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


def _rot_y(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, 0, s], [0, 1, 0], [-s, 0, c]])


def _rot_z(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[c, -s, 0], [s, c, 0], [0, 0, 1]])


def _px4_q(roll_frd, pitch_frd, yaw_ned):
    """Quaternió PX4 [w, x, y, z] a partir d'angles Z-Y-X en FRD/NED."""
    x, y, z, w = _quat_from_euler(roll_frd, pitch_frd, yaw_ned)
    return [w, x, y, z]


def test_roll_pitch_known_cases():
    # Morro avall 10° (pitch FRD = -10°) -> pitch FLU = +10°.
    roll, pitch = roll_pitch_flu_from_px4_q(_px4_q(0.0, math.radians(-10), 0.3))
    assert abs(roll) < 1e-9 and abs(math.degrees(pitch) - 10.0) < 1e-6
    # Ala dreta avall 5° -> roll +5° en tots dos marcs.
    roll, pitch = roll_pitch_flu_from_px4_q(_px4_q(math.radians(5), 0.0, -2.0))
    assert abs(math.degrees(roll) - 5.0) < 1e-6 and abs(pitch) < 1e-9


def test_roll_pitch_flu_matches_full_rotation():
    """Comparació amb el càlcul directe: R_enu_flu = T · R_ned_frd · D."""
    T = np.array([[0, 1, 0], [1, 0, 0], [0, 0, -1]])   # NED -> ENU
    D = np.diag([1, -1, -1])                           # FLU -> FRD
    rng = np.random.default_rng(1)
    for roll, pitch, yaw in rng.uniform([-0.5, -0.5, -math.pi], [0.5, 0.5, math.pi], (50, 3)):
        R_ned_frd = _rot_z(yaw) @ _rot_y(pitch) @ _rot_x(roll)
        R_enu_flu = T @ R_ned_frd @ D
        r_flu, p_flu = roll_pitch_flu_from_px4_q(_px4_q(roll, pitch, yaw))
        yaw_enu = yaw_ned_to_enu(yaw)
        assert np.allclose(_rot_z(yaw_enu) @ _rot_y(p_flu) @ _rot_x(r_flu), R_enu_flu)


def test_level_point_ahead_when_nose_down():
    """Morro avall: un punt 10 m endavant (en el cos) queda per SOTA del dron."""
    _, p_flu = roll_pitch_flu_from_px4_q(_px4_q(0.0, math.radians(-10), 0.0))
    punt_anivellat = _rot_y(p_flu) @ np.array([10.0, 0.0, 0.0])
    assert punt_anivellat[2] < -1.7
