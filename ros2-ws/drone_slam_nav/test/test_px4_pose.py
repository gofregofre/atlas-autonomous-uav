"""Tests de la pose de PX4 en format ROS (px4_pose.py)."""
import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))

from drone_slam_nav.frames import roll_pitch_flu_from_px4_q, yaw_from_quaternion  # noqa: E402
from drone_slam_nav.px4_ev import (quat_enu_flu_to_px4, variances_from_ros_cov,  # noqa: E402
                                   yaw_ned_from_px4_quat)
from drone_slam_nav.px4_pose import (VAR_DESCONEGUDA, cov36_from_px4,  # noqa: E402
                                     odometry_to_pose_enu, pose_valida, quat_px4_to_enu_flu,
                                     quat_rot, sigmes_de_cov36)

NAN = float('nan')


def px4_q_from_euler_ned(roll, pitch, yaw):
    """Quaternió PX4 [w, x, y, z] (Z-Y-X, cos FRD -> NED) a partir d'angles NED."""
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return [cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy]


def test_posicio_ned_a_enu():
    p, _, _ = odometry_to_pose_enu([1.0, 2.0, -3.0], [1, 0, 0, 0], [0, 0, 0], [0, 0, 0])
    assert p == pytest.approx([2.0, 1.0, 3.0])          # Est, Nord, Amunt


@pytest.mark.parametrize('yaw_ned_deg, yaw_enu_deg', [(0, 90), (90, 0), (180, -90), (-90, 180),
                                                      (30, 60)])
def test_yaw(yaw_ned_deg, yaw_enu_deg):
    q = quat_px4_to_enu_flu(px4_q_from_euler_ned(0.0, 0.0, math.radians(yaw_ned_deg)))
    diff = math.remainder(yaw_from_quaternion(*q) - math.radians(yaw_enu_deg), 2 * math.pi)
    assert abs(diff) < 1e-9


def test_roll_pitch_coherents_amb_frames():
    """El roll/pitch del quaternió ENU ha de coincidir amb frames.roll_pitch_flu_from_px4_q."""
    q_px4 = px4_q_from_euler_ned(math.radians(10), math.radians(-7), math.radians(40))
    x, y, z, w = quat_px4_to_enu_flu(q_px4)
    roll = math.atan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y))
    pitch = math.asin(2 * (w * y - z * x))
    assert (roll, pitch) == pytest.approx(roll_pitch_flu_from_px4_q(q_px4), abs=1e-9)


def test_anada_i_tornada_amb_px4_ev():
    """ENU -> PX4 (el que fa ev_publisher) -> ENU (el que fa px4_pose) = el mateix gir."""
    rng = np.random.default_rng(27)
    for _ in range(200):
        q = rng.normal(size=4)
        q /= np.linalg.norm(q)
        q_px4 = quat_enu_flu_to_px4(q)
        q_back = quat_px4_to_enu_flu(q_px4)
        assert np.abs(quat_rot(q_back) - quat_rot(q)).max() < 1e-9
        assert q_back[3] >= 0.0
        # i el yaw NED de PX4 és el yaw ENU vist des de l'altre conveni
        y_enu = yaw_from_quaternion(*q_back)
        assert abs(math.remainder(yaw_ned_from_px4_quat(q_px4) - (math.pi / 2 - y_enu),
                                  2 * math.pi)) < 1e-9


def test_covariancia_diagonal_i_permutada():
    cov = cov36_from_px4([0.04, 0.09, 0.25], [0.001, 0.002, 0.003])
    assert len(cov) == 36
    assert [cov[k] for k in (0, 7, 14, 21, 28, 35)] == pytest.approx(
        [0.09, 0.04, 0.25, 0.001, 0.002, 0.003])        # σ²Est = σ² del 2n eix NED
    assert sum(abs(v) for k, v in enumerate(cov) if k % 7) == 0.0
    pos_ned, _ = variances_from_ros_cov(cov)              # i px4_ev ho desfà igual
    assert pos_ned == pytest.approx([0.04, 0.09, 0.25])


def test_nan_es_converteix_en_desconegut_i_fa_aturar():
    cov = cov36_from_px4([NAN, 0.01, -1.0], [NAN, NAN, NAN])
    assert cov[0] == 0.01 and cov[7] == VAR_DESCONEGUDA and cov[14] == VAR_DESCONEGUDA
    assert cov[35] == VAR_DESCONEGUDA
    s_xy, s_yaw = sigmes_de_cov36(cov)
    assert s_xy > 0.5 and s_yaw > math.radians(5.0)     # el seguidor i el mapper s'aturen


def test_sigmes():
    cov = cov36_from_px4([0.01, 0.04, 1.0], [0, 0, math.radians(2.0) ** 2])
    s_xy, s_yaw = sigmes_de_cov36(cov)
    assert s_xy == pytest.approx(0.2)                     # el pitjor dels dos eixos
    assert math.degrees(s_yaw) == pytest.approx(2.0)


def test_pose_valida():
    assert pose_valida([0, 0, 0], [1, 0, 0, 0])
    assert not pose_valida([NAN, 0, 0], [1, 0, 0, 0])
    assert not pose_valida([0, 0, 0], [NAN, 0, 0, 0])
