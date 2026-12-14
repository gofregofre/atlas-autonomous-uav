"""Tests de les conversions per a /fmu/in/vehicle_visual_odometry (px4_ev.py)."""
import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))

from drone_slam_nav.frames import yaw_enu_to_ned  # noqa: E402
from drone_slam_nav.lidar_odom import rot_to_quat, rot_zyx  # noqa: E402
from drone_slam_nav.px4_ev import (ArrivalClock, anchor_offset, cov3_enu_to_ned,  # noqa: E402
                                   local_position_ned_to_enu, position_enu_to_ned,
                                   px4_quat_to_rot, px4_variances, quat_enu_flu_to_px4,
                                   rot_enu_flu_to_ned_frd, stamp_to_us, variances_from_ros_cov,
                                   velocity_enu_to_ned, yaw_ned_from_px4_quat)
from drone_slam_nav.stabilize import rot_enu_flu_from_px4_q  # noqa: E402


def _q_ros(yaw_enu, pitch_flu=0.0, roll_flu=0.0):
    """Quaternió ROS (x, y, z, w) del cos FLU al món ENU, angles Z-Y-X."""
    return rot_to_quat(rot_zyx(yaw_enu, pitch_flu, roll_flu))


def _q_px4(yaw_ned, pitch_frd, roll_frd):
    """Quaternió de PX4 [w, x, y, z] a partir d'angles Z-Y-X en FRD/NED (com test_stabilize)."""
    cy, sy = math.cos(yaw_ned / 2), math.sin(yaw_ned / 2)
    cp, sp = math.cos(pitch_frd / 2), math.sin(pitch_frd / 2)
    cr, sr = math.cos(roll_frd / 2), math.sin(roll_frd / 2)
    return [cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy]


def _same_rotation(q1, q2, tol=1e-9):
    """q i -q són el mateix gir."""
    q1, q2 = np.asarray(q1, dtype=float), np.asarray(q2, dtype=float)
    return min(np.abs(q1 - q2).max(), np.abs(q1 + q2).max()) < tol


# ------------------------------------------------------------------ posició i velocitat
def test_position_east_north_up():
    # 3 m a l'Est, 4 m al Nord, 2 m amunt -> NED: Nord 4, Est 3, Avall -2
    assert position_enu_to_ned([3.0, 4.0, 2.0]) == pytest.approx([4.0, 3.0, -2.0])


def test_position_round_trip_with_px4_local_position():
    p_ned = [1.5, -2.0, -3.0]
    assert position_enu_to_ned(local_position_ned_to_enu(*p_ned)) == pytest.approx(p_ned)


def test_velocity_same_permutation():
    # volant cap a l'Oest a 1 m/s i pujant 0,5 m/s
    assert velocity_enu_to_ned([-1.0, 0.0, 0.5]) == pytest.approx([0.0, -1.0, -0.5])


# ------------------------------------------------------------------ actitud
@pytest.mark.parametrize('yaw_enu_deg, yaw_ned_deg', [
    (90.0, 0.0),      # mirant al Nord
    (0.0, 90.0),      # mirant a l'Est
    (180.0, -90.0),   # mirant a l'Oest
    (-90.0, 180.0),   # mirant al Sud
    (45.0, 45.0),     # Nord-Est
    (30.0, 60.0),
])
def test_yaw_cardinal_points(yaw_enu_deg, yaw_ned_deg):
    q = quat_enu_flu_to_px4(_q_ros(math.radians(yaw_enu_deg)))
    yaw = math.degrees(yaw_ned_from_px4_quat(q))
    diff = (yaw - yaw_ned_deg + 180.0) % 360.0 - 180.0
    assert abs(diff) < 1e-9


def test_yaw_matches_existing_frames_helper():
    for yaw_enu in np.linspace(-3.0, 3.0, 13):
        q = quat_enu_flu_to_px4(_q_ros(yaw_enu))
        assert yaw_ned_from_px4_quat(q) == pytest.approx(yaw_enu_to_ned(yaw_enu), abs=1e-9) or \
            abs(abs(yaw_ned_from_px4_quat(q) - yaw_enu_to_ned(yaw_enu)) - 2 * math.pi) < 1e-9


def test_level_facing_north_is_identity_quaternion():
    assert _same_rotation(quat_enu_flu_to_px4(_q_ros(math.pi / 2)), [1.0, 0.0, 0.0, 0.0])


def test_quaternion_w_is_non_negative_and_unit():
    for yaw in np.linspace(-math.pi, math.pi, 17):
        q = quat_enu_flu_to_px4(_q_ros(yaw, 0.1, -0.2))
        assert q[0] >= 0.0
        assert np.linalg.norm(q) == pytest.approx(1.0)


def test_nose_down_in_flu_is_nose_down_in_frd():
    # FLU: pitch > 0 = morro AVALL; FRD: pitch > 0 = morro AMUNT.
    # Mirant al Nord, morro 10° avall: l'eix endavant del cos en NED té component z > 0 (avall).
    q = quat_enu_flu_to_px4(_q_ros(math.pi / 2, math.radians(10.0), 0.0))
    R = px4_quat_to_rot(q)
    endavant_ned = R[:, 0]
    assert endavant_ned[0] == pytest.approx(math.cos(math.radians(10.0)))
    assert endavant_ned[2] == pytest.approx(math.sin(math.radians(10.0)))


def test_right_wing_down():
    # FLU roll > 0 = ala dreta AVALL (gir al voltant d'endavant, esquerra puja).
    # En FRD l'eix y apunta a la dreta: la dreta del cos en NED ha de tenir z > 0 (avall).
    q = quat_enu_flu_to_px4(_q_ros(math.pi / 2, 0.0, math.radians(15.0)))
    dreta_ned = px4_quat_to_rot(q)[:, 1]
    assert dreta_ned[2] == pytest.approx(math.sin(math.radians(15.0)))


@pytest.mark.parametrize('yaw, pitch, roll', [
    (0.0, 0.0, 0.0), (0.7, 0.1, -0.2), (-2.5, -0.3, 0.25), (3.0, 0.05, 0.4), (1.2, -0.5, -0.1)])
def test_inverse_of_validated_stabilizer_conversion(yaw, pitch, roll):
    # stabilize.rot_enu_flu_from_px4_q (PX4 -> ENU/FLU) ja es va validar en vol (Fase 22);
    # la nostra conversió ENU/FLU -> PX4 n'ha de ser exactament la inversa.
    q_px4 = _q_px4(yaw, pitch, roll)
    R_enu_flu = rot_enu_flu_from_px4_q(q_px4)
    assert _same_rotation(quat_enu_flu_to_px4(rot_to_quat(R_enu_flu)), q_px4)


def test_rotation_vectors_physically_consistent():
    # Un vector fix del cos (p. ex. el LiDAR 0,33 m amunt) ha de caure al mateix punt físic
    # calculat en ENU i en NED.
    R_enu_flu = rot_zyx(0.8, 0.2, -0.1)
    v_flu = np.array([0.1, 0.2, 0.33])
    v_frd = np.diag([1.0, -1.0, -1.0]) @ v_flu
    v_enu = R_enu_flu @ v_flu
    v_ned = rot_enu_flu_to_ned_frd(R_enu_flu) @ v_frd
    assert position_enu_to_ned(v_enu) == pytest.approx(list(v_ned))


# ------------------------------------------------------------------ covariàncies
def test_cov3_swaps_east_north():
    C = np.diag([0.04, 0.09, 0.25])           # σ Est 0,2, Nord 0,3, Amunt 0,5
    assert np.diag(cov3_enu_to_ned(C)) == pytest.approx([0.09, 0.04, 0.25])


def test_cov3_cross_term_sign():
    # correlació Est–Amunt +0,01 -> en NED és Est–Avall: canvia de signe
    C = np.array([[0.04, 0.0, 0.01], [0.0, 0.09, 0.0], [0.01, 0.0, 0.25]])
    Cn = cov3_enu_to_ned(C)
    assert Cn[1, 2] == pytest.approx(-0.01)
    assert Cn[2, 1] == pytest.approx(-0.01)
    assert np.allclose(Cn, Cn.T)


def test_variances_from_ros_cov_kiss_style():
    # KISS-ICP: diagonal fixa 0,1 (posició) i 0,1 (orientació)
    cov = np.zeros(36)
    cov[[0, 7, 14]] = [0.01, 0.02, 0.03]
    cov[[21, 28, 35]] = [0.001, 0.002, 0.003]
    pos, ori = variances_from_ros_cov(cov)
    assert pos == pytest.approx([0.02, 0.01, 0.03])
    assert ori == pytest.approx([0.002, 0.001, 0.003])


def test_px4_variances_from_std():
    pos, ori = px4_variances(pos_std=0.1, yaw_std=math.radians(2.0))
    assert pos == pytest.approx([0.01, 0.01, 0.01])
    assert math.isnan(ori[0]) and math.isnan(ori[1])
    assert ori[2] == pytest.approx(math.radians(2.0) ** 2)
    pos, ori = px4_variances(0.1, 0.05, z_std=1.0, tilt_std=0.02)
    assert pos == pytest.approx([0.01, 0.01, 1.0])
    assert ori == pytest.approx([0.0004, 0.0004, 0.0025])


# ------------------------------------------------------------------ rellotge
def test_stamp_to_us():
    assert stamp_to_us(27_000, 123_456_789) == 27_000_123_456
    assert stamp_to_us(0, 999) == 0               # < 1 µs es trunca


def test_arrival_clock_exact_lookup():
    c = ArrivalClock()
    c.record((100, 0), 1_796_000_000_000_000)
    c.record((100, 100_000_000), 1_796_000_000_101_000)
    assert c.sample_time_us((100, 100_000_000)) == 1_796_000_000_101_000
    assert c.sample_time_us((100, 0)) == 1_796_000_000_000_000
    assert (c.hits, c.misses) == (2, 0)


def test_arrival_clock_drift_does_not_accumulate():
    # Simulació al 99 % del temps real: cada 0,1 s de simulació són 0,10101 s de ROS.
    c = ArrivalClock()
    t0_ros = 1_796_000_000_000_000
    for k in range(600):                            # 60 s de simulació
        sim_us = 1_000_000_000 + k * 100_000
        c.record((sim_us // 1_000_000, (sim_us % 1_000_000) * 1000), t0_ros + int(k * 101_010.1))
    k = 599
    sim_us = 1_000_000_000 + k * 100_000
    key = (sim_us // 1_000_000, (sim_us % 1_000_000) * 1000)
    # exacte, malgrat ~0,6 s de deriva acumulada entre els dos rellotges
    assert c.sample_time_us(key) == t0_ros + int(k * 101_010.1)


def test_arrival_clock_miss_uses_last_offset():
    c = ArrivalClock()
    c.record((50, 0), 2_000_000_000)                # desfasament = 2e9 − 50e6 µs
    t = c.sample_time_us((50, 200_000_000))         # 0,2 s després, no anotat
    assert t == 50_200_000 + (2_000_000_000 - 50_000_000)
    assert c.misses == 1


def test_arrival_clock_unknown_returns_none():
    assert ArrivalClock().sample_time_us((1, 0)) is None


def test_arrival_clock_bounded():
    c = ArrivalClock(max_entries=5)
    for k in range(20):
        c.record((k, 0), k * 1_000_000 + 7)
    assert len(c._t) == 5
    assert c.sample_time_us((19, 0)) == 19_000_007
    assert c.sample_time_us((0, 0)) == 7            # oblidat -> desfasament (7 µs)
    assert c.misses == 1


# ------------------------------------------------------------------ ancoratge
def test_anchor_offset():
    d = anchor_offset([0.0, 0.0, 0.0], local_position_ned_to_enu(-0.03, -0.004, 0.05))
    assert d == pytest.approx([-0.004, -0.03, -0.05])
    p = np.array([1.0, 2.0, 0.0]) + d
    assert list(p) == pytest.approx([0.996, 1.97, -0.05])


# ---------------------------------------------------------------- EvGate (Fita 5b)

def test_evgate_oberta_per_defecte():
    from drone_slam_nav.px4_ev import EvGate
    g = EvGate()
    assert g.oberta and g.canvis == 0
    assert not g.posa(True)              # mateix estat: no compta com a canvi
    assert g.canvis == 0


def test_evgate_canvia_i_compta():
    from drone_slam_nav.px4_ev import EvGate
    g = EvGate(oberta=True)
    assert g.posa(False)
    assert not g.oberta and g.canvis == 1
    assert g.posa(True) and g.canvis == 2
    assert not g.posa(True)              # repetida: sense efecte


def test_evgate_neix_tancada_i_veritat_del_booleà():
    from drone_slam_nav.px4_ev import EvGate
    g = EvGate(oberta=False)
    assert not g.oberta
    assert g.posa(1)                     # valors no bools es converteixen
    assert g.oberta is True
