"""Tests del núvol estabilitzat (stabilize.py)."""
import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))

from drone_slam_nav.frames import (roll_pitch_flu_from_px4_q, yaw_from_quaternion,  # noqa: E402
                                   yaw_ned_to_enu)
from drone_slam_nav.ground_filter import xyz_from_buffer  # noqa: E402
from drone_slam_nav.lidar_odom import make_transform, rot_zyx  # noqa: E402
from drone_slam_nav.stabilize import (rot_enu_flu_from_px4_q, rotate_points,  # noqa: E402
                                      unstabilize, write_xyz)


def _q_px4(yaw_ned, pitch_frd, roll_frd):
    """Quaternió de PX4 [w, x, y, z] a partir d'angles Z-Y-X en FRD/NED."""
    cy, sy = math.cos(yaw_ned / 2), math.sin(yaw_ned / 2)
    cp, sp = math.cos(pitch_frd / 2), math.sin(pitch_frd / 2)
    cr, sr = math.cos(roll_frd / 2), math.sin(roll_frd / 2)
    return [cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy]


def test_level_drone_facing_north():
    # PX4: yaw NED 0 = mirant al Nord -> en ENU el cos mira a +y
    R = rot_enu_flu_from_px4_q(_q_px4(0.0, 0.0, 0.0))
    assert R @ [1, 0, 0] == pytest.approx([0, 1, 0])     # endavant -> Nord
    assert R @ [0, 1, 0] == pytest.approx([-1, 0, 0])    # esquerra -> Oest
    assert R @ [0, 0, 1] == pytest.approx([0, 0, 1])     # amunt -> amunt


@pytest.mark.parametrize('yaw, pitch, roll', [(0.3, 0.1, -0.2), (-2.5, -0.15, 0.25), (1.9, 0.0, 0.05)])
def test_consistent_with_existing_frame_functions(yaw, pitch, roll):
    """Ha de coincidir amb R = Rz(yaw_enu)·Ry(pitch_flu)·Rx(roll_flu) de frames.py."""
    q = _q_px4(yaw, pitch, roll)
    roll_flu, pitch_flu = roll_pitch_flu_from_px4_q(q)
    yaw_enu = yaw_ned_to_enu(yaw_from_quaternion(q[1], q[2], q[3], q[0]))
    assert rot_enu_flu_from_px4_q(q) == pytest.approx(rot_zyx(yaw_enu, pitch_flu, roll_flu))


def _escena():
    rng = np.random.default_rng(0)
    return rng.uniform(-15, 15, size=(300, 3))


def test_pure_rotation_disappears_when_prior_is_exact():
    """Dron girant sobre si mateix: en el marc estabilitzat l'escena no es mou."""
    escena = _escena()
    for yaw in (0.0, 0.7, 2.0, -1.2):
        R = rot_zyx(yaw, 0.05, -0.03)                 # actitud real (cos -> món)
        p_lidar = rotate_points(escena, R.T)          # el que veu el LiDAR
        assert rotate_points(p_lidar, R) == pytest.approx(escena)


def test_prior_error_cancels_in_final_pose():
    """Si l'actitud de PX4 s'equivoca, el resultat final continua sent la pose bona."""
    R_real = rot_zyx(1.1, 0.04, -0.02)
    c = np.array([3.0, -2.0, 2.3])
    T_real = make_transform(R_real, c)                         # pose real del LiDAR
    R_prior = R_real @ rot_zyx(math.radians(4.0), 0.01, 0.0)   # PX4 s'equivoca 4°
    # KISS-ICP perfecte: troba la pose del marc S que fa encaixar el núvol estabilitzat
    T_kiss = make_transform(R_real @ R_prior.T, c)
    assert unstabilize(T_kiss, R_prior) == pytest.approx(T_real)


def test_write_xyz_keeps_other_fields():
    dt = np.dtype({'names': ['x', 'y', 'z', 'intensity', 'ring'],
                   'formats': ['<f4', '<f4', '<f4', '<f4', '<u2'],
                   'offsets': [0, 4, 8, 16, 24], 'itemsize': 32})
    a = np.zeros(3, dtype=dt)
    a['x'], a['y'], a['z'] = [1, 2, 3], [4, 5, 6], [7, 8, 9]
    a['intensity'], a['ring'] = [0.5, 0.6, 0.7], [3, 4, 5]
    nou = np.array([[10, 20, 30], [11, 21, 31], [12, 22, 32]], dtype=float)
    out = write_xyz(a.tobytes(), 32, nou)
    assert xyz_from_buffer(out, 32) == pytest.approx(nou)
    b = np.frombuffer(out, dtype=dt)
    assert b['ring'].tolist() == [3, 4, 5]
    assert b['intensity'].tolist() == pytest.approx([0.5, 0.6, 0.7])
    with pytest.raises(ValueError):
        write_xyz(a.tobytes(), 32, nou[:2])
