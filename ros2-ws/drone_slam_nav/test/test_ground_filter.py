"""Tests del filtre de terra del LiDAR (ground_filter.py) amb núvols sintètics."""
import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))

from drone_slam_nav.ground_filter import keep_mask, select_points, xyz_from_buffer  # noqa: E402

H = 2.33          # m: altura del LiDAR sobre el terra volant a 2 m (base_link + 0,33)


def _escena(h=H):
    """Terra pla (fins a 25 m) + paret vertical a x = 10 m, en el marc ANIVELLAT del LiDAR."""
    g = np.linspace(-25.0, 25.0, 51)
    gx, gy = np.meshgrid(g, g)
    terra = np.column_stack([gx.ravel(), gy.ravel(), np.full(gx.size, -h)])
    py, pz = np.meshgrid(np.linspace(-4.0, 4.0, 17), np.linspace(-h, 3.0, 12))
    paret = np.column_stack([np.full(py.size, 10.0), py.ravel(), pz.ravel()])
    return terra, paret


def _al_sensor(punts_anivellats, roll, pitch):
    """Inversa de level_points: el que veu el LiDAR quan el dron té aquest roll i pitch."""
    cr, sr, cp, sp = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    return punts_anivellats @ (ry @ rx)          # p_sensor = R^T p  (en files: p @ R)


def test_level_ground_removed_wall_kept():
    terra, paret = _escena()
    assert not keep_mask(terra).any()
    m = keep_mask(paret)
    assert np.array_equal(m, paret[:, 2] > -1.0)            # de la paret, només la part de sota
    assert m.sum() > 0.6 * len(paret)


@pytest.mark.parametrize('roll, pitch', [(0.0, math.radians(10)), (math.radians(-10), 0.0),
                                         (math.radians(7), math.radians(-7))])
def test_tilted_drone_needs_levelling(roll, pitch):
    terra, paret = _escena()
    terra_s, paret_s = _al_sensor(terra, roll, pitch), _al_sensor(paret, roll, pitch)
    assert keep_mask(terra_s).sum() > 100                  # sense anivellar: "parets" falses
    assert not keep_mask(terra_s, roll, pitch).any()       # anivellant: cap punt de terra
    assert np.array_equal(keep_mask(paret_s, roll, pitch), paret[:, 2] > -1.0)


def test_on_the_ground_keeps_ground_known_limitation():
    terra, _ = _escena(h=0.4)                              # dron a terra: LiDAR a 0,4 m
    assert keep_mask(terra).all()


def test_non_finite_points_removed():
    xyz = np.array([[5.0, 0.0, 0.0], [np.inf, 0.0, 0.0], [np.nan, 1.0, 0.0], [-np.inf, 0, 0]])
    assert keep_mask(xyz, math.radians(5), 0.0).tolist() == [True, False, False, False]


def _empaqueta(xyz, intensitat, anell):
    """Núvol com el de Gazebo (mirat al rosbag): 32 bytes/punt, x/y/z float32 als bytes 0/4/8,
    intensity float32 al 16 i ring uint16 al 24; la resta és farciment."""
    dt = np.dtype({'names': ['x', 'y', 'z', 'intensity', 'ring'],
                   'formats': ['<f4', '<f4', '<f4', '<f4', '<u2'],
                   'offsets': [0, 4, 8, 16, 24], 'itemsize': 32})
    a = np.zeros(len(xyz), dtype=dt)
    a['x'], a['y'], a['z'] = xyz[:, 0], xyz[:, 1], xyz[:, 2]
    a['intensity'], a['ring'] = intensitat, anell
    return a.tobytes(), dt


def test_buffer_roundtrip_keeps_all_fields():
    xyz = np.array([[10.0, 1.0, 0.5], [3.0, 0.0, -2.3], [np.inf, np.inf, np.inf], [8.0, -2.0, 1.0]])
    data, dt = _empaqueta(xyz, intensitat=[1.0, 2.0, 3.0, 4.0], anell=[7, 0, 15, 9])
    llegit = xyz_from_buffer(data, 32)
    assert np.allclose(llegit[[0, 1, 3]], xyz[[0, 1, 3]])
    assert np.isinf(llegit[2]).all()
    m = keep_mask(llegit)
    sortida = np.frombuffer(select_points(data, 32, m), dtype=dt)
    assert sortida['ring'].tolist() == [7, 9]
    assert sortida['intensity'].tolist() == [1.0, 4.0]
    assert sortida['z'].tolist() == pytest.approx([0.5, 1.0])


def test_buffer_size_must_match_point_step():
    with pytest.raises(ValueError):
        xyz_from_buffer(b'\x00' * 33, 32)
