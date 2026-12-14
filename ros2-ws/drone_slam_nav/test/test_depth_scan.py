"""Tests de depth_scan.py (núvol 3D -> escàner 2D) amb núvols inventats."""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))

from drone_slam_nav.depth_scan import camera_to_body, level_points, points_to_scan  # noqa: E402


def _wall(x, y_min=-3.0, y_max=3.0, z_min=-2.0, z_max=2.0, n=60):
    """Paret vertical perpendicular a l'eix x, a distància x (punts en FLU)."""
    ys, zs = np.meshgrid(np.linspace(y_min, y_max, n), np.linspace(z_min, z_max, n))
    return np.column_stack([np.full(ys.size, x), ys.ravel(), zs.ravel()])


def _ground(height, x_max=15.0, n=80):
    """Terra pla `height` metres per sota del dron."""
    xs, ys = np.meshgrid(np.linspace(0.5, x_max, n), np.linspace(-8.0, 8.0, n))
    return np.column_stack([xs.ravel(), ys.ravel(), np.full(xs.size, -height)])


def test_camera_to_body_adds_offset():
    p = camera_to_body(np.array([[1.0, 0.0, 0.0]]), offset=(0.1, 0.0, 0.2))
    assert np.allclose(p, [[1.1, 0.0, 0.2]])


def test_wall_ahead_gives_its_distance():
    scan = points_to_scan(_wall(3.0), n_bins=21)
    centre = scan[10]
    assert abs(centre[1]) < 1e-9                    # sector central: phi = 0
    assert abs(centre[0] - 3.0) < 0.05              # paret a 3 m
    # Als costats la distància horitzontal creix: r = 3 / cos(phi).
    for r, phi in scan:
        if np.isfinite(r):
            assert abs(r - 3.0 / math.cos(phi)) < 0.15


def test_nearest_point_wins():
    nuvol = np.vstack([_wall(5.0), _wall(2.0, y_min=-0.2, y_max=0.2)])
    scan = points_to_scan(nuvol, n_bins=21)
    assert abs(scan[10, 0] - 2.0) < 0.05            # al centre, la paret petita de davant
    assert abs(scan[4, 0] - 5.0 / math.cos(scan[4, 1])) < 0.15   # al costat, la del fons


def test_ground_is_outside_band():
    scan = points_to_scan(_ground(2.26))
    assert np.isinf(scan[:, 0]).all()               # terra a -2.26 m: no és obstacle


def test_far_and_invalid_points_are_no_return():
    nuvol = np.vstack([_wall(12.0), [[np.inf, np.inf, np.inf]], [[np.nan, 0.0, 0.0]]])
    scan = points_to_scan(nuvol, max_range=8.0)
    assert np.isinf(scan[:, 0]).all()


def test_tilted_drone_needs_levelling():
    """Morro avall 15°: sense anivellar, el terra llunyà entra a la franja (obstacle fals)."""
    pitch = math.radians(15.0)                      # FLU: pitch > 0 = morro avall
    terra_mon = _ground(2.26)
    # Punts vistos des del cos inclinat: p_cos = (Ry(pitch))^T · p_anivellat
    terra_cos = level_points(terra_mon, 0.0, -pitch)
    assert np.isfinite(points_to_scan(terra_cos)[:, 0]).any()          # obstacle fals
    terra_anivellat = level_points(terra_cos, 0.0, pitch)
    assert np.allclose(terra_anivellat, terra_mon)
    assert np.isinf(points_to_scan(terra_anivellat)[:, 0]).all()       # arreglat


def test_scan_angles_cover_fov():
    scan = points_to_scan(np.empty((0, 3)), fov=math.radians(70.0), n_bins=140)
    assert scan.shape == (140, 2)
    assert abs(scan[0, 1] + math.radians(35.0) - math.radians(0.25)) < 1e-9
    assert abs(scan[-1, 1] - math.radians(35.0) + math.radians(0.25)) < 1e-9
