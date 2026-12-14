"""Tests de smoke_core (Fita 5d, Fase 36): fum volumètric per al LiDAR 3D."""
import math
import os
import time

import numpy as np
import pytest

from drone_slam_nav.smoke_core import (ATENUAT, DEFAULT_PARAMS, NET, PERDUT, RETRO, SmokeZone,
                                       degrade_cloud_bytes, degrade_scan, extinction,
                                       grid_directions, load_smoke_config, make_zone,
                                       optical_depth, ranges_and_directions, ray_ellipsoid,
                                       smoke_marker_spheres, visibility_m)

CONFIG = os.path.join(os.path.dirname(__file__), '..', 'config', 'smoke_zones.yaml')
I3 = np.eye(3)


def _zona(**kw):
    d = dict(name='z', x=0.0, y=0.0, z=0.0, rx=1.0, ry=1.0, rz=1.0, yaw=0.0, beta0=1.0,
             gamma=1.0)
    d.update(kw)
    return SmokeZone(**d)


def _empaqueta(xyz, intensitat=0.0, anell=0):
    """Núvol com el de Gazebo: 32 B/punt, x/y/z/intensity float32 a 0/4/8/16, ring uint16 a 24."""
    dt = np.dtype({'names': ['x', 'y', 'z', 'intensity', 'ring'],
                   'formats': ['<f4', '<f4', '<f4', '<f4', '<u2'],
                   'offsets': [0, 4, 8, 16, 24], 'itemsize': 32})
    a = np.zeros(len(xyz), dtype=dt)
    a['x'], a['y'], a['z'] = xyz[:, 0], xyz[:, 1], xyz[:, 2]
    a['intensity'], a['ring'] = intensitat, anell
    return a.tobytes(), dt


OFF = {'x': 0, 'y': 4, 'z': 8, 'intensity': 16}


# ------------------------------------------------------------ física bàsica

def test_koschmieder_visibility():
    assert visibility_m(1.0) == pytest.approx(3.912)
    assert visibility_m(0.3) == pytest.approx(13.04, abs=0.01)
    assert visibility_m(0.0) == math.inf


def test_extinction_centre_edge_and_outside():
    z = _zona(x=1.0, rx=2.0, ry=1.0, rz=1.0, beta0=0.8)
    assert extinction(np.array([1.0, 0, 0]), z) == pytest.approx(0.8)
    assert extinction(np.array([3.0, 0, 0]), z) == pytest.approx(0.0)       # vora en x (rx 2)
    assert extinction(np.array([1.0, 1.5, 0]), z) == pytest.approx(0.0)     # fora en y
    assert extinction(np.array([2.0, 0, 0]), z) == pytest.approx(0.8 * 0.75)


def test_extinction_respects_yaw():
    z = _zona(rx=3.0, ry=0.5, yaw=math.radians(90))     # eix llarg girat cap a +y
    assert extinction(np.array([0, 2.0, 0]), z) > 0
    assert extinction(np.array([2.0, 0, 0]), z) == 0


def test_ray_sphere_interval_exact():
    z = _zona(x=5.0)
    t_in, t_out = ray_ellipsoid(np.zeros(3), np.array([[1.0, 0, 0], [0, 1.0, 0]]), z)
    assert t_in[0] == pytest.approx(4.0) and t_out[0] == pytest.approx(6.0)
    assert np.isnan(t_in[1]) and np.isnan(t_out[1])


def test_ray_from_inside_has_negative_entry():
    t_in, t_out = ray_ellipsoid(np.zeros(3), np.array([[0, 0, 1.0]]), _zona(rz=2.0))
    assert t_in[0] == pytest.approx(-2.0) and t_out[0] == pytest.approx(2.0)


def test_optical_depth_gauss_legendre_exact_for_gamma_1_and_2():
    # Diàmetre d'una esfera unitat: ∫(1 − t²) dt de −1 a 1 = 4/3; amb gamma 2: 16/15
    d = np.array([[1.0, 0, 0]])
    o = np.array([-5.0, 0, 0])
    for g, esperat in [(1.0, 4.0 / 3.0), (2.0, 16.0 / 15.0)]:
        tau = optical_depth(o, d, np.array([4.0]), np.array([6.0]), _zona(gamma=g))
        assert tau[0] == pytest.approx(esperat, rel=1e-9)


def test_optical_depth_zero_for_empty_or_nan_interval():
    d = np.array([[1.0, 0, 0]] * 2)
    tau = optical_depth(np.zeros(3), d, np.array([3.0, np.nan]), np.array([2.0, np.nan]), _zona())
    assert tau.tolist() == [0.0, 0.0]


# ------------------------------------------------------------ graella i direccions (D5)

def test_grid_directions_match_gazebo_layout():
    d = grid_directions(16, 360)
    assert d.shape == (5760, 3)
    assert np.allclose(np.linalg.norm(d, axis=1), 1.0)
    el = np.degrees(np.arcsin(d[:, 2])).reshape(16, 360)
    az = np.degrees(np.arctan2(d[:, 1], d[:, 0])).reshape(16, 360)
    assert el[0, 0] == pytest.approx(-15.0, abs=0.01) and el[15, 0] == pytest.approx(15.0, abs=0.01)
    assert az[0, 0] == pytest.approx(-180.0, abs=0.01) and az[0, 180] == pytest.approx(0.0, abs=0.01)
    assert az[0, 1] - az[0, 0] == pytest.approx(1.0, abs=0.01)


def test_ranges_and_directions_uses_grid_only_for_inf():
    xyz = np.array([[3.0, 4.0, 0.0], [np.inf, -np.inf, np.inf], [np.nan, 0, 0]])
    grid = np.array([[0, 0, 1.0], [0, 1.0, 0], [-1.0, 0, 0]])
    r, d = ranges_and_directions(xyz, grid)
    assert r[0] == pytest.approx(5.0) and np.allclose(d[0], [0.6, 0.8, 0])
    assert np.isinf(r[1]) and np.allclose(d[1], [0, 1, 0])
    assert np.isinf(r[2]) and np.allclose(d[2], [-1, 0, 0])


# ------------------------------------------------------------ degradació

def _rajos(n, dist=10.0):
    d = np.tile([1.0, 0, 0], (n, 1))
    return np.full(n, dist), d


def test_no_smoke_keeps_points_and_synthesizes_intensity_D1():
    r, d = _rajos(1000)
    rng = np.random.default_rng(0)
    r2, inten, codi, tau = degrade_scan(r, d, I3, np.zeros(3), [], DEFAULT_PARAMS, rng)
    assert np.array_equal(r2, r) and (codi == NET).all() and (tau == 0).all()
    assert inten.min() >= 180.0 and inten.max() <= 220.0          # D1: mai intensitat 0
    assert inten.mean() == pytest.approx(200.0, abs=2.0)


def test_ray_missing_the_smoke_is_untouched():
    r, d = _rajos(200)
    zona = _zona(y=5.0, beta0=5.0)
    r2, _, codi, _ = degrade_scan(r, d, I3, np.zeros(3), [zona], DEFAULT_PARAMS,
                                  np.random.default_rng(1))
    assert (codi == NET).all() and np.array_equal(r2, r)


def test_obstacle_in_front_of_smoke_is_not_affected():
    # El fum és DARRERE de l'obstacle (a 6 m), l'impacte a 3 m: el raig no hi arriba
    r, d = _rajos(200, dist=3.0)
    r2, _, codi, tau = degrade_scan(r, d, I3, np.zeros(3), [_zona(x=6.0, beta0=5.0)],
                                    DEFAULT_PARAMS, np.random.default_rng(2))
    assert (tau == 0).all() and (codi == NET).all()


def test_dense_smoke_blinds_and_backscatters():
    # Cortina de 2 m amb beta0 1,2: tau = 1,6 -> T = 0,04 < t_min: cap retorn real
    n = 4000
    r, d = _rajos(n)
    zona = _zona(x=5.0, beta0=1.2)
    r2, inten, codi, tau = degrade_scan(r, d, I3, np.zeros(3), [zona], DEFAULT_PARAMS,
                                        np.random.default_rng(3))
    assert tau[0] == pytest.approx(1.2 * 4.0 / 3.0)
    assert (codi == ATENUAT).sum() == 0
    frac_bs = (codi == RETRO).mean()
    esperat = DEFAULT_PARAMS['p_bs_max'] * (1 - math.exp(-2 * tau[0]))
    assert frac_bs == pytest.approx(esperat, abs=0.03)
    bs = codi == RETRO
    assert r2[bs].min() >= 4.0 - 1e-9 and r2[bs].max() <= 6.0 + 1e-9    # dins el fum
    assert inten[bs].min() >= 8.0 and inten[bs].max() <= 28.0           # intensitat baixa
    assert np.isinf(r2[codi == PERDUT]).all()


def test_thin_smoke_attenuates_intensity_beer_lambert():
    n = 4000
    r, d = _rajos(n, dist=8.0)
    zona = _zona(x=4.0, beta0=0.15)            # tau = 0,2 -> T = 0,67
    _, inten, codi, tau = degrade_scan(r, d, I3, np.zeros(3), [zona], DEFAULT_PARAMS,
                                       np.random.default_rng(4))
    T = math.exp(-2 * tau[0])
    at = codi == ATENUAT
    assert at.mean() > 0.4
    assert inten[at].mean() == pytest.approx(200.0 * T, rel=0.03)


def test_inf_rays_through_smoke_produce_backscatter_D5():
    # Rajos al cel (inf) que travessen una cortina: retrodispersió, MAI retorn real ni NaN
    n = 3000
    r = np.full(n, np.inf)
    d = np.tile([1.0, 0, 0], (n, 1))
    r2, _, codi, tau = degrade_scan(r, d, I3, np.zeros(3), [_zona(x=5.0, beta0=1.0)],
                                    DEFAULT_PARAMS, np.random.default_rng(5))
    assert (tau > 0).all()
    assert (codi == RETRO).mean() > 0.3
    assert (codi == ATENUAT).sum() == 0 and (codi == NET).sum() == 0
    assert not np.isnan(r2).any()
    assert np.isfinite(r2[codi == RETRO]).all()


def test_inf_ray_beyond_max_range_smoke_is_ignored():
    r = np.full(10, np.inf)
    d = np.tile([1.0, 0, 0], (10, 1))
    _, _, codi, tau = degrade_scan(r, d, I3, np.zeros(3), [_zona(x=40.0, rx=5.0, beta0=2.0)],
                                   DEFAULT_PARAMS, np.random.default_rng(6))
    assert (tau == 0).all() and (codi == NET).all()


def test_sensor_inside_smoke_backscatter_respects_min_range():
    n = 3000
    r, d = _rajos(n, dist=12.0)
    r2, _, codi, _ = degrade_scan(r, d, I3, np.zeros(3), [_zona(rx=8.0, ry=8.0, rz=8.0)],
                                  DEFAULT_PARAMS, np.random.default_rng(7))
    bs = codi == RETRO
    assert bs.mean() > 0.35
    assert r2[bs].min() >= DEFAULT_PARAMS['min_range'] - 1e-9


def test_pose_rotation_and_origin_are_used():
    # Fum a +y del món; dron girat 90° (el seu +x apunta a +y): el raig endavant el travessa
    r, d = _rajos(500)
    Rz90 = np.array([[0, -1.0, 0], [1.0, 0, 0], [0, 0, 1.0]])
    zona = _zona(y=5.0, beta0=1.0)
    _, _, codi_gir, _ = degrade_scan(r, d, Rz90, np.zeros(3), [zona], DEFAULT_PARAMS,
                                     np.random.default_rng(8))
    _, _, codi_recte, _ = degrade_scan(r, d, I3, np.zeros(3), [zona], DEFAULT_PARAMS,
                                       np.random.default_rng(8))
    _, _, codi_lluny, _ = degrade_scan(r, d, Rz90, np.array([20.0, 0, 0]), [zona],
                                       DEFAULT_PARAMS, np.random.default_rng(8))
    assert (codi_gir != NET).all() and (codi_recte == NET).all() and (codi_lluny == NET).all()


def test_deterministic_with_same_seed():
    r, d = _rajos(500)
    a = degrade_scan(r, d, I3, np.zeros(3), [_zona(x=5.0)], DEFAULT_PARAMS,
                     np.random.default_rng(42))
    b = degrade_scan(r, d, I3, np.zeros(3), [_zona(x=5.0)], DEFAULT_PARAMS,
                     np.random.default_rng(42))
    assert np.array_equal(a[0], b[0]) and np.array_equal(a[2], b[2])


# ------------------------------------------------------------ núvol empaquetat (bytes)

def test_cloud_bytes_keep_size_ring_and_untouched_points():
    xyz = np.array([[10.0, 0, 0], [0, 10.0, 0], [np.inf, np.inf, np.inf]])
    data, dt = _empaqueta(xyz, intensitat=0.0, anell=[3, 7, 15])
    grid = np.array([[1.0, 0, 0], [0, 1.0, 0], [0, 0, 1.0]])
    out, codi = degrade_cloud_bytes(data, 32, OFF, grid, I3, np.zeros(3), [], DEFAULT_PARAMS,
                                    np.random.default_rng(0))
    assert len(out) == len(data)
    a = np.frombuffer(out, dtype=dt)
    assert a['ring'].tolist() == [3, 7, 15]
    assert np.allclose(a['x'][:2], [10.0, 0]) and np.isinf(a['x'][2])
    assert (a['intensity'][:2] >= 180).all()              # D1 també al núvol de bytes


def test_cloud_bytes_backscatter_point_lies_on_the_ray():
    n = 400
    xyz = np.tile([[6.0, 8.0, 0.0]], (n, 1))              # direcció (0,6; 0,8; 0), 10 m
    data, dt = _empaqueta(xyz)
    zona = _zona(x=3.0, y=4.0, beta0=1.5)                 # fum a 5 m sobre el raig
    out, codi = degrade_cloud_bytes(data, 32, OFF, None, I3, np.zeros(3), [zona],
                                    DEFAULT_PARAMS, np.random.default_rng(9))
    a = np.frombuffer(out, dtype=dt)
    bs = codi == RETRO
    assert bs.sum() > 50
    p = np.stack([a['x'][bs], a['y'][bs], a['z'][bs]], axis=1)
    rr = np.linalg.norm(p, axis=1)
    assert np.allclose(p / rr[:, None], [0.6, 0.8, 0.0], atol=1e-5)
    assert rr.min() >= 4.0 - 1e-4 and rr.max() <= 6.0 + 1e-4
    perd = codi == PERDUT
    assert np.isinf(a['x'][perd]).all() and not np.isnan(a['x']).any()


def test_cloud_bytes_rejects_bad_size():
    with pytest.raises(ValueError):
        degrade_cloud_bytes(b'\x00' * 33, 32, OFF, None, I3, np.zeros(3), [], DEFAULT_PARAMS,
                            np.random.default_rng(0))


def test_full_scan_latency_under_budget():
    # Escaneig sencer 16 × 360 amb el fum de l'escenari sectorial (criteri < 2,5 ms/frame;
    # aquí amb marge per a màquines lentes de test: < 10 ms de mediana)
    zones, params = load_smoke_config(CONFIG, 'sector_hesco')
    grid = grid_directions(16, 360)
    r = np.where(grid[:, 2] > 0.0, np.inf, 12.0)
    xyz = grid * r[:, None]
    data, _ = _empaqueta(np.where(np.isfinite(xyz), xyz, np.inf))
    rng = np.random.default_rng(0)
    ts = []
    for _ in range(15):
        t0 = time.perf_counter()
        degrade_cloud_bytes(data, 32, OFF, grid, I3, np.array([0, 0, 2.33]), zones, params, rng)
        ts.append(time.perf_counter() - t0)
    assert np.median(ts) < 0.010


# ------------------------------------------------------------ configuració i marcadors

def test_config_scenarios_load_and_sector_covers_60_to_120_deg():
    zones, params = load_smoke_config(CONFIG, 'sector_hesco')
    assert len(zones) == 1 and params['i0_min'] == 180.0 and params['max_range'] == 30.0
    assert load_smoke_config(CONFIG, 'cap')[0] == []
    # Sector tapat vist des de l'origen a 2,33 m (calculat amb les direccions de la graella)
    grid = grid_directions(16, 360)
    t_in, _ = ray_ellipsoid(np.array([0, 0, 2.33]), grid, zones[0])
    cols = np.unique(np.flatnonzero(np.isfinite(t_in) & (t_in > 0)) % 360)
    assert 60 <= len(cols) <= 120
    with pytest.raises(ValueError):
        load_smoke_config(CONFIG, 'no_existeix')


def test_make_zone_validates():
    with pytest.raises(ValueError):
        make_zone({'x': 0, 'y': 0, 'z': 0, 'rx': 0, 'ry': 1, 'rz': 1, 'beta0': 1})
    with pytest.raises(ValueError):
        make_zone({'x': 0, 'y': 0, 'z': 0, 'rx': 1, 'ry': 1, 'rz': 1, 'beta0': 1, 'gamma': 9})


def test_markers_capped_at_25_spheres_D8():
    zones, _ = load_smoke_config(CONFIG, 'sector_hesco')
    esf = smoke_marker_spheres(zones)
    assert 20 <= len(esf) <= 25
    tres = smoke_marker_spheres(zones * 3)
    assert len(tres) <= 25
    for e in esf[3:]:          # volutes dins l'el·lipsoide i amb alpha coherent
        assert extinction(e['center'], zones[0]) > 0
        assert 0.05 <= e['alpha'] <= 0.30
    assert smoke_marker_spheres([]) == []


def test_closed_form_tau_equals_gauss_legendre_on_oblique_rays():
    # Forma tancada (gamma 1 i 2) == Gauss-Legendre 5 punts sobre rajos obliqus qualssevol
    from drone_slam_nav.smoke_core import _interval, _ray_quadratic, _tau
    rng = np.random.default_rng(3)
    d = rng.normal(size=(400, 3))
    d /= np.linalg.norm(d, axis=1)[:, None]
    o = np.array([0.3, -0.4, 1.1])
    for g in (1.0, 2.0):
        z = _zona(x=2.0, y=1.0, z=1.5, rx=1.5, ry=3.0, rz=1.2, yaw=0.6, gamma=g)
        A, B, C = _ray_quadratic(o, d, z)
        t_in, t_out = _interval(A, B, C)
        a = np.maximum(t_in, 0.0)
        b = np.minimum(t_out, rng.uniform(0.5, 8.0, len(d)))
        assert (b > a).sum() > 40
        tf = _tau(A, B, C, a, b, z)
        tg = _tau(A, B, C, a, b, z, force_gl=True)
        assert np.allclose(tf, tg, rtol=1e-10, atol=1e-12)


def test_optical_depth_clips_interval_to_the_ellipsoid():
    # Demanar més tram del que hi ha fum no afegeix res (fora de l'el·lipsoide beta = 0)
    d = np.array([[1.0, 0, 0]])
    o = np.array([-5.0, 0, 0])
    tau = optical_depth(o, d, np.array([-10.0]), np.array([50.0]), _zona(gamma=1.0))
    assert tau[0] == pytest.approx(4.0 / 3.0, rel=1e-9)
