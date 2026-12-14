"""Tests de doppler_ego (Fita 5d, Fase 37): ego-velocitat RANSAC-LSQ amb el Doppler del radar."""
import math
import time

import numpy as np
import pytest

from drone_slam_nav.doppler_ego import (DEFAULT_EGO, directions_from_points, ego_velocity,
                                        moving_mask)
from drone_slam_nav.mmwave_core import (DEFAULT_RADAR, RADAR_ORIGIN, radial_velocity,
                                        simulate_radar, sph_to_cart)
from drone_slam_nav.smoke_core import grid_directions

D = math.radians


def _dirs(n, rng, az_max=60.0, el_max=15.0):
    """n direccions unitàries dins del FOV del radar (±60° × ±15°)."""
    return sph_to_cart(1.0, rng.uniform(-D(az_max), D(az_max), n),
                       rng.uniform(-D(el_max), D(el_max), n))


def _doppler(dirs, v, rng, sigma=0.05):
    return radial_velocity(dirs, v) + rng.normal(0.0, sigma, len(dirs))


def _err_xy(est, v):
    return float(np.hypot(*(est.v[:2] - np.asarray(v)[:2])))


# ------------------------------------------------------------ geometria (D3)

def test_directions_use_radar_origin_D3():
    d, r = directions_from_points(np.array([[5.0, 0.0, 0.33], [0.0, 3.0, 0.33]]))
    assert d == pytest.approx(np.array([[1.0, 0, 0], [0, 1.0, 0]]))
    assert r == pytest.approx([5.0, 3.0])
    assert RADAR_ORIGIN[2] == pytest.approx(0.33)


# ------------------------------------------------------------ precisió

def test_exact_recovery_without_noise():
    rng = np.random.default_rng(0)
    d = _dirs(40, rng)
    v = np.array([0.7, -0.3, 0.2])
    est = ego_velocity(d, radial_velocity(d, v), DEFAULT_EGO, rng)
    assert est.ok and est.reason == 'ok'
    assert est.v == pytest.approx(v, abs=1e-9)
    assert est.n_inliers == 40


def test_noisy_estimate_within_budget():
    rng = np.random.default_rng(1)
    errs = []
    for _ in range(100):
        d = _dirs(50, rng)
        v = rng.uniform(-1.5, 1.5, 3) * [1, 1, 0.3]
        est = ego_velocity(d, _doppler(d, v, rng), DEFAULT_EGO, rng)
        assert est.ok
        errs.append(_err_xy(est, v))
    assert np.sqrt(np.mean(np.square(errs))) < 0.03      # criteri del prompt: <= 0,08 m/s


def test_hover_gives_near_zero():
    rng = np.random.default_rng(2)
    d = _dirs(50, rng)
    est = ego_velocity(d, _doppler(d, np.zeros(3), rng), DEFAULT_EGO, rng)
    assert est.ok and np.hypot(*est.v[:2]) < 0.03


def test_climbing_does_not_spoil_horizontal():
    rng = np.random.default_rng(3)
    v = np.array([0.6, 0.2, 0.5])                        # pujant 0,5 m/s
    errs = []
    for _ in range(50):
        d = _dirs(50, rng)
        est = ego_velocity(d, _doppler(d, v, rng), DEFAULT_EGO, rng)
        assert est.ok
        errs.append(_err_xy(est, v))
    assert max(errs) < 0.06


def test_covariance_is_consistent_with_empirical_error():
    rng = np.random.default_rng(4)
    v = np.array([0.8, -0.4, 0.0])
    d = _dirs(40, rng)
    ex, sx = [], []
    for _ in range(300):
        est = ego_velocity(d, _doppler(d, v, rng), DEFAULT_EGO, rng)
        ex.append(est.v[0] - v[0])
        sx.append(math.sqrt(est.cov[0, 0]))
    assert 0.5 < np.std(ex) / np.mean(sx) < 2.0


# ------------------------------------------------------------ rebuig de blancs mòbils i clutter

SIGMA_V = DEFAULT_RADAR['sigma_v']                       # 0,05 m/s: el soroll real del radar


@pytest.mark.parametrize('v_blanc', [0.40, 0.5, 1.0, -2.0])
def test_moving_target_clearly_above_threshold_is_rejected(v_blanc):
    """Rebuig NET (els 5 ecos fora en 1 escombrada) a partir de ~0,40 m/s, amb el soroll real.

    Taxa mesurada (Monte Carlo, 2.000 escombrades, sigma 0,05): 100 % dels ecos a >= 0,40 m/s.
    """
    rng = np.random.default_rng(5)
    v = np.array([0.8, 0.1, 0.0])
    d = _dirs(40, rng)
    vr = _doppler(d, v, rng, sigma=SIGMA_V)
    blanc = np.arange(5)                                 # 5 ecos d'un mateix objecte (persona)
    vr[blanc] += v_blanc
    est = ego_velocity(d, vr, DEFAULT_EGO, rng)
    assert est.ok
    assert not est.inliers[blanc].any()
    assert moving_mask(d, vr, est.v, DEFAULT_EGO)[blanc].all()
    assert _err_xy(est, v) < 0.06


def _taxa_rebuig(v_blanc, n, rng):
    """(fracció d'ecos del blanc rebutjats, err_xy p99) en n escombrades amb sigma real."""
    rebutjats, errs = 0, []
    for _ in range(n):
        v = np.array([0.8, 0.1, 0.0])
        d = _dirs(40, rng)
        vr = _doppler(d, v, rng, sigma=SIGMA_V)
        vr[:5] += v_blanc
        est = ego_velocity(d, vr, DEFAULT_EGO, rng)
        assert est.ok
        rebutjats += int(moving_mask(d, vr, est.v, DEFAULT_EGO)[:5].sum())
        errs.append(_err_xy(est, v))
    return rebutjats / (5 * n), float(np.percentile(errs, 99))


@pytest.mark.parametrize('v_blanc, taxa_min', [(0.26, 0.90), (0.30, 0.97)])
def test_moving_target_near_threshold_rejection_rate(v_blanc, taxa_min):
    """Límit honest: prop del llindar (0,15 m/s = 3 sigma) el rebuig NO és total.

    Mesurat (Monte Carlo, 2.000 escombrades, sigma 0,05): 0,26 m/s -> 96,4 % dels ecos
    (84,3 % d'escombrades amb els 5 fora); 0,30 m/s -> 99,5 % (97,8 %). El test exigeix un
    marge per sota d'aquestes taxes (300 escombrades) i que la velocitat del dron no es mogui.
    """
    taxa, err_p99 = _taxa_rebuig(v_blanc, 300, np.random.default_rng(50))
    assert taxa >= taxa_min
    assert err_p99 < 0.07


def test_slow_target_below_threshold_is_accepted_limit():
    """Límit honest: un objecte a 0,05 m/s no es distingeix d'un d'estàtic (soroll 0,05 m/s)."""
    rng = np.random.default_rng(6)
    d = _dirs(40, rng)
    vr = _doppler(d, np.array([0.5, 0.0, 0.0]), rng, sigma=0.02)
    vr[:4] += 0.05
    est = ego_velocity(d, vr, DEFAULT_EGO, rng)
    assert est.ok and est.inliers[:4].all()


def test_clutter_30_percent_is_rejected():
    rng = np.random.default_rng(7)
    v = np.array([-0.5, 0.9, 0.1])
    d = _dirs(60, rng)
    vr = _doppler(d, v, rng)
    falsos = rng.choice(60, 18, replace=False)
    vr[falsos] = rng.uniform(-3, 3, 18)
    est = ego_velocity(d, vr, DEFAULT_EGO, rng)
    assert est.ok and _err_xy(est, v) < 0.05
    lluny = np.abs(vr[falsos] - radial_velocity(d[falsos], v)) > 0.3
    assert not est.inliers[falsos[lluny]].any()


# ------------------------------------------------------------ quan NO es pot (no inventar)

def test_too_few_detections():
    rng = np.random.default_rng(8)
    d = _dirs(4, rng)
    est = ego_velocity(d, radial_velocity(d, np.ones(3)), DEFAULT_EGO, rng)
    assert not est.ok and 'poques' in est.reason and np.isnan(est.v).all()


def test_majority_incoherent_is_not_ok():
    rng = np.random.default_rng(9)
    d = _dirs(30, rng)
    vr = _doppler(d, np.array([0.5, 0, 0]), rng)
    vr[:20] = rng.uniform(-3, 3, 20)
    est = ego_velocity(d, vr, DEFAULT_EGO, rng)
    assert not est.ok


def test_single_wall_direction_poor_geometry_is_not_ok():
    """Totes les deteccions d'un con de ±2° (una sola paret de cara): v lateral inobservable."""
    rng = np.random.default_rng(10)
    d = _dirs(30, rng, az_max=2.0, el_max=2.0)
    est = ego_velocity(d, _doppler(d, np.array([0.5, 0.3, 0]), rng), DEFAULT_EGO, rng)
    assert not est.ok


def test_nan_doppler_is_ignored():
    rng = np.random.default_rng(11)
    d = _dirs(40, rng)
    v = np.array([0.3, -0.6, 0.0])
    vr = _doppler(d, v, rng)
    vr[:10] = np.nan
    est = ego_velocity(d, vr, DEFAULT_EGO, rng)
    assert est.ok and not est.inliers[:10].any() and _err_xy(est, v) < 0.05


# ------------------------------------------------------------ cadena sencera i cost

def _sala(origen_z=2.33):
    g = grid_directions(16, 360)
    t = np.full(len(g), np.inf)
    with np.errstate(divide='ignore', invalid='ignore'):
        for tt in (np.where(g[:, 0] > 0, 8.0 / g[:, 0], np.inf),
                   np.where(g[:, 1] > 0, 6.0 / g[:, 1], np.inf),
                   np.where(g[:, 1] < 0, -6.0 / g[:, 1], np.inf),
                   np.where(g[:, 2] < 0, -origen_z / g[:, 2], np.inf)):
            t = np.minimum(t, tt)
    return g * t[:, None]


def test_end_to_end_simulated_radar_rms_below_008():
    """Radar emulat (soroll d'angle, P_D, clutter) + RANSAC-LSQ: RMS v_xy <= 0,08 m/s."""
    rng = np.random.default_rng(12)
    escena = _sala()
    errs, n_ok = [], 0
    for _ in range(100):
        v = np.array([rng.uniform(-1.0, 1.0), rng.uniform(-1.0, 1.0), rng.uniform(-0.3, 0.3)])
        det = simulate_radar(escena, v, DEFAULT_RADAR, rng)
        d, _ = directions_from_points(det['xyz'])
        est = ego_velocity(d, det['doppler'], DEFAULT_EGO, rng)
        if est.ok:
            n_ok += 1
            errs.append(_err_xy(est, v))
    assert n_ok >= 98
    assert np.sqrt(np.mean(np.square(errs))) <= 0.08


@pytest.mark.parametrize('v_blanc, taxa_min', [(0.30, 0.95), (0.50, 1.0)])
def test_end_to_end_moving_target_rejection_rate(v_blanc, taxa_min):
    """Radar emulat sencer (soroll d'angle, P_D, clutter, sigma_v 0,05) amb 5 ecos reals d'un blanc.

    Mesurat (Monte Carlo, 2.000 escombrades): 0,30 m/s -> 99,1 % dels ecos rebutjats (95,7 %
    d'escombrades amb els 5 fora); 0,50 m/s -> 100 %.
    """
    rng = np.random.default_rng(14)
    escena = _sala()
    rebutjats = total = 0
    for _ in range(200):
        v = np.array([rng.uniform(-1.0, 1.0), rng.uniform(-1.0, 1.0), rng.uniform(-0.3, 0.3)])
        det = simulate_radar(escena, v, DEFAULT_RADAR, rng)
        reals = np.flatnonzero(~det['clutter'])
        blanc = rng.choice(reals, 5, replace=False)
        dop = det['doppler'].copy()
        dop[blanc] += v_blanc
        d, _ = directions_from_points(det['xyz'])
        est = ego_velocity(d, dop, DEFAULT_EGO, rng)
        if not est.ok:
            continue
        rebutjats += int(moving_mask(d, dop, est.v, DEFAULT_EGO)[blanc].sum())
        total += 5
    assert total >= 5 * 195
    assert rebutjats / total >= taxa_min


def test_latency_ransac_lsq():
    rng = np.random.default_rng(13)
    d = _dirs(75, rng)
    vr = _doppler(d, np.array([1.0, 0.2, 0.0]), rng)
    ego_velocity(d, vr, DEFAULT_EGO, rng)
    ts = []
    for _ in range(50):
        t0 = time.perf_counter()
        ego_velocity(d, vr, DEFAULT_EGO, rng)
        ts.append(time.perf_counter() - t0)
    assert np.median(ts) < 0.003


def test_deterministic_with_seed():
    d = _dirs(40, np.random.default_rng(14))
    vr = _doppler(d, np.array([0.4, 0.4, 0.0]), np.random.default_rng(15))
    a = ego_velocity(d, vr, DEFAULT_EGO, np.random.default_rng(16))
    b = ego_velocity(d, vr, DEFAULT_EGO, np.random.default_rng(16))
    assert np.array_equal(a.v, b.v) and np.array_equal(a.inliers, b.inliers)
    assert DEFAULT_RADAR['sigma_v'] == 0.05
