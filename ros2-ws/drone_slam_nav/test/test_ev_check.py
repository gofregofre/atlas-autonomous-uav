"""Tests del jutge de la visió externa (ev_check.py)."""
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))

from drone_slam_nav.ev_check import (angle_diff, effective_variance, fit_rotation_2d,  # noqa: E402,E501
                                     innovation_test_ratio, interp_at, nearest_index,
                                     percentile)


def test_angle_diff_wraps():
    assert angle_diff(math.radians(179), math.radians(-179)) == pytest.approx(math.radians(-2))
    assert angle_diff(math.radians(-179), math.radians(179)) == pytest.approx(math.radians(2))
    assert angle_diff(0.3, 0.1) == pytest.approx(0.2)


def test_interp_midpoint_and_edges():
    t = [0, 10_000, 20_000]                       # µs, 100 Hz
    v = [[0.0, 0.0], [1.0, -2.0], [3.0, -2.0]]
    assert interp_at(t, v, 5_000) == pytest.approx([0.5, -1.0])
    assert interp_at(t, v, 15_000) == pytest.approx([2.0, -2.0])
    assert interp_at(t, v, 0) == pytest.approx([0.0, 0.0])
    assert interp_at(t, v, 20_000) == pytest.approx([3.0, -2.0])


def test_interp_no_extrapolation():
    assert interp_at([0, 10], [[0.0], [1.0]], -1) is None
    assert interp_at([0, 10], [[0.0], [1.0]], 11) is None
    assert interp_at([], [], 0) is None


def test_nearest_index():
    t = [0, 10, 20, 30]
    assert nearest_index(t, -5) == 0
    assert nearest_index(t, 4) == 0
    assert nearest_index(t, 6) == 1
    assert nearest_index(t, 26) == 3
    assert nearest_index(t, 99) == 3


def test_test_ratio_gate():
    # σ_mesura 0,1 m, σ_estat 0,1 m -> S = 0,02 m²; porta 5σ -> límit |ν| = 5·√0,02 = 0,707 m
    lim = 5.0 * math.sqrt(0.02)
    assert innovation_test_ratio(lim, 0.01, 0.01, 5.0) == pytest.approx(1.0)
    assert innovation_test_ratio(0.2, 0.01, 0.01, 5.0) == pytest.approx(0.04 / 0.5)
    assert innovation_test_ratio(-1.0, 0.01, 0.01, 5.0) > 1.0


def test_effective_variance_like_ekf2():
    assert effective_variance(0.0025, 0.1) == pytest.approx(0.01)   # el paràmetre fa de mínim
    assert effective_variance(0.04, 0.1) == pytest.approx(0.04)     # missatge més gran
    assert effective_variance(float('nan'), 0.1) == pytest.approx(0.01)
    assert effective_variance(None, 0.05) == pytest.approx(0.0025)
    assert effective_variance(0.0, 0.0) == pytest.approx(1e-4)      # sòl de 0,01 m


def test_percentile():
    v = list(range(1, 101))
    assert percentile(v, 50) == 50
    assert percentile(v, 95) == 95
    assert percentile(v, 100) == 100
    assert percentile([7.0], 95) == 7.0
    assert percentile([], 50) is None


def test_fit_rotation_2d_recovers_angle():
    import random
    rnd = random.Random(1)
    ang = math.radians(-22.0)
    c, s = math.cos(ang), math.sin(ang)
    a = [(4.0 * k / 40, 0.0) for k in range(41)] + [(4.0, 4.0 * k / 40) for k in range(41)]
    b = [(10 + c * x - s * y + rnd.gauss(0, 0.03), -3 + s * x + c * y + rnd.gauss(0, 0.03))
         for x, y in a]
    res = fit_rotation_2d(a, b)
    assert math.degrees(res[0]) == pytest.approx(-22.0, abs=0.5)
    assert res[1] > 0.5            # sense girar (centrats): ~0,7 m
    assert res[2] < 0.06           # girant, només queda el soroll


def test_fit_rotation_2d_not_observable():
    assert fit_rotation_2d([(0, 0), (0.1, 0)], [(0, 0), (0.1, 0)]) is None
    assert fit_rotation_2d([(0, 0), (0.2, 0), (0.3, 0.1)], [(0, 0), (0.2, 0), (0.3, 0.1)]) is None
