"""Tests ràpids de la lògica pura: EKF, GridMap2D i A*.

Executar:  python3 test/test_core.py   (o bé  python3 -m pytest test/)
"""
import os
import signal
import sys
import time

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))

from drone_slam_nav.ekf import (EKF, angle_wrap, measurement_jacobian, measurement_model,  # noqa: E402
                                motion_jacobians, motion_model)
from drone_slam_nav.grid_map import (GridMap2D, grid_origin_xy, occupancy_values,  # noqa: E402
                                    prob_to_logodds)
from drone_slam_nav.planner import a_star  # noqa: E402

ALPHAS = (0.05, 0.06, 0.02, 0.01)
Q = np.diag([0.05**2, np.deg2rad(1.0)**2])
LANDMARKS = [(2.0, 2.0), (-2.0, 2.0), (2.0, -2.0), (-2.0, -2.0), (0.0, 3.0)]


class Timeout:
    """Fa fallar el test si el bloc triga més de `segons` (detecta bucles infinits)."""

    def __init__(self, segons):
        self.segons = segons

    def _handler(self, *_):
        raise TimeoutError(f'Ha trigat més de {self.segons} s: possible bucle infinit')

    def __enter__(self):
        signal.signal(signal.SIGALRM, self._handler)
        signal.alarm(self.segons)

    def __exit__(self, *_):
        signal.alarm(0)


def numerical_jacobian(f, mu, eps=1e-6):
    f0 = f(mu)
    J = np.zeros((f0.shape[0], 3))
    for i in range(3):
        d = np.zeros((3, 1))
        d[i, 0] = eps
        diff = f(mu + d) - f0
        diff[-1, 0] = angle_wrap(diff[-1, 0])
        J[:, i] = diff[:, 0] / eps
    return J


def sample_true_motion(pose, trans, rot1, rot2, rng):
    """Moviment REAL amb soroll (model d'odometria de Thrun)."""
    a1, a2, a3, a4 = ALPHAS
    r1 = rot1 + rng.normal(0.0, np.sqrt(a1 * rot1**2 + a2 * trans**2))
    t = trans + rng.normal(0.0, np.sqrt(a3 * trans**2 + a4 * (rot1**2 + rot2**2)))
    r2 = rot2 + rng.normal(0.0, np.sqrt(a1 * rot2**2 + a2 * trans**2))
    return motion_model(pose, t, r1, r2)


# ---------------------------------------------------------------- EKF

def test_jacobians_match_numerical():
    mu = np.array([[0.3], [-0.7], [1.2]])
    trans, rot1, rot2 = 0.4, 0.3, -0.2

    G, V, M = motion_jacobians(mu, trans, rot1, rot2, ALPHAS)
    G_num = numerical_jacobian(lambda m: motion_model(m, trans, rot1, rot2), mu)
    assert np.allclose(G, G_num, atol=1e-5)

    def g_u(u):
        return motion_model(mu, u[1, 0], u[0, 0], u[2, 0])
    V_num = numerical_jacobian(g_u, np.array([[rot1], [trans], [rot2]]))
    assert np.allclose(V, V_num, atol=1e-5)

    a1, a2, a3, a4 = ALPHAS
    assert np.isclose(M[0, 0], a1 * rot1**2 + a2 * trans**2)
    assert np.isclose(M[2, 2], a1 * rot2**2 + a2 * trans**2)

    for lm in LANDMARKS:
        H = measurement_jacobian(mu, lm)
        H_num = numerical_jacobian(lambda m: measurement_model(m, lm), mu)
        assert np.allclose(H, H_num, atol=1e-5)


def test_ekf_converges():
    rng = np.random.default_rng(42)
    pose_real = np.array([[0.5], [-0.4], [0.2]])
    ekf = EKF(mu0=[0.0, 0.0, 0.0], sigma0=np.identity(3) * 500, alphas=ALPHAS, Q=Q)
    traca_inicial = np.trace(ekf.sigma)

    errors = []
    for _ in range(80):
        trans, rot1, rot2 = 0.1, 0.08, 0.0
        pose_real = sample_true_motion(pose_real, trans, rot1, rot2, rng)
        z = [measurement_model(pose_real, lm) + rng.multivariate_normal([0, 0], Q).reshape(2, 1)
             for lm in LANDMARKS]
        ekf.predict(trans, rot1, rot2)
        ekf.correct(z, LANDMARKS)
        errors.append(np.hypot(*(ekf.mu[0:2, 0] - pose_real[0:2, 0])))

    err_theta = abs(angle_wrap(ekf.mu[2, 0] - pose_real[2, 0]))
    print(f'  EKF: error XY final={errors[-1]:.3f} m, mitjana últims 20={np.mean(errors[-20:]):.3f} m, '
          f'error theta={np.rad2deg(err_theta):.2f} deg, traça sigma {traca_inicial:.0f} -> {np.trace(ekf.sigma):.5f}')
    assert np.mean(errors[-20:]) < 0.10
    assert err_theta < np.deg2rad(3.0)
    assert np.trace(ekf.sigma) < 0.01 * traca_inicial


# ---------------------------------------------------------------- GridMap2D

def test_grid_update_marks_free_and_occupied():
    grid = GridMap2D()
    grid.update(0.0, 0.0, 0.0, [np.array([[1.0], [0.0]])])
    p = grid.probabilities()
    cx_obs, cy_obs = grid.world_to_cell(1.0, 0.0)
    cx_mid, cy_mid = grid.world_to_cell(0.5, 0.0)
    assert p[cy_obs, cx_obs] > 0.5
    assert p[cy_mid, cx_mid] < 0.5
    assert grid.world_to_cell(*grid.cell_to_world(57, 43)) == (57, 43)


def test_grid_update_no_return_only_frees():
    """Amb max_range, un raig sense retorn (r >= max_range) només allibera cel·les."""
    grid = GridMap2D()
    grid.update(0.0, 0.0, 0.0, [np.array([[np.inf], [0.0]])], max_range=2.0)
    p = grid.probabilities()
    assert (p <= 0.5).all()                                  # cap cel·la ocupada
    cx, cy = grid.world_to_cell(1.85, 0.0)
    assert p[cy, cx] < 0.5                                   # lliure fins a max_range
    cx, cy = grid.world_to_cell(2.5, 0.0)
    assert p[cy, cx] == 0.5                                  # més enllà: desconegut
    # Una mesura normal (r < max_range) continua marcant l'obstacle (cap al nord, cel·la nova).
    grid.update(0.0, 0.0, 0.0, [np.array([[1.0], [np.pi / 2]])], max_range=2.0)
    cx, cy = grid.world_to_cell(0.0, 1.0)
    assert grid.probabilities()[cy, cx] > 0.5


def test_occupancy_values_layout():
    """Un obstacle a (1.0, -2.0) ha d'anar a data[cy * amplada + cx], com a OccupancyGrid."""
    grid = GridMap2D(files=60, columnes=80, resolucio=0.1, origen_cela=(40, 30))
    grid.update(0.0, 0.0, 0.0, [np.array([[np.hypot(1.0, -2.0)], [np.arctan2(-2.0, 1.0)]])])
    data = occupancy_values(grid)
    assert data.dtype == np.int8 and data.shape == (60 * 80,)
    assert set(np.unique(data)) <= set(range(-1, 101))
    idx = int(np.argmax(data))
    cy, cx = divmod(idx, grid.columnes)
    ox, oy = grid_origin_xy(grid)
    x = ox + (cx + 0.5) * grid.res
    y = oy + (cy + 0.5) * grid.res
    assert abs(x - 1.05) < 1e-9 and abs(y - (-1.95)) < 1e-9
    assert data[0] == -1                                   # cel·la mai observada
    assert data[grid.world_to_cell(0.5, -1.0)[1] * 80 + grid.world_to_cell(0.5, -1.0)[0]] < 50


# ---------------------------------------------------------------- A*

def _assert_valid_path(path, start, goal):
    assert path[0] == start and path[-1] == goal
    for a, b in zip(path, path[1:]):
        assert max(abs(a[0] - b[0]), abs(a[1] - b[1])) == 1


def test_astar_unknown_map_finds_path():
    grid = np.zeros((100, 100))
    with Timeout(5):
        path = a_star(grid, (50, 50), (80, 20))
    _assert_valid_path(path, (50, 50), (80, 20))


def test_astar_avoids_wall_through_gap():
    grid = np.full((100, 100), prob_to_logodds(0.1))
    grid[:, 60] = prob_to_logodds(0.95)
    grid[70, 60] = prob_to_logodds(0.1)
    with Timeout(5):
        path = a_star(grid, (10, 10), (90, 10))
    _assert_valid_path(path, (10, 10), (90, 10))
    assert (60, 70) in path
    assert all(grid[cy, cx] < 0 for cx, cy in path)


def test_astar_no_path_returns_quickly():
    grid = np.zeros((100, 100))
    grid[:, 60] = prob_to_logodds(0.95)
    t0 = time.time()
    with Timeout(5):
        path = a_star(grid, (10, 10), (90, 10))
    print(f'  A* sense ruta: retorna {path} en {time.time() - t0:.3f} s')
    assert path == []


def test_astar_start_equals_goal():
    assert a_star(np.zeros((10, 10)), (3, 3), (3, 3)) == [(3, 3)]


if __name__ == '__main__':
    tests = [v for k, v in sorted(globals().items()) if k.startswith('test_')]
    for t in tests:
        t()
        print(f'OK  {t.__name__}')
    print(f'\n{len(tests)} tests superats')
