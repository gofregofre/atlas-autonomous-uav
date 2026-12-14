"""Tests de l'odometria (poses -> rot1, trans, rot2) i del format de covariància ROS."""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))

from drone_slam_nav.ekf import angle_wrap, motion_model  # noqa: E402
from drone_slam_nav.odometry import (add_odometry_noise, covariance_3x3_to_ros,  # noqa: E402
                                     odometry_from_poses)


def _same_pose(a, b):
    a = np.asarray(a, dtype=float).reshape(3)
    b = np.asarray(b, dtype=float).reshape(3)
    return np.allclose(a[:2], b[:2], atol=1e-9) and abs(angle_wrap(a[2] - b[2])) < 1e-9


def test_forward_motion():
    rot1, trans, rot2 = odometry_from_poses((0.0, 0.0, 0.0), (1.0, 0.0, 0.0))
    assert (rot1, trans, rot2) == (0.0, 1.0, 0.0)


def test_lateral_motion_of_drone():
    """Dron mirant a l'Est que es mou 1 m cap al Nord sense girar: rot1=+90°, rot2=-90°."""
    rot1, trans, rot2 = odometry_from_poses((0.0, 0.0, 0.0), (0.0, 1.0, 0.0))
    assert math.isclose(rot1, math.pi / 2) and math.isclose(trans, 1.0)
    assert math.isclose(rot2, -math.pi / 2)


def test_motion_model_reconstructs_current_pose():
    """Propietat clau: aplicar l'odometria a la pose anterior dona la pose actual."""
    rng = np.random.default_rng(3)
    for _ in range(200):
        prev = (*rng.uniform(-10, 10, 2), rng.uniform(-math.pi, math.pi))
        curr = (*(np.array(prev[:2]) + rng.uniform(-1, 1, 2)), rng.uniform(-math.pi, math.pi))
        rot1, trans, rot2 = odometry_from_poses(prev, curr, min_trans=0.0)
        mu = motion_model(np.array(prev).reshape(3, 1), trans, rot1, rot2)
        assert _same_pose(mu, curr)


def test_tiny_motion_puts_all_rotation_in_rot2():
    rot1, trans, rot2 = odometry_from_poses((0.0, 0.0, 0.0), (0.001, -0.002, 0.3), min_trans=0.005)
    assert rot1 == 0.0 and trans < 0.005 and math.isclose(rot2, 0.3)


def test_noise_zero_alphas_is_identity_and_statistics():
    rng = np.random.default_rng(0)
    assert np.allclose(add_odometry_noise(0.2, 0.5, -0.1, (0, 0, 0, 0), rng), (0.2, 0.5, -0.1))

    alphas = (0.001, 0.06, 0.02, 0.0001)
    mostres = np.array([add_odometry_noise(0.2, 0.5, -0.1, alphas, rng) for _ in range(20000)])
    var_esperada = [alphas[0] * 0.2**2 + alphas[1] * 0.5**2,
                    alphas[2] * 0.5**2 + alphas[3] * (0.2**2 + 0.1**2),
                    alphas[0] * 0.1**2 + alphas[1] * 0.5**2]
    assert np.allclose(mostres.mean(axis=0), [0.2, 0.5, -0.1], atol=0.01)
    assert np.allclose(mostres.var(axis=0), var_esperada, rtol=0.05)


def test_covariance_to_ros_layout():
    sigma = np.array([[1.0, 0.1, 0.2],
                      [0.1, 2.0, 0.3],
                      [0.2, 0.3, 3.0]])
    cov = np.array(covariance_3x3_to_ros(sigma, var_z=0.5, var_roll_pitch=0.7)).reshape(6, 6)
    assert cov[0, 0] == 1.0 and cov[1, 1] == 2.0 and cov[5, 5] == 3.0   # x, y, yaw
    assert cov[0, 1] == cov[1, 0] == 0.1
    assert cov[0, 5] == cov[5, 0] == 0.2 and cov[1, 5] == cov[5, 1] == 0.3
    assert cov[2, 2] == 0.5 and cov[3, 3] == cov[4, 4] == 0.7
    assert np.allclose(cov, cov.T)


def test_covariance_ros_round_trip():
    from drone_slam_nav.odometry import covariance_ros_to_3x3
    sigma = np.array([[1.0, 0.1, 0.2], [0.1, 2.0, 0.3], [0.2, 0.3, 3.0]])
    assert np.allclose(covariance_ros_to_3x3(covariance_3x3_to_ros(sigma)), sigma)


def test_nees_known_case_and_angle_wrap():
    from drone_slam_nav.odometry import pose_error_nees
    sigma = np.diag([0.1**2, 0.1**2, np.deg2rad(2.0)**2])
    exy, eth, nees = pose_error_nees((1.1, 0.0, math.pi - 0.01), (1.0, 0.0, -math.pi + 0.01), sigma)
    assert math.isclose(exy, 0.1)
    assert math.isclose(eth, -0.02, abs_tol=1e-12)       # NO 2π - 0.02
    assert math.isclose(nees, 1.0 + (0.02 / np.deg2rad(2.0))**2)


def test_nees_of_consistent_filter_averages_3():
    """Errors generats amb la mateixa Sigma que declara el filtre -> NEES mitjà ≈ 3."""
    from drone_slam_nav.odometry import pose_error_nees
    rng = np.random.default_rng(5)
    sigma = np.array([[0.04, 0.01, 0.0], [0.01, 0.02, 0.001], [0.0, 0.001, 0.003]])
    nees = [pose_error_nees(rng.multivariate_normal([0, 0, 0], sigma), (0, 0, 0), sigma)[2]
            for _ in range(5000)]
    assert abs(np.mean(nees) - 3.0) < 0.15
    assert abs(np.mean(np.array(nees) < 7.815) - 0.95) < 0.01


def test_backward_motion():
    """Dron mirant a l'Est que es mou 1 m cap a l'Oest: enrere, sense rotacions virtuals de 180°."""
    rot1, trans, rot2 = odometry_from_poses((0.0, 0.0, 0.0), (-1.0, 0.0, 0.0))
    assert abs(rot1) < 1e-12 and math.isclose(trans, -1.0) and abs(rot2) < 1e-12
    rot1, trans, rot2 = odometry_from_poses((0.0, 0.0, 0.0), (-1.0, 0.0, 0.0), allow_backward=False)
    assert math.isclose(abs(rot1), math.pi) and math.isclose(trans, 1.0)


def test_backward_keeps_reconstruction_and_limits_rot1():
    rng = np.random.default_rng(4)
    for _ in range(500):
        prev = (*rng.uniform(-10, 10, 2), rng.uniform(-math.pi, math.pi))
        curr = (*(np.array(prev[:2]) + rng.uniform(-1, 1, 2)), rng.uniform(-math.pi, math.pi))
        rot1, trans, rot2 = odometry_from_poses(prev, curr, min_trans=0.0)
        assert abs(rot1) <= math.pi / 2 + 1e-12
        assert _same_pose(motion_model(np.array(prev).reshape(3, 1), trans, rot1, rot2), curr)
