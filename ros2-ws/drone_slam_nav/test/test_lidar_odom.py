"""Tests de la cadena KISS-ICP -> pose del dron en `map` (lidar_odom.py)."""
import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))

from drone_slam_nav.lidar_odom import (  # noqa: E402
    LIDAR_OFFSET, anchor_odom, invert_transform, make_transform, odom_to_body,
    pose_error, pose_to_transform, quat_to_rot, rot_to_quat, rot_zyx, with_z, yaw_from_rot)


def _random_transform(rng):
    R = rot_zyx(rng.uniform(-np.pi, np.pi), rng.uniform(-0.3, 0.3), rng.uniform(-0.3, 0.3))
    return make_transform(R, rng.uniform(-5.0, 5.0, 3))


def test_quat_to_rot_known_case():
    s = math.sin(math.pi / 4.0)
    R = quat_to_rot(0.0, 0.0, s, math.cos(math.pi / 4.0))
    assert np.allclose(R @ np.array([1.0, 0.0, 0.0]), [0.0, 1.0, 0.0], atol=1e-9)


def test_quat_rot_round_trip():
    rng = np.random.default_rng(1)
    for _ in range(100):
        q = rng.normal(size=4)
        q = q / np.linalg.norm(q)
        if q[3] < 0.0:
            q = -q
        q2 = np.array(rot_to_quat(quat_to_rot(*q)))
        assert np.allclose(q, q2, atol=1e-9)


def test_yaw_from_rot_zyx():
    for yaw in (-3.0, -1.0, 0.0, 0.7, 1.5, 3.1):
        assert abs(yaw_from_rot(rot_zyx(yaw, 0.0, 0.0)) - yaw) < 1e-9


def test_invert_transform():
    rng = np.random.default_rng(2)
    for _ in range(50):
        T = _random_transform(rng)
        assert np.allclose(T @ invert_transform(T), np.eye(4), atol=1e-9)


def test_anchor_identity_gives_ref():
    rng = np.random.default_rng(3)
    T_ref = _random_transform(rng)
    T_map_odom = anchor_odom(T_ref, np.eye(4))
    assert np.allclose(odom_to_body(T_map_odom, np.eye(4)), T_ref, atol=1e-9)


def test_tilt_in_place():
    # Dron quiet a (1, 2, 3), nivell, yaw 0; ancoratge amb T_kiss = I.
    T_ref = pose_to_transform([1.0, 2.0, 3.0], [0.0, 0.0, 0.0, 1.0])
    T_map_odom = anchor_odom(T_ref, np.eye(4))
    # Pitch de 20° sobre el propi centre: el LiDAR es mou R·o - o.
    o = np.asarray(LIDAR_OFFSET)
    R = rot_zyx(0.0, math.radians(20.0), 0.0)
    T_kiss = make_transform(R, R @ o - o)
    T_body = odom_to_body(T_map_odom, T_kiss)
    assert np.allclose(T_body[:3, 3], [1.0, 2.0, 3.0], atol=1e-9)
    assert np.allclose(T_body[:3, :3], R, atol=1e-9)
    # Sense corregir l'offset el "desplaçament" seria la corda 2·0.33·sin(10°).
    naive = np.linalg.norm(T_kiss[:3, 3])
    assert abs(naive - 2.0 * 0.33 * math.sin(math.radians(10.0))) < 1e-6


def test_forward_with_initial_yaw():
    # Anclatge amb el cos a l'origen mirant al Nord (yaw 90°); KISS avança 2 m.
    T_ref = pose_to_transform([0.0, 0.0, 0.0], [0.0, 0.0, math.sin(math.pi / 4.0),
                                               math.cos(math.pi / 4.0)])
    T_map_odom = anchor_odom(T_ref, np.eye(4))
    T_kiss = make_transform(np.eye(3), [2.0, 0.0, 0.0])
    T_body = odom_to_body(T_map_odom, T_kiss)
    assert np.allclose(T_body[:3, 3], [0.0, 2.0, 0.0], atol=1e-9)
    assert abs(yaw_from_rot(T_body[:3, :3]) - math.pi / 2.0) < 1e-9


def test_late_anchoring_reproduces_trajectory():
    rng = np.random.default_rng(4)
    o = np.asarray(LIDAR_OFFSET)
    T_bl = make_transform(np.eye(3), o)
    T_true = [_random_transform(rng) for _ in range(10)]
    T_kiss = [invert_transform(T_true[0] @ T_bl) @ T @ T_bl for T in T_true]
    T_map_odom = anchor_odom(T_true[4], T_kiss[4])
    for T, Tk in zip(T_true, T_kiss):
        assert np.allclose(odom_to_body(T_map_odom, Tk), T, atol=1e-9)


def test_pose_error():
    T_est = pose_to_transform([1.0, 1.0, 0.5], quat_to_rot_xyzw_deg(10.0))
    T_ref = pose_to_transform([0.0, 0.0, 0.0], quat_to_rot_xyzw_deg(-10.0))
    dxy, dz, dyaw = pose_error(T_est, T_ref)
    assert abs(dxy - math.sqrt(2.0)) < 1e-9
    assert abs(dz - 0.5) < 1e-9
    assert abs(dyaw - math.radians(20.0)) < 1e-9


def test_pose_error_yaw_wrap():
    T_est = pose_to_transform([0.0, 0.0, 0.0], quat_to_rot_xyzw_deg(179.0))
    T_ref = pose_to_transform([0.0, 0.0, 0.0], quat_to_rot_xyzw_deg(-179.0))
    _, _, dyaw = pose_error(T_est, T_ref)
    assert abs(dyaw - math.radians(-2.0)) < 1e-9


def quat_to_rot_xyzw_deg(yaw_deg):
    """Quaternió x,y,z,w d'un yaw en graus (ajuda dels tests)."""
    half = math.radians(yaw_deg) / 2.0
    return (0.0, 0.0, math.sin(half), math.cos(half))


def test_with_z_only_changes_height():
    T = make_transform(rot_zyx(0.7, 0.05, -0.02), np.array([1.0, 2.0, 0.6]))
    T2 = with_z(T, 2.0)
    assert T2[2, 3] == 2.0
    assert T2[:2, 3] == pytest.approx([1.0, 2.0])
    assert T2[:3, :3] == pytest.approx(T[:3, :3])
    assert T[2, 3] == 0.6          # l'original no es toca

