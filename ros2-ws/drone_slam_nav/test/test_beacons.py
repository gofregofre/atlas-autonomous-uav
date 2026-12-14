"""Tests de la lectura de balises i del model SDF de la columna."""
import os
import sys
import xml.etree.ElementTree as ET

import pytest

ARREL = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
sys.path.insert(0, ARREL)

from drone_slam_nav.beacons import column_center_z, column_sdf, landmarks_xy, load_beacons  # noqa: E402

CONFIG = os.path.join(ARREL, 'config', 'beacons.yaml')


def test_load_project_config():
    cfg = load_beacons(CONFIG)
    assert cfg['world'] == 'baylands'
    assert landmarks_xy(cfg) == [(6.0, 6.0), (-6.0, 6.0), (-6.0, -6.0), (6.0, -6.0)]


def test_column_reaches_above_flight_altitude():
    cfg = load_beacons(CONFIG)
    col = cfg['column']
    z = column_center_z(cfg)
    assert z - col['height'] / 2 < 0.0
    assert z + col['height'] / 2 > 2.0 + 1.0


def test_duplicate_names_rejected(tmp_path):
    f = tmp_path / 'dup.yaml'
    f.write_text('world: w\ncolumn: {radius: 1, height: 1, z_base: 0}\n'
                 'beacons:\n  - {name: a, x: 0, y: 0}\n  - {name: a, x: 1, y: 1}\n')
    with pytest.raises(ValueError):
        load_beacons(str(f))


def test_column_sdf_is_valid_xml():
    model = ET.fromstring(column_sdf('beacon_0', 0.3, 5.5, [1.0, 0.0, 0.0])).find('model')
    assert model.get('name') == 'beacon_0'
    assert model.find('static').text == 'true'
    cyl = model.find('link/collision/geometry/cylinder')
    assert float(cyl.find('radius').text) == 0.3
    assert float(cyl.find('length').text) == 5.5


# ------------------------------------------------------------ mesures (r, phi)

def test_measurements_without_noise_known_case():
    """Dron a l'origen mirant a l'Est (yaw ENU 0): les 4 balises de (±6, ±6)."""
    import math
    import numpy as np
    from drone_slam_nav.beacons import simulate_measurements

    lms = landmarks_xy(load_beacons(CONFIG))
    z = simulate_measurements(0.0, 0.0, 0.0, lms, np.zeros((2, 2)), np.random.default_rng(0))
    esperat_phi = [45.0, 135.0, -135.0, -45.0]
    for zi, phi in zip(z, esperat_phi):
        assert zi.shape == (2, 1)
        assert abs(zi[0, 0] - 6.0 * math.sqrt(2.0)) < 1e-9
        assert abs(math.degrees(zi[1, 0]) - phi) < 1e-9


def test_measurements_bearing_is_relative_to_heading():
    """Si el dron gira +90° (mira al Nord), totes les balises es veuen 90° més a la dreta."""
    import math
    import numpy as np
    from drone_slam_nav.beacons import simulate_measurements
    from drone_slam_nav.ekf import angle_wrap

    lms = [(6.0, 6.0)]
    rng = np.random.default_rng(0)
    z0 = simulate_measurements(1.0, 2.0, 0.0, lms, np.zeros((2, 2)), rng)[0]
    z90 = simulate_measurements(1.0, 2.0, math.pi / 2, lms, np.zeros((2, 2)), rng)[0]
    assert abs(z0[0, 0] - z90[0, 0]) < 1e-12
    assert abs(angle_wrap(z0[1, 0] - z90[1, 0] - math.pi / 2)) < 1e-12


def test_measurement_noise_matches_Q():
    import numpy as np
    from drone_slam_nav.beacons import simulate_measurements
    from drone_slam_nav.ekf import measurement_model

    Q = np.diag([0.05**2, np.deg2rad(1.0)**2])
    lm = (6.0, -6.0)
    rng = np.random.default_rng(1)
    exacte = measurement_model(np.array([[0.5], [-0.4], [0.3]]), lm)
    errors = np.hstack([simulate_measurements(0.5, -0.4, 0.3, [lm], Q, rng)[0] - exacte
                        for _ in range(5000)])
    assert np.allclose(errors.mean(axis=1), 0.0, atol=3e-3)
    C = np.cov(errors)
    assert np.allclose(np.diag(C), np.diag(Q), rtol=0.1)       # variàncies de r i phi
    assert abs(C[0, 1] / np.sqrt(C[0, 0] * C[1, 1])) < 0.05    # r i phi independents


def test_pack_unpack_round_trip_with_subset():
    """Només es veuen les balises 3 i 1 (en aquest ordre): l'id ha de sobreviure el viatge."""
    import numpy as np
    from drone_slam_nav.beacons import pack_measurements, unpack_measurements

    z = [np.array([[3.1], [-1.2]]), np.array([[8.5], [2.4]])]
    data = pack_measurements([3, 1], z)
    assert data == [3.0, 3.1, -1.2, 1.0, 8.5, 2.4]
    ids, z2 = unpack_measurements(data)
    assert ids == [3, 1]
    assert all(np.allclose(a, b) and b.shape == (2, 1) for a, b in zip(z, z2))
    assert unpack_measurements([]) == ([], [])


def test_unpack_rejects_bad_length():
    from drone_slam_nav.beacons import unpack_measurements
    with pytest.raises(ValueError):
        unpack_measurements([0.0, 1.0])
