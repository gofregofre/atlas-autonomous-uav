"""Tests de mmwave_core (Fita 5d, Fase 37): radar mmWave de 77 GHz emulat a partir del LiDAR."""
import math
import struct
import time

import numpy as np
import pytest

from drone_slam_nav.mmwave_core import (DEFAULT_RADAR, RADAR_FIELDS, RADAR_ORIGIN,
                                        RADAR_POINT_STEP, PoseVelocity, bin_index, cart_to_sph,
                                        cloud_data_from_cdr, grid_bins, grid_matches,
                                        first_echo_per_bin, fov_segments, lidar_xyz_from_bytes,
                                        merge_params, n_bins, pack_radar_points,
                                        pose_from_cdr, radar_origin_from_pose,
                                        radial_velocity, simulate_radar, sph_to_cart,
                                        unpack_radar_points)
from drone_slam_nav.smoke_core import grid_directions

D = math.radians
EXACTE = merge_params({'sigma_r': 0.0, 'sigma_az_deg': 0.0, 'sigma_el_deg': 0.0, 'sigma_v': 0.0,
                       'p_d_min': 1.0, 'p_d_max': 1.0, 'clutter_min': 0, 'clutter_max': 0})
GRID = grid_directions(16, 360)          # escombrada de Gazebo: 16 anells ±15°, 360 columnes


def _sala(origen_z=2.33, paret_x=8.0, paret_y=6.0):
    """Escombrada (5760, 3) a lidar3d_link dins una sala: paret davant (x), parets laterals (±y),
    terra a −origen_z. inf on no toca res (darrere queda obert)."""
    t = np.full(len(GRID), np.inf)
    d = GRID
    with np.errstate(divide='ignore', invalid='ignore'):
        for tt in (np.where(d[:, 0] > 0, paret_x / d[:, 0], np.inf),
                   np.where(d[:, 1] > 0, paret_y / d[:, 1], np.inf),
                   np.where(d[:, 1] < 0, -paret_y / d[:, 1], np.inf),
                   np.where(d[:, 2] < 0, -origen_z / d[:, 2], np.inf)):
            t = np.minimum(t, tt)
    t[t > 30.0] = np.inf
    return d * t[:, None]


# ------------------------------------------------------------ geometria i cel·les (D4)

def test_default_bins_are_24_by_3_with_honest_vertical_fov():
    assert n_bins(DEFAULT_RADAR) == (24, 3)
    assert DEFAULT_RADAR['el_fov_deg'] == 15.0         # D4: el LiDAR pare només arriba a ±15°


def test_spherical_round_trip():
    rng = np.random.default_rng(0)
    p = rng.uniform(-10, 10, (100, 3))
    r, az, el = cart_to_sph(p)
    assert np.allclose(sph_to_cart(r, az, el), p)
    r, az, el = cart_to_sph(np.array([0.0, 2.0, 0.0]))
    assert (r, math.degrees(az), el) == pytest.approx((2.0, 90.0, 0.0))


def test_bin_index_limits_and_edges():
    p = DEFAULT_RADAR
    az = np.array([0.0, D(61), D(-60), D(60), 0.0, 0.0, 0.0, D(179)])
    el = np.array([0.0, 0.0, D(-15), D(15), D(16), D(-15), D(15), 0.0])
    b = bin_index(az, el, p)
    assert b[0] >= 0 and b[1] == -1 and b[4] == -1 and b[7] == -1     # fora de ±60° / ±15°
    assert b[2] == 0                                    # cantonada −60°, −15° = primera cel·la
    assert b[3] == 24 * 3 - 1                           # vora +60°, +15° compta com a dins
    assert b[5] % 3 == 0 and b[6] % 3 == 2              # franges d'elevació 0 i 2


def test_lidar_grid_fills_at_most_72_cells_and_all_3_elevation_bands():
    _, az, el = cart_to_sph(GRID)
    b = bin_index(az, el, DEFAULT_RADAR)
    usades = np.unique(b[b >= 0])
    assert len(usades) == 72
    assert set(usades % 3) == {0, 1, 2}


def test_first_echo_per_bin_keeps_nearest():
    r = np.array([5.0, 3.0, 7.0, 2.0, 9.0])
    b = np.array([1, 1, 2, -1, 2])
    sel = first_echo_per_bin(r, b)
    assert list(sel) == [1, 2]
    assert len(first_echo_per_bin(r, np.full(5, -1))) == 0


def test_radial_velocity_sign_approaching_is_negative():
    d = np.array([[1.0, 0, 0], [0, 1.0, 0], [-1.0, 0, 0]])
    vr = radial_velocity(d, np.array([1.0, 0, 0]))
    assert vr == pytest.approx([-1.0, 0.0, 1.0])


# ------------------------------------------------------------ emulació

def test_simulate_exact_wall_detections_in_base_link_with_offset_D3():
    det = simulate_radar(_sala(), np.zeros(3), EXACTE, np.random.default_rng(1))
    assert len(det['xyz']) == 72                        # una detecció per cel·la, sense clutter
    assert not det['clutter'].any()
    rel = det['xyz'] - RADAR_ORIGIN                     # D3: origen del radar a (0, 0, 0,33)
    _, az, el = cart_to_sph(rel)
    assert np.all(np.abs(az) <= D(60) + 1e-6) and np.all(np.abs(el) <= D(15) + 1e-6)
    davant = np.abs(az) < D(20)
    assert np.all(det['xyz'][davant & (el > D(-6)), 0] == pytest.approx(8.0, abs=0.6))


def test_d3_offset_moves_points_up_033():
    xyz = np.array([[5.0, 0.0, 0.0]])
    det = simulate_radar(xyz, None, EXACTE, np.random.default_rng(0))
    assert det['xyz'][0] == pytest.approx([5.0, 0.0, 0.33])
    assert RADAR_ORIGIN == pytest.approx([0.0, 0.0, 0.33])


def test_grid_fast_path_gives_same_detections_as_general_path():
    """Camí ràpid (cel·les precalculades de la graella ordenada) == camí general (trigonometria)."""
    gb = grid_bins(GRID, DEFAULT_RADAR)
    assert len(gb.idx) in (120 * 16, 121 * 16)          # ~121 columnes (±60°) × 16 anells
    escena = _sala()
    escena[::7] = np.inf                                # forats (cel)
    for llavor in range(5):
        a = simulate_radar(escena, np.ones(3), DEFAULT_RADAR, np.random.default_rng(llavor))
        b = simulate_radar(escena.astype(np.float32), np.ones(3), DEFAULT_RADAR,
                           np.random.default_rng(llavor), grid=gb)
        assert len(a['xyz']) == len(b['xyz'])
        # un raig just a la vora de dues cel·les (float32 vs float64) pot canviar de cel·la
        diferents = np.abs(b['xyz'] - a['xyz']).max(axis=1) > 1e-3
        assert diferents.sum() <= 2


def test_grid_matches_detects_wrong_order():
    escena = _sala()
    assert grid_matches(escena, GRID)
    assert not grid_matches(escena[::-1], GRID)          # ordre diferent: no es fa servir
    assert not grid_matches(escena[:100], GRID)


def test_range_limits_inf_and_behind_are_ignored():
    xyz = np.array([[0.3, 0, 0], [16.0, 0, 0], [np.inf, np.inf, np.inf], [np.nan, 0, 0],
                    [-5.0, 0, 0], [0, 5.0, 0], [10.0, 0.0, 0.0]])
    det = simulate_radar(xyz, np.zeros(3), EXACTE, np.random.default_rng(0))
    assert len(det['xyz']) == 1 and det['xyz'][0, 0] == pytest.approx(10.0)
    assert np.all(np.isfinite(det['xyz'])) and np.all(np.isfinite(det['doppler']))


def test_exact_doppler_matches_minus_d_dot_v():
    v = np.array([0.8, -0.3, 0.2])
    det = simulate_radar(_sala(), v, EXACTE, np.random.default_rng(2))
    d = det['xyz'] - RADAR_ORIGIN
    d /= np.linalg.norm(d, axis=1)[:, None]
    assert det['doppler'] == pytest.approx(-(d @ v), abs=1e-5)


def test_unknown_velocity_gives_nan_doppler():
    det = simulate_radar(_sala(), None, DEFAULT_RADAR, np.random.default_rng(3))
    assert len(det['doppler']) > 0 and np.all(np.isnan(det['doppler']))


def test_clutter_count_and_fov():
    rng = np.random.default_rng(4)
    for _ in range(50):
        det = simulate_radar(_sala(), np.zeros(3), DEFAULT_RADAR, rng)
        c = det['clutter']
        assert 1 <= c.sum() <= 3
        r, az, el = cart_to_sph(det['xyz'][c] - RADAR_ORIGIN)
        assert np.all((r >= 0.5) & (r <= 15.0)) and np.all(np.abs(az) <= D(60))
        assert np.all(det['rcs'][c] < det['rcs'][~c].min())         # ecos falsos febles


def test_detection_probability_and_sparse_output():
    rng = np.random.default_rng(5)
    n = [(~simulate_radar(_sala(), np.zeros(3), DEFAULT_RADAR, rng)['clutter']).sum()
         for _ in range(200)]
    assert 0.75 * 72 <= np.mean(n) <= 0.92 * 72
    assert 25 <= min(n) and max(n) <= 90                 # 25–90 deteccions útils (blueprint)


def test_noise_statistics_match_parameters():
    rng = np.random.default_rng(6)
    p = merge_params({'clutter_min': 0, 'clutter_max': 0, 'p_d_min': 1.0, 'p_d_max': 1.0})
    xyz = np.array([[10.0, 0.0, 0.0]])
    v = np.array([1.0, 0.0, 0.0])
    out = [simulate_radar(xyz, v, p, rng) for _ in range(3000)]
    pts = np.array([o['xyz'][0] for o in out]) - RADAR_ORIGIN
    r, az, el = cart_to_sph(pts)
    assert np.std(r) == pytest.approx(0.08, rel=0.1)
    assert math.degrees(np.std(az)) == pytest.approx(2.5, rel=0.1)
    assert math.degrees(np.std(el)) == pytest.approx(4.5, rel=0.1)
    dop = np.array([o['doppler'][0] for o in out])
    assert np.mean(dop) == pytest.approx(-1.0, abs=0.01) and np.std(dop) == pytest.approx(0.05,
                                                                                         rel=0.1)


def test_pack_unpack_round_trip():
    xyz = np.array([[1.0, 2.0, 3.0], [4.0, 5.0, 6.0]])
    data = pack_radar_points(xyz, np.array([7.0, 8.0]), np.array([-0.5, np.nan]))
    assert len(data) == 2 * RADAR_POINT_STEP
    off = dict(RADAR_FIELDS)
    x2, rcs, dop = unpack_radar_points(data, RADAR_POINT_STEP, off)
    assert x2 == pytest.approx(xyz) and rcs == pytest.approx([7.0, 8.0])
    assert dop[0] == pytest.approx(-0.5) and np.isnan(dop[1])


def test_lidar_xyz_from_gazebo_layout():
    dt = np.dtype({'names': ['x', 'y', 'z', 'intensity', 'ring'],
                   'formats': ['<f4', '<f4', '<f4', '<f4', '<u2'],
                   'offsets': [0, 4, 8, 16, 24], 'itemsize': 32})
    a = np.zeros(3, dtype=dt)
    a['x'], a['y'], a['z'] = [1, np.inf, 3], [4, np.inf, 6], [7, np.inf, 9]
    xyz = lidar_xyz_from_bytes(a.tobytes(), 32, {'x': 0, 'y': 4, 'z': 8, 'intensity': 16})
    assert xyz[0] == pytest.approx([1, 4, 7]) and np.isinf(xyz[1]).all()
    with pytest.raises(ValueError):
        lidar_xyz_from_bytes(a.tobytes()[:-4], 32, {'x': 0, 'y': 4, 'z': 8})


def test_fov_segments_for_rviz():
    s = fov_segments(DEFAULT_RADAR)
    assert s.shape == (4 + 2 * 8 + 2, 2, 3)
    dist = np.linalg.norm(s - RADAR_ORIGIN, axis=2)
    assert dist.max() == pytest.approx(15.0)


# ------------------------------------------------------------ velocitat real (D6)

def _poses_ground_truth(v, n=500, seed=0, gz_hz=40.0):
    """Simula /ground_truth/pose: Gazebo a gz_hz, temporitzador a 50 Hz que REPETEIX l'última pose
    (instant d'arribada amb jitter de ±3 ms)."""
    rng = np.random.default_rng(seed)
    t_gz = np.arange(0, n / 50.0, 1 / gz_hz)
    out = []
    for k in range(n):
        t_pub = k / 50.0 + rng.uniform(-0.003, 0.003)
        j = np.searchsorted(t_gz, t_pub, side='right') - 1
        out.append((t_pub, np.asarray(v) * t_gz[max(j, 0)]))
    return out


def test_pose_velocity_no_derivative_spikes_D6():
    v = np.array([1.0, -0.5, 0.2])
    pv = PoseVelocity()
    errs, naive = [], []
    prev = None
    for t, p in _poses_ground_truth(v):
        pv.add(t, p)
        if prev is not None:
            naive.append(np.linalg.norm((p - prev[1]) / (t - prev[0]) - v))
        prev = (t, p)
        est = pv.velocity(t)
        if est is not None:
            errs.append(np.linalg.norm(est - v))
    assert len(errs) > 400
    assert max(errs) < 0.12 and np.sqrt(np.mean(np.square(errs))) < 0.05
    assert max(naive) > 0.9                  # la derivada crua a 50 Hz té pics (repeticions)
    assert pv.repeats > 0


def test_pose_velocity_stationary_identical_poses_is_zero_not_none():
    pv = PoseVelocity()
    for k in range(30):
        pv.add(k / 50.0, np.array([1.0, 2.0, 3.0]))
    v = pv.velocity(29 / 50.0)
    assert v is not None and np.allclose(v, 0.0)


def test_pose_velocity_hover_with_arrival_gaps_never_none():
    """Dron quiet + forats d'arribada de fins a 62 ms (mesurat, DIARI_ERRORS §55): mai None."""
    rng = np.random.default_rng(1)
    pv = PoseVelocity()
    t, nones = 0.0, 0
    for k in range(500):
        t += rng.choice([0.0003, 0.02, 0.02, 0.02, 0.062])
        pv.add(t, np.array([-4.0, -1.5, 2.33]))
        if k > 20:
            v = pv.velocity(t)
            nones += v is None
            assert v is None or np.allclose(v, 0.0)
    assert nones == 0


def test_fov_prefilter_keeps_exact_edges():
    """El prefiltre barat no perd punts de les vores exactes (±60°, ±15°) ni de l'abast."""
    xyz = sph_to_cart(np.array([10.0, 10.0, 10.0, 0.501, 14.999]),
                      np.array([D(60), D(-60), 0.0, 0.0, 0.0]),
                      np.array([D(15), D(-15), D(15), 0.0, D(-15)]))
    det = simulate_radar(xyz, np.zeros(3), EXACTE, np.random.default_rng(0))
    assert len(det['xyz']) == 5


def test_pose_velocity_stale_or_short_window_is_none():
    pv = PoseVelocity()
    assert pv.velocity(0.0) is None
    pv.add(0.0, np.zeros(3))
    pv.add(0.05, np.ones(3) * 0.05)
    assert pv.velocity(0.05) is None                     # 2 mostres, 50 ms < 0,1 s
    for k in range(2, 12):
        pv.add(k * 0.02 + 0.01, np.ones(3) * (k * 0.02 + 0.01))
    assert pv.velocity(0.23) == pytest.approx([1, 1, 1], abs=1e-6)
    assert pv.velocity(0.23 + 0.5) is None                # darrera pose > 0,3 s


def _cdr_pose_stamped(frame_id, vals, sec=12, nsec=34):
    """PoseStamped en CDR little-endian fet a mà (alineació relativa al final de la capçalera)."""
    body = struct.pack('<iI', sec, nsec)
    s = frame_id.encode() + b'\0'
    body += struct.pack('<I', len(s)) + s
    body += b'\0' * (-len(body) % 8)
    return b'\x00\x01\x00\x00' + body + struct.pack('<7d', *vals)


@pytest.mark.parametrize('frame', ['map', '', 'base_link', 'odom_long_frame_name'])
def test_pose_from_cdr_reads_last_56_bytes(frame):
    vals = (1.5, -2.25, 3.0, 0.1, 0.2, 0.3, 0.927)
    assert pose_from_cdr(_cdr_pose_stamped(frame, vals)) == pytest.approx(vals)
    assert pose_from_cdr(b'\x00\x00\x00\x00' + b'\0' * 80) is None      # big-endian: no


def test_pose_from_cdr_matches_rclpy_serializer():
    ser = pytest.importorskip('rclpy.serialization')
    gm = pytest.importorskip('geometry_msgs.msg')
    m = gm.PoseStamped()
    m.header.frame_id = 'map'
    m.pose.position.x, m.pose.position.y, m.pose.position.z = 1.0, 2.0, 3.0
    m.pose.orientation.z, m.pose.orientation.w = 0.6, 0.8
    assert pose_from_cdr(ser.serialize_message(m)) == pytest.approx((1, 2, 3, 0, 0, 0.6, 0.8))


@pytest.mark.parametrize('pad', [0, 3])
def test_cloud_data_from_cdr_finds_data_and_stamp(pad):
    dades = bytes(range(256)) * 4                          # 1.024 bytes
    cos = struct.pack('<iI', 77, 88) + struct.pack('<I', 4) + b'map\0' + b'\x07' * 40
    cos += struct.pack('<I', len(dades)) + dades + b'\x01' + b'\0' * pad
    raw = b'\x00\x01\x00\x00' + cos
    (st, data) = cloud_data_from_cdr(raw, len(dades))
    assert st == (77, 88) and bytes(data) == dades
    assert cloud_data_from_cdr(raw, len(dades) - 32) is None   # mida diferent: no endevina


def test_cloud_data_from_cdr_matches_rclpy_serializer():
    ser = pytest.importorskip('rclpy.serialization')
    sm = pytest.importorskip('sensor_msgs.msg')
    xyz = np.arange(30, dtype=float).reshape(10, 3)
    m = sm.PointCloud2(height=1, width=10, point_step=20, row_step=200, is_dense=True)
    m.header.stamp.sec, m.header.stamp.nanosec = 5, 6
    m.header.frame_id = 'lidar3d_link'
    m.fields = [sm.PointField(name=n, offset=o, datatype=7, count=1) for n, o in RADAR_FIELDS]
    m.data = pack_radar_points(xyz, np.zeros(10), np.ones(10))
    st, data = cloud_data_from_cdr(ser.serialize_message(m), 200)
    assert st == (5, 6)
    assert unpack_radar_points(data, 20, dict(RADAR_FIELDS))[0] == pytest.approx(xyz)


def test_radar_origin_from_pose_matches_rotation_D3():
    from drone_slam_nav.px4_pose import quat_rot
    rng = np.random.default_rng(3)
    for _ in range(20):
        q = rng.normal(size=4)
        q /= np.linalg.norm(q)
        p = rng.uniform(-5, 5, 3)
        esperat = quat_rot(q) @ RADAR_ORIGIN + p
        assert radar_origin_from_pose(*p, *q) == pytest.approx(esperat)


def test_simulate_latency_full_scan():
    rng = np.random.default_rng(7)
    scan = _sala()
    simulate_radar(scan, np.ones(3), DEFAULT_RADAR, rng)
    ts = []
    for _ in range(30):
        t0 = time.perf_counter()
        simulate_radar(scan, np.ones(3), DEFAULT_RADAR, rng)
        ts.append(time.perf_counter() - t0)
    assert np.median(ts) < 0.005               # < 5 ms (marge per a màquines carregades)
