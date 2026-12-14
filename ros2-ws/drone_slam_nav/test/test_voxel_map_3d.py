"""Tests del mapa d'ocupació 3D (voxel_map_3d.py): coordenades, raycasting, inflat, serialització."""
import array
import math
import os
import sys
import time

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))

from drone_slam_nav.stabilize import rot_enu_flu_from_px4_q  # noqa: E402
from drone_slam_nav.voxel_map_3d import (FREE, OCCUPIED, UNKNOWN, VoxelMap3D,  # noqa: E402
                                         decode_grid_meta, disc_kernel, encode_grid_meta,
                                         lidar_to_map, logit)


def _v(m, x, y, z):
    """Valor L del vòxel que conté (x, y, z)."""
    (iz, iy, ix), dins = m.world_to_voxel([[x, y, z]])
    assert dins[0]
    return float(m.L[iz[0], iy[0], ix[0]])


def _obs(m, x, y, z):
    (iz, iy, ix), _ = m.world_to_voxel([[x, y, z]])
    return bool(m.observed[iz[0], iy[0], ix[0]])


def _un_ocupat(m, x, y, z):
    (iz, iy, ix), _ = m.world_to_voxel([[x, y, z]])
    m.L[iz[0], iy[0], ix[0]] = m.l_max
    m.observed[iz[0], iy[0], ix[0]] = True
    return iz[0], iy[0], ix[0]


# ------------------------------------------------------------ mida i coordenades

def test_mida_del_pla():
    m = VoxelMap3D()
    assert m.shape == (32, 144, 144)
    assert m.L.size == 663_552
    assert m.L.nbytes == 2_654_208          # 2,65 MB float32
    assert m.L.dtype == np.float32
    assert not m.observed.any()


def test_world_to_voxel_punts_coneguts():
    m = VoxelMap3D()
    (iz, iy, ix), dins = m.world_to_voxel([[-18.0, -18.0, -0.5], [0.0, 0.0, 0.0],
                                           [17.99, 17.99, 7.49], [0.3, -0.1, 2.0]])
    assert dins.all()
    assert list(ix) == [0, 72, 143, 73]
    assert list(iy) == [0, 72, 143, 71]
    assert list(iz) == [0, 2, 31, 10]


def test_world_to_voxel_fora_de_limits():
    m = VoxelMap3D()
    _, dins = m.world_to_voxel([[18.0, 0, 1], [0, -18.01, 1], [0, 0, -0.51], [0, 0, 7.5],
                                [np.nan, 0, 1], [np.inf, 0, 1], [1.0, 1.0, 1.0]])
    assert list(dins) == [False] * 6 + [True]


def test_voxel_to_world_es_el_centre():
    m = VoxelMap3D()
    iz, iy, ix = np.array([0, 2, 31]), np.array([0, 72, 143]), np.array([0, 72, 143])
    c = m.voxel_to_world(iz, iy, ix)
    np.testing.assert_allclose(c[1], [0.125, 0.125, 0.125])
    (jz, jy, jx), dins = m.world_to_voxel(c)
    assert dins.all() and list(jz) == list(iz) and list(jy) == list(iy) and list(jx) == list(ix)


# ------------------------------------------------------------ LiDAR -> map

def test_lidar_to_map_sense_gir():
    pts, o = lidar_to_map([[1.0, 0.0, 0.0]], np.eye(3), [1.0, 2.0, 3.0])
    np.testing.assert_allclose(pts[0], [2.0, 2.0, 3.33])
    np.testing.assert_allclose(o, [1.0, 2.0, 3.33])


def test_lidar_to_map_amb_actitud_px4():
    """PX4 q = identitat: morro al NORD (NED). Un punt 5 m endavant ha de quedar a +y (ENU)."""
    R = rot_enu_flu_from_px4_q([1.0, 0.0, 0.0, 0.0])
    pts, o = lidar_to_map([[5.0, 0.0, 0.0], [0.0, 2.0, 0.0]], R, [0.0, 0.0, 2.0])
    np.testing.assert_allclose(pts[0], [0.0, 5.0, 2.33], atol=1e-12)
    np.testing.assert_allclose(pts[1], [-2.0, 0.0, 2.33], atol=1e-12)   # esquerra = oest
    np.testing.assert_allclose(o, [0.0, 0.0, 2.33], atol=1e-12)


def test_lidar_to_map_inclinat_el_desplacament_gira():
    """Pitch de 30° (morro avall, FLU: gir +30° sobre y): l'origen del LiDAR es desplaça endavant."""
    a = math.radians(30.0)
    R = np.array([[math.cos(a), 0, math.sin(a)], [0, 1, 0], [-math.sin(a), 0, math.cos(a)]])
    _, o = lidar_to_map(np.zeros((1, 3)), R, [0.0, 0.0, 0.0])
    np.testing.assert_allclose(o, [0.33 * math.sin(a), 0.0, 0.33 * math.cos(a)])


# ------------------------------------------------------------ raycasting

def test_raig_allibera_el_cami_i_marca_l_impacte():
    m = VoxelMap3D()
    n, n_lliures, n_ocupats = m.update_rays([0.1, 0.1, 2.1], [[5.1, 0.1, 2.1]])
    assert (n, n_ocupats) == (1, 1)
    assert n_lliures == 20                          # x de 0,1 a 5,1: 20 vòxels abans de l'impacte
    for x in np.arange(0.1, 5.0, 0.25):
        assert _v(m, x, 0.1, 2.1) == pytest.approx(m.l_miss)
    assert _v(m, 5.1, 0.1, 2.1) == pytest.approx(m.l_hit)
    assert not _obs(m, 5.4, 0.1, 2.1)               # darrere de l'impacte: ni vist
    assert not _obs(m, 2.0, 0.6, 2.1)               # al costat del raig: ni vist
    assert m.version == 1


def test_raig_mes_enlla_de_max_range_nomes_allibera():
    m = VoxelMap3D()
    _, n_lliures, n_ocupats = m.update_rays([0.1, 0.1, 2.1], [[0.1, 15.1, 2.1]], max_range=10.0)
    assert n_ocupats == 0
    assert _v(m, 0.1, 9.8, 2.1) == pytest.approx(m.l_miss)
    assert not _obs(m, 0.1, 10.4, 2.1)
    assert not _obs(m, 0.1, 15.1, 2.1)
    assert n_lliures == 40


def test_raig_diagonal_3d():
    m = VoxelMap3D()
    o, h = np.array([0.05, 0.05, 0.55]), np.array([4.05, 3.05, 3.55])
    m.update_rays(o, [h])
    for t in np.linspace(0.0, 0.92, 30):
        p = o + t * (h - o)
        assert _v(m, *p) == pytest.approx(m.l_miss)
    assert _v(m, *h) == pytest.approx(m.l_hit)
    assert m.observed.sum() <= 40                   # només una fila prima de vòxels


def test_clamping_log_odds():
    m = VoxelMap3D()
    for _ in range(20):
        m.update_rays([0.1, 0.1, 2.1], [[3.1, 0.1, 2.1]])
    assert _v(m, 3.1, 0.1, 2.1) == pytest.approx(3.5)
    assert _v(m, 1.1, 0.1, 2.1) == pytest.approx(-2.0)
    assert m.L.max() <= m.l_max and m.L.min() >= m.l_min


def test_cada_voxel_canvia_un_cop_per_escombrada():
    m = VoxelMap3D()
    m.update_rays([0.1, 0.1, 2.1], [[3.1, 0.1, 2.1]] * 10)
    assert _v(m, 1.1, 0.1, 2.1) == pytest.approx(m.l_miss)
    assert _v(m, 3.1, 0.1, 2.1) == pytest.approx(m.l_hit)


def test_impacte_guanya_a_lliure_en_la_mateixa_escombrada():
    """El raig A travessa el vòxel (2,1; 0,1; 2,1) on acaba el raig B: ha de quedar +l_hit."""
    m = VoxelMap3D()
    m.update_rays([0.1, 0.1, 2.1], [[5.1, 0.1, 2.1], [2.1, 0.1, 2.1]])
    assert _v(m, 2.1, 0.1, 2.1) == pytest.approx(m.l_hit)
    assert _v(m, 3.1, 0.1, 2.1) == pytest.approx(m.l_miss)


def test_punts_no_finits_i_buits_s_ignoren():
    m = VoxelMap3D()
    assert m.update_rays([0, 0, 2], np.zeros((0, 3))) == (0, 0, 0)
    n, _, n_ocupats = m.update_rays([0.1, 0.1, 2.1], [[np.inf, 0, 2], [np.nan, 1, 1],
                                                     [2.1, 0.1, 2.1]])
    assert (n, n_ocupats) == (1, 1)


def test_impacte_fora_del_mapa_no_peta():
    m = VoxelMap3D()
    _, _, n_ocupats = m.update_rays([16.1, 0.1, 2.1], [[19.9, 0.1, 2.1]])
    assert n_ocupats == 0
    assert _v(m, 17.9, 0.1, 2.1) == pytest.approx(m.l_miss)


def test_un_impacte_ocupa_i_vuit_passades_el_buiden():
    """occ_th 0,65 (L 0,62): 1 impacte ja és ocupat; des de l_max calen 8 rajos per buidar-lo."""
    m = VoxelMap3D()
    m.update_rays([0.1, 0.1, 2.1], [[3.1, 0.1, 2.1]])
    assert m.to_grid_bytes()[m.world_to_voxel([[3.1, 0.1, 2.1]])[0]][0] == OCCUPIED
    _un_ocupat(m, 3.1, 0.1, 2.1)
    for k in range(8):
        assert m.occupied_mask().sum() == 1, k
        m.update_rays([0.1, 0.1, 2.1], [[6.1, 0.1, 2.1]])
        m.L[m.world_to_voxel([[6.1, 0.1, 2.1]])[0]] = 0.0     # traiem l'impacte del darrere
    assert m.occupied_mask().sum() == 0
    assert logit(0.65) == pytest.approx(0.619, abs=1e-3)


# ------------------------------------------------------------ inflat

def test_disc_kernel():
    k = disc_kernel(4)
    assert k.shape == (9, 9) and k.dtype == np.uint8
    assert int(k.sum()) == 49
    assert k[4, 0] == 1 and k[0, 0] == 0 and k[1, 1] == 0


def test_inflat_d_un_voxel_es_un_cilindre_exacte():
    """R_xy 0,90 -> 4 vòxels (disc de 49), R_z 0,70 -> 3 vòxels (segment de 7): 343 vòxels."""
    m = VoxelMap3D()
    iz, iy, ix = _un_ocupat(m, 0.1, 0.1, 2.1)
    inf = m.inflate_cylinder(0.90, 0.70)
    assert inf.dtype == bool and inf.shape == m.shape
    assert int(inf.sum()) == 49 * 7
    for dz in range(-3, 4):
        capa = inf[iz + dz, iy - 4:iy + 5, ix - 4:ix + 5]
        np.testing.assert_array_equal(capa, disc_kernel(4).astype(bool))
    assert not inf[iz + 4, iy, ix] and not inf[iz - 4, iy, ix]
    assert inf[iz, iy, ix + 4] and not inf[iz, iy, ix + 5]
    assert not inf[iz, iy + 3, ix + 3]                 # 3² + 3² = 18 > 16


def test_inflat_asimetric():
    m = VoxelMap3D()
    iz, iy, ix = _un_ocupat(m, 0.1, 0.1, 3.1)
    inf = m.inflate_cylinder(r_xy_m=0.50, r_z_m=1.00)  # 2 vòxels en XY, 4 en Z
    assert int(inf.sum()) == 13 * 9
    assert inf[iz + 4, iy, ix] and not inf[iz + 5, iy, ix]
    assert inf[iz, iy + 2, ix] and not inf[iz, iy + 3, ix]


def test_inflat_a_la_vora_i_radi_zero():
    m = VoxelMap3D()
    _un_ocupat(m, -17.9, -17.9, -0.4)                  # cantonada (0, 0, 0)
    inf = m.inflate_cylinder(0.90, 0.70)
    assert int(inf.sum()) == 17 * 4                    # quart de disc amb eixos (17) x 4 capes
    np.testing.assert_array_equal(m.inflate_cylinder(0.0, 0.0), m.occupied_mask())


def test_inflat_d_una_paret_real():
    """Paret a x = 5 m, de terra fins a 2,2 m (hesco_w), vista des de (0, 0, 2)."""
    m = VoxelMap3D()
    yy, zz = np.meshgrid(np.arange(-3.0, 3.0, 0.1), np.arange(0.0, 2.2, 0.1))
    paret = np.column_stack([np.full(yy.size, 5.05), yy.ravel(), zz.ravel()])
    m.update_rays([0.0, 0.0, 2.0], paret)
    inf = m.inflate_cylinder()
    def dins(x, y, z):
        (iz, iy, ix), _ = m.world_to_voxel([[x, y, z]])
        return bool(inf[iz[0], iy[0], ix[0]])
    assert dins(4.1, 0.0, 1.0) and not dins(3.9, 0.0, 1.0)   # 1,00 m davant la paret
    assert dins(5.1, 0.0, 2.8) and not dins(5.1, 0.0, 3.1)   # 0,75 m per sobre (capa 2,0–2,25)


# ------------------------------------------------------------ serialització

def test_to_grid_bytes_codis():
    m = VoxelMap3D()
    m.update_rays([0.1, 0.1, 2.1], [[3.1, 0.1, 2.1]])
    g = m.to_grid_bytes()
    assert g.dtype == np.uint8 and g.shape == m.shape and g.nbytes == 663_552
    def codi(x, y, z):
        return int(g[m.world_to_voxel([[x, y, z]])[0]][0])
    assert codi(1.1, 0.1, 2.1) == FREE
    assert codi(3.1, 0.1, 2.1) == OCCUPIED
    assert codi(5.1, 0.1, 2.1) == UNKNOWN
    assert int((g == OCCUPIED).sum()) == 1 and int((g == FREE).sum()) == 12


@pytest.mark.parametrize('tipus', ['bytes', 'array', 'ndarray'])
def test_grid_bytes_anada_i_tornada_sense_perdua(tipus):
    m = VoxelMap3D()
    rng = np.random.default_rng(1)
    hits = rng.uniform([-15, -15, 0], [15, 15, 6], size=(800, 3))
    m.update_rays([0.0, 0.0, 2.0], hits)
    g = m.to_grid_bytes()
    buf = {'bytes': g.tobytes(), 'array': array.array('B', g.tobytes()), 'ndarray': g}[tipus]
    m2 = VoxelMap3D.from_grid_bytes(buf, m.shape, m.origin, m.res)
    assert m2.shape == m.shape
    np.testing.assert_allclose(m2.origin, m.origin)
    np.testing.assert_array_equal(m2.to_grid_bytes(), g)
    np.testing.assert_array_equal(m2.inflate_cylinder(), m.inflate_cylinder())


def test_from_grid_bytes_mida_incorrecta():
    with pytest.raises(ValueError):
        VoxelMap3D.from_grid_bytes(bytes(100), (32, 144, 144), (-18, -18, -0.5), 0.25)


def test_occupied_points_son_els_centres():
    m = VoxelMap3D()
    _un_ocupat(m, 0.1, 0.1, 2.1)
    _un_ocupat(m, -5.0, 3.0, 1.0)
    p = m.occupied_points()
    assert p.dtype == np.float32 and p.shape == (2, 3)
    np.testing.assert_allclose(sorted(map(tuple, p)), [(-4.875, 3.125, 1.125),
                                                      (0.125, 0.125, 2.125)])


def test_metadades_layout_anada_i_tornada():
    dims = encode_grid_meta((32, 144, 144), (-18.0, -18.0, -0.5), 0.25)
    assert [(d[1], d[2]) for d in dims] == [(32, 663_552), (144, 20_736), (144, 144)]
    shape, origin, res = decode_grid_meta(dims)
    assert shape == (32, 144, 144) and origin == (-18.0, -18.0, -0.5) and res == 0.25
    with pytest.raises(ValueError):
        decode_grid_meta(dims[:2])


# ------------------------------------------------------------ rendiment (Ryzen 7 2700X)

def _millor_de(f, n=5):
    t = []
    for _ in range(n):
        t0 = time.perf_counter()
        f()
        t.append((time.perf_counter() - t0) * 1000.0)
    return min(t)


def test_rendiment_raycasting_2500_rajos():
    """< 25 ms per 2.500 rajos de 2–20 m (pla §3, pas 4)."""
    rng = np.random.default_rng(0)
    d = rng.normal(size=(2500, 3))
    d /= np.linalg.norm(d, axis=1, keepdims=True)
    o = np.array([0.0, 0.0, 2.0])
    hits = o + d * rng.uniform(2.0, 20.0, size=(2500, 1))
    m = VoxelMap3D()
    ms = _millor_de(lambda: m.update_rays(o, hits))
    print(f'\n  raycasting 2.500 rajos: {ms:.1f} ms')
    assert ms < 25.0


def test_rendiment_inflat():
    """< 15 ms per a l'inflat cilíndric 144 x 144 x 32 (pla §3, pas 4)."""
    m = VoxelMap3D()
    rng = np.random.default_rng(0)
    m.L.reshape(-1)[rng.choice(m.L.size, 5000, replace=False)] = m.l_max
    ms = _millor_de(m.inflate_cylinder)
    print(f'\n  inflat cilíndric: {ms:.1f} ms')
    assert ms < 15.0
