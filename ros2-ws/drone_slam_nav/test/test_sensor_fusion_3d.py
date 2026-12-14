"""Tests de la fusió LiDAR + radar en 2 capes (sensor_fusion_3d.py) i dels pesos d'update_rays."""
import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))

from drone_slam_nav import sensor_fusion_3d as sf  # noqa: E402
from drone_slam_nav.mmwave_core import (DEFAULT_RADAR, RADAR_ORIGIN,  # noqa: E402
                                        simulate_radar)
from drone_slam_nav.smoke_core import (DEFAULT_PARAMS, RETRO, NET, SmokeZone,  # noqa: E402
                                       degrade_scan, grid_directions)
from drone_slam_nav.voxel_map_3d import FREE, OCCUPIED, UNKNOWN, VoxelMap3D, logit  # noqa: E402

P = sf.merge_params()


def _vox(m, x, y, z):
    (iz, iy, ix), dins = m.world_to_voxel([[x, y, z]])
    assert dins[0]
    return iz[0], iy[0], ix[0]


def _L(m, x, y, z):
    return float(m.L[_vox(m, x, y, z)])


# ------------------------------------------------------------ paràmetres

def test_parametres_desconeguts_fallen():
    with pytest.raises(KeyError):
        sf.merge_params({'i_smoke': 40})
    assert sf.merge_params({'clear_margin': 1.5})['clear_margin'] == 1.5
    assert P['clear_margin'] >= 1.0               # D7: marge >= 1,0 m abans de r_radar


# ------------------------------------------------------------ detector de fum (LiDAR)

def test_range_image_i_no_finits():
    xyz = np.array([[3.0, 4.0, 0.0], [np.inf, 0, 0], [np.nan, 1, 1], [0, 0, 2.0]])
    r = sf.range_image(xyz, 2, 2)
    assert r.shape == (2, 2)
    assert r[0, 0] == pytest.approx(5.0) and r[1, 1] == pytest.approx(2.0)
    assert np.isinf(r[0, 1]) and np.isinf(r[1, 0])
    with pytest.raises(ValueError):
        sf.range_image(xyz, 3, 2)


def test_dispersio_superficie_llisa_zero_i_azimut_circular():
    r = np.full((3, 6), 5.0)
    r[:, 0] = 5.1                      # la columna 0 té de veïna la 5 (azimut circular)
    d = sf.local_dispersion(r)
    assert d[1, 3] == pytest.approx(0.0)
    assert d[1, 5] == pytest.approx(0.0)  # veïns 4 (5,0), 0 (5,1), amunt/avall (5,0): mediana 0
    assert d[1, 0] == pytest.approx(0.05)  # veïns 5,0 5,0 5,1 5,1 -> |Δ| 0,1 0,1 0 0: mediana 0,05


def test_dispersio_punt_aillat_o_no_finit_infinita():
    r = np.full((3, 3), np.inf)
    r[1, 1] = 4.0
    d = sf.local_dispersion(r)
    assert np.isinf(d[1, 1])            # cap veí finit
    assert np.isinf(d[0, 0])            # el punt mateix no és finit


def test_classificacio_clean_low_smoke():
    inten = np.array([200.0, 20.0, 20.0, np.nan, 44.9, 45.0])
    disp = np.array([5.0, 0.05, 0.8, 0.05, np.inf, 0.9])
    c = sf.classify_points(inten, disp, P)
    assert list(c) == [sf.CLEAN, sf.LOW, sf.SMOKE, sf.LOW, sf.SMOKE, sf.CLEAN]


def test_sense_senyal_d_intensitat_no_classifica():
    """Núvol cru de Gazebo (intensitat 0, D1): no s'ha de prendre el món sencer per fum."""
    assert not sf.has_intensity_signal(np.zeros(1000), P)
    assert sf.has_intensity_signal(np.r_[np.full(800, 200.0), np.full(200, 15.0)], P)
    assert not sf.has_intensity_signal(np.zeros(0), P)
    rng = np.random.default_rng(0)
    xyz = rng.normal(0, 5, (16 * 360, 3))
    c, usada = sf.classify_cloud(xyz, np.zeros(16 * 360), 16, 360, P)
    assert not usada and (c == sf.CLEAN).all()
    c, usada = sf.classify_cloud(xyz[:100], np.zeros(100), 1, 100, P)   # no ordenat
    assert not usada and (c == sf.CLEAN).all()


def test_pesos_dels_impactes():
    w = sf.hit_weights(np.array([sf.CLEAN, sf.LOW, sf.SMOKE]), P)
    assert w.dtype == np.float32
    assert list(w) == pytest.approx([1.0, 1.0, P['w_smoke']])


# ------------------------------------------------------------ update_rays amb pesos

def test_update_rays_sense_pesos_identic_a_la_5c():
    rng = np.random.default_rng(3)
    pts = rng.uniform(-8, 8, (500, 3))
    pts[:, 2] = rng.uniform(0, 5, 500)
    a, b = VoxelMap3D(), VoxelMap3D()
    o = [0.0, 0.0, 2.0]
    ra = a.update_rays(o, pts)
    rb = b.update_rays(o, pts, hit_weight=np.ones(500))
    assert ra == rb
    assert np.array_equal(a.L, b.L) and np.array_equal(a.observed, b.observed)


def test_impacte_feble_no_guanya_al_raig_lliure():
    m = VoxelMap3D()
    o = [0.0, 0.0, 2.0]
    # punt feble a x = 3 i un raig fort que hi passa pel mateix vòxel fins a x = 6
    pts = np.array([[3.1, 0.1, 2.1], [6.1, 0.1, 2.1]])
    m.update_rays(o, pts, hit_weight=[0.05, 1.0])
    assert _L(m, 3.1, 0.1, 2.1) == pytest.approx(m.l_miss)
    assert _L(m, 6.1, 0.1, 2.1) == pytest.approx(m.l_hit)
    # sol, el feble només suma l_hit · 0,05
    m2 = VoxelMap3D()
    m2.update_rays(o, pts[:1], hit_weight=[0.05])
    assert _L(m2, 3.1, 0.1, 2.1) == pytest.approx(m2.l_hit * 0.05, rel=1e-5)
    with pytest.raises(ValueError):
        m2.update_rays(o, pts, hit_weight=[1.0])


# ------------------------------------------------------------ mapa de dues capes

def test_fusio_sense_radar_ni_classes_igual_que_5c():
    rng = np.random.default_rng(4)
    pts = rng.uniform(-8, 8, (800, 3))
    pts[:, 2] = rng.uniform(0, 5, 800)
    f, m = sf.FusionMap3D(), VoxelMap3D()
    f.integrate_lidar([0, 0, 2.0], pts)
    m.update_rays([0, 0, 2.0], pts)
    assert np.array_equal(f.to_grid_bytes(), m.to_grid_bytes())
    assert np.array_equal(f.occupied_points(), m.occupied_points())
    assert f.suspect_count() == 0


def test_comptador_de_sospita():
    f = sf.FusionMap3D()
    o = [0.0, 0.0, 2.0]
    p = np.array([[4.1, 0.1, 2.1]])
    for k in range(6):
        f.integrate_lidar(o, p, classes=[sf.LOW])
    assert f.suspect[_vox(f.lidar, 4.1, 0.1, 2.1)] == P['s_max']
    f.integrate_lidar(o, p, classes=[sf.CLEAN])       # un impacte net el protegeix
    assert f.suspect[_vox(f.lidar, 4.1, 0.1, 2.1)] == 0


def test_radar_a_map_amb_origen_d3():
    pts = np.array([[5.0, 0.0, 0.33]])
    out, o = sf.radar_to_map(pts, np.eye(3), [1.0, 2.0, 2.0])
    assert out[0] == pytest.approx([6.0, 2.0, 2.33])
    assert o == pytest.approx([1.0, 2.0, 2.33])
    # gir de 90° (yaw): el davant del dron mira al nord
    R = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1.0]])
    out, o = sf.radar_to_map(pts, R, [0, 0, 2.0])
    assert out[0] == pytest.approx([0.0, 5.0, 2.33])
    # roll de 90°: l'origen del radar (0,33 m amunt) es gira amb el dron
    c = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0.0]])
    _, o = sf.radar_to_map(pts, c, [0, 0, 2.0], origin_body=RADAR_ORIGIN)
    assert o == pytest.approx([0.0, -0.33, 2.0])


def test_radar_ignora_terra_lluny_i_no_finits():
    o = np.array([0.0, 0.0, 2.33])
    pts = np.array([[9.0, 0, 0.05],      # terra (franja −15..−5°)
                    [20.0, 0, 2.0],      # fora d'abast
                    [np.nan, 0, 2.0],
                    [6.0, 1.0, 1.5]])
    assert list(sf.radar_keep_mask(pts, o, P)) == [False, False, False, True]


def test_radar_confirma_amb_dues_deteccions_i_no_amb_una():
    f = sf.FusionMap3D()
    o = [0.0, 0.0, 2.33]
    eco = np.array([[8.1, 0.1, 2.1]])
    f.integrate_radar(o, eco)
    assert not f.radar_confirmed_mask()[_vox(f.lidar, 8.1, 0.1, 2.1)]   # un eco fals sol: no
    f.integrate_radar(o, eco)
    assert f.radar_confirmed_mask()[_vox(f.lidar, 8.1, 0.1, 2.1)]       # 2 × 0,65 = 1,3 > 0,85
    assert len(f.radar_confirmed_points()) == 1


def test_histeresi_de_la_confirmacio_del_radar():
    f = sf.FusionMap3D()
    v = _vox(f.lidar, 8.1, 0.1, 2.1)
    f.integrate_radar([0, 0, 2.33], [[8.1, 0.1, 2.1]])
    f.integrate_radar([0, 0, 2.33], [[8.1, 0.1, 2.1]])          # L_radar 1,30: confirmat
    assert f.radar_confirmed_mask()[v]
    f.radar.L[v] = 0.5                       # baixa per sota de 0,85 però per sobre de 0,0
    f._conf_dirty = True
    assert f.radar_confirmed_mask()[v]       # continua confirmat (histèresi)
    f.radar.L[v] = -0.1
    f._conf_dirty = True
    assert not f.radar_confirmed_mask()[v]


def test_lidar_cec_no_esborra_obstacle_confirmat_pel_radar():
    f = sf.FusionMap3D()
    v = _vox(f.lidar, 8.1, 0.1, 2.1)
    f.lidar.L[v] = 0.0                            # el LiDAR no hi arriba (fum): no ho sap
    for _ in range(3):
        f.integrate_radar([0, 0, 2.33], [[8.1, 0.1, 2.1]])
    assert f.fused_L()[v] > logit(0.65)
    assert f.to_grid_bytes()[v] == OCCUPIED


def test_veto_del_lidar_net_clarament_lliure():
    """DIARI §56: el feix del radar taca per sobre dels obstacles; si el LiDAR NET hi veu lliure,
    el radar no hi posa obstacle. Si el vòxel és sospitós de fum, el LiDAR no pot vetar."""
    f = sf.FusionMap3D()
    v = _vox(f.lidar, 8.1, 0.1, 2.1)
    f.lidar.L[v] = P['l_lidar_free_veto']         # 3 rajos nets hi han passat
    for _ in range(3):
        f.integrate_radar([0, 0, 2.33], [[8.1, 0.1, 2.1]])
    assert not f.radar_confirmed_mask()[v]
    assert f.to_grid_bytes()[v] == FREE
    f.suspect[v] = 1
    assert f.radar_confirmed_mask()[v]
    assert f.to_grid_bytes()[v] == OCCUPIED


def test_ecos_compatibles_amb_el_terra():
    o = np.array([0.0, 0.0, 2.33])
    pts = np.array([[9.0, 0.0, 0.6],      # el −11,1°; el terra a 9 m és a −15,0°: 3,9° < 9° -> terra
                    [7.4, 0.0, 1.5],      # el −6,4°; terra a −18,4°: 12° > 9° -> obstacle
                    [1.5, 0.0, 2.0],      # més a prop que h: el raig no pot tocar el terra
                    [9.0, 0.0, 3.5]])     # per sobre de l'horitzó
    assert list(sf.radar_ground_mask(pts, o, P)) == [True, False, False, False]
    assert list(sf.radar_keep_mask(pts, o, P)) == [False, True, True, True]
    # amb el dron a terra (h = 0,33 m) gairebé tot és compatible amb el terra (preu honest)
    assert sf.radar_ground_mask([[7.4, 0.0, 1.0]], [0, 0, 0.33], P)[0]


def test_fov_del_radar_a_base_link():
    pts = np.array([[5.0, 0.0, 0.33],                       # davant
                    [5.0, 5.0 * math.tan(math.radians(61)), 0.33],   # 61° d'azimut
                    [5.0, 0.0, 0.33 + 5.0 * math.tan(math.radians(16))],  # 16° d'elevació
                    [-5.0, 0.0, 0.33]])                    # darrere
    assert list(sf.radar_fov_mask(pts, P)) == [True, False, False, False]


def test_ray_clearing_nomes_sospitosos_i_amb_marge_d7():
    f = sf.FusionMap3D()
    o = np.array([0.0, 0.0, 2.125])
    fum, pilar, prop = (4.1, 0.0, 2.125), (5.6, 0.0, 2.125), (7.6, 0.0, 2.125)
    for p, s in ((fum, 2), (pilar, 0), (prop, 2)):
        f.lidar.L[_vox(f.lidar, *p)] = 2.0
        f.suspect[_vox(f.lidar, *p)] = s
    n = f.ray_clear(o, np.array([[8.3, 0.0, 2.125]]))      # r_radar = 8,3 m: neteja fins a 7,3
    assert n >= 1
    assert _L(f.lidar, *fum) == pytest.approx(2.0 - P['clear_step'])   # sospitós: netejat
    assert _L(f.lidar, *pilar) == pytest.approx(2.0)                   # net (S = 0): intacte
    assert _L(f.lidar, *prop) == pytest.approx(2.0)                    # dins del marge d'1 m


def test_espai_lliure_del_radar_nomes_rebaixa_vòxels_sospitosos():
    f = sf.FusionMap3D()
    a, b = _vox(f.lidar, 4.1, 0.0, 2.125), _vox(f.lidar, 4.1, 0.0, 2.125)
    f.lidar.L[a] = 1.0
    f.radar.L[a] = -2.0
    f.radar_used = True
    f._conf_dirty = True
    assert f.fused_L()[a] == pytest.approx(1.0)               # vòxel no sospitós: igual
    f.suspect[b] = 1
    assert f.fused_L()[b] == pytest.approx(1.0 - 0.35 * 2.0)  # sospitós: 1,0 − 0,70


def test_graella_nomes_codis_5c_i_lliure_vist_pel_radar():
    f = sf.FusionMap3D()
    f.integrate_radar([0, 0, 2.33], [[10.1, 0.1, 2.1]] * 1)
    g = f.to_grid_bytes()
    assert set(np.unique(g)) <= {UNKNOWN, FREE, OCCUPIED}
    assert g[_vox(f.lidar, 5.0, 0.05, 2.2)] == FREE            # només el radar hi ha passat


def test_count_in_box():
    pts = np.array([[0, 0, 0], [1, 1, 1], [2, 2, 2.0]])
    assert sf.count_in_box(pts, [0.5, 0.5, 0.5], [2, 2, 2]) == 2


# ------------------------------------------------------------ escena: mur darrere d'una cortina

WALL = ((7.4, -2.14, 0.0), (8.4, 2.14, 2.2))          # com hesco_w, però a l'est (x positiva)
CURTAIN = SmokeZone('cortina', 5.7, 0.0, 1.6, 0.9, 4.0, 2.0, 0.0, 1.0, 1.0)
PHANTOM_BOX = ((4.7, -4.0, 0.3), (6.7, 4.0, 3.6))
WALL_BOX = ((7.2, -2.2, 0.3), (8.6, 2.2, 2.3))


def _escombrada_neta(origin, dirs, caixes=(WALL,)):
    """Distàncies d'un LiDAR anivellat a `origin` contra caixes alineades + el terra (z = 0)."""
    t = np.full(len(dirs), np.inf)
    avall = dirs[:, 2] < -1e-6
    t[avall] = -origin[2] / dirs[avall, 2]
    for caixa in caixes:
        lo, hi = np.array(caixa[0]), np.array(caixa[1])
        with np.errstate(divide='ignore', invalid='ignore'):
            t1, t2 = (lo - origin) / dirs, (hi - origin) / dirs
        tmin = np.nanmax(np.minimum(t1, t2), axis=1)
        tmax = np.nanmin(np.maximum(t1, t2), axis=1)
        toca = (tmax >= tmin) & (tmin > 0) & (tmin < t)
        t[toca] = tmin[toca]
    t[(t < 0.5) | (t > 30.0)] = np.inf
    return t


def _escena(use_radar, classifica, n=12, seed=5):
    rng = np.random.default_rng(seed)
    dirs = grid_directions(16, 360)
    base = np.array([0.0, 0.0, 2.0])
    o_lidar = base + RADAR_ORIGIN
    f = sf.FusionMap3D()
    for _ in range(n):
        r = _escombrada_neta(o_lidar, dirs)
        rn, inten, codi, _ = degrade_scan(r, dirs, np.eye(3), o_lidar, [CURTAIN],
                                          DEFAULT_PARAMS, rng)
        xyz = dirs * rn[:, None]
        cl, usada = sf.classify_cloud(xyz, inten, 16, 360, P)
        assert usada
        fin = np.isfinite(rn)
        f.integrate_lidar(o_lidar, xyz[fin] + o_lidar, cl[fin] if classifica else None)
        if use_radar:
            net = dirs * r[:, None]
            for _ in range(5):          # radar a 10 Hz, mapa a 2 Hz
                det = simulate_radar(net, np.zeros(3), DEFAULT_RADAR, rng)
                xyz_r = det['xyz'][sf.radar_fov_mask(det['xyz'], P)]
                pm, om = sf.radar_to_map(xyz_r, np.eye(3), base)
                f.integrate_radar(om, pm)
    return f, codi, cl


def test_escena_detector_de_fum_separa_retrodispersio_de_parets():
    _, codi, cl = _escena(False, True, n=1)
    retro, net = codi == RETRO, codi == NET
    assert retro.sum() > 50
    assert np.mean(cl[retro] == sf.SMOKE) > 0.80       # la majoria de punts de fum, detectats
    assert np.mean(cl[net] == sf.CLEAN) == 1.0         # cap punt net pres per fum


def test_escena_ab_mur_fantasma_i_mur_real():
    """A: LiDAR sol (5c) -> mur fantasma a la cortina. B: fusió -> fantasma netejat, mur real vist.

    Mesurat (llavors 5/6/7, 12 escombrades): sense fum 0 fantasmes i 144 vòxels de mur;
    A 642–673 fantasmes, mur 118–120; B 39–52 fantasmes, mur 99–106 (92–97 confirmats pel radar).
    """
    fa, _, _ = _escena(False, False)
    fb, _, _ = _escena(True, True)
    occ_a, occ_b = fa.occupied_points(), fb.occupied_points()
    fant_a = sf.count_in_box(occ_a, *PHANTOM_BOX)
    fant_b = sf.count_in_box(occ_b, *PHANTOM_BOX)
    assert fant_a > 300
    assert fant_b <= 0.12 * fant_a
    assert sf.count_in_box(fb.radar_confirmed_points(), *WALL_BOX) > 50
    assert sf.count_in_box(occ_b, *WALL_BOX) >= 80
    assert fb.n_cleared > 0


def test_escena_pilar_prim_no_l_esborra_el_radar_d7():
    """Pilar de 0,6 m (com building_frame_e) a 5 m davant d'un mur a 9 m, aire net, 12 escombrades
    amb 5 de radar cadascuna: el pilar ha de continuar ocupat al mapa fusionat."""
    pilar = ((5.0, -0.3, 0.0), (5.6, 0.3, 3.4))
    mur = ((9.0, -4.0, 0.0), (10.0, 4.0, 3.0))
    rng = np.random.default_rng(11)
    dirs = grid_directions(16, 360)
    base = np.array([0.0, 0.0, 2.0])
    o_lidar = base + RADAR_ORIGIN
    f = sf.FusionMap3D()
    for _ in range(12):
        r = _escombrada_neta(o_lidar, dirs, (pilar, mur))
        rn, inten, _, _ = degrade_scan(r, dirs, np.eye(3), o_lidar, [], DEFAULT_PARAMS, rng)
        xyz = dirs * rn[:, None]
        cl, usada = sf.classify_cloud(xyz, inten, 16, 360, P)
        assert usada and (cl[np.isfinite(rn)] == sf.CLEAN).mean() > 0.99
        fin = np.isfinite(rn)
        f.integrate_lidar(o_lidar, xyz[fin] + o_lidar, cl[fin])
        for _ in range(5):
            det = simulate_radar(dirs * r[:, None], np.zeros(3), DEFAULT_RADAR, rng)
            xyz_r = det['xyz'][sf.radar_fov_mask(det['xyz'], P)]
            pm, om = sf.radar_to_map(xyz_r, np.eye(3), base)
            f.integrate_radar(om, pm)
    cara = ((4.9, -0.4, 1.0), (5.3, 0.4, 3.0))       # cara del pilar que veu el LiDAR
    n_lidar = sf.count_in_box(f.lidar.occupied_points(), *cara)
    assert n_lidar >= 10
    assert sf.count_in_box(f.occupied_points(), *cara) == n_lidar
    assert f.n_cleared == 0
