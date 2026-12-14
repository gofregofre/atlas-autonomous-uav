"""Tests del planificador 3D (planner_3d.py): A* 3D en 2 passades, línia de visió, simplificació,
B-spline verificada i camí complet, sobre la geometria REAL de config/obstacles.yaml.

Els escenaris rasteritzen les caixes d'obstacles.yaml a la graella del mapa 3D (144 × 144 × 32 a
0,25 m, origen (−18, −18, −0,5)): un vòxel és ocupat si la caixa el toca. Terra ocupat a z 0..0,25 m.
Fons LLIURE = mapa conegut (com després d'un vol); fons DESCONEGUT = com el mapa de la prova 7a fet
des de terra (DIARI §43, §44).
"""
import functools
import heapq
import itertools
import math
import os
import sys
import time

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))

from drone_slam_nav.obstacles import all_world_boxes, load_obstacles  # noqa: E402
from drone_slam_nav.planner_3d import (a_star_3d, densify_path, ijk_to_xyz,  # noqa: E402
                                       line_of_sight_3d, line_voxels_3d, nearest_free_voxel_3d,
                                       octile_3d, path_clear_3d, path_yaws_3d,
                                       horizontal_mask_3d,
                                       pending_path_clear_3d, plan_path_3d, planning_mask,
                                       simplify_path_3d, smooth_path_3d, xyz_to_ijk, z_limits_k)
from drone_slam_nav.voxel_map_3d import FREE, OCCUPIED, UNKNOWN, VoxelMap3D  # noqa: E402

CONFIG = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'config', 'obstacles.yaml')
SHAPE = (32, 144, 144)
ORIGIN = np.array([-18.0, -18.0, -0.5])
RES = 0.25
ZK = (6, 24)          # capes permeses: z 1,0..5,5 m


def _ijk(x, y, z):
    return xyz_to_ijk((x, y, z), ORIGIN, RES)


def _rasteritza(caixes):
    """Màscara (nz, ny, nx) dels vòxels que toca alguna caixa (Box d'obstacles.py, amb yaw)."""
    occ = np.zeros(SHAPE, dtype=bool)
    nz, ny, nx = SHAPE
    for b in caixes:
        c, s = math.cos(b.yaw), math.sin(b.yaw)
        hx, hy = b.sx / 2 + RES / 2, b.sy / 2 + RES / 2      # + mig vòxel: "la caixa el toca"
        rx, ry = abs(c) * hx + abs(s) * hy, abs(s) * hx + abs(c) * hy
        i0 = max(0, int(math.floor((b.x - rx - ORIGIN[0]) / RES)))
        i1 = min(nx, int(math.ceil((b.x + rx - ORIGIN[0]) / RES)) + 1)
        j0 = max(0, int(math.floor((b.y - ry - ORIGIN[1]) / RES)))
        j1 = min(ny, int(math.ceil((b.y + ry - ORIGIN[1]) / RES)) + 1)
        k0 = max(0, int(math.floor((b.z0 - RES / 2 - ORIGIN[2]) / RES)))
        k1 = min(nz, int(math.ceil((b.z0 + b.sz + RES / 2 - ORIGIN[2]) / RES)) + 1)
        if i0 >= i1 or j0 >= j1 or k0 >= k1:
            continue
        X, Y = np.meshgrid(ORIGIN[0] + (np.arange(i0, i1) + 0.5) * RES - b.x,
                           ORIGIN[1] + (np.arange(j0, j1) + 0.5) * RES - b.y)
        dins_xy = (np.abs(c * X + s * Y) <= hx) & (np.abs(-s * X + c * Y) <= hy)
        zs = ORIGIN[2] + (np.arange(k0, k1) + 0.5) * RES
        dins_z = (zs >= b.z0 - RES / 2) & (zs <= b.z0 + b.sz + RES / 2)
        occ[k0:k1, j0:j1, i0:i1] |= dins_z[:, None, None] & dins_xy[None, :, :]
    return occ


@functools.lru_cache(maxsize=None)
def _escenari(noms, fons=FREE, r_z=0.70):
    """(grid uint8, inflat bool) amb els obstacles `noms` (tupla, o None = tots) i terra ocupat.

    r_z: 0,70 als tests antics (pla 7a); 1,0 és el valor del node (planner_3d_node).

    Compartit entre tests (memòria cau): NO modificar els arrays retornats.
    """
    caixes = all_world_boxes(load_obstacles(CONFIG))
    noms = sorted(caixes) if noms is None else noms
    occ = _rasteritza([b for n in noms for b in caixes[n]])
    occ[2] = True                                   # terra: z 0..0,25 m
    g = np.full(SHAPE, fons, dtype=np.uint8)
    g[occ] = OCCUPIED
    inf = VoxelMap3D.from_grid_bytes(g, SHAPE, ORIGIN, RES).inflate_cylinder(0.90, r_z)
    return g, inf


def _pla(noms, start, goal, fons=FREE, r_z=0.70, **kw):
    g, inf = _escenari(noms, fons, r_z)
    return plan_path_3d(g, ORIGIN, RES, start, goal, inflated=inf, **kw)


def _millor_ms(f, n=3):
    t = []
    for _ in range(n):
        t0 = time.perf_counter()
        f()
        t.append((time.perf_counter() - t0) * 1000.0)
    return min(t)


def _buit(fons=FREE):
    return np.full(SHAPE, fons, dtype=np.uint8), np.zeros(SHAPE, dtype=bool)


# ------------------------------------------------------------ coordenades i heurística

def test_capes_z_del_pla():
    assert z_limits_k(-0.5, 0.25, 1.0, 5.5) == ZK
    z = ijk_to_xyz([(6, 0, 0), (23, 0, 0)], ORIGIN, RES)[:, 2]
    assert z.tolist() == [1.125, 5.375]              # tot el vòxel dins de [1,0, 5,5] m


def test_xyz_ijk_anada_i_tornada():
    for ijk in [(0, 0, 0), (10, 72, 30), (31, 143, 143)]:
        assert xyz_to_ijk(ijk_to_xyz([ijk], ORIGIN, RES)[0], ORIGIN, RES) == ijk
    assert _ijk(0.0, 0.0, 2.0) == (10, 72, 72)


@pytest.mark.parametrize('w_z', [1.0, 1.4])
def test_octile_3d_es_la_distancia_exacta_de_la_graella(w_z):
    """Comparada amb un Dijkstra de 26 veïns sobre una graella buida 13 × 13 × 13."""
    R = 6
    dist = {(0, 0, 0): 0.0}
    cua = [(0.0, (0, 0, 0))]
    while cua:
        d, p = heapq.heappop(cua)
        if d > dist[p]:
            continue
        for dx, dy, dz in itertools.product((-1, 0, 1), repeat=3):
            q = (p[0] + dx, p[1] + dy, p[2] + dz)
            if q == p or max(map(abs, q)) > R:
                continue
            nd = d + math.sqrt(dx * dx + dy * dy + (w_z * dz) ** 2)
            if nd < dist.get(q, math.inf):
                dist[q] = nd
                heapq.heappush(cua, (nd, q))
    err = max(abs(d - octile_3d(*q, w_z=w_z)) for q, d in dist.items())
    assert err < 1e-9


# ------------------------------------------------------------ A* 3D

def test_a_star_recta_en_espai_lliure():
    g, inf = _buit()
    st = {}
    cami = a_star_3d(g, inf, (10, 72, 60), (10, 72, 80), stats=st)
    assert cami == [(10, 72, x) for x in range(60, 81)]
    assert st['passada'] == 1 and st['expansions'] <= 25     # heurística exacta: gairebé recte


def test_a_star_inici_igual_a_objectiu():
    g, inf = _buit()
    assert a_star_3d(g, inf, (10, 72, 72), (10, 72, 72)) == [(10, 72, 72)]


def test_a_star_extrems_prohibits_retornen_buit_de_seguida():
    g, inf = _buit()
    inf = inf.copy()
    inf[10, 72, 80] = True
    st = {}
    assert a_star_3d(g, inf, (10, 72, 60), (10, 72, 80), stats=st) == []
    assert st['motiu'] == 'objectiu_bloquejat' and st['ms'] < 10.0
    assert a_star_3d(g, inf, (2, 72, 60), (10, 72, 70), stats=st) == []    # a terra (capa 2)
    assert st['motiu'] == 'inici_bloquejat'


def test_a_star_no_talla_cantonades():
    """Dos vòxels prohibits que es toquen per una aresta fan paret: no s'hi passa en diagonal."""
    g, inf = _buit()
    inf = inf.copy()
    inf[10, 50, 51] = inf[10, 51, 50] = True
    cami = a_star_3d(g, inf, (10, 50, 50), (10, 51, 51))
    assert len(cami) > 2
    assert all(line_of_sight_3d(inf, a, b) for a, b in zip(cami[:-1], cami[1:]))


def test_hesco_w_el_cami_puja_per_sobre():
    """Mur de gabions de 2,2 m (x −7,94..−6,86, y −3,64..0,64): sobrevol a 2,9–3,5 m (pla 7a)."""
    pts, info = _pla(('hesco_w',), (0.0, 0.0, 2.0), (-10.0, -1.5, 2.0))
    assert pts is not None and info['astar']['passada'] == 1
    sobre = pts[(pts[:, 0] > -7.94) & (pts[:, 0] < -6.86)]
    assert len(sobre) > 0
    assert 2.2 + 0.70 <= sobre[:, 2].min() and sobre[:, 2].max() <= 3.5
    assert -3.64 < sobre[:, 1].min() and sobre[:, 1].max() < 0.64      # per sobre, no pel costat
    assert all(1.0 <= z <= 5.5 for z in pts[:, 2])


def test_llosa_de_building_frame_e_hi_passa_per_sota():
    """Llosa a 3,4 m entre 2 pilars (y −3,5 i 0,5): el camí hi passa per sota, a ~2 m (pla 7a)."""
    pts, info = _pla(('building_frame_e',), (0.0, 0.0, 2.0), (10.0, -1.5, 2.0))
    assert pts is not None
    sota = pts[(pts[:, 0] > 6.9) & (pts[:, 0] < 9.5)]
    assert len(sota) > 0
    assert 1.8 <= sota[:, 2].min() and sota[:, 2].max() <= 3.4 - 0.70     # per sota de la llosa
    assert -2.3 <= sota[:, 1].min() and sota[:, 1].max() <= -0.7          # entre els pilars inflats


def test_hesco_w_amb_r_z_1_0_del_node_tambe_hi_passa_per_sobre():
    """Amb R_z 1,0 m (planner_3d_node): sobrevol a >= 2,2 + 1,0 m i dins de z_max."""
    pts, info = _pla(('hesco_w',), (0.0, 0.0, 2.0), (-10.0, -1.5, 2.0), r_z=1.0)
    assert pts is not None and info['motiu'] is None
    sobre = pts[(pts[:, 0] > -7.94) & (pts[:, 0] < -6.86)]
    assert len(sobre) > 0
    assert 2.2 + 1.0 <= sobre[:, 2].min() and sobre[:, 2].max() <= 5.5
    assert -3.64 < sobre[:, 1].min() and sobre[:, 1].max() < 0.64      # per sobre, no pel costat


def test_llosa_de_building_frame_e_amb_r_z_1_0_hi_passa_per_sota():
    """Amb R_z 1,0 m (planner_3d_node): encara hi cap per sota de la llosa de 3,4 m (z <= 2,4 m)."""
    pts, info = _pla(('building_frame_e',), (0.0, 0.0, 2.0), (10.0, -1.5, 2.0), r_z=1.0)
    assert pts is not None and info['motiu'] is None
    sota = pts[(pts[:, 0] > 6.9) & (pts[:, 0] < 9.5)]
    assert len(sota) > 0
    assert 1.0 <= sota[:, 2].min() and sota[:, 2].max() <= 3.4 - 1.0      # per sota de la llosa
    assert -2.3 <= sota[:, 1].min() and sota[:, 1].max() <= -0.7          # entre els pilars inflats


def test_containers_e_de_5_2_m_els_voreja_horitzontalment():
    """Dos contenidors apilats (5,18 m + inflat > 5,5 m): el camí els voreja i no puja."""
    pts, _ = _pla(('containers_e',), (8.5, -9.5, 2.0), (14.5, -1.0, 2.0))
    assert pts is not None
    assert pts[:, 2].max() < 2.5
    assert pts[:, 1].min() < -7.1 - 0.9            # passa per l'extrem sud (y −7,1) + inflat


def test_w_z_decideix_entre_sobrevolar_i_vorejar():
    """Mur de 3,0 m d'alt i 4 m de llarg: amb w_z 1,0 hi passa per sobre, amb 1,4 el voreja."""
    g = np.full(SHAPE, FREE, dtype=np.uint8)
    a, b = _ijk(0.0, -2.0, 0.0), _ijk(0.0, 2.0, 3.0)
    g[2:b[0] + 1, a[1]:b[1] + 1, a[2]] = OCCUPIED
    inf = VoxelMap3D.from_grid_bytes(g, SHAPE, ORIGIN, RES).inflate_cylinder(0.90, 0.70)
    sobre, _ = plan_path_3d(g, ORIGIN, RES, (-5, 0, 2.0), (5, 0, 2.0), inflated=inf, w_z=1.0)
    voreja, _ = plan_path_3d(g, ORIGIN, RES, (-5, 0, 2.0), (5, 0, 2.0), inflated=inf, w_z=1.4)
    assert sobre[:, 2].max() > 3.0 + 0.70 and np.abs(sobre[:, 1]).max() < 0.5
    assert voreja[:, 2].max() < 2.5 and np.abs(voreja[:, 1]).max() > 2.0 + 0.90


def _passadis():
    """Tot desconegut menys un passadís CONEGUT 0 -> (0, 3) -> (10, 3) -> (10, 0) a z 1,75–2,25 m.

    Recte pel desconegut: 10 m × 2,5 = 25,0. Pel passadís: 16 m × 1,36 = 21,7 (més barat).
    """
    g = np.full(SHAPE, UNKNOWN, dtype=np.uint8)
    z0, z1 = _ijk(0, 0, 1.75)[0], _ijk(0, 0, 2.25)[0] + 1
    for x0, x1, y0, y1 in [(-0.5, 0.5, -0.5, 3.5), (-0.5, 10.5, 2.5, 3.5), (9.5, 10.5, -0.5, 3.5)]:
        a, b = _ijk(x0, y0, 2.0), _ijk(x1, y1, 2.0)
        g[z0:z1, a[1]:b[1] + 1, a[2]:b[2] + 1] = FREE
    return g


def test_k_unknown_prefereix_el_passadis_conegut():
    g = _passadis()
    inf = np.zeros(SHAPE, dtype=bool)
    st = {}
    cami = a_star_3d(g, inf, _ijk(0, 0, 2.0), _ijk(10, 0, 2.0), stats=st)
    assert st['passada'] == 1
    assert max(iy for _, iy, _ in cami) >= _ijk(0, 2.5, 0)[1]          # entra al passadís
    recte = a_star_3d(g, inf, _ijk(0, 0, 2.0), _ijk(10, 0, 2.0), k_unknown=0.0)
    assert max(iy for _, iy, _ in recte) <= _ijk(0, 0.5, 0)[1]          # sense K_unk: recte


def test_segona_passada_quan_el_mapa_es_desconegut():
    """Com la prova 7a des de terra: la 1a passada s'esgota (2.500) i la 2a troba el camí (DIARI §44)."""
    g, inf = _escenari(None, UNKNOWN)
    pts, info = plan_path_3d(g, ORIGIN, RES, (0.0, 0.0, 0.2), (-10.0, -1.5, 2.0), inflated=inf)
    st = info['astar']
    assert pts is not None
    assert st['passada'] == 2 and st['expansions_1'] == 2500 and st['expansions_2'] <= 2500
    sobre = pts[(pts[:, 0] > -7.94) & (pts[:, 0] < -6.86)]
    assert sobre[:, 2].min() >= 2.9
    ms = _millor_ms(lambda: plan_path_3d(g, ORIGIN, RES, (0.0, 0.0, 0.2), (-10.0, -1.5, 2.0),
                                         inflated=inf))
    print(f'\n  7a sintètica (tot desconegut, dron a terra): {ms:.1f} ms')
    assert ms < 60.0


def test_laberint_tancat_retorna_buit_sense_bloquejar_se():
    """Caixa tancada de 60.000 vòxels lliures i l'objectiu fora: [] en < 70 ms (pla, pas 6)."""
    g, inf = _buit()
    inf = inf.copy()
    inf[6:24, 40:100, 40:100] = True
    inf[6:24, 41:99, 41:99] = False
    st = {}
    t0 = time.perf_counter()
    assert a_star_3d(g, inf, (10, 70, 70), (10, 120, 120), stats=st) == []
    ms = (time.perf_counter() - t0) * 1000.0
    print(f"\n  laberint tancat: {ms:.1f} ms, {st['expansions']} expansions ({st['motiu']})")
    assert st['motiu'] in ('max_expansions', 'temps') and st['expansions'] <= 5000
    assert ms < 70.0


def test_el_pressupost_de_temps_talla_la_cerca():
    g, inf = _buit()
    inf = inf.copy()
    inf[6:24, 40:100, 40:100] = True
    inf[6:24, 41:99, 41:99] = False
    st = {}
    t0 = time.perf_counter()
    assert a_star_3d(g, inf, (10, 70, 70), (10, 120, 120), max_expansions=10 ** 7,
                     time_budget_ms=20.0, stats=st) == []
    assert st['motiu'] == 'temps' and (time.perf_counter() - t0) * 1000.0 < 30.0


# ------------------------------------------------------------ línia de visió i simplificació

def test_line_voxels_eix_i_diagonal_pura():
    vox, cant = line_voxels_3d((5, 5, 5), (5, 5, 9))
    assert vox == [(5, 5, x) for x in range(5, 10)] and cant == []
    vox, cant = line_voxels_3d((0, 0, 0), (3, 3, 3))
    assert vox == [(k, k, k) for k in range(4)]
    assert len(cant) == 3 * 6          # 3 vèrtexs travessats × 6 vòxels tocats per la punta


def test_line_voxels_es_simetric():
    rng = np.random.default_rng(1)
    for _ in range(300):
        a, b = (tuple(int(v) for v in rng.integers(0, 12, 3)) for _ in range(2))
        v1, c1 = line_voxels_3d(a, b)
        v2, c2 = line_voxels_3d(b, a)
        assert v1 == v2[::-1] and set(c1) == set(c2)
        # Vòxels consecutius: com a molt 1 pas per eix (camí connex).
        assert all(max(abs(p - q) for p, q in zip(s, t)) == 1 for s, t in zip(v1[:-1], v1[1:]))


def test_line_of_sight_lliure_bloquejat_i_fora_del_mapa():
    inf = np.zeros((8, 8, 8), dtype=bool)
    assert line_of_sight_3d(inf, (1, 1, 1), (6, 5, 2))
    inf[3, 3, 1] = True
    assert not line_of_sight_3d(inf, (1, 1, 1), (5, 5, 1))
    assert not line_of_sight_3d(inf, (1, 1, 1), (1, 1, 8))           # surt de la graella


def test_line_of_sight_no_talla_cantonades():
    """Un sol vòxel prohibit tocat per l'aresta (o el vèrtex) ja talla la visió."""
    inf = np.zeros((8, 8, 8), dtype=bool)
    inf[4, 3, 4] = True                                # toca l'aresta del pas (4,3,3) -> (4,4,4)
    assert not line_of_sight_3d(inf, (4, 2, 2), (4, 6, 6))
    inf[:] = False
    inf[3, 3, 4] = True                                # toca el vèrtex de (3,3,3) -> (4,4,4)
    assert not line_of_sight_3d(inf, (2, 2, 2), (6, 6, 6))
    assert line_of_sight_3d(inf, (2, 2, 1), (6, 6, 5))  # la mateixa diagonal desplaçada: lliure


def test_simplify_d_una_recta_queda_en_2_punts():
    inf = np.zeros(SHAPE, dtype=bool)
    cami = [(10, 72, 60 + k) for k in range(10)] + [(10 + k, 72, 69) for k in range(1, 4)]
    assert simplify_path_3d(inf, cami) == [(10, 72, 60), (13, 72, 69)]


def test_simplify_del_sobrevol_conserva_extrems_i_visio():
    g, inf = _escenari(('hesco_w',))
    bloq = planning_mask(inf, *ZK)
    _, info = plan_path_3d(g, ORIGIN, RES, (0.0, 0.0, 2.0), (-10.0, -1.5, 2.0), inflated=inf)
    cami = info['celes']
    assert all(line_of_sight_3d(bloq, a, b) for a, b in zip(cami[:-1], cami[1:]))  # A* = visió
    v = simplify_path_3d(bloq, cami)
    assert v[0] == cami[0] and v[-1] == cami[-1] and 3 <= len(v) <= 6
    assert all(line_of_sight_3d(bloq, a, b) for a, b in zip(v[:-1], v[1:]))


# ------------------------------------------------------------ suavitzat

@pytest.mark.parametrize('noms, start, goal', [
    (('hesco_w',), (0.0, 0.0, 2.0), (-10.0, -1.5, 2.0)),
    (('containers_e',), (8.5, -9.5, 2.0), (14.5, -1.0, 2.0)),
    (None, (0.0, 0.0, 2.0), (-10.0, -1.5, 2.0)),
])
def test_la_b_spline_mai_entra_a_la_zona_inflada(noms, start, goal):
    g, inf = _escenari(noms)
    pts, info = plan_path_3d(g, ORIGIN, RES, start, goal, inflated=inf)
    assert info['suavitzat'] in ('bspline', 'bspline_s0')
    assert path_clear_3d(planning_mask(inf, *ZK), pts, ORIGIN, RES)
    trams = np.linalg.norm(np.diff(pts, axis=0), axis=1)
    assert trams.max() < 1.25 * 0.4                     # mostrejat cada ~0,4 m
    assert np.allclose(pts[0], start)


def test_si_la_corba_toca_un_prohibit_torna_la_poligonal():
    """Polilínia just per la VORA entre vòxels i un tub fet exactament amb els vòxels que toca:
    qualsevol desviació de la corba en surt -> fallback poligonal (col·lisió zero)."""
    pts = np.array([[0.125, 0.25, 2.125], [2.0, 0.25, 2.125], [2.0, 2.125, 2.125]])
    mostres = densify_path(pts, RES / 4.0)
    q = np.floor((mostres - ORIGIN) / RES).astype(int)
    bloq = np.ones(SHAPE, dtype=bool)
    bloq[q[:, 2], q[:, 1], q[:, 0]] = False
    out, mode = smooth_path_3d(bloq, pts, ORIGIN, RES)
    assert mode == 'poligonal'
    assert np.allclose(out, densify_path(pts, 0.4))
    assert path_clear_3d(bloq, out, ORIGIN, RES)


def test_suavitzat_de_2_punts_es_recte():
    out, mode = smooth_path_3d(np.zeros(SHAPE, dtype=bool), [[0, 0, 2], [2, 0, 3]], ORIGIN, RES)
    assert mode == 'recte' and np.allclose(out[[0, -1]], [[0, 0, 2], [2, 0, 3]])


# ------------------------------------------------------------ vòxel lliure més proper

def test_nearest_free_voxel_3d():
    inf = np.zeros(SHAPE, dtype=bool)
    assert nearest_free_voxel_3d(inf, (10, 72, 72), *ZK) == (10, 72, 72)
    assert nearest_free_voxel_3d(inf, (2, 72, 72), *ZK) == (6, 72, 72)      # dron a terra
    assert nearest_free_voxel_3d(inf, (30, 72, 72), *ZK) == (23, 72, 72)    # massa amunt
    inf[6:24, 70:75, 70:76] = True                     # bloc: el lliure més proper és a 3 vòxels
    iz, iy, ix = nearest_free_voxel_3d(inf, (10, 72, 72), *ZK)
    assert (iz - 10) ** 2 + (iy - 72) ** 2 + (ix - 72) ** 2 == 9
    assert nearest_free_voxel_3d(inf, (10, 72, 72), *ZK, r_max=2) is None
    assert nearest_free_voxel_3d(inf, (10, 200, 72), *ZK) is None           # fora de la graella


# ------------------------------------------------------------ camí complet (plan_path_3d)

def test_objectiu_de_la_prova_7a_dins_de_ruin_w_es_mou_i_sobrevola_hesco():
    """(-10, -1,5, 2,0) cau a l'inflat de ruin_w (4,4 m): es mou al lliure més proper."""
    pts, info = _pla(None, (0.0, 0.0, 2.0), (-10.0, -1.5, 2.0))
    assert pts is not None and info['motiu'] is None
    mogut = np.array(info['objectiu_mogut'])
    assert np.linalg.norm(mogut - [-10.0, -1.5, 2.0]) < 1.0
    assert np.allclose(pts[-1], mogut) and np.allclose(pts[0], [0.0, 0.0, 2.0])
    sobre = pts[(pts[:, 0] > -7.94) & (pts[:, 0] < -6.86)]
    assert 2.9 <= sobre[:, 2].min() and sobre[:, 2].max() <= 3.5
    g, inf = _escenari(None)
    ms = _millor_ms(lambda: plan_path_3d(g, ORIGIN, RES, (0.0, 0.0, 2.0), (-10.0, -1.5, 2.0),
                                         inflated=inf))
    print(f'\n  sobrevol hesco_w (mapa conegut, tots els obstacles): {ms:.1f} ms')
    assert ms < 60.0


def test_dron_a_terra_primer_tram_es_un_pas_de_sortida():
    pts, info = _pla(('hesco_w',), (0.0, 0.0, 0.2), (-10.0, -1.5, 2.0))
    assert info['sortida']
    assert np.allclose(pts[0], [0.0, 0.0, 0.2])                # surt d'on és el dron
    assert pts[1][2] == pytest.approx(1.125)                   # primer vòxel permès (capa 6)
    assert pts[1:, 2].min() >= 1.0


def test_extrems_reals_sense_fregar_l_inflat():
    """Cas real: el tram dron (8,5, −9,5) -> 2n vèrtex fregava 2 mostres d'un vòxel inflat (mur en T
    proper); es conserva el centre del vòxel inicial com a vèrtex extra."""
    g, inf = _escenari(None)
    pts, info = plan_path_3d(g, ORIGIN, RES, (8.5, -9.5, 2.0), (14.5, -1.0, 2.0), inflated=inf)
    assert np.allclose(pts[0], [8.5, -9.5, 2.0]) and np.allclose(pts[-1], [14.5, -1.0, 2.0])
    assert path_clear_3d(planning_mask(inf, *ZK), pts, ORIGIN, RES)
    assert path_clear_3d(planning_mask(inf, *ZK), info['vertexs'], ORIGIN, RES)


def test_fora_del_mapa_o_sense_cami_retorna_none_amb_motiu():
    pts, info = _pla(('hesco_w',), (0.0, 0.0, 2.0), (25.0, 0.0, 2.0))
    assert pts is None and 'fora del mapa' in info['motiu']
    g, inf = _buit()
    inf = inf.copy()
    inf[6:24, 40:100, 40:100] = True
    inf[6:24, 41:99, 41:99] = False
    pts, info = plan_path_3d(g, ORIGIN, RES, ijk_to_xyz([(10, 70, 70)], ORIGIN, RES)[0],
                             (12.0, 12.0, 2.0), inflated=inf)
    assert pts is None and ('max_expansions' in info['motiu'] or 'temps' in info['motiu'])


def test_sense_inflat_el_calcula_igual():
    g, inf = _escenari(('hesco_w',))
    a, _ = plan_path_3d(g, ORIGIN, RES, (0.0, 0.0, 2.0), (-10.0, -1.5, 2.0), inflated=inf)
    b, _ = plan_path_3d(g, ORIGIN, RES, (0.0, 0.0, 2.0), (-10.0, -1.5, 2.0), r_z=0.70)
    assert np.allclose(a, b)


def test_yaw_dels_trams_i_trams_verticals():
    """Yaw = el del tram horitzontal que surt de cada punt; el pas de sortida vertical hereta el següent."""
    pts = [[0, 0, 0.2], [0, 0, 1.125], [1, 0, 1.125], [1, 1, 2.0], [1, 1, 3.0]]
    yaws = path_yaws_3d(pts)
    assert len(yaws) == 5
    assert yaws == pytest.approx([0.0, 0.0, math.pi / 2, math.pi / 2, math.pi / 2])
    assert path_yaws_3d([[0, 0, 0], [0, 0, 1]]) == [0.0, 0.0]


# Punts de sortida del Pla #20 del vol d1 (DIARI §59), suavitzats amb s = 0 (bspline_s0) i amb s > 0:
# a la baixada vertical final la corba es passa uns mm (s0) o ~0,1 m (s > 0) en xy i torna enrere.
D1_S0 = [(-8.350, -4.680, 2.860), (-8.677, -4.509, 3.011), (-8.898, -4.287, 3.184),
         (-8.877, -3.948, 3.399), (-8.880, -3.624, 3.619), (-8.880, -3.230, 3.617),
         (-8.880, -2.846, 3.615), (-8.880, -2.428, 3.640), (-8.880, -2.371, 3.305),
         (-8.880, -2.382, 2.902), (-8.880, -2.380, 2.512), (-8.880, -2.380, 2.120)]
D1_S = [(-8.350, -4.680, 2.860), (-8.643, -4.522, 3.040), (-8.797, -4.262, 3.254),
        (-8.886, -3.938, 3.430), (-8.925, -3.580, 3.557), (-8.927, -3.216, 3.621),
        (-8.906, -2.874, 3.612), (-8.875, -2.582, 3.516), (-8.847, -2.368, 3.322),
        (-8.837, -2.260, 3.017), (-8.858, -2.287, 2.589), (-8.880, -2.380, 2.120)]


@pytest.mark.parametrize('pts', [D1_S0, D1_S])
def test_yaw_baixada_final_sense_girs_de_180(pts):
    """Vol d1: els trams minúsculs o gairebé verticals de la baixada final no giren el rumb 180°."""
    yaws = np.degrees(path_yaws_3d(pts))
    salts = np.abs((np.diff(yaws) + 180.0) % 360.0 - 180.0)
    assert salts.max() < 90.0
    assert abs(((yaws[-1] - 90.0) + 180.0) % 360.0 - 180.0) < 20.0   # acaba mirant al nord


def test_horizontal_mask_3d_criteris():
    """xy > 0,05 m i xy > 0,5·|dz|: minúsculs, verticals i molt inclinats no donen rumb."""
    pts = [[0, 0, 2], [0.01, 0, 2], [0.01, 0, 3], [0.11, 0, 2.6], [1.11, 0, 2.6], [2.11, 0, 3.6]]
    assert horizontal_mask_3d(pts).tolist() == [False, False, False, True, True]
    assert horizontal_mask_3d([[0, 0, 0]]).tolist() == []
    # un plànol amb pendent de 45° continua donant rumb (pujades normals de l'A*)
    assert horizontal_mask_3d([[0, 0, 2], [0.5, 0.5, 2.7]]).tolist() == [True]


def test_densify_path_vectoritzat_igual_que_el_bucle():
    """La versió vectoritzada dona els mateixos punts que dividir cada tram un per un."""
    rng = np.random.default_rng(3)
    for _ in range(50):
        P = rng.uniform(-5, 5, size=(int(rng.integers(2, 8)), 3))
        P[int(rng.integers(0, len(P)))] = P[0]            # algun tram de longitud 0
        esperat = [P[:1]]
        for a, b in zip(P[:-1], P[1:]):
            n = max(1, int(math.ceil(np.linalg.norm(b - a) / 0.4 - 1e-9)))
            esperat.append(a + (np.arange(1, n + 1)[:, None] / n) * (b - a))
        assert np.allclose(densify_path(P, 0.4), np.vstack(esperat))
    assert densify_path([[1, 2, 3]], 0.4).shape == (1, 3)


# ------------------------------------------------- comprovació del tros pendent (node, a cada tic)

def _mascara_pendent():
    """Màscara petita: 10 x 10 x 4 m, res 0,25, origen (0, 0, 0); capes de sota d'1,0 m prohibides."""
    bloq = np.zeros((16, 40, 40), dtype=bool)
    bloq[:4] = True
    return bloq, (0.0, 0.0, 0.0), 0.25


def _bloqueja(bloq, x0, x1, y0, y1, z0, z1, res=0.25):
    bloq[int(z0 / res):int(math.ceil(z1 / res)), int(y0 / res):int(math.ceil(y1 / res)),
         int(x0 / res):int(math.ceil(x1 / res))] = True


def test_pendent_cas_auditor_objectiu_i_penultim_inflats():
    """[p, objectiu] tots dos dins de la zona inflada pel mapa nou -> cal replanificar (abans es donava
    per bo: se saltava el 1r punt i amb 1 sol punt no es comprovava res)."""
    bloq, o, r = _mascara_pendent()
    pendent = [(7.6, 5.0, 2.0), (8.0, 5.0, 2.0)]
    assert pending_path_clear_3d(bloq, pendent, (7.0, 5.0, 2.0), o, r)
    _bloqueja(bloq, 7.5, 9.0, 4.0, 6.0, 1.0, 3.0)
    assert not pending_path_clear_3d(bloq, pendent, (7.0, 5.0, 2.0), o, r)   # dron lliure
    assert not pending_path_clear_3d(bloq, pendent, (7.7, 5.0, 2.0), o, r)   # dron també inflat


def test_pendent_dron_a_terra_no_replanifica():
    """Dron a terra (vòxel prohibit) i camí amb pas de sortida: és lliure (si no, replanificaria cada
    segon). També a mig enlairament, quan el punt més proper ja és el de 1,125 m."""
    bloq, o, r = _mascara_pendent()
    cami = np.array([(5.0, 5.0, 0.2), (5.0, 5.0, 1.125), (8.0, 5.0, 2.0)])
    assert pending_path_clear_3d(bloq, cami, (5.0, 5.0, 0.2), o, r)
    assert pending_path_clear_3d(bloq, cami[1:], (5.0, 5.0, 0.9), o, r)
    _bloqueja(bloq, 6.0, 7.0, 4.0, 6.0, 1.0, 4.0)                           # obstacle nou al camí
    assert not pending_path_clear_3d(bloq, cami, (5.0, 5.0, 0.2), o, r)


def test_pendent_comprova_el_tram_del_dron_desviat():
    bloq, o, r = _mascara_pendent()
    pendent = [(5.0, 5.0, 2.0), (8.0, 5.0, 2.0)]
    assert pending_path_clear_3d(bloq, pendent, (5.0, 8.0, 2.0), o, r)
    _bloqueja(bloq, 4.0, 6.0, 6.25, 6.75, 1.0, 4.0)                          # mur entre dron i camí
    assert path_clear_3d(bloq, pendent, o, r)                                # el camí sol, lliure
    assert not pending_path_clear_3d(bloq, pendent, (5.0, 8.0, 2.0), o, r)


def test_pendent_nomes_queda_l_objectiu():
    bloq, o, r = _mascara_pendent()
    assert pending_path_clear_3d(bloq, [(8.0, 5.0, 2.0)], (8.0, 5.0, 2.0), o, r)
    _bloqueja(bloq, 7.5, 9.0, 4.0, 6.0, 1.0, 3.0)
    assert not pending_path_clear_3d(bloq, [(8.0, 5.0, 2.0)], (8.0, 5.0, 2.0), o, r)
    assert not pending_path_clear_3d(bloq, [(8.0, 5.0, 2.0)], (6.0, 5.0, 2.0), o, r)


def test_pendent_fora_de_la_graella():
    bloq, o, r = _mascara_pendent()
    assert not pending_path_clear_3d(bloq, [(8.0, 5.0, 2.0), (12.0, 5.0, 2.0)], (7.0, 5.0, 2.0), o, r)
