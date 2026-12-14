"""Tests de path_utils.py (OccupancyGrid -> A* -> waypoints) amb mapes inventats."""
import math
import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))

from drone_slam_nav.grid_map import GridMap2D, grid_origin_xy, logodds_to_prob, occupancy_values  # noqa: E402,E501
from drone_slam_nav.path_utils import (carrot_point, cell_to_world, closest_segment, inflate, landing_due, plan_path, unseen_ahead, line_cells, line_of_sight,  # noqa: E402,E501
                                       nearest_free_cell, occupancy_to_logodds,
                                       occupancy_to_prob, path_length, planning_logodds,
                                       ramp_angle, ramp_point, segment_yaws, simplify_path, world_to_cell)
from drone_slam_nav.planner import a_star  # noqa: E402

RES = 0.1
ORIGEN = (-15.0, -15.0)


def _column_prob(n=300, centre=(6.0, 6.0), radi=0.3):
    """Mapa 30x30 m lliure (p = 0.1) amb una columna circular ocupada (p = 1)."""
    prob = np.full((n, n), 0.1)
    for cy in range(n):
        for cx in range(n):
            x, y = cell_to_world(cx, cy, ORIGEN, RES)
            if math.hypot(x - centre[0], y - centre[1]) <= radi:
                prob[cy, cx] = 1.0
    return prob


# ------------------------------------------------------------ OccupancyGrid -> matrius

def test_occupancy_roundtrip_with_grid_map():
    """El que publica el mapper (occupancy_values) torna a donar les mateixes probabilitats."""
    g = GridMap2D(files=4, columnes=5, resolucio=RES, origen_cela=(2, 2))
    g.grid_logodds[1, 3] = 3.0      # ocupada (cy=1, cx=3)
    g.grid_logodds[2, 0] = -3.0     # lliure
    data = occupancy_values(g).tolist()
    prob = occupancy_to_prob(data, amplada=5, alcada=4)
    assert prob.shape == (4, 5)
    assert abs(prob[1, 3] - logodds_to_prob(3.0)) < 0.01
    assert abs(prob[2, 0] - logodds_to_prob(-3.0)) < 0.01
    assert prob[0, 0] == 0.5                       # -1 (desconeguda) -> 0.5


def test_occupancy_to_logodds_is_finite():
    l = occupancy_to_logodds([0, 100, -1, 50], amplada=2, alcada=2)
    assert np.all(np.isfinite(l))
    assert l[0, 0] < 0 < l[0, 1]
    assert l[1, 0] == 0.0 and abs(l[1, 1]) < 1e-12


# ------------------------------------------------------------ cel·les <-> món

def test_world_cell_roundtrip_and_origin_is_corner():
    assert world_to_cell(-15.0, -15.0, ORIGEN, RES) == (0, 0)
    assert world_to_cell(0.0, 0.0, ORIGEN, RES) == (150, 150)
    assert world_to_cell(-0.01, 0.0, ORIGEN, RES) == (149, 150)
    x, y = cell_to_world(150, 150, ORIGEN, RES)
    assert abs(x - 0.05) < 1e-12 and abs(y - 0.05) < 1e-12        # centre, no cantonada
    for p in [(3.27, -4.91), (9.0, 9.0), (-14.95, 14.95)]:
        c = world_to_cell(*p, ORIGEN, RES)
        q = cell_to_world(*c, ORIGEN, RES)
        assert abs(q[0] - p[0]) <= RES / 2 + 1e-9 and abs(q[1] - p[1]) <= RES / 2 + 1e-9


def test_same_convention_as_mapper():
    """world_to_cell de path_utils (a partir de /map) == world_to_cell de GridMap2D (mapper)."""
    g = GridMap2D(files=300, columnes=300, resolucio=RES, origen_cela=(150, 150))
    origen = grid_origin_xy(g)
    for p in [(0.0, 0.0), (5.55, -2.31), (-7.04, 6.0)]:
        assert world_to_cell(*p, origen, RES) == g.world_to_cell(*p)


# ------------------------------------------------------------ inflat

def test_inflate_single_cell_is_a_disk():
    m = np.zeros((21, 21), dtype=bool)
    m[10, 10] = True
    inf = inflate(m, 5)
    assert inf[10, 15] and inf[15, 10] and inf[6, 7]      # distàncies 5, 5 i 5.0
    assert not inf[10, 16]                                 # distància 6
    assert not inf[14, 14]                                 # distància 5.66 > 5
    assert inf.sum() == 81                                 # cel·les amb dx²+dy² <= 25


def test_inflate_near_border_does_not_wrap():
    m = np.zeros((10, 10), dtype=bool)
    m[0, 0] = True
    inf = inflate(m, 2)
    assert inf[0, 2] and inf[2, 0] and inf[1, 1]
    assert not inf[9, 9] and not inf[0, 9] and not inf[9, 0]


def test_planning_logodds_blocks_inflated_cells():
    prob = np.full((11, 11), 0.5)
    prob[5, 5] = 0.97
    l, bloq = planning_logodds(prob, radi_celes=2)
    assert bloq[5, 7] and not bloq[5, 8]
    assert logodds_to_prob(l[5, 7]) >= 0.65
    assert l[0, 0] == 0.0                     # desconeguda segueix sent desconeguda


# ------------------------------------------------------------ línia de visió

def test_line_cells_straight_and_diagonal():
    assert line_cells((0, 0), (3, 0)) == [(0, 0), (1, 0), (2, 0), (3, 0)]
    diag = line_cells((0, 0), (2, 2))
    assert diag[0] == (0, 0) and diag[-1] == (2, 2)
    assert diag == [(0, 0), (1, 1), (2, 2)]          # per la diagonal exacta: vèrtex a vèrtex


def test_line_cells_is_connected_and_symmetric():
    for a, b in [((0, 0), (7, 3)), ((5, 5), (-2, 9)), ((3, 1), (3, -4))]:
        celes = line_cells(a, b)
        assert celes[0] == a and celes[-1] == b
        for p, q in zip(celes[:-1], celes[1:]):
            assert max(abs(p[0] - q[0]), abs(p[1] - q[1])) == 1     # sense forats
        assert set(celes) == set(line_cells(b, a))


def test_diagonal_cannot_slip_between_touching_corners():
    bloq = np.zeros((3, 3), dtype=bool)
    bloq[0, 1] = True      # (cx=1, cy=0)
    bloq[1, 0] = True      # (cx=0, cy=1)
    assert not line_of_sight(bloq, (0, 0), (1, 1))


def test_diagonal_may_graze_a_single_corner():
    """Una sola cel·la tocada per la punta no talla el segment (igual que un pas diagonal d'A*)."""
    bloq = np.zeros((3, 3), dtype=bool)
    bloq[0, 1] = True
    assert line_of_sight(bloq, (0, 0), (1, 1))
    bloq[1, 1] = True
    assert not line_of_sight(bloq, (0, 0), (2, 2))


# ------------------------------------------------------------ A* + simplificació (cas Fita 4)

def _plan(prob, inici_xy, objectiu_xy, radi_m=0.7):
    radi_celes = radi_m / RES
    l, bloq = planning_logodds(prob, radi_celes)
    a = world_to_cell(*inici_xy, ORIGEN, RES)
    b = world_to_cell(*objectiu_xy, ORIGEN, RES)
    cami = a_star(l, a, b)
    return cami, simplify_path(cami, bloq), bloq


def test_path_around_column_keeps_clearance():
    """De (0, 0) a (9, 9) amb la columna de (6, 6) al mig: el camí l'esquiva amb marge."""
    prob = _column_prob()
    cami, waypoints, bloq = _plan(prob, (0.0, 0.0), (9.0, 9.0), radi_m=0.7)
    assert cami, 'no hi ha camí'
    assert len(waypoints) <= 4                       # inici, 1–2 vèrtexs, objectiu
    pts = [cell_to_world(*c, ORIGEN, RES) for c in waypoints]
    # Distància mínima dels SEGMENTS (no només dels vèrtexs) al centre de la columna
    d_min = math.inf
    for a, b in zip(pts[:-1], pts[1:]):
        for t in np.linspace(0.0, 1.0, 200):
            x = a[0] + t * (b[0] - a[0])
            y = a[1] + t * (b[1] - a[1])
            d_min = min(d_min, math.hypot(x - 6.0, y - 6.0))
    assert d_min > 0.3 + 0.6, d_min                 # radi columna + gairebé tot l'inflat
    # El camí simplificat és més curt que el de cel·les i poc més llarg que la recta.
    recta = math.hypot(9.0, 9.0)
    assert recta < path_length(pts) < recta + 0.5


def test_simplified_segments_are_collision_free():
    prob = _column_prob()
    _, waypoints, bloq = _plan(prob, (0.0, 0.0), (9.0, 9.0))
    for a, b in zip(waypoints[:-1], waypoints[1:]):
        assert line_of_sight(bloq, a, b)


def test_straight_line_when_free():
    prob = np.full((300, 300), 0.1)
    cami, waypoints, _ = _plan(prob, (0.0, 0.0), (5.0, -3.0))
    assert len(cami) > 10
    assert waypoints == [cami[0], cami[-1]]


def test_simplify_short_paths_unchanged():
    bloq = np.zeros((5, 5), dtype=bool)
    assert simplify_path([], bloq) == []
    assert simplify_path([(0, 0)], bloq) == [(0, 0)]
    assert simplify_path([(0, 0), (1, 1)], bloq) == [(0, 0), (1, 1)]


# ------------------------------------------------------------ yaw i cel·la lliure

def test_segment_yaws_enu():
    yaws = segment_yaws([(0, 0), (1, 0), (1, 1), (0, 1), (0, 0)])
    assert np.allclose(yaws, [0.0, math.pi / 2, math.pi, -math.pi / 2])
    assert segment_yaws([(0, 0)]) == []


def test_nearest_free_cell():
    bloq = np.zeros((20, 20), dtype=bool)
    bloq[5:15, 5:15] = True
    assert nearest_free_cell(bloq, (2, 2)) == (2, 2)             # ja és lliure
    assert nearest_free_cell(bloq, (6, 10)) == (4, 10)           # surt per l'esquerra
    assert nearest_free_cell(bloq, (10, 10), radi_max=3) is None
    c = nearest_free_cell(bloq, (10, 10), radi_max=10)
    assert c is not None and not bloq[c[1], c[0]]
    assert math.hypot(c[0] - 10, c[1] - 10) == 5.0              # (15, 10) o simètriques


def test_closest_segment():
    wps = [(0.0, 0.0), (4.0, 0.0), (4.0, 4.0), (8.0, 4.0)]
    assert closest_segment((1.0, 0.3), wps) == 0
    assert closest_segment((4.2, 2.0), wps) == 1
    assert closest_segment((4.0, 0.0), wps) == 1          # al vèrtex: el tram més avançat
    assert closest_segment((9.0, 5.0), wps) == 2
    assert closest_segment((0.0, 0.0), [(0.0, 0.0)]) == 0


def test_carrot_point_stays_on_segment_until_vertex():
    wps = [(0.0, 0.0), (4.0, 0.0), (4.0, 4.0)]
    x, y, i, _ = carrot_point((1.0, 0.2), wps, lookahead=1.0, tol_vertex=0.3)
    assert i == 0 and abs(x - 2.0) < 1e-9 and y == 0.0          # 1 m per davant
    x, y, i, _ = carrot_point((3.5, 0.0), wps, lookahead=1.0, tol_vertex=0.3)
    assert i == 0 and (x, y) == (4.0, 0.0)                      # no talla la cantonada
    x, y, i, _ = carrot_point((3.8, 0.0), wps, lookahead=1.0, tol_vertex=0.3)
    assert i == 1 and abs(x - 4.0) < 1e-9 and abs(y - 1.0) < 1e-9   # vèrtex assolit: tram següent
    x, y, i, d = carrot_point((4.0, 3.9), wps, lookahead=1.0, tol_vertex=0.3)
    assert i == 1 and (x, y) == (4.0, 4.0) and abs(d - 0.1) < 1e-9  # final: la pastanaga és l'objectiu
    assert segment_yaws(wps)[i] == math.pi / 2


def test_carrot_point_single_point():
    assert carrot_point((0.0, 0.0), [(1.0, 1.0)], 1.0, 0.3) == (1.0, 1.0, 0, math.sqrt(2.0))


# ------------------------------------------------------------ columna mig vista (vol del 2026-12-04)

def _partial_column(vista_des_de, arc_deg, centre=(6.0, 6.0), radi=0.3):
    """Només l'arc de ±arc_deg de la columna que mira cap a `vista_des_de`; la resta desconegut."""
    n = 300
    xs = ORIGEN[0] + (np.arange(n) + 0.5) * RES
    X, Y = np.meshgrid(xs, xs)
    d = np.hypot(X - centre[0], Y - centre[1])
    vx, vy = vista_des_de[0] - centre[0], vista_des_de[1] - centre[1]
    cos_angle = ((X - centre[0]) * vx + (Y - centre[1]) * vy) / np.maximum(d * math.hypot(vx, vy), 1e-9)
    prob = np.full((n, n), 0.5)
    prob[(d <= radi) & (d >= radi - 0.1) & (cos_angle > math.cos(math.radians(arc_deg)))] = 0.97
    return prob


def _min_dist_to(punts, c):
    return min(math.hypot(a[0] + t * (b[0] - a[0]) - c[0], a[1] + t * (b[1] - a[1]) - c[1])
               for a, b in zip(punts[:-1], punts[1:]) for t in np.linspace(0.0, 1.0, 400))


def _worst_partial(radi_m):
    pitjor = math.inf
    for inici, objectiu in [((9.1, 8.9), (-8.7, -7.2)), ((9.0, 9.0), (3.0, 3.0)),
                            ((8.5, 9.5), (4.0, 2.0)), ((9.5, 8.0), (2.0, 4.5))]:
        prob = _partial_column(inici, arc_deg=20.0)
        l, bloq = planning_logodds(prob, radi_m / RES)
        punts, _ = plan_path(prob, l, bloq, ORIGEN, RES, inici, objectiu)
        pitjor = min(pitjor, _min_dist_to(punts, (6.0, 6.0)))
    return pitjor


def test_partially_seen_column_needs_bigger_inflation():
    """Amb només ±20° de la columna al mapa, el camí pot passar a ~sqrt(0.27² + r²) del centre.

    r = 0.7 -> < 0.8 m (el que va passar en vol: punta d'hèlix a 0.386 m + columna 0.3 = 0.686).
    r = 0.9 -> > 0.9 m: marge > 0.2 m fins i tot amb la columna mig vista.
    """
    assert _worst_partial(0.7) < 0.8
    assert _worst_partial(0.9) > 0.9


def test_escape_step_when_drone_inside_inflated_zone():
    prob = _column_prob()
    l, bloq = planning_logodds(prob, 0.9 / RES)
    dron = (6.0, 6.8)                      # a 0.8 m del centre: dins de la zona inflada (1.2 m)
    assert bloq[world_to_cell(*dron, ORIGEN, RES)[::-1]]
    punts, info = plan_path(prob, l, bloq, ORIGEN, RES, dron, (6.0, 9.0))
    assert info['sortida']
    assert punts[0] == dron
    sortida = punts[1]
    assert not bloq[world_to_cell(*sortida, ORIGEN, RES)[::-1]]
    assert math.hypot(sortida[0] - dron[0], sortida[1] - dron[1]) < 0.6    # pas curt
    assert math.hypot(sortida[0] - 6.0, sortida[1] - 6.0) > 1.0             # cap enfora
    assert punts[-1] == (6.0, 9.0)


def test_plan_path_reports_failures():
    prob = _column_prob()
    l, bloq = planning_logodds(prob, 0.9 / RES)
    assert plan_path(prob, l, bloq, ORIGEN, RES, (0.0, 0.0), (40.0, 0.0))[0] is None
    punts, info = plan_path(prob, l, bloq, ORIGEN, RES, (0.0, 0.0), (6.0, 6.0))
    assert info['objectiu_mogut'] is not None                  # objectiu dins la columna: es mou
    assert math.hypot(punts[-1][0] - 6.0, punts[-1][1] - 6.0) > 1.1


# ------------------------------------------------------------ mirar abans d'avançar (xoc del 2026-12-05)

def test_unseen_ahead_free_known_path():
    valors = np.zeros((300, 300), dtype=np.int8)                 # tot vist i lliure
    assert unseen_ahead(valors, ORIGEN, RES, (0.0, 0.0), [(0.0, 0.0), (5.0, 0.0)], 0, 2.0) is None


def test_unseen_ahead_detects_unknown_and_occupied():
    valors = np.zeros((300, 300), dtype=np.int8)
    valors[150, 165:] = -1                                         # desconegut a partir de x = 1.5
    d, tipus = unseen_ahead(valors, ORIGEN, RES, (0.0, 0.05), [(0.0, 0.05), (5.0, 0.05)], 0, 2.0)
    assert tipus == 'desconeguda' and 1.4 < d <= 1.55
    assert unseen_ahead(valors, ORIGEN, RES, (0.0, 0.05), [(0.0, 0.05), (5.0, 0.05)], 0, 1.0) is None
    valors[150, 160] = 100                                         # obstacle a x = 1.0
    d, tipus = unseen_ahead(valors, ORIGEN, RES, (0.0, 0.05), [(0.0, 0.05), (5.0, 0.05)], 0, 2.0)
    assert tipus == 'ocupada' and 0.95 < d <= 1.05


def test_unseen_ahead_follows_the_corner():
    """Després del vèrtex (1, 0) el camí puja: la cel·la desconeguda de (1, 0.5) es detecta."""
    valors = np.zeros((300, 300), dtype=np.int8)
    valors[world_to_cell(1.0, 0.5, ORIGEN, RES)[::-1]] = -1
    wps = [(0.0, 0.0), (1.0, 0.0), (1.0, 3.0)]
    d, tipus = unseen_ahead(valors, ORIGEN, RES, (0.0, 0.0), wps, 0, 2.0)
    assert tipus == 'desconeguda' and 1.4 < d < 1.6
    assert unseen_ahead(valors, ORIGEN, RES, (0.0, 0.0), [(0.0, 0.0), (0.0, -3.0)], 0, 2.0) is None


def test_unseen_ahead_outside_map_is_unknown():
    valors = np.zeros((300, 300), dtype=np.int8)
    d, tipus = unseen_ahead(valors, ORIGEN, RES, (14.5, 0.0), [(14.5, 0.0), (20.0, 0.0)], 0, 2.0)
    assert tipus == 'desconeguda' and d < 0.6


def test_ramp_point_advances_at_constant_speed():
    # (0,0) -> (3,4), distància 5 m, speed 1 m/s.
    assert ramp_point((0.0, 0.0), (3.0, 4.0), 1.0, 0.0) == (0.0, 0.0)
    x, y = ramp_point((0.0, 0.0), (3.0, 4.0), 1.0, 2.5)
    assert abs(x - 1.5) < 1e-9 and abs(y - 2.0) < 1e-9
    assert ramp_point((0.0, 0.0), (3.0, 4.0), 1.0, 5.0) == (3.0, 4.0)
    assert ramp_point((0.0, 0.0), (3.0, 4.0), 1.0, 100.0) == (3.0, 4.0)


def test_ramp_point_edge_cases():
    assert ramp_point((1.0, 2.0), (1.0, 2.0), 1.0, 0.5) == (1.0, 2.0)   # p0 == p1
    assert ramp_point((1.0, 2.0), (4.0, 6.0), 1.0, -1.0) == (1.0, 2.0)  # t < 0 -> p0


def test_ramp_angle_turns_at_constant_rate():
    r = math.radians
    assert ramp_angle(0.0, r(90), r(30), 0.0) == pytest.approx(0.0)
    assert ramp_angle(0.0, r(90), r(30), 1.0) == pytest.approx(r(30))
    assert ramp_angle(0.0, r(90), r(30), 2.5) == pytest.approx(r(75))
    assert ramp_angle(0.0, r(90), r(30), 10.0) == pytest.approx(r(90))      # no se'n passa


def test_ramp_angle_takes_shortest_way_across_pi():
    r = math.radians
    # de 170° a -170°: el camí curt és +20° passant per 180°, no -340°
    assert ramp_angle(r(170), r(-170), r(30), 0.5) == pytest.approx(r(-175))
    assert ramp_angle(r(170), r(-170), r(30), 1.0) == pytest.approx(r(-170))
    # de 0° a -90°: gira en negatiu
    assert ramp_angle(0.0, r(-90), r(30), 1.0) == pytest.approx(r(-30))


def test_ramp_angle_zero_rate_jumps():
    assert ramp_angle(0.0, 2.0, 0.0, 0.0) == pytest.approx(2.0)


def test_landing_due_waits_after_goal():
    assert not landing_due(100.0, 107.9, 8.0)      # encara no han passat 8 s
    assert landing_due(100.0, 108.0, 8.0)          # just als 8 s
    assert landing_due(100.0, 100.0, 0.0)          # espera 0 = aterrar de seguida


def test_landing_due_never_without_goal_or_when_disabled():
    assert not landing_due(None, 1e9, 8.0)         # objectiu no assolit
    assert not landing_due(100.0, 1e9, -1.0)       # espera negativa = no aterrar mai (Fita 4)
