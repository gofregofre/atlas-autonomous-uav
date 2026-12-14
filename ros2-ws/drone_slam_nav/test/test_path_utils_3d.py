"""Tests de path_utils_3d (P35, pas 8): pastanaga 3D i "mirar abans d'avançar" al mapa 3D."""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from drone_slam_nav.path_utils_3d import (MAX_DEV, STOP_UNSEEN, carrot_point_3d,  # noqa: E402
                                          clear_column_below, closest_segment_3d, lookahead_unseen, stall_action,
                                          stall_since, turn_yaw_step, unseen_ahead_3d,
                                          unseen_progressa)
from drone_slam_nav.path_utils import ramp_angle  # noqa: E402
from drone_slam_nav.planner_3d import densify_path  # noqa: E402
from drone_slam_nav.voxel_map_3d import FREE, OCCUPIED, UNKNOWN  # noqa: E402

LA, DZ = 0.8, 0.6          # lookahead i max_dz_step dels tests
ORIGIN, RES = (-2.0, -2.0, 0.0), 0.25


def _dens(pts, pas=0.4):
    """Com el /plan del P34: un punt cada ~0,4 m."""
    return densify_path(np.asarray(pts, dtype=float), pas)


def _mapa(valor=FREE):
    """Graella 16 x 16 x 8 m (64 x 64 x 32 vòxels), origen (-2, -2, 0)."""
    return np.full((32, 64, 64), valor, dtype=np.uint8)


def _posa(g, xyz, valor):
    iz, iy, ix = (int(math.floor((c - o) / RES)) for c, o in zip(xyz[::-1], ORIGIN[::-1]))
    g[iz, iy, ix] = valor


# ------------------------------------------------------------------ carrot_point_3d

def test_pastanaga_recta_horitzontal():
    cami = _dens([(0, 0, 2), (8, 0, 2)])
    c, i, d = carrot_point_3d(cami, (1.0, 0.0, 2.0), LA, DZ)
    assert np.allclose(c, (1.8, 0.0, 2.0), atol=1e-9)
    assert d == 7.0
    assert np.allclose(cami[i][0], 0.8) and i == 2      # tram 0,8 -> 1,2 (l'empat va al més avançat)


def test_pastanaga_passa_d_un_punt_al_seguent():
    """El camí té un punt cada 0,4 m: la pastanaga NO es queda al final del tram (al 2D sí)."""
    cami = _dens([(0, 0, 2), (8, 0, 2)])
    c, _, _ = carrot_point_3d(cami, (0.3, 0.0, 2.0), LA, DZ)   # tram 0 -> 0,4
    assert np.isclose(c[0], 1.1)


def test_pastanaga_tram_inclinat():
    """Pujada de 30°: la pastanaga avança 0,8 m PEL TRAM (dz 0,4 < 0,6)."""
    a = math.radians(30)
    cami = _dens([(0, 0, 2), (4 * math.cos(a), 0, 2 + 4 * math.sin(a))])
    c, _, _ = carrot_point_3d(cami, (0.0, 0.0, 2.0), LA, DZ)
    assert np.allclose(c, (0.8 * math.cos(a), 0.0, 2.0 + 0.8 * math.sin(a)), atol=1e-9)


def test_pastanaga_limita_dz_sense_sortir_del_cami():
    """Pujada de 60°: el lookahead donaria dz 0,69 > 0,6. La pastanaga s'atura on dz = 0,6, sobre
    el camí (x = 0,6 / tan 60° = 0,35 m), i no a 0,8 m endavant amb la z retallada (per sota del
    camí, cap al mur)."""
    a = math.radians(60)
    cami = _dens([(0, 0, 2), (3 * math.cos(a), 0, 2 + 3 * math.sin(a))])
    c, _, _ = carrot_point_3d(cami, (0.0, 0.0, 2.0), LA, DZ)
    assert np.isclose(c[2] - 2.0, DZ)
    assert np.isclose(c[0], (c[2] - 2.0) / math.tan(a))       # sobre el camí


def test_pastanaga_pujada_vertical():
    """Pas de sortida vertical (P34): la pastanaga puja 0,6 m com a molt, sense moure's en xy."""
    cami = _dens([(3, 3, 1.125), (3, 3, 4.0), (6, 3, 4.0)])
    c, i, _ = carrot_point_3d(cami, (3.0, 3.0, 1.5), LA, DZ)
    assert np.allclose(c[:2], (3.0, 3.0)) and np.isclose(c[2], 2.1)
    c, _, _ = carrot_point_3d(cami, (3.0, 3.0, 1.5), LA, 1.0)
    assert np.isclose(c[2], 2.3)                               # amb dz màx 1,0, el lookahead mana


def test_pastanaga_baixada_limita_dz():
    cami = _dens([(0, 0, 4), (0.5, 0, 2), (4, 0, 2)])
    c, _, _ = carrot_point_3d(cami, (0.0, 0.0, 4.0), LA, DZ)
    assert np.isclose(4.0 - c[2], DZ) and c[0] < 0.5


def test_pastanaga_dron_enrere_en_una_pujada():
    """Dron 1,0 m per sota del camí: z limitada a z_dron + 0,6."""
    cami = _dens([(0, 0, 3), (8, 0, 3)])
    c, _, _ = carrot_point_3d(cami, (2.0, 0.0, 2.0), LA, DZ)
    assert np.isclose(c[2], 2.6)


def test_pastanaga_cotes_z():
    """La z de la pastanaga sempre dins de [1,0, 5,5] m."""
    c, _, _ = carrot_point_3d(_dens([(0, 0, 0.5), (8, 0, 0.5)]), (1.0, 0.0, 0.6), LA, DZ)
    assert c[2] == 1.0
    c, _, _ = carrot_point_3d(_dens([(0, 0, 6.0), (8, 0, 6.0)]), (1.0, 0.0, 5.8), LA, DZ)
    assert c[2] == 5.5


def test_pastanaga_no_talla_la_cantonada():
    """Cantonada de 90° (camí poligonal): amb el dron a 0,6 m de la cantonada, el lookahead
    arribaria 0,2 m després; la pastanaga queda just després (<= 0,128 m), perquè la recta
    projecció -> pastanaga no s'aparti > MAX_DEV de la cantonada."""
    cami = _dens([(0, 0, 2), (4, 0, 2), (4, 4, 2)])
    c, _, _ = carrot_point_3d(cami, (3.4, 0.0, 2.0), LA, DZ)
    assert np.isclose(c[0], 4.0) and 0.05 < c[1] <= 0.128
    v = c - np.array([3.4, 0.0, 2.0])
    d_cantonada = np.linalg.norm(np.cross(v, np.array([4.0, 0.0, 2.0]) - np.array([3.4, 0.0, 2.0])))
    assert d_cantonada / np.linalg.norm(v) <= MAX_DEV + 1e-9
    c, _, _ = carrot_point_3d(cami, (3.2, 0.0, 2.0), LA, DZ)   # a 0,8 m: just a la cantonada
    assert np.allclose(c, (4.0, 0.0, 2.0))
    c, _, _ = carrot_point_3d(cami, (4.0, 0.2, 2.0), LA, DZ)   # ja ha girat: torna a avançar 0,8
    assert np.allclose(c, (4.0, 1.0, 2.0))


def test_pastanaga_corba_suau_avanca_sencera():
    """Corba de radi 5 m (com una B-spline): la desviació en 0,8 m és 0,016 m < MAX_DEV."""
    th = np.linspace(0, math.pi / 2, 40)
    cami = np.c_[5 * np.sin(th), 5 - 5 * np.cos(th), np.full_like(th, 2.0)]
    c, _, _ = carrot_point_3d(cami, cami[5], LA, DZ)
    s = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(cami, axis=0), axis=1))])
    i = int(np.searchsorted(s, s[5] + LA))
    assert np.linalg.norm(c - cami[5]) > 0.78 and np.linalg.norm(c - cami[i]) < 0.15


def test_pastanaga_dron_desviat_lateralment():
    """El dron a 0,3 m del camí: la pastanaga és SOBRE el camí, 0,8 m més enllà de la projecció."""
    cami = _dens([(0, 0, 2), (8, 0, 2)])
    c, _, _ = carrot_point_3d(cami, (2.0, 0.3, 2.0), LA, DZ)
    assert np.allclose(c, (2.8, 0.0, 2.0))


def test_pastanaga_final_i_un_sol_punt():
    cami = _dens([(0, 0, 2), (1, 0, 2)])
    c, i, d = carrot_point_3d(cami, (0.9, 0.0, 2.0), LA, DZ)
    assert np.allclose(c, (1.0, 0.0, 2.0)) and np.isclose(d, 0.1) and i == len(cami) - 2
    c, i, d = carrot_point_3d([(5.0, 5.0, 2.0)], (4.0, 5.0, 2.0), LA, DZ)
    assert np.allclose(c, (5.0, 5.0, 2.0)) and i == 0 and np.isclose(d, 1.0)


def test_closest_segment_3d_empat_i_alcada():
    cami = np.array([(0, 0, 2), (2, 0, 2), (2, 0, 4), (0, 0, 4)], dtype=float)
    assert closest_segment_3d(cami, (2.0, 0.0, 2.0)) == (1, 0.0)        # empat -> el més avançat
    i, t = closest_segment_3d(cami, (0.5, 0.0, 3.9))                    # la z decideix el tram
    assert i == 2 and np.isclose(t, 0.75)


# ------------------------------------------------------------------ unseen_ahead_3d

def test_unseen_tot_lliure():
    cami = _dens([(0, 0, 2), (6, 0, 2)])
    assert unseen_ahead_3d(_mapa(), ORIGIN, RES, cami, (0.0, 0.0, 2.0), 2.0) is None


def test_unseen_desconegut_en_una_pujada():
    """Vòxel desconegut a z 3,1 sobre el camí que puja: es detecta a la seva z, no a la del dron."""
    g = _mapa()
    _posa(g, (1.5, 0.0, 3.1), UNKNOWN)
    cami = _dens([(0, 0, 2), (2, 0, 3.5), (5, 0, 3.5)])
    r = unseen_ahead_3d(g, ORIGIN, RES, cami, (0.0, 0.0, 2.0), 2.0)
    assert r is not None and r[1] == 'desconegut' and 1.6 < r[0] < 2.0 and r[2][2] > 3.0
    assert unseen_ahead_3d(g, ORIGIN, RES, _dens([(0, 0, 2), (5, 0, 2)]), (0, 0, 2), 2.0) is None


def test_unseen_ocupat_i_distancia():
    g = _mapa()
    _posa(g, (1.1, 0.0, 2.0), OCCUPIED)
    r = unseen_ahead_3d(g, ORIGIN, RES, _dens([(0, 0, 2), (6, 0, 2)]), (0.0, 0.0, 2.0), 2.0)
    assert r[1] == 'ocupat' and 1.0 <= r[0] <= 1.0625            # cara del vòxel a x = 1,0


def test_unseen_mes_enlla_de_clear_ahead():
    g = _mapa()
    _posa(g, (2.6, 0.0, 2.0), UNKNOWN)
    cami = _dens([(0, 0, 2), (6, 0, 2)])
    assert unseen_ahead_3d(g, ORIGIN, RES, cami, (0.0, 0.0, 2.0), 2.0) is None
    assert unseen_ahead_3d(g, ORIGIN, RES, cami, (0.0, 0.0, 2.0), 3.0)[1] == 'desconegut'


def test_unseen_pujada_vertical():
    """Pas de sortida vertical: un vòxel desconegut 1 m per sobre del dron es detecta."""
    g = _mapa()
    _posa(g, (3.0, 3.0, 2.6), UNKNOWN)
    cami = _dens([(3, 3, 1.125), (3, 3, 4.0), (6, 3, 4.0)])
    r = unseen_ahead_3d(g, ORIGIN, RES, cami, (3.0, 3.0, 1.5), 2.0)
    assert r[1] == 'desconegut' and 1.0 <= r[0] <= 1.0625         # cara a z = 2,5


def test_unseen_comença_al_dron_i_no_mira_enrere():
    """El tros ja recorregut (desconegut) no compta; el recorregut comença al dron."""
    g = _mapa()
    _posa(g, (0.5, 0.0, 2.0), UNKNOWN)
    cami = _dens([(0, 0, 2), (6, 0, 2)])
    assert unseen_ahead_3d(g, ORIGIN, RES, cami, (1.5, 0.0, 2.0), 2.0) is None
    assert 0.3 <= unseen_ahead_3d(g, ORIGIN, RES, cami, (0.2, 0.0, 2.0), 2.0)[0] <= 0.3625


def test_unseen_fora_de_la_graella():
    cami = _dens([(10, 0, 2), (16, 0, 2)])
    r = unseen_ahead_3d(_mapa(), ORIGIN, RES, cami, (13.0, 0.0, 2.0), 2.0)
    assert r[1] == 'desconegut' and 0.9 < r[0] < 1.1                # la graella acaba a x = 14


def test_unseen_cami_d_un_sol_punt():
    """Camí retallat a 1 punt (tram final): es mira dron -> objectiu, no només el dron (auditoria)."""
    g = _mapa()
    assert unseen_ahead_3d(g, ORIGIN, RES, [(8.0, 5.0, 2.0)], (6.5, 5.0, 2.0), 2.0) is None
    _posa(g, (7.3, 5.0, 2.0), UNKNOWN)
    r = unseen_ahead_3d(g, ORIGIN, RES, [(8.0, 5.0, 2.0)], (6.5, 5.0, 2.0), 2.0)
    assert r[1] == 'desconegut' and 0.75 <= r[0] <= 0.8125
    g = _mapa()
    _posa(g, (8.0, 5.0, 2.0), OCCUPIED)                                  # l'objectiu mateix
    assert unseen_ahead_3d(g, ORIGIN, RES, [(8.0, 5.0, 2.0)], (6.5, 5.0, 2.0), 2.0)[1] == 'ocupat'


# ------------------------------------------------------------ decisions del seguidor (pas 9)

def test_lookahead_unseen_cami_lliure_i_ocupat():
    assert STOP_UNSEEN == 1.0
    assert lookahead_unseen(None, 0.75) == 0.75
    assert lookahead_unseen((1.9, 'ocupat', None), 0.75) == 0.0        # ocupat: parada immediata
    assert lookahead_unseen((0.1, 'ocupat', None), 0.75) == 0.0


def test_lookahead_unseen_frenada_suau_i_parada():
    assert lookahead_unseen((2.0, 'desconegut', None), 0.75) == 0.75   # d - 1,0 = 1,0 > 0,75
    assert math.isclose(lookahead_unseen((1.5, 'desconegut', None), 0.75), 0.5)
    assert math.isclose(lookahead_unseen((1.1, 'desconegut', None), 0.75), 0.1)
    assert lookahead_unseen((1.0, 'desconegut', None), 0.75) == 0.0    # d <= stop_unseen: parada
    assert lookahead_unseen((0.3, 'desconegut', None), 0.75) == 0.0


def test_unseen_progressa_amb_histeresi_d_un_voxel():
    assert unseen_progressa(None)
    assert not unseen_progressa((1.9, 'ocupat', None))
    assert not unseen_progressa((1.0, 'desconegut', None))
    assert not unseen_progressa((1.25, 'desconegut', None))            # frontera a 1,25: encallat
    assert unseen_progressa((1.26, 'desconegut', None))


def test_stall_since_conserva_l_inici_i_es_reinicia_en_avançar():
    assert stall_since(None, 10.0, False) is None
    assert stall_since(None, 10.0, True) == 10.0
    assert stall_since(10.0, 14.0, True) == 10.0
    assert stall_since(10.0, 14.0, False) is None


def test_stall_action_avis_i_land():
    assert stall_action(None, 100.0, 8.0, 25.0, True) is None
    assert stall_action(0.0, 7.99, 8.0, 25.0, True) is None
    assert stall_action(0.0, 8.0, 8.0, 25.0, True) == 'avis'
    assert stall_action(0.0, 24.99, 8.0, 25.0, True) == 'avis'
    assert stall_action(0.0, 25.0, 8.0, 25.0, True) == 'land'
    assert stall_action(0.0, 500.0, 8.0, 25.0, False) == 'avis'        # land_after < 0: mai LAND


def test_frenada_suau_s_atura_a_un_metre_de_la_frontera():
    """Integració: camí recte, mapa lliure fins a x = 3 i desconegut després. La pastanaga amb el
    lookahead efectiu no passa mai de x = 2 (1,0 m abans de la frontera) + 1 mostra (res/4 =
    0,0625 m: la 1a mostra desconeguda pot caure fins a 1 pas més enllà de la vora del vòxel; mesurat
    2,029). És a dir, el dron s'atura a 0,94–1,00 m de la frontera, sempre > R_xy 0,90 m."""
    g = _mapa()
    g[:, :, int((3.0 - ORIGIN[0]) / RES):] = UNKNOWN
    cami = _dens([(0, 0, 2), (8, 0, 2)])
    for x in np.arange(0.0, 2.01, 0.25):
        pos = (x, 0.0, 2.0)
        la = lookahead_unseen(unseen_ahead_3d(g, ORIGIN, RES, cami, pos, 2.0), 0.75)
        if la > 0.0:
            c, _, _ = carrot_point_3d(cami, pos, la, DZ)
            assert c[0] <= 2.0 + RES / 4.0 + 1e-6
        else:
            assert x >= 2.0 - 1e-6


# --- Gir quiet pas a pas (DIARI §48) ---------------------------------------------------------
RATE, DT = math.radians(30.0), 0.05        # 30 °/s a 20 Hz -> 1,5° per cicle


def _wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def test_turn_yaw_step_amb_objectiu_fix_fa_el_mateix_que_ramp_angle():
    """Objectiu fix: la consigna pas a pas és la mateixa rampa de 30 °/s que abans (90° en 3 s)."""
    yaw, sentit = 0.0, 0
    for k in range(1, 70):
        yaw, sentit = turn_yaw_step(yaw, math.radians(90.0), RATE, DT, sentit)
        assert math.isclose(yaw, ramp_angle(0.0, math.radians(90.0), RATE, k * DT), abs_tol=1e-9)
    assert math.isclose(yaw, math.radians(90.0)) and sentit == 0        # no es passa


def test_turn_yaw_step_replanificacio_que_creua_180_no_salta_ni_inverteix():
    """El cas de l'auditor: gir des de 0° cap a +170°; a mig gir un pla nou dona -170° (= +190°).
    Abans (rampa des de yaw0 = 0° fix): la consigna saltava de +90° a -90° en 1 cicle. Ara: cap pas
    > 1,5° i continua girant a l'esquerra fins a +190°."""
    yaw, sentit = 0.0, 0
    for _ in range(60):                                   # 3 s -> +90°
        yaw, sentit = turn_yaw_step(yaw, math.radians(170.0), RATE, DT, sentit)
    assert math.isclose(yaw, math.radians(90.0), abs_tol=1e-9) and sentit == 1
    # la rampa vella saltava 180°:
    vell = ramp_angle(0.0, math.radians(-170.0), RATE, 61 * DT)
    assert abs(_wrap(vell - yaw)) > math.radians(170.0)
    objectiu = math.radians(-170.0)
    for _ in range(200):
        nou, sentit = turn_yaw_step(yaw, objectiu, RATE, DT, sentit)
        pas = _wrap(nou - yaw)
        assert -1e-9 <= pas <= RATE * DT + 1e-9            # mai salta ni gira enrere
        yaw = nou
    assert math.isclose(_wrap(yaw - objectiu), 0.0, abs_tol=1e-9) and sentit == 0


def test_turn_yaw_step_objectiu_que_tremola_a_180_no_inverteix_el_sentit():
    """Un gir de 180° (p. ex. tornar enrere) amb un pla que tremola ±2° al voltant de l'oposat: el
    camí curt canvia de costat a cada cicle. Amb la memòria de sentit, la consigna gira sempre cap
    al costat del 1r pas (aquí la dreta: -178°) i hi arriba en ~6 s; sense memòria (sentit = 0 a
    cada pas) es quedaria a prop de 0°."""
    yaw, sentit = 0.0, 0
    for k in range(130):
        obj = math.radians(178.0 if k % 2 else -178.0)
        nou, sentit = turn_yaw_step(yaw, obj, RATE, DT, sentit)
        assert abs(_wrap(nou - yaw)) <= RATE * DT + 1e-9                   # mai salta
        if abs(_wrap(yaw - math.pi)) > math.radians(4.0):                  # fora de la banda ±2°
            assert _wrap(nou - yaw) < 0.0                                  # sempre a la dreta
        yaw = nou
    assert abs(_wrap(yaw - math.pi)) < math.radians(3.0)
    sense, _s = 0.0, 0
    for k in range(130):
        sense, _s = turn_yaw_step(sense, math.radians(178.0 if k % 2 else -178.0), RATE, DT)
    assert abs(sense) < math.radians(3.0)


def test_turn_yaw_step_canvi_de_sentit_real_es_continu():
    """Si el pla nou queda clarament a l'altre costat (fora del marge de 20°), el sentit canvia,
    però sense salt: el pas és com a molt rate * dt."""
    yaw, sentit = turn_yaw_step(math.radians(40.0), math.radians(90.0), RATE, DT, 1)
    assert sentit == 1
    nou, sentit = turn_yaw_step(yaw, math.radians(-60.0), RATE, DT, sentit)
    assert sentit == -1 and math.isclose(_wrap(nou - yaw), -RATE * DT, abs_tol=1e-9)


def test_turn_yaw_step_dt_retallat_i_casos_limit():
    # un cicle perdut de 2 s o una parada: com a molt rate * 0,1 s = 3°
    yaw, s = turn_yaw_step(0.0, math.radians(90.0), RATE, 2.0)
    assert math.isclose(yaw, math.radians(3.0), abs_tol=1e-9) and s == 1
    assert turn_yaw_step(0.3, 1.0, RATE, -1.0) == (0.3, 1)            # dt < 0: no es mou
    assert turn_yaw_step(0.5, 0.5, RATE, DT, 1) == (0.5, 0)            # ja hi és
    yaw, s = turn_yaw_step(0.0, 2.0, 0.0, DT)                          # rate <= 0: de cop
    assert math.isclose(yaw, 2.0) and s == 0
    # exactament a 180° sense sentit previ: tria un sentit i hi va sense passar de ±pi
    yaw, s = turn_yaw_step(0.0, math.pi, RATE, DT)
    assert s in (1, -1) and math.isclose(abs(yaw), RATE * DT, abs_tol=1e-9)
    # la consigna sempre surt dins (-pi, pi]
    yaw, s = turn_yaw_step(math.radians(179.5), math.radians(-170.0), RATE, DT, 1)
    assert -math.pi < yaw <= math.pi and math.isclose(yaw, math.radians(-179.0), abs_tol=1e-9)


# --- Columna sota el dron amb el làser cap avall (DIARI §50) ---------------------------------


def test_clear_column_below_allibera_fins_a_30_cm_del_terra():
    """Dron a (0,1, 0,1, 3,0) i làser 3,0 m: terra a z 0 -> lliures els vòxels sencers de 0,30 m
    al vòxel del dron: [0,50, 3,25) = capes 2..12 de la columna (8, 8). La resta, intacta."""
    g = _mapa(UNKNOWN)
    g2, n = clear_column_below(g, ORIGIN, RES, (0.1, 0.1, 3.0), 3.0)
    assert n == 11
    assert np.all(g2[2:13, 8, 8] == FREE)
    assert g2[1, 8, 8] == UNKNOWN and g2[13, 8, 8] == UNKNOWN        # el vòxel del terra i el de sobre
    assert np.all(g == UNKNOWN)                                       # l'entrada no es toca
    g2[2:13, 8, 8] = UNKNOWN
    assert np.all(g2 == UNKNOWN)                                      # cap altra columna


def test_clear_column_below_no_toca_els_ocupats_ni_casos_invalids():
    g = _mapa(UNKNOWN)
    g[6, 8, 8] = OCCUPIED                                             # p. ex. el sostre d'un mur
    g[9, 8, 8] = FREE
    g2, n = clear_column_below(g, ORIGIN, RES, (0.1, 0.1, 3.0), 3.0)
    assert g2[6, 8, 8] == OCCUPIED and n == 9                         # 11 - ocupat - ja lliure
    for d in (0.0, -1.0, float('nan'), float('inf')):
        g3, n3 = clear_column_below(g, ORIGIN, RES, (0.1, 0.1, 3.0), d)
        assert n3 == 0 and g3 is g
    assert clear_column_below(g, ORIGIN, RES, (50.0, 0.1, 3.0), 3.0)[1] == 0   # fora del mapa
    assert clear_column_below(g, ORIGIN, RES, (0.1, 0.1, 0.4), 0.3)[1] == 0    # a terra: res
    g4 = _mapa(FREE)
    g5, n5 = clear_column_below(g4, ORIGIN, RES, (0.1, 0.1, 3.0), 3.0)
    assert n5 == 0 and g5 is g4                                       # res a canviar: cap còpia


def test_baixada_vertical_a_l_objectiu_es_desencalla_amb_el_laser():
    """El cas del 2n intent de c2: el camí acaba amb una baixada vertical de 0,8 m dins de vòxels
    que el LiDAR no ha vist (sota el dron). Sense el làser: 'desconegut' a < 1,0 m -> parada. Amb
    el làser (terra a 2,9 m per sota): camí vist i lliure."""
    g = _mapa(FREE)
    g[:12, 8, 8] = UNKNOWN                                            # columna de sota, mai vista
    cami = _dens([(-1.0, 0.1, 2.9), (0.1, 0.1, 2.9), (0.1, 0.1, 2.1)])
    pos = (0.1, 0.1, 2.9)
    davant = unseen_ahead_3d(g, ORIGIN, RES, cami, pos, 2.0)
    assert davant is not None and davant[1] == 'desconegut'
    assert lookahead_unseen(davant, 0.75) == 0.0
    g2, n = clear_column_below(g, ORIGIN, RES, pos, 2.9)
    assert n > 0
    assert unseen_ahead_3d(g2, ORIGIN, RES, cami, pos, 2.0) is None
