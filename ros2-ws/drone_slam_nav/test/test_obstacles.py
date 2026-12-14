"""Tests dels obstacles fixos (config/obstacles.yaml): lectura, caixes, SDF, distàncies i disposició."""
import math
import os
import sys
import xml.etree.ElementTree as ET

import pytest

ARREL = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..')
sys.path.insert(0, ARREL)

from drone_slam_nav.beacons import landmarks_xy, load_beacons  # noqa: E402
from drone_slam_nav.obstacles import (TYPES, Box, all_world_boxes, distance_to_box,  # noqa: E402
                                      distance_to_boxes, load_obstacles, local_boxes,
                                      obstacle_sdf, surface_distances, world_boxes)

CONFIG = os.path.join(ARREL, 'config', 'obstacles.yaml')
BEACONS = os.path.join(ARREL, 'config', 'beacons.yaml')
MARGE = 2.0           # m: separació mínima exigida
QUADRAT = 4.0         # m: semicostat del quadrat dels vols de mesura


def _caixa(x=0.0, y=0.0, z0=0.0, sx=2.0, sy=1.0, sz=3.0, yaw=0.0):
    return Box(x, y, z0, sx, sy, sz, yaw, (0.5, 0.5, 0.5))


# ---------------------------------------------------------------- distància punt-caixa

def test_distance_inside_is_zero():
    assert distance_to_box(0.3, -0.2, _caixa()) == 0.0


def test_distance_along_axes():
    b = _caixa()                                   # semieixos 1.0 (x) i 0.5 (y)
    assert distance_to_box(3.0, 0.0, b) == pytest.approx(2.0)
    assert distance_to_box(0.0, -1.5, b) == pytest.approx(1.0)


def test_distance_to_corner_is_diagonal():
    assert distance_to_box(4.0, 4.5, _caixa()) == pytest.approx(5.0)    # (3, 4) des de la cantonada


def test_distance_rotated_box():
    b = _caixa(x=10.0, y=5.0, yaw=math.pi / 2)    # ara és llarga en y (semieix 1.0) i estreta en x (0.5)
    assert distance_to_box(10.0, 8.0, b) == pytest.approx(2.0)
    assert distance_to_box(12.0, 5.0, b) == pytest.approx(1.5)


def test_distance_3d_above_box():
    b = _caixa(sz=1.2)                             # parapet d'1,2 m
    assert distance_to_box(0.0, 0.0, b) == 0.0                    # en planta, a sobre
    assert distance_to_box(0.0, 0.0, b, pz=2.0) == pytest.approx(0.8)
    assert distance_to_box(0.0, 0.0, b, pz=0.5) == 0.0


def test_distance_to_boxes_is_minimum():
    caixes = [_caixa(x=10.0), _caixa(x=-5.0)]
    assert distance_to_boxes(0.0, 0.0, caixes) == pytest.approx(4.0)


# ---------------------------------------------------------------- caixes i transformacions

def test_world_boxes_rotation_and_translation():
    o = {'name': 'c', 'type': 'container', 'x': 3.0, 'y': -2.0, 'z': 0.5, 'yaw': math.pi / 2,
         'length': 6.06}
    cos = world_boxes(o)[0]                        # el cos del contenidor, centrat a l'origen local
    assert (cos.x, cos.y, cos.z0) == pytest.approx((3.0, -2.0, 0.5))
    porta = world_boxes(o)[1]                      # porta a l'extrem +x local -> +y del món
    assert porta.x == pytest.approx(3.0)
    assert porta.y == pytest.approx(-2.0 + 6.06 / 2 + 0.02)
    assert porta.yaw == pytest.approx(math.pi / 2)


def test_bury_extends_only_ground_boxes():
    o = {'name': 'c', 'type': 'container', 'x': 0.0, 'y': 0.0, 'z': 0.0, 'yaw': 0.0, 'levels': 2}
    sense = local_boxes(o)
    amb = local_boxes(o, bury=1.0)
    for a, b in zip(sense, amb):
        if a.z0 <= 0.0:
            assert (b.z0, b.sz) == pytest.approx((a.z0 - 1.0, a.sz + 1.0))
            assert b.z0 + b.sz == pytest.approx(a.z0 + a.sz)       # el sostre no es mou
        else:
            assert b == a


def test_ruined_wall_skips_gaps():
    o = {'name': 'r', 'type': 'ruined_wall', 'heights': [3.0, 0, 0, 2.5]}
    parets = [b for b in local_boxes(o) if b.sz >= 2.0]
    assert len(parets) == 2
    assert [b.x for b in parets] == pytest.approx([-1.5, 1.5])


def test_every_type_builds_boxes():
    exemples = {'t_wall': {}, 'container': {}, 'ruined_wall': {'heights': [2.0, 3.0]},
                'vehicle': {'kind': 'car'}, 'sandbags': {}, 'apc': {}, 'building_frame': {},
                'hesco': {}}
    assert set(exemples) == set(TYPES)
    for tipus, extra in exemples.items():
        caixes = local_boxes({'name': 'x', 'type': tipus, **extra})
        assert caixes and all(b.sx > 0 and b.sy > 0 and b.sz > 0 for b in caixes)


# ---------------------------------------------------------------- SDF

def test_sdf_has_one_visual_and_collision_per_box():
    cfg = load_obstacles(CONFIG)
    for o in cfg['obstacles']:
        arrel = ET.fromstring(obstacle_sdf(o, cfg['bury']))
        model = arrel.find('model')
        assert model.get('name') == o['name']
        assert model.find('static').text == 'true'
        n = len(local_boxes(o))
        assert len(model.findall('link/visual')) == n
        assert len(model.findall('link/collision')) == n


# ---------------------------------------------------------------- YAML

def test_load_project_config():
    cfg = load_obstacles(CONFIG)
    assert cfg['world'] == 'baylands'
    assert len(cfg['obstacles']) >= 5
    noms_balises = {b['name'] for b in load_beacons(BEACONS)['beacons']}
    assert not noms_balises & {o['name'] for o in cfg['obstacles']}


def _escriu(tmp_path, text):
    p = tmp_path / 'o.yaml'
    p.write_text(text)
    return str(p)


def test_duplicate_names_rejected(tmp_path):
    p = _escriu(tmp_path, 'obstacles:\n - {name: a, type: sandbags, x: 0, y: 0}\n'
                          ' - {name: a, type: sandbags, x: 5, y: 0}\n')
    with pytest.raises(ValueError, match='repetits'):
        load_obstacles(p)


def test_unknown_type_rejected(tmp_path):
    p = _escriu(tmp_path, 'obstacles:\n - {name: a, type: tanc, x: 0, y: 0}\n')
    with pytest.raises(ValueError, match='desconegut'):
        load_obstacles(p)


# ---------------------------------------------------------------- disposició al món

def _perimetre_quadrat(semi, pas=0.1):
    n = int(round(2 * semi / pas))
    punts = []
    for i in range(n + 1):
        t = -semi + i * pas
        punts += [(t, semi), (t, -semi), (semi, t), (-semi, t)]
    return punts


def test_layout_keeps_clear_of_square_columns_and_origin():
    """Quadrat i origen lliures (≥ 2 m). Les columnes no es creen a la Fita 5, però si algun dia
    es creen alhora amb els obstacles no s'han de trepitjar (≥ 0,5 m de la seva superfície)."""
    cfg = load_obstacles(CONFIG)
    balises = load_beacons(BEACONS)
    radi_col = balises['column']['radius']
    for nom, caixes in all_world_boxes(cfg).items():
        assert distance_to_boxes(0.0, 0.0, caixes) >= MARGE, nom
        for x, y in landmarks_xy(balises):
            assert distance_to_boxes(x, y, caixes) - radi_col >= 0.5, (nom, x, y)
        for x, y in _perimetre_quadrat(QUADRAT):
            assert distance_to_boxes(x, y, caixes) >= MARGE, (nom, x, y)


def test_layout_surrounds_the_flight_area():
    """Geometria vertical (≥ 2,5 m) en almenys 6 dels 8 sectors de 45° vistos des de l'origen."""
    cfg = load_obstacles(CONFIG)
    sectors = set()
    for caixes in all_world_boxes(cfg).values():
        for b in caixes:
            if b.z0 + b.sz >= 2.5:
                sectors.add(int((math.degrees(math.atan2(b.y, b.x)) % 360) // 45))
    assert len(sectors) >= 6, sorted(sectors)


def test_building_frame_can_be_flown_under():
    """Entre els pilars hi ha pas: a 2 m d'alt, sota la llosa, a ≥ 1 m de tot."""
    o = {'name': 'b', 'type': 'building_frame', 'x': 0.0, 'y': 0.0, 'z': 0.0, 'yaw': 0.0}
    caixes = world_boxes(o, bury=1.0)
    assert distance_to_boxes(0.0, 0.0, caixes, pz=2.0) >= 1.0
    assert distance_to_boxes(0.0, 0.0, caixes) == 0.0          # en planta, és "a sobre" de la llosa


def test_obstacles_reach_the_2d_map_band():
    """L'anell interior ha de sortir al mapa 2D volant a 2 m (franja del mapper: 1,5–2,5 m)."""
    cfg = load_obstacles(CONFIG)
    for o in cfg['obstacles']:
        if math.hypot(o['x'], o['y']) < 9.0:
            assert max(b.z0 + b.sz for b in world_boxes(o)) >= 2.2, o['name']


# ---------------------------------------------------------------- jutge (surface_distances)

def test_surface_distances_columns_are_2d():
    d = surface_distances(3.0, 4.0, 50.0, columns=[('c0', 0.0, 0.0)], column_radius=0.3)
    assert d == {'c0': pytest.approx(4.7)}


def test_surface_distances_obstacles_are_3d():
    parapet = [_caixa(x=0.0, y=0.0, sz=1.2)]                 # 2 × 1 m, 1,2 m d'alt
    d = surface_distances(0.0, 0.0, 2.0, obstacles={'sacs': parapet})
    assert d['sacs'] == pytest.approx(0.8)                  # per sobre: queda 0,8 m
    d = surface_distances(4.0, 0.0, 0.5, obstacles={'sacs': parapet})
    assert d['sacs'] == pytest.approx(3.0)                  # al costat: 4 - 1


def test_surface_distances_mixed_and_empty():
    d = surface_distances(0.0, 0.0, 2.0, columns=[('c0', 6.0, 0.0)], column_radius=0.3,
                          obstacles={'mur': [_caixa(x=0.0, y=-5.0)]})
    assert set(d) == {'c0', 'mur'}
    assert d['c0'] == pytest.approx(5.7)
    assert d['mur'] == pytest.approx(4.5)
    assert surface_distances(0.0, 0.0, 2.0) == {}


def test_surface_distances_project_world_from_origin():
    """Dron a l'origen a 2 m: el més proper és el blindat del nord. En planta les seves rodes
    són a 6,0 m, però només fan 1,1 m d'alt: en 3D, a 2 m, la distància és una mica més gran."""
    cfg = load_obstacles(CONFIG)
    caixes = all_world_boxes(cfg)
    d = surface_distances(0.0, 0.0, 2.0, obstacles=caixes)
    assert len(d) == len(cfg['obstacles'])
    assert min(d, key=d.get) == 'apc_burnt_n'
    d_planta = distance_to_boxes(0.0, 0.0, caixes['apc_burnt_n'])
    assert d_planta == pytest.approx(6.0, abs=0.1)
    assert d_planta < d['apc_burnt_n'] < d_planta + 0.3
