"""Obstacles fixos de la "zona de combat" (Fita 5): lectura de config/obstacles.yaml,
descomposició de cada obstacle en caixes, model SDF per a Gazebo i distància punt-caixa.

Idea: cada tipus d'obstacle (mur en T, contenidor, ruïna, vehicle, sacs terrers) és una
llista de CAIXES. Les caixes serveixen per a tot:
  - Gazebo: una caixa = un <visual> + un <collision> dins d'un model estàtic.
  - Jutge: distància real del dron a l'obstacle = mínim de les distàncies a les seves caixes.

Convencions (ENU del món de Gazebo, metres, radians):
  - Obstacle: origen (x, y, z) i gir `yaw` al voltant de z. `z` = cota del terra en aquell punt.
  - Caixa local: centre (x, y) i base z0 en el marc de l'obstacle; mides (sx, sy, sz); gir propi yaw.
  - Les caixes que toquen el terra (z0 = 0) s'allarguen `bury` metres cap avall: el terreny de
    baylands no és pla i així no queden flotant (com la base de les columnes, z_base = -1.5).
"""
import math
import os
from typing import NamedTuple

import yaml

# Colors (r, g, b) entre 0 i 1
FORMIGO = (0.62, 0.61, 0.58)
FORMIGO_FOSC = (0.53, 0.52, 0.49)
ARREBOSSAT = (0.71, 0.65, 0.56)
TOTXO = (0.55, 0.33, 0.25)
SORRA = (0.72, 0.65, 0.47)
SORRA_FOSCA = (0.62, 0.55, 0.39)
VERD_OLIVA = (0.29, 0.32, 0.20)
CREMAT = (0.18, 0.17, 0.16)
GOMA = (0.07, 0.07, 0.07)
OXID = (0.50, 0.24, 0.14)

# Llum ambiental de l'escena de baylands (<scene><ambient> de baylands.sdf): és VIOLETA.
# Ogre2 (el motor de Gazebo) IGNORA l'<ambient> dels materials: el llum ambiental multiplica el
# color difús i el gris surt lila. Es corregeix el difús canal per canal amb el factor
# (mitjana/ambient)^TINT_COMP: 0 = sense correcció, 1 = neutre a l'ombra (però verdós al sol).
SCENE_AMBIENT = (0.8, 0.5, 1.0)
TINT_COMP = 0.5


def scene_color(color):
    """Color difús que, sota el llum violeta de baylands, es veu com `color`."""
    mitjana = sum(SCENE_AMBIENT) / 3
    return tuple(min(1.0, c * (mitjana / s) ** TINT_COMP) for c, s in zip(color, SCENE_AMBIENT))


class Box(NamedTuple):
    x: float       # centre (m)
    y: float
    z0: float      # cota de la base (m)
    sx: float      # mides (m)
    sy: float
    sz: float
    yaw: float     # rad
    color: tuple


def _box(x, y, z0, sx, sy, sz, color, yaw=0.0):
    return Box(float(x), float(y), float(z0), float(sx), float(sy), float(sz), float(yaw),
               tuple(float(c) for c in color))


# ---------------------------------------------------------------- tipus d'obstacle
# Cada funció rep el diccionari de l'obstacle (YAML) i retorna caixes en el marc LOCAL.
# L'eix x local és la "llargada" de l'obstacle.

def _t_wall(o):
    """Fila de murs en T de formigó (T-wall de 3,7 m, segments d'1,52 m amb base d'1,2 m)."""
    n = int(o.get('count', 5))
    h = float(o.get('height', 3.7))
    w, gap = 1.52, 0.04
    llarg = n * w + (n - 1) * gap
    caixes = []
    for i in range(n):
        cx = -llarg / 2 + w / 2 + i * (w + gap)
        color = FORMIGO if i % 2 == 0 else FORMIGO_FOSC
        caixes.append(_box(cx, 0.0, 0.0, w, 1.2, 0.45, color))         # peu de la T
        caixes.append(_box(cx, 0.0, 0.45, w, 0.3, h - 0.45, color))     # placa vertical
    return caixes


def _container(o):
    """Contenidor marítim (6,06 o 12,19 m × 2,44 × 2,59), un o més pisos apilats."""
    llarg = float(o.get('length', 6.06))
    pisos = int(o.get('levels', 1))
    colors = o.get('colors') or [OXID]
    w, h = 2.44, 2.59
    caixes = []
    for k in range(pisos):
        color = colors[k % len(colors)]
        caixes.append(_box(0.0, 0.0, k * h, llarg, w, h, color))
        # portes: marc fosc a l'extrem +x
        caixes.append(_box(llarg / 2 + 0.02, 0.0, k * h + 0.1, 0.04, w - 0.2, h - 0.2, CREMAT))
    return caixes


def _ruined_wall(o):
    """Paret en ruïnes: trams d'1 m amb alçades irregulars (0 = forat) i runa al peu."""
    alcades = [float(h) for h in o['heights']]
    gruix = float(o.get('thickness', 0.4))
    w = float(o.get('segment', 1.0))
    llarg = len(alcades) * w
    caixes = []
    for i, h in enumerate(alcades):
        if h <= 0.0:
            continue
        cx = -llarg / 2 + w / 2 + i * w
        color = ARREBOSSAT if h > 2.0 else TOTXO
        caixes.append(_box(cx, 0.0, 0.0, w, gruix, h, color))
    # runa: blocs baixos al costat -y de la paret, girats
    for k, (rx, ry, rs, ryaw) in enumerate([(-0.3, -1.0, 0.9, 0.4), (0.25, -1.4, 0.6, 1.1),
                                            (0.1, -0.9, 0.5, 2.0)]):
        cx = rx * llarg
        caixes.append(_box(cx, ry, 0.0, rs * 1.6, rs, rs * 0.5, TOTXO if k % 2 else ARREBOSSAT, ryaw))
    return caixes


def _vehicle(o):
    """Vehicle abandonat fet de caixes: `kind` = truck (camió de 6,5 m) o car (cotxe de 4,3 m)."""
    color = o.get('color', VERD_OLIVA)
    if o.get('kind', 'truck') == 'truck':
        caixes = [
            _box(0.0, 0.0, 0.5, 6.5, 2.3, 0.5, GOMA),              # xassís
            _box(2.25, 0.0, 1.0, 1.8, 2.3, 1.5, color),            # cabina (davant = +x)
            _box(-0.9, 0.0, 1.0, 4.3, 2.4, 1.9, color),            # caixa de càrrega
        ]
        rodes_x, ample, d = (2.3, -1.2, -2.4), 2.3, 1.0
    else:
        caixes = [
            _box(0.0, 0.0, 0.3, 4.3, 1.8, 0.7, color),             # carrosseria
            _box(-0.2, 0.0, 1.0, 2.2, 1.6, 0.6, color),            # habitacle
        ]
        rodes_x, ample, d = (1.4, -1.4), 1.8, 0.65
    for rx in rodes_x:
        for costat in (-1, 1):
            caixes.append(_box(rx, costat * (ample / 2 - 0.1), 0.0, d, 0.35, d, GOMA))
    return caixes


def _sandbags(o):
    """Parapet de sacs terrers: 3 fileres que s'estrenyen cap amunt (1,2 m d'alt)."""
    llarg = float(o.get('length', 5.0))
    caixes = []
    for k, (gruix, color) in enumerate([(0.9, SORRA), (0.75, SORRA_FOSCA), (0.6, SORRA)]):
        caixes.append(_box(0.0, 0.0, 0.4 * k, llarg - 0.15 * k, gruix, 0.4, color))
    return caixes


def _apc(o):
    """Blindat 8×8 cremat (≈ 7 m × 3 m × 2,6 m): torreta girada, una roda arrencada i tirada a terra."""
    casc, sup, torre = CREMAT, (0.25, 0.18, 0.12), (0.13, 0.12, 0.11)
    gir = math.radians(float(o.get('turret_deg', 40.0)))
    caixes = [
        _box(0.0, 0.0, 0.45, 6.4, 2.4, 1.0, casc),                 # casc inferior (davant = +x)
        _box(3.45, 0.0, 0.65, 0.5, 2.1, 0.6, casc),                # morro
        _box(-0.4, 0.0, 1.45, 5.0, 2.2, 0.55, sup),                # casc superior, rovellat
        _box(0.3, 0.0, 2.0, 1.7, 1.7, 0.55, torre, gir),           # torreta girada
    ]
    llarg_cano = 2.6
    d = 0.85 + llarg_cano / 2
    caixes.append(_box(0.3 + d * math.cos(gir), d * math.sin(gir), 2.2,
                       llarg_cano, 0.12, 0.12, torre, gir))       # canó
    for rx in (-2.3, -0.8, 0.8, 2.3):
        for costat in (-1, 1):
            if (rx, costat) == (2.3, 1):
                continue                                          # roda arrencada per l'explosió
            caixes.append(_box(rx, costat * 1.38, 0.0, 1.1, 0.36, 1.1, GOMA))
    caixes.append(_box(-4.0, 0.6, 0.0, 1.1, 1.1, 0.36, GOMA, 0.3))   # la roda, tirada al darrere
    return caixes


def _building_frame(o):
    """Esquelet d'edifici esfondrat: 2 pilars, llosa trencada a `slab_z` m, ferros i runa.

    El dron hi pot passar PER SOTA de la llosa (entre els pilars).
    """
    sep = float(o.get('spacing', 4.0))
    z_llosa = float(o.get('slab_z', 3.4))
    p = sep / 2
    return [
        _box(-p, 0.0, 0.0, 0.6, 0.6, z_llosa + 1.2, FORMIGO),          # pilar que continua amunt
        _box(p, 0.0, 0.0, 0.6, 0.6, z_llosa, FORMIGO_FOSC),            # pilar trencat a la llosa
        _box(-p + 1.5, 0.0, z_llosa, 3.0, 2.6, 0.25, FORMIGO),         # tros de llosa gran
        _box(p - 0.3, 0.2, z_llosa, 1.4, 1.8, 0.25, FORMIGO_FOSC, 0.15),  # tros petit, desplaçat
        _box(p - 0.12, 0.12, z_llosa + 0.25, 0.04, 0.04, 0.6, OXID),   # ferros que sobresurten
        _box(p + 0.15, -0.1, z_llosa + 0.25, 0.04, 0.04, 0.45, OXID),
        _box(-p - 0.6, 0.9, 0.0, 1.2, 0.8, 0.5, TOTXO, 0.4),           # runa
        _box(p + 0.7, -0.8, 0.0, 0.9, 0.7, 0.4, ARREBOSSAT, 1.2),
        _box(0.3, 1.6, 0.0, 1.6, 0.6, 0.3, FORMIGO_FOSC, -0.3),        # tros de llosa caigut
    ]


def _hesco(o):
    """Barrera de gabions de sorra (tipus HESCO): mòduls d'1,07 m, 2,2 m d'alt."""
    n = int(o.get('count', 4))
    h = float(o.get('height', 2.2))
    w = 1.07
    return [_box(-n * w / 2 + w / 2 + i * w, 0.0, 0.0, w, w, h,
                 SORRA_FOSCA if i % 2 == 0 else (0.55, 0.53, 0.45))
            for i in range(n)]


TYPES = {
    't_wall': _t_wall,
    'container': _container,
    'ruined_wall': _ruined_wall,
    'vehicle': _vehicle,
    'sandbags': _sandbags,
    'apc': _apc,
    'building_frame': _building_frame,
    'hesco': _hesco,
}


# ---------------------------------------------------------------- lectura del YAML

def default_config_path():
    """Ruta de l'obstacles.yaml instal·lat amb el paquet."""
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory('drone_slam_nav'), 'config', 'obstacles.yaml')


def load_obstacles(path):
    """Llegeix i valida el YAML d'obstacles. Retorna el diccionari complet."""
    with open(path, encoding='utf-8') as f:
        cfg = yaml.safe_load(f)
    obs = cfg.get('obstacles') or []
    if not obs:
        raise ValueError(f'{path}: no hi ha cap obstacle')
    noms = [o['name'] for o in obs]
    if len(set(noms)) != len(noms):
        raise ValueError(f'{path}: noms d\'obstacle repetits {noms}')
    for o in obs:
        if o.get('type') not in TYPES:
            raise ValueError(f'{path}: {o["name"]}: tipus desconegut {o.get("type")!r} '
                             f'(possibles: {sorted(TYPES)})')
        o['x'] = float(o['x'])
        o['y'] = float(o['y'])
        o['z'] = float(o.get('z', 0.0))
        o['yaw'] = math.radians(float(o.get('yaw_deg', 0.0)))
    cfg['bury'] = float(cfg.get('bury', 1.0))
    return cfg


# ---------------------------------------------------------------- geometria

def local_boxes(o, bury=0.0):
    """Caixes de l'obstacle `o` en el seu marc local; les que toquen el terra, enterrades `bury` m."""
    caixes = TYPES[o['type']](o)
    if bury > 0.0:
        caixes = [b._replace(z0=b.z0 - bury, sz=b.sz + bury) if b.z0 <= 1e-9 else b for b in caixes]
    return caixes


def world_boxes(o, bury=0.0):
    """Caixes de l'obstacle `o` en ENU del món (centre girat i desplaçat, yaw sumat)."""
    c, s = math.cos(o['yaw']), math.sin(o['yaw'])
    return [b._replace(x=o['x'] + c * b.x - s * b.y,
                       y=o['y'] + s * b.x + c * b.y,
                       z0=o['z'] + b.z0,
                       yaw=o['yaw'] + b.yaw)
            for b in local_boxes(o, bury)]


def all_world_boxes(cfg):
    """{nom_obstacle: [caixes en el món]} per a tots els obstacles del YAML."""
    return {o['name']: world_boxes(o, cfg['bury']) for o in cfg['obstacles']}


def distance_to_box(px, py, box, pz=None):
    """Distància del punt (px, py[, pz]) a la caixa (0 si és a dins).

    Sense `pz`: distància a la PLANTA de la caixa (2D). Amb `pz`: distància 3D.
    Mètode: passar el punt al marc de la caixa (girar -yaw) i mirar quant surt de cada semieix.
    """
    c, s = math.cos(box.yaw), math.sin(box.yaw)
    dx, dy = px - box.x, py - box.y
    lx = c * dx + s * dy
    ly = -s * dx + c * dy
    ex = max(abs(lx) - box.sx / 2, 0.0)
    ey = max(abs(ly) - box.sy / 2, 0.0)
    ez = 0.0 if pz is None else max(box.z0 - pz, pz - (box.z0 + box.sz), 0.0)
    return math.hypot(ex, ey, ez)


def distance_to_boxes(px, py, boxes, pz=None):
    return min(distance_to_box(px, py, b, pz) for b in boxes)


def box_corners_xy(box):
    """4 cantonades (x, y) de la planta d'una caixa, per dibuixar-la."""
    c, s = math.cos(box.yaw), math.sin(box.yaw)
    hx, hy = box.sx / 2, box.sy / 2
    return [(box.x + c * ax - s * ay, box.y + s * ax + c * ay)
            for ax, ay in ((hx, hy), (-hx, hy), (-hx, -hy), (hx, -hy))]


# ---------------------------------------------------------------- SDF

def obstacle_sdf(o, bury=0.0):
    """Model SDF estàtic de l'obstacle: un link amb un <visual> i un <collision> per caixa.

    Les poses de les caixes són LOCALS: la posició i el yaw de l'obstacle es donen en crear-lo
    (`ros_gz_sim create -x -y -z -Y`).
    """
    parts = []
    for i, b in enumerate(local_boxes(o, bury)):
        pose = f'<pose>{b.x:.3f} {b.y:.3f} {b.z0 + b.sz / 2:.3f} 0 0 {b.yaw:.4f}</pose>'
        geo = f'<geometry><box><size>{b.sx:.3f} {b.sy:.3f} {b.sz:.3f}</size></box></geometry>'
        r, g, bl = scene_color(b.color)
        mat = (f'<material><ambient>{r:.3f} {g:.3f} {bl:.3f} 1</ambient>'
               f'<diffuse>{r:.3f} {g:.3f} {bl:.3f} 1</diffuse>'
               '<specular>0.05 0.05 0.05 1</specular></material>')
        parts.append(f'<collision name="c{i}">{pose}{geo}</collision>'
                     f'<visual name="v{i}">{pose}{geo}{mat}</visual>')
    return ('<?xml version="1.0"?><sdf version="1.9">'
            f'<model name="{o["name"]}"><static>true</static><link name="link">'
            + ''.join(parts) + '</link></model></sdf>')


# ---------------------------------------------------------------- jutge

def surface_distances(x, y, z, columns=(), column_radius=0.0, obstacles=None):
    """Distància del punt (x, y, z) a la SUPERFÍCIE de cada objecte del món: {nom: d}.

    - columns: [(nom, cx, cy), ...] cilindres verticals més alts que el vol -> distància en planta,
      d = |p - c| - column_radius.
    - obstacles: {nom: [Box, ...]} (all_world_boxes) -> distància 3D a la caixa més propera
      (volant per sobre d'un parapet baix, la distància és l'alçada que queda, no 0).
    d = 0 vol dir punt a dins (o tocant). El marge real és d - radi del dron.
    """
    d = {nom: math.hypot(x - cx, y - cy) - column_radius for nom, cx, cy in columns}
    for nom, caixes in (obstacles or {}).items():
        d[nom] = distance_to_boxes(x, y, caixes, pz=z)
    return d
