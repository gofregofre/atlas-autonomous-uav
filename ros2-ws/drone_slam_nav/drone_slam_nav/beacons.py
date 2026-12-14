"""Balises de posició coneguda: lectura de config/beacons.yaml, model SDF de la columna
i simulació de les mesures (r, phi) que rep l'EKF."""
import os

import numpy as np
import yaml

from .ekf import angle_wrap, measurement_model


def default_config_path():
    """Ruta del beacons.yaml instal·lat amb el paquet."""
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory('drone_slam_nav'), 'config', 'beacons.yaml')


def load_beacons(path):
    """Llegeix i valida el YAML de balises. Retorna el diccionari complet."""
    with open(path, encoding='utf-8') as f:
        cfg = yaml.safe_load(f)

    beacons = cfg.get('beacons') or []
    if not beacons:
        raise ValueError(f'{path}: no hi ha cap balisa')
    noms = [b['name'] for b in beacons]
    if len(set(noms)) != len(noms):
        raise ValueError(f'{path}: noms de balisa repetits {noms}')
    for b in beacons:
        b['x'] = float(b['x'])
        b['y'] = float(b['y'])
        b['color'] = [float(c) for c in b.get('color', [0.8, 0.8, 0.8])]
    return cfg


def landmarks_xy(cfg):
    """Llista [(x, y), ...] en ENU, en el mateix ordre que el YAML (format del teu EKF)."""
    return [(b['x'], b['y']) for b in cfg['beacons']]


def column_center_z(cfg):
    col = cfg['column']
    return col['z_base'] + col['height'] / 2.0


def column_sdf(name, radius, height, color):
    """Model SDF d'una columna cilíndrica estàtica (amb col·lisió, visible per a la càmera)."""
    r, g, b = color
    geometria = f'<cylinder><radius>{radius}</radius><length>{height}</length></cylinder>'
    return (
        '<?xml version="1.0"?>'
        '<sdf version="1.9">'
        f'<model name="{name}">'
        '<static>true</static>'
        '<link name="link">'
        f'<collision name="collision"><geometry>{geometria}</geometry></collision>'
        f'<visual name="visual"><geometry>{geometria}</geometry>'
        f'<material><ambient>{r} {g} {b} 1</ambient><diffuse>{r} {g} {b} 1</diffuse></material>'
        '</visual>'
        '</link>'
        '</model>'
        '</sdf>'
    )


def simulate_measurements(x, y, theta, landmarks, Q, rng):
    """Mesures (r, phi) des de la pose REAL (x, y, theta) cap a cada landmark, amb soroll Q.

    Equivalent a range_bearing() del codi original: geometria exacta (measurement_model de
    l'EKF) + soroll gaussià N(0, Q). Tot en ENU; phi és relatiu al rumb del dron.
    Retorna una llista de vectors 2x1, en el mateix ordre que `landmarks` (format d'EKF.correct).
    """
    pose = np.array([[x], [y], [theta]], dtype=float)
    Q = np.asarray(Q, dtype=float)
    mesures = []
    for lm in landmarks:
        z = measurement_model(pose, lm) + rng.multivariate_normal([0.0, 0.0], Q).reshape(2, 1)
        z[1, 0] = angle_wrap(z[1, 0])
        mesures.append(z)
    return mesures


def pack_measurements(ids, measurements):
    """[id0, r0, phi0, id1, r1, phi1, ...] per a std_msgs/Float64MultiArray.

    `id` = índex de la balisa dins del YAML. Així es poden enviar NOMÉS les balises vistes
    (camp de visió, abast...) i l'EKF continua sabent quina és cada una.
    """
    if len(ids) != len(measurements):
        raise ValueError(f'{len(ids)} ids però {len(measurements)} mesures')
    data = []
    for i, z in zip(ids, measurements):
        z = np.asarray(z, dtype=float).reshape(2)
        data += [float(i), float(z[0]), float(z[1])]
    return data


def unpack_measurements(data):
    """Inversa de pack_measurements: retorna (ids, [z 2x1, ...]) llestos per a EKF.correct."""
    if len(data) % 3 != 0:
        raise ValueError(f'Longitud {len(data)} no és múltiple de 3 (id, r, phi)')
    ids, mesures = [], []
    for k in range(0, len(data), 3):
        ids.append(int(round(data[k])))
        mesures.append(np.array([[data[k + 1]], [data[k + 2]]], dtype=float))
    return ids, mesures
