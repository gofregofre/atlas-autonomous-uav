"""Del núvol de punts de la càmera de profunditat a un "escàner 2D" (r, phi).

Pas a pas (tot amb arrays NumPy de forma (N, 3), una fila per punt):
  1. camera_to_body(): camera_link -> base_link (només una translació: la càmera no està girada).
  2. level_points():   treu la inclinació del dron (roll, pitch) -> marc "anivellat"
                       (x endavant en horitzontal, z amunt de veritat, mateix yaw que el dron).
  3. points_to_scan(): es queda amb la franja d'alçada [z_min, z_max] al voltant del dron,
                       divideix el camp de visió en sectors i guarda el punt MÉS PROPER de cada un.

Convencions (verificades a la Fase 12): el núvol de Gazebo ve en FLU
(x endavant, y esquerra, z amunt), frame 'camera_link'. Píxels sense retorn = +-inf o NaN.
"""
import math

import numpy as np

# Posició de la càmera de profunditat respecte de base_link (m), de x500_depth + OakD-Lite:
# (0.12, 0.03, 0.242) del suport + (0.01233, -0.03, 0.01878) del sensor.
CAMERA_OFFSET = (0.13233, 0.0, 0.26078)
CAMERA_HFOV = 1.274   # rad (73°), camp de visió horitzontal del sensor


def camera_to_body(points, offset=CAMERA_OFFSET):
    """Punts de camera_link a base_link: sumar la posició de la càmera."""
    return np.asarray(points, dtype=float) + np.asarray(offset, dtype=float)


def level_points(points, roll, pitch):
    """Gira els punts del cos (FLU) al marc anivellat: p' = Ry(pitch) · Rx(roll) · p.

    roll, pitch en FLU (veure frames.roll_pitch_flu_from_px4_q).
    """
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    rot_x = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
    rot_y = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
    return np.asarray(points, dtype=float) @ (rot_y @ rot_x).T


def points_to_scan(points, z_min=-0.5, z_max=0.5, fov=math.radians(70.0), n_bins=140,
                   min_range=0.3, max_range=8.0):
    """Escàner 2D a partir de punts anivellats (marc base_link anivellat).

    Retorna un array (n_bins, 2) amb files [r, phi]:
      - phi: centre del sector (rad, 0 = endavant, positiu cap a l'esquerra), dins [-fov/2, fov/2]
      - r:   distància HORITZONTAL al punt més proper del sector dins la franja d'alçada,
             o np.inf si no n'hi ha cap més a prop que max_range ("res fins a max_range").
    Els punts més a prop que min_range es descarten (soroll o el mateix dron).
    """
    pts = np.asarray(points, dtype=float).reshape(-1, 3)
    pts = pts[np.isfinite(pts).all(axis=1)]
    x, y, z = pts[:, 0], pts[:, 1], pts[:, 2]
    r = np.hypot(x, y)
    phi = np.arctan2(y, x)

    ok = (z >= z_min) & (z <= z_max) & (r >= min_range) & (np.abs(phi) <= fov / 2.0)
    amplada = fov / n_bins
    sector = np.clip(((phi[ok] + fov / 2.0) / amplada).astype(int), 0, n_bins - 1)

    r_scan = np.full(n_bins, np.inf)
    np.minimum.at(r_scan, sector, r[ok])        # el més proper de cada sector
    r_scan[r_scan >= max_range] = np.inf

    phi_scan = -fov / 2.0 + (np.arange(n_bins) + 0.5) * amplada
    return np.column_stack([r_scan, phi_scan])
