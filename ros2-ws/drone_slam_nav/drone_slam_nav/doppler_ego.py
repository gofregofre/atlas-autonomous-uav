"""Ego-velocitat del dron a partir del Doppler del radar (Fita 5d, Fase 37). Funcions pures.

Idea (Kellner 2013; Doer & Trommer 2020): si el món és estàtic, cada detecció i del radar compleix
    v_r,i = −d_i · v + soroll        (d_i = direcció unitària des del radar, v = velocitat del radar)
Amb M >= 3 deteccions en direccions diferents és un sistema lineal sobredeterminat  A·v = v_r,
A = −D. Es resol en dos passos:
  1. RANSAC: es proven `iterations` trios de deteccions a l'atzar; cada trio dona una v candidata
     (sistema 3 × 3) i es compten les deteccions que la compleixen amb |residu| < inlier_th.
     Es queda la candidata amb més deteccions d'acord.
  2. Mínims quadrats (LSQ) amb totes les deteccions d'acord, 2 cops (refina i torna a classificar).
Les deteccions que NO compleixen el model (|residu| >= inlier_th) són objectes que es mouen
(persona, vehicle) o ecos falsos (clutter): es rebutgen en UNA sola escombrada, sense memòria.

Covariància: Cov(v) = s² · (AᵀA)⁻¹ amb s² = suma de residus² / (n − 3). La v només es dona per
bona si hi ha prou deteccions d'acord i la incertesa horitzontal (sigma xy) és petita: si totes
les deteccions venen d'una mateixa direcció (p. ex. una sola paret de cara), la component lateral
no es pot saber i es diu (no s'inventa).

Marcs: les deteccions de /radar/points són a base_link; la direcció es calcula des de l'origen
del radar (mmwave_core.RADAR_ORIGIN = (0, 0, 0,33), D3). La v resultant és la velocitat del radar
en eixos de base_link (FLU). Per passar-la a base_link caldria restar ω × 0,33 m (IMU).
"""
from typing import NamedTuple

import numpy as np

from .mmwave_core import RADAR_ORIGIN

DEFAULT_EGO = {
    'inlier_th': 0.15,        # m/s: |residu| màxim d'una detecció estàtica (3 · sigma_v)
    'iterations': 40,         # trios RANSAC
    'min_points': 6,          # deteccions mínimes per intentar-ho
    'min_inliers': 6,
    'min_inlier_ratio': 0.5,  # fracció mínima de deteccions estàtiques
    'max_sigma_xy': 0.10,     # m/s: incertesa horitzontal màxima per donar la v per bona
    'min_det': 1e-3,          # |det| mínim d'un trio (direccions no coplanars)
}


class EgoVelocity(NamedTuple):
    ok: bool
    v: np.ndarray            # (3,) m/s, eixos base_link (NaN si no es pot)
    cov: np.ndarray          # (3, 3)
    inliers: np.ndarray      # (M,) bool: deteccions estàtiques coherents
    n_inliers: int
    rmse: float              # m/s, residu dels inliers
    reason: str              # 'ok' o per què no


def merge_params(overrides=None):
    p = dict(DEFAULT_EGO)
    p.update(overrides or {})
    return p


def directions_from_points(xyz_base, origin=RADAR_ORIGIN):
    """Direccions unitàries (M, 3) i distàncies (M,) des de l'origen del radar (D3)."""
    rel = np.asarray(xyz_base, dtype=float).reshape(-1, 3) - np.asarray(origin, dtype=float)
    r = np.linalg.norm(rel, axis=1)
    return rel / np.where(r > 0, r, 1.0)[:, None], r


def _lsq(A, b):
    v, *_ = np.linalg.lstsq(A, b, rcond=None)
    return v


def _fail(m, reason):
    nan = np.full(3, np.nan)
    return EgoVelocity(False, nan, np.full((3, 3), np.nan), np.zeros(m, bool), 0, float('nan'),
                       reason)


def ego_velocity(dirs, vr, params, rng):
    """Ego-velocitat (EgoVelocity) a partir de direccions (M, 3) i Doppler (M,)."""
    dirs = np.asarray(dirs, dtype=float).reshape(-1, 3)
    vr = np.asarray(vr, dtype=float).reshape(-1)
    m_tot = len(vr)
    valid = np.isfinite(vr) & np.all(np.isfinite(dirs), axis=1)
    idx_valid = np.flatnonzero(valid)
    M = len(idx_valid)
    if M < max(params['min_points'], 3):
        return _fail(m_tot, f'poques deteccions ({M})')
    A = -dirs[idx_valid]
    b = vr[idx_valid]
    th = params['inlier_th']

    # 1. RANSAC vectoritzat: K trios sense repetició
    K = int(params['iterations'])
    trios = np.argsort(rng.random((K, M)), axis=1)[:, :3]
    At = A[trios]                                   # (K, 3, 3)
    bt = b[trios]                                   # (K, 3)
    det = np.linalg.det(At)
    bons = np.abs(det) > params['min_det']
    if not bons.any():
        return _fail(m_tot, 'direccions coplanars')
    V = np.linalg.solve(At[bons], bt[bons][..., None])[..., 0]      # (K', 3)
    res = np.abs(V @ A.T - b)                                       # (K', M)
    n_ok = (res < th).sum(axis=1)
    best = V[np.argmax(n_ok)]

    # 2. LSQ amb els inliers, dues passades
    inl = np.abs(A @ best - b) < th
    v = best
    for _ in range(2):
        if inl.sum() < 3:
            break
        v = _lsq(A[inl], b[inl])
        inl = np.abs(A @ v - b) < th
    n_in = int(inl.sum())
    inliers = np.zeros(m_tot, bool)
    inliers[idx_valid[inl]] = True
    if n_in < 3:
        return _fail(m_tot, 'cap model coherent')
    r_in = A[inl] @ v - b[inl]
    rmse = float(np.sqrt(np.mean(r_in ** 2)))
    s2 = max(float((r_in ** 2).sum()) / max(n_in - 3, 1), 1e-6)
    cov = s2 * np.linalg.pinv(A[inl].T @ A[inl])
    sigma_xy = float(np.sqrt(max(np.linalg.eigvalsh(cov[:2, :2]).max(), 0.0)))

    if n_in < params['min_inliers']:
        reason = f'poques deteccions estàtiques ({n_in})'
    elif n_in < params['min_inlier_ratio'] * M:
        reason = f'massa deteccions incoherents ({n_in}/{M})'
    elif sigma_xy > params['max_sigma_xy']:
        reason = f'geometria pobra (sigma xy {sigma_xy:.2f} m/s)'
    else:
        reason = 'ok'
    return EgoVelocity(reason == 'ok', v, cov, inliers, n_in, rmse, reason)


def moving_mask(dirs, vr, v, params):
    """Deteccions incoherents amb la ego-velocitat v (objecte mòbil o clutter): |residu| >= th."""
    res = np.abs(-(np.asarray(dirs, dtype=float) @ np.asarray(v, dtype=float))
                 - np.asarray(vr, dtype=float))
    return np.isfinite(res) & (res >= params['inlier_th'])
