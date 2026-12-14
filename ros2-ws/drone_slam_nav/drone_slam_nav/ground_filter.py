"""Filtre de terra del núvol del LiDAR 3D (Fita 5a), abans de KISS-ICP. Funcions pures (NumPy).

Per què: l'ICP punt-a-punt de KISS-ICP aparella cada punt amb el veí més proper del mapa local.
Els punts de terra sempre troben un veí a sota encara que el dron s'hagi desplaçat, i "estiren"
l'estimació cap a "no m'he mogut" (mesurat a la Fase 22: amb terra 0,5–1,4 m d'error a les
parades del quadrat; sense terra 0,09–0,15 m).

Què fa: treu els punts no finits i els que, en el marc ANIVELLAT del LiDAR, són per sota de
`z_min` (per defecte −1,0 m, és a dir, 1 m per sota del LiDAR). Els punts que queden NO es
transformen: el núvol de sortida conserva el marc del sensor (lidar3d_link) i tots els camps
(x, y, z, intensity, ring), com espera KISS-ICP.

Per què anivellar: el LiDAR va solidari amb el dron. Inclinat 10°, el terra a 20 m queda
20·sin(10°) − h ≈ +1,1 m respecte del LiDAR (a h = 2,3 m) i, sense anivellar, passaria el filtre.
Anivellar = girar amb el roll i el pitch del dron (depth_scan.level_points). El LiDAR està muntat
sense gir respecte de base_link (models/x500_lidar3d: només 0,33 m amunt), o sigui que el roll i
el pitch de PX4 valen tal qual.

Limitació coneguda: a terra el LiDAR és a ≈ 0,4 m del terra, que queda per sobre de z_min i NO es
treu. No fa mal (a terra el dron no es mou en horitzontal); a partir d'≈ 1 m d'altura ja es treu.
"""
import numpy as np

from .depth_scan import level_points


def xyz_from_buffer(data, point_step, offsets=(0, 4, 8)):
    """Coordenades (N, 3) float64 d'un núvol empaquetat (bytes de PointCloud2, float32 x, y, z).

    `offsets`: posició en bytes de x, y, z dins de cada punt (camps de PointCloud2).
    """
    raw = np.frombuffer(data, dtype=np.uint8)
    if raw.size % point_step:
        raise ValueError(f'{raw.size} bytes no és múltiple de point_step = {point_step}')
    punts = raw.reshape(-1, point_step)
    cols = [punts[:, o:o + 4].copy().view(np.float32).reshape(-1) for o in offsets]
    return np.stack(cols, axis=1).astype(float)


def keep_mask(xyz, roll=0.0, pitch=0.0, z_min=-1.0):
    """Màscara booleana dels punts a CONSERVAR: finits i amb z anivellada > z_min.

    xyz: (N, 3) en el marc del LiDAR (FLU); roll, pitch del dron en FLU (rad).
    """
    xyz = np.asarray(xyz, dtype=float).reshape(-1, 3)
    finits = np.isfinite(xyz).all(axis=1)
    z = np.full(len(xyz), -np.inf)
    z[finits] = level_points(xyz[finits], roll, pitch)[:, 2]
    return finits & (z > z_min)


def select_points(data, point_step, mask):
    """Bytes dels punts amb mask = True, en el mateix ordre i amb tots els camps intactes."""
    punts = np.frombuffer(data, dtype=np.uint8).reshape(-1, point_step)
    return punts[np.asarray(mask, dtype=bool)].tobytes()
