"""Radar mmWave de 77 GHz emulat (Fita 5d, Fase 37). Funcions pures (NumPy, sense ROS).

Què fa: a partir del núvol NET del LiDAR 3D de Gazebo (/lidar3d/points, abans del fum) fabrica
les deteccions que donaria un radar frontal de 77 GHz tipus TI IWR6843AOP:
  - Camp de visió frontal ±60° en azimut i ±15° en elevació (D4: el LiDAR pare només arriba a
    ±15°, així que el radar no pot inventar res entre 15° i 20°).
  - Resolució angular baixa: cel·les de 5° (azimut) × 10° (elevació) = 24 × 3 = 72 cel·les.
    Per cel·la es queda el retorn MÉS PROPER (primer eco del feix).
  - Abast 0,5–15 m. Soroll esfèric: sigma_r 0,08 m, sigma_az 2,5°, sigma_el 4,5°.
  - Probabilitat de detecció P_D de 0,75 a 0,92 (sortejada cada escombrada), 1–3 ecos falsos
    (clutter) per escombrada amb Doppler aleatori.
  - Doppler radial de cada detecció:  v_r = −d·v_radar + N(0, sigma_v = 0,05 m/s)
    (d = direcció unitària real de l'eco; v_r < 0 = s'acosta). Entorn estàtic.
  - El fum NO afecta el radar: lambda = c/f = 3,9 mm >> partícules de ~1 µm (Rayleigh).

Honestedat: és una emulació geomètrica (sense propagació electromagnètica, multicamí, RCS físic
ni penetració de materials). El camp 'rcs' és sintètic (dBsm aleatori), NO físic.

D3 — Marc: els punts del LiDAR són a lidar3d_link (0,33 m sobre base_link, sense gir). El radar
       s'emula a l'origen del LiDAR i els seus punts es publiquen a base_link sumant
       RADAR_ORIGIN = (0, 0, 0,33) explícitament. doppler_ego fa servir el MATEIX origen per
       calcular les direccions.
  D4 — FOV vertical ±15°, 3 franges de 10° (−15..−5, −5..5, 5..15).
  D6 — La velocitat "real" del radar (per fabricar el Doppler) NO es deriva de /ground_truth/pose
       mostra a mostra: aquest tòpic surt d'un temporitzador a 50 Hz que REPETEIX la darrera pose
       de Gazebo (ground_truth.py). PoseVelocity descarta les repeticions i ajusta una recta
       (mínims quadrats) sobre una finestra >= 0,1 s: sense pics de derivada.

Marcs: entrada lidar3d_link (FLU); sortida base_link (FLU). La velocitat que mesura el Doppler
és la del PUNT on hi ha el radar (inclou ω × 0,33 m si el dron fa roll/pitch), en eixos de
base_link.
"""
import math
import struct
from collections import deque
from typing import NamedTuple

import numpy as np

from .voxel_map_3d import LIDAR_OFFSET

# Origen del radar a base_link (D3): el radar s'emula al mateix punt que el LiDAR.
RADAR_ORIGIN = np.asarray(LIDAR_OFFSET, dtype=float)

DEFAULT_RADAR = {
    'az_fov_deg': 60.0,      # ±60° azimut
    'el_fov_deg': 15.0,      # ±15° elevació (D4)
    'az_bin_deg': 5.0,       # cel·les de 5° × 10°
    'el_bin_deg': 10.0,
    'r_min': 0.5,            # m
    'r_max': 15.0,           # m
    'sigma_r': 0.08,         # m
    'sigma_az_deg': 2.5,
    'sigma_el_deg': 4.5,
    'sigma_v': 0.05,         # m/s, soroll del Doppler
    'p_d_min': 0.75,         # probabilitat de detecció (sortejada per escombrada)
    'p_d_max': 0.92,
    'clutter_min': 1,        # ecos falsos per escombrada
    'clutter_max': 3,
    'clutter_v_max': 3.0,    # m/s, Doppler dels ecos falsos (uniforme ±)
    'rcs_min': 0.0,          # dBsm sintètic dels ecos reals (NO físic)
    'rcs_max': 15.0,
    'rcs_clutter_min': -15.0,
    'rcs_clutter_max': -5.0,
}

# Camps de /radar/points (float32, 20 B per punt)
RADAR_FIELDS = (('x', 0), ('y', 4), ('z', 8), ('rcs', 12), ('doppler', 16))
RADAR_POINT_STEP = 20


def merge_params(overrides=None):
    p = dict(DEFAULT_RADAR)
    p.update(overrides or {})
    return p


def n_bins(params):
    """(n_azimut, n_elevació): 24 × 3 amb els valors per defecte."""
    n_az = int(round(2.0 * params['az_fov_deg'] / params['az_bin_deg']))
    n_el = int(round(2.0 * params['el_fov_deg'] / params['el_bin_deg']))
    return n_az, n_el


# ------------------------------------------------------------------ geometria

def cart_to_sph(xyz):
    """(r, azimut, elevació) en radians; azimut 0 = +x (endavant), positiu cap a +y (esquerra)."""
    xyz = np.asarray(xyz, dtype=float)
    r = np.linalg.norm(xyz, axis=-1)
    az = np.arctan2(xyz[..., 1], xyz[..., 0])
    with np.errstate(invalid='ignore', divide='ignore'):
        el = np.arcsin(np.clip(xyz[..., 2] / np.where(r > 0, r, 1.0), -1.0, 1.0))
    return r, az, el


def sph_to_cart(r, az, el):
    ce = np.cos(el)
    return np.stack([r * ce * np.cos(az), r * ce * np.sin(az), r * np.sin(el)], axis=-1)


def bin_index(az, el, params):
    """Índex de cel·la (az_i · n_el + el_i) o −1 si és fora del FOV. Les vores (±60°, ±15°)
    compten com a dins (el LiDAR té anells exactament a ±15°)."""
    n_az, n_el = n_bins(params)
    a_fov, e_fov = math.radians(params['az_fov_deg']), math.radians(params['el_fov_deg'])
    eps = 1e-6
    dins = (np.abs(az) <= a_fov + eps) & (np.abs(el) <= e_fov + eps)
    ai = np.clip(np.floor((az + a_fov) / math.radians(params['az_bin_deg'])), 0, n_az - 1)
    ei = np.clip(np.floor((el + e_fov) / math.radians(params['el_bin_deg'])), 0, n_el - 1)
    idx = (ai * n_el + ei).astype(np.int64)
    return np.where(dins, idx, -1)


def first_echo_per_bin(r, bins):
    """Índexs del retorn més proper de cada cel·la (bins >= 0), ordenats per cel·la."""
    valid = np.flatnonzero(bins >= 0)
    if valid.size == 0:
        return valid
    order = valid[np.lexsort((r[valid], bins[valid]))]
    b = bins[order]
    first = np.ones(len(order), dtype=bool)
    first[1:] = b[1:] != b[:-1]
    return order[first]


def radial_velocity(dirs, v_sensor):
    """Doppler ideal: v_r = −d·v (negatiu = l'objecte s'acosta al radar)."""
    return -(np.asarray(dirs, dtype=float) @ np.asarray(v_sensor, dtype=float))


# ------------------------------------------------------------------ emulació del radar

def _fov_candidates(xyz, params):
    """Màscara barata (sense trigonometria) dels punts finits que poden ser dins del FOV i de
    l'abast. És un superconjunt amb un marge de 0,1°: bin_index decideix les vores exactes.
    Redueix ~3× la feina de cart_to_sph (el FOV frontal és 1/3 de l'escombrada)."""
    x, y, z = xyz[:, 0], xyz[:, 1], xyz[:, 2]
    ta = math.tan(math.radians(min(params['az_fov_deg'] + 0.1, 89.9)))
    te = math.tan(math.radians(params['el_fov_deg'] + 0.1))
    h2 = x * x + y * y
    r2 = h2 + z * z
    with np.errstate(invalid='ignore'):
        m = (x > 0) & (y * y <= ta * ta * x * x) & (z * z <= te * te * h2)
        m &= (r2 >= params['r_min'] ** 2 * 0.99) & (r2 <= params['r_max'] ** 2 * 1.01)
    return m & np.isfinite(r2)


class GridBins(NamedTuple):
    """Cel·les del radar precalculades per a una graella ordenada del LiDAR (height × width)."""
    idx: np.ndarray       # índexs dins del núvol dels rajos que cauen dins del FOV
    bins: np.ndarray      # cel·la de cada un d'aquests rajos


def grid_bins(grid_dirs, params):
    """GridBins a partir de les direccions de la graella (smoke_core.grid_directions). Amb el
    núvol ordenat de Gazebo, la cel·la de cada raig és FIXA: es calcula un sol cop i a cada
    escombrada només cal la distància dels ~1.900 rajos del FOV (0 trigonometria)."""
    _, az, el = cart_to_sph(grid_dirs)
    b = bin_index(az, el, params)
    idx = np.flatnonzero(b >= 0)
    return GridBins(idx, b[idx])


def grid_matches(xyz, grid_dirs, tol_deg=0.5):
    """True si els punts finits del núvol tenen la direcció de la graella (per validar un cop
    que el núvol és la graella ordenada que s'espera, abans de fer servir grid_bins)."""
    xyz = np.asarray(xyz, dtype=float).reshape(-1, 3)
    r = np.linalg.norm(xyz, axis=1)
    ok = np.isfinite(r) & (r > 0)
    if len(xyz) != len(grid_dirs) or ok.sum() < 10:
        return False
    cosang = np.einsum('ij,ij->i', xyz[ok] / r[ok, None], grid_dirs[ok])
    return bool(cosang.min() >= math.cos(math.radians(tol_deg)))


def simulate_radar(xyz_lidar, v_sensor, params, rng, origin=RADAR_ORIGIN, grid=None):
    """Deteccions del radar a partir d'una escombrada NETA del LiDAR (punts a lidar3d_link).

    xyz_lidar: (N, 3), amb ±inf/NaN per als rajos sense impacte.
    v_sensor:  velocitat (3,) del radar en eixos de base_link, o None si no se sap (Doppler NaN).
    grid:      GridBins si el núvol és la graella ordenada de Gazebo (camí ràpid; mateix resultat).
    Retorna dict: 'xyz' (M, 3) a base_link (D3), 'rcs' (M,), 'doppler' (M,), 'clutter' (M,) bool,
                  'p_d' (la probabilitat de detecció d'aquesta escombrada).
    """
    xyz = np.asarray(xyz_lidar).reshape(-1, 3)          # float32 de Gazebo o float64
    if grid is not None:
        pts = xyz[grid.idx].astype(float)
        with np.errstate(invalid='ignore'):
            r = np.sqrt(np.einsum('ij,ij->i', pts, pts))
            rang = (r >= params['r_min']) & (r <= params['r_max'])     # NaN/inf: fals
        bins = np.where(rang, grid.bins, -1)
    else:
        pts = xyz[_fov_candidates(xyz, params)].astype(float)
        r, az, el = cart_to_sph(pts)
        rang = (r >= params['r_min']) & (r <= params['r_max'])
        bins = np.where(rang, bin_index(az, el, params), -1)
    sel = first_echo_per_bin(r, bins)
    p_d = float(rng.uniform(params['p_d_min'], params['p_d_max']))
    sel = sel[rng.random(len(sel)) < p_d]
    m = len(sel)

    # Doppler amb la direcció REAL de l'eco; posició amb soroll esfèric (com el DOA del radar).
    # Tots els sorteigs d'una escombrada en 2 crides (CPU: cada crida de NumPy costa µs).
    z = rng.standard_normal((4, m))
    u = rng.random(m)
    dirs = pts[sel] / r[sel, None] if m else np.zeros((0, 3))
    if v_sensor is None:
        dop = np.full(m, np.nan)
    else:
        dop = radial_velocity(dirs, v_sensor) + params['sigma_v'] * z[0]
    _, az_s, el_s = cart_to_sph(pts[sel])               # només les ~70 deteccions
    rn = np.maximum(r[sel] + params['sigma_r'] * z[1], 0.0)
    azn = az_s + math.radians(params['sigma_az_deg']) * z[2]
    eln = el_s + math.radians(params['sigma_el_deg']) * z[3]
    xyz_s = sph_to_cart(rn, azn, eln)
    rcs = params['rcs_min'] + (params['rcs_max'] - params['rcs_min']) * u

    # Ecos falsos (clutter): posició, Doppler i rcs aleatoris dins del FOV (uniformes)
    k = int(rng.integers(params['clutter_min'], params['clutter_max'] + 1))
    a_fov, e_fov = math.radians(params['az_fov_deg']), math.radians(params['el_fov_deg'])
    c = rng.random((5, k))
    xyz_c = sph_to_cart(params['r_min'] + (params['r_max'] - params['r_min']) * c[0],
                        a_fov * (2 * c[1] - 1), e_fov * (2 * c[2] - 1))
    dop_c = params['clutter_v_max'] * (2 * c[3] - 1)
    rcs_c = params['rcs_clutter_min'] + (params['rcs_clutter_max']
                                         - params['rcs_clutter_min']) * c[4]

    out_xyz = np.vstack([xyz_s.reshape(-1, 3), xyz_c.reshape(-1, 3)]) + origin    # D3
    return {'xyz': out_xyz,
            'rcs': np.concatenate([rcs, rcs_c]),
            'doppler': np.concatenate([dop, dop_c if v_sensor is not None else np.full(k, np.nan)]),
            'clutter': np.concatenate([np.zeros(m, bool), np.ones(k, bool)]),
            'p_d': p_d}


def lidar_xyz_from_bytes(data, point_step, offsets):
    """(N, 3) float32 dels camps x/y/z d'un PointCloud2 de Gazebo (simulate_radar només passa a
    float64 els ~1.000 punts candidats del FOV)."""
    raw = np.frombuffer(data, dtype=np.uint8)
    if raw.size % point_step or point_step % 4 or any(offsets[k] % 4 for k in ('x', 'y', 'z')):
        raise ValueError(f'{raw.size} bytes, point_step {point_step}, offsets {offsets}: '
                         f'cal múltiples de 4 i núvol sencer')
    f32 = raw.view(np.float32).reshape(-1, point_step // 4)
    return f32[:, [offsets['x'] // 4, offsets['y'] // 4, offsets['z'] // 4]]


def cloud_data_from_cdr(raw, n_bytes):
    """(segell (sec, nanosec), bytes de 'data') d'un sensor_msgs/PointCloud2 serialitzat, sense
    deserialitzar els ~184 KB (CPU). En CDR little-endian el missatge és ... data (uint32 longitud
    + bytes) i is_dense (1 byte), i pot acabar amb 0–3 bytes de farciment: es busca la posició on
    la longitud que precedeix les dades val exactament n_bytes (la mida coneguda del núvol).
    Torna None si no quadra (llavors cal deserialitzar)."""
    if len(raw) < 4 + 8 + 4 + n_bytes + 1 or raw[0] != 0 or raw[1] != 1:
        return None
    for pad in range(4):
        fi = len(raw) - pad - 1                        # índex de is_dense
        ini = fi - n_bytes
        if ini >= 16 and struct.unpack_from('<I', raw, ini - 4)[0] == n_bytes:
            return struct.unpack_from('<iI', raw, 4), memoryview(raw)[ini:fi]
    return None


def pack_radar_points(xyz, rcs, doppler):
    """Bytes de /radar/points: x, y, z, rcs, doppler en float32 (20 B per punt)."""
    a = np.empty((len(xyz), 5), dtype=np.float32)
    a[:, 0:3] = xyz
    a[:, 3] = rcs
    a[:, 4] = doppler
    return a.tobytes()


def unpack_radar_points(data, point_step, offsets):
    """(xyz (M, 3), rcs (M,), doppler (M,)) en float64 a partir dels bytes de /radar/points."""
    raw = np.frombuffer(data, dtype=np.uint8)
    if raw.size % point_step or point_step % 4:
        raise ValueError(f'{raw.size} bytes, point_step {point_step}')
    f32 = raw.view(np.float32).reshape(-1, point_step // 4)
    col = {k: offsets[k] // 4 for k in ('x', 'y', 'z', 'rcs', 'doppler')}
    xyz = f32[:, [col['x'], col['y'], col['z']]].astype(float)
    return xyz, f32[:, col['rcs']].astype(float), f32[:, col['doppler']].astype(float)


def fov_segments(params, origin=RADAR_ORIGIN, n_arc=8):
    """Segments (K, 2, 3) a base_link del con del radar per a RViz2 (LINE_LIST): 4 arestes des de
    l'origen fins a r_max i els arcs superior i inferior a r_max."""
    a, e, R = (math.radians(params['az_fov_deg']), math.radians(params['el_fov_deg']),
               params['r_max'])
    segs = []
    for sa in (-a, a):
        for se in (-e, e):
            segs.append((origin, origin + sph_to_cart(R, sa, se)))
    azs = np.linspace(-a, a, n_arc + 1)
    for se in (-e, e):
        p = origin + sph_to_cart(R, azs, np.full_like(azs, se))
        segs += [(p[i], p[i + 1]) for i in range(n_arc)]
    for sa in (-a, a):
        segs.append((origin + sph_to_cart(R, sa, -e), origin + sph_to_cart(R, sa, e)))
    return np.array(segs, dtype=float)


# ------------------------------------------------------------------ velocitat real (D6)

def pose_from_cdr(raw):
    """(x, y, z, qx, qy, qz, qw) d'un geometry_msgs/PoseStamped serialitzat, sense deserialitzar.

    En CDR little-endian (capçalera 00 01 00 00) el missatge acaba EXACTAMENT amb els 7 float64
    de la pose (alineats a 8 bytes, res al darrere): són els darrers 56 bytes. Estalvia CPU a
    50 Hz. Torna None si la codificació no és CDR little-endian (llavors cal deserialitzar).
    """
    if len(raw) < 4 + 8 + 4 + 56 or raw[0] != 0 or raw[1] != 1:
        return None
    return struct.unpack_from('<7d', raw, len(raw) - 56)


def radar_origin_from_pose(x, y, z, qx, qy, qz, qw, h=float(RADAR_ORIGIN[2])):
    """Posició a 'map' de l'origen del radar (h metres sobre base_link): p + R·(0, 0, h).
    R·e_z és la 3a columna de la matriu del quaternió."""
    return (x + h * 2.0 * (qx * qz + qw * qy),
            y + h * 2.0 * (qy * qz - qw * qx),
            z + h * (1.0 - 2.0 * (qx * qx + qy * qy)))


class PoseVelocity:
    """Velocitat del radar a partir de poses del món, sense pics de derivada (D6).

    add(t, p): t = instant d'arribada (s, monotònic), p = posició (3,) a 'map'. Una pose IDÈNTICA
    a l'última guardada i arribada a menys de `repeat_gap` s és una repetició del temporitzador
    de ground_truth (50 Hz) i es descarta. velocity(t) ajusta una recta per mínims quadrats a les
    mostres de [t − window, t] (calen >= min_samples i >= min_span s) i en torna el pendent. Si
    no n'hi ha prou (dron quiet: només es guarda una pose idèntica cada >= 40 ms; o forats
    d'arribada de fins a 60 ms, DIARI_ERRORS §55), es torna a provar amb max_window.
    """

    def __init__(self, window=0.2, min_span=0.1, min_samples=3, repeat_gap=0.04, max_age=0.3,
                 history=1.0, max_window=0.4):
        self.window, self.min_span, self.min_samples = window, min_span, min_samples
        self.max_window = max(max_window, window)
        self.repeat_gap, self.max_age, self.history = repeat_gap, max_age, history
        self.t = deque()
        self.p = deque()
        self.repeats = 0

    def add(self, t, p):
        p = np.asarray(p, dtype=float)
        if self.t and t - self.t[-1] < self.repeat_gap and np.array_equal(p, self.p[-1]):
            self.repeats += 1
            return False
        self.t.append(float(t))
        self.p.append(p)
        while self.t and self.t[0] < t - self.history:
            self.t.popleft()
            self.p.popleft()
        return True

    def velocity(self, t_now):
        """Velocitat (3,) a 'map' o None si no hi ha prou mostres recents."""
        if not self.t or t_now - self.t[-1] > self.max_age:
            return None
        t = np.fromiter(self.t, dtype=float)
        for w in (self.window, self.max_window):
            sel = (t >= t_now - w) & (t <= t_now + 1e-9)
            ts = t[sel]
            if len(ts) >= self.min_samples and ts[-1] - ts[0] >= self.min_span:
                P = np.array(self.p)[sel]
                tc = ts - ts.mean()
                return (tc[:, None] * (P - P.mean(axis=0))).sum(axis=0) / (tc ** 2).sum()
        return None
