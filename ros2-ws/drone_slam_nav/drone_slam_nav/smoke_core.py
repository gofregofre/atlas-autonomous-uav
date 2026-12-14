"""Fum volumètric per al LiDAR 3D (Fita 5d, Fase 36). Funcions pures (NumPy, sense ROS).

Què fa: degrada un núvol NET de Gazebo (/lidar3d/points) com ho faria una zona de fum real a un
LiDAR de 905 nm. Gazebo no simula fum: s'aplica per programa ("fum per programa", honestedat).

Model físic (presentacio_wow/blueprint_5c_5d.md §3.- Cada zona és un el·lipsoide en ENU ('map'): centre (x, y, z), semieixos (rx, ry, rz), gir yaw
    al voltant de z, extinció màxima beta0 (1/m) i exponent gamma:
        beta(p) = beta0 · max(0, 1 − u²)^gamma,   u² = (dx'/rx)² + (dy'/ry)² + (dz'/rz)²
    Visibilitat de Koschmieder: V ≈ 3,912 / beta0 (beta0 = 1,0 -> 3,9 m).
  - Per a cada raig: tram dins del fum [t_in, t_out] (quadràtica raig–el·lipsoide, exacta) i
    profunditat òptica tau = ∫ beta dt (gamma = 1 i 2: polinomis de grau 2 i 4 en t, en forma
    tancada, idèntica a Gauss-Legendre de 5 punts; altres gamma: Gauss-Legendre de 5 punts).
  - Beer-Lambert en doble camí (anar i tornar): T = exp(−2·tau).
  - Retrodispersió (retorn fals dins el fum, intensitat baixa) amb probabilitat
        P_bs = p_bs_max · (1 − T)    (només si tau > tau_bs_min)
    a la distància  r_bs = clip(t_in + Exp(mitjana 1/(2·beta_mitjana)) + N(0, sigma_bs)).
  - Si no hi ha retrodispersió, el retorn real arriba amb probabilitat
        P_ret = clip(T · (1 − alpha_range · (R/R_max)²), 0, 1)   (0 si T < t_min)
    i amb intensitat I0 · T. Si tampoc, el raig es perd (±inf, com el cel obert de Gazebo).

Correccions obligatòries aplicades:
  D1 — Gazebo gpu_lidar NO dona reflectivitat física: la intensitat base I0 es SINTETITZA per a
       tots els impactes sòlids, uniforme a [i0_min, i0_max] = [180, 220], abans de multiplicar
       per T. Si no, tot el món tindria intensitat baixa i el mapa ho prendria per fum.
  D5 — Rajos sense impacte (±inf, ~1.000 de 5.760 cap al cel): es tracten amb R_eff = max_range
       (30 m) per calcular el tram dins el fum i la retrodispersió. La direcció d'aquests rajos
       surt de la graella ordenada 16 × 360 de Gazebo (fila = anell −15°..+15° cada 2°, columna =
       azimut −180°..179°, DIARI_ERRORS §47); la dels rajos amb impacte, del mateix punt.
  D8 — Les funcions no toquen capçaleres: el node conserva header.stamp exacte. Els marcadors de
       RViz2 es limiten a <= 25 esferes en total (smoke_marker_spheres).

Marcs: els punts del núvol són a lidar3d_link (FLU, sense gir respecte de base_link, 0,33 m amunt,
voxel_map_3d.LIDAR_OFFSET). La pose de base_link a 'map' (ENU) ve de /ground_truth/pose: el fum
és part del MÓN simulat (com Gazebo), no del "cervell"; el cervell (mapper_3d) no llegeix mai
config/smoke_zones.yaml.
"""
import math
from typing import NamedTuple

import numpy as np
import yaml

# Codis de què li ha passat a cada raig (estadístiques i tests)
NET = 0          # fora del fum o tau = 0: punt original, intensitat I0
ATENUAT = 1      # ha travessat fum i el retorn real ha arribat (intensitat I0·T)
RETRO = 2        # retrodispersió: punt fals dins el fum (intensitat baixa)
PERDUT = 3       # ha travessat fum i no ha tornat res (±inf)

# Graella del gpu_lidar de models/x500_lidar3d/model.sdf
SCAN_V_MIN, SCAN_V_MAX = -0.2618, 0.2618          # rad (±15°), 16 anells
SCAN_H_MIN, SCAN_H_MAX = -3.14159, 3.12414        # rad (−180°..179°), 360 columnes

# Nodes i pesos de Gauss-Legendre de 5 punts a [−1, 1]
_GL_X, _GL_W = np.polynomial.legendre.leggauss(5)

DEFAULT_PARAMS = {
    'max_range': 30.0,       # m: abast del LiDAR (R_eff dels rajos ±inf, D5)
    'min_range': 0.5,        # m: el LiDAR no dona res més a prop
    'i0_min': 180.0,         # D1: intensitat sintètica dels impactes sòlids
    'i0_max': 220.0,
    'p_bs_max': 0.45,        # probabilitat màxima de retrodispersió
    'tau_bs_min': 0.15,      # per sota, el fum és massa prim per retornar res
    'sigma_bs': 0.20,        # m: soroll de distància dels retorns de fum
    'i_bs_min': 8.0,         # intensitat dels retorns de fum
    'i_bs_max': 28.0,
    'alpha_range': 0.30,     # pèrdua de retorn amb la distància
    't_min': 0.08,           # transmissió mínima per tenir retorn real
}


class SmokeZone(NamedTuple):
    name: str
    x: float          # centre ENU (m)
    y: float
    z: float
    rx: float         # semieixos (m)
    ry: float
    rz: float
    yaw: float        # rad, gir al voltant de z
    beta0: float      # extinció al centre (1/m)
    gamma: float      # exponent de caiguda cap a la vora (1..2)


def visibility_m(beta0):
    """Visibilitat meteorològica de Koschmieder (contrast 2 %): V = 3,912 / beta0 (m)."""
    return 3.912 / float(beta0) if beta0 > 0 else math.inf


def make_zone(d):
    """SmokeZone a partir d'un diccionari del YAML (valida els camps)."""
    z = SmokeZone(name=str(d.get('name', 'fum')), x=float(d['x']), y=float(d['y']),
                  z=float(d['z']), rx=float(d['rx']), ry=float(d['ry']), rz=float(d['rz']),
                  yaw=math.radians(float(d.get('yaw_deg', 0.0))), beta0=float(d['beta0']),
                  gamma=float(d.get('gamma', 1.0)))
    if min(z.rx, z.ry, z.rz) <= 0:
        raise ValueError(f'{z.name}: semieixos han de ser > 0')
    if z.beta0 < 0 or not 0.5 <= z.gamma <= 4.0:
        raise ValueError(f'{z.name}: beta0 >= 0 i gamma entre 0,5 i 4')
    return z


def load_smoke_config(path, scenario):
    """(zones, params) de l'escenari `scenario` de config/smoke_zones.yaml."""
    with open(path, encoding='utf-8') as f:
        cfg = yaml.safe_load(f)
    escenaris = cfg.get('scenarios') or {}
    if scenario not in escenaris:
        raise ValueError(f'{path}: escenari {scenario!r} desconegut '
                         f'(possibles: {sorted(escenaris)})')
    params = dict(DEFAULT_PARAMS)
    for k, v in (cfg.get('params') or {}).items():
        if k not in DEFAULT_PARAMS:
            raise ValueError(f'{path}: paràmetre desconegut {k!r}')
        params[k] = float(v)
    zones = [make_zone(d) for d in (escenaris[scenario] or [])]
    return zones, params


# ------------------------------------------------------------------ geometria dels rajos

def grid_directions(height, width, v_lim=(SCAN_V_MIN, SCAN_V_MAX),
                    h_lim=(SCAN_H_MIN, SCAN_H_MAX)):
    """Direccions unitàries (height·width, 3) del LiDAR (FLU), en l'ordre del núvol de Gazebo.

    Fila i = anell (elevació de v_lim[0] a v_lim[1]); columna j = azimut (de h_lim[0] a h_lim[1]).
    """
    el = np.linspace(v_lim[0], v_lim[1], height) if height > 1 else np.zeros(1)
    az = np.linspace(h_lim[0], h_lim[1], width) if width > 1 else np.zeros(1)
    E, A = np.meshgrid(el, az, indexing='ij')
    ce = np.cos(E)
    d = np.stack([ce * np.cos(A), ce * np.sin(A), np.sin(E)], axis=-1)
    return d.reshape(-1, 3)


def ranges_and_directions(xyz, grid_dirs=None):
    """Distància (N,) i direcció unitària (N, 3) de cada raig, en el marc del LiDAR.

    Punts finits: de les seves coordenades. Rajos no finits (±inf o NaN): distància inf i la
    direcció de `grid_dirs` (si no n'hi ha, (1, 0, 0); D5).
    """
    xyz = np.asarray(xyz, dtype=float).reshape(-1, 3)
    if grid_dirs is not None:
        d = np.asarray(grid_dirs, dtype=float).reshape(-1, 3)
        if len(d) != len(xyz):
            raise ValueError(f'graella de {len(d)} direccions per a {len(xyz)} punts')
    else:
        d = np.zeros((len(xyz), 3))
        d[:, 0] = 1.0
    with np.errstate(invalid='ignore', over='ignore'):
        r = np.sqrt(np.einsum('ij,ij->i', xyz, xyz))
        ok = np.isfinite(r) & (r > 1e-9)
        d = np.where(ok[:, None], xyz / np.where(ok, r, 1.0)[:, None], d)
    r = np.where(ok, r, np.inf)
    return r, d


def _zone_matrix(zone):
    """Matriu 3×3 ENU -> marc de la zona escalat pels semieixos (gir −yaw i divisió per r)."""
    c, s = math.cos(zone.yaw), math.sin(zone.yaw)
    return np.array([[c / zone.rx, s / zone.rx, 0.0],
                     [-s / zone.ry, c / zone.ry, 0.0],
                     [0.0, 0.0, 1.0 / zone.rz]])


def _to_unit_sphere(points_or_dirs, zone, is_dir):
    """Coordenades del marc de la zona escalades pels semieixos (el·lipsoide -> esfera unitat)."""
    v = np.asarray(points_or_dirs, dtype=float)
    if not is_dir:
        v = v - np.array([zone.x, zone.y, zone.z])
    return v @ _zone_matrix(zone).T


def extinction(points, zone):
    """beta(p) (1/m) de la zona per a punts (..., 3) en ENU."""
    q = _to_unit_sphere(points, zone, is_dir=False)
    u2 = (q ** 2).sum(axis=-1)
    return zone.beta0 * np.maximum(0.0, 1.0 - u2) ** zone.gamma


def _ray_quadratic(origin, dirs, zone):
    """Coeficients de |q(t)|² = A·t² + B·t + C, amb q = punt del raig o + t·d a l'esfera unitat.

    u²(t) del model és aquest polinomi: serveix per a la intersecció (u² = 1) i per a beta(t).
    """
    o = _to_unit_sphere(np.asarray(origin, dtype=float).reshape(3), zone, False)
    d = _to_unit_sphere(dirs, zone, True)
    return np.einsum('ij,ij->i', d, d), 2.0 * (d @ o), float(o @ o)


def _interval(A, B, C):
    disc = B * B - 4.0 * A * (C - 1.0)
    t_in = np.full(len(A), np.nan)
    t_out = np.full(len(A), np.nan)
    ok = (disc > 0) & (A > 0)
    sq = np.sqrt(disc[ok])
    t_in[ok] = (-B[ok] - sq) / (2.0 * A[ok])
    t_out[ok] = (-B[ok] + sq) / (2.0 * A[ok])
    return t_in, t_out


def _tau(A, B, C, t0, t1, zone, force_gl=False):
    """∫ beta0·max(0, 1 − u²(t))^gamma dt de t0 a t1 (0 si t1 <= t0).

    PRECONDICIÓ: [t0, t1] dins del tram [t_in, t_out] de l'el·lipsoide (allà 1 − u² >= 0 i el
    max(0, ·) no fa res). Amb gamma = 1 o 2 l'integrand és un polinomi de grau 2 o 4 en t i es fa
    en forma tancada centrada al punt mig (s = t − mig: els termes senars s'anul·len). És el
    mateix valor que Gauss-Legendre de 5 punts (exacta fins a grau 9) però sense la matriu (M, 5)
    (cost dominant a 10 Hz). Altres gamma: Gauss-Legendre de 5 punts.
    """
    valid = np.isfinite(t0) & np.isfinite(t1) & (t1 > t0)
    tau = np.zeros(len(t0))
    if not valid.any():
        return tau
    a, b = t0[valid], t1[valid]
    h, mid = 0.5 * (b - a), 0.5 * (b + a)
    Av, Bv = A[valid], B[valid]
    if zone.gamma in (1.0, 2.0) and not force_gl:
        w0 = 1.0 - ((Av * mid + Bv) * mid + C)      # 1 − u² al punt mig
        w1 = -(2.0 * Av * mid + Bv)                  # derivada
        w2 = -Av                                     # 1 − u²(mig + s) = w0 + w1·s + w2·s²
        h3 = h * h * h
        if zone.gamma == 1.0:
            integral = 2.0 * h * w0 + (2.0 / 3.0) * h3 * w2
        else:
            integral = (2.0 * h * w0 * w0 + (2.0 / 3.0) * h3 * (w1 * w1 + 2.0 * w0 * w2)
                        + 0.4 * h3 * h * h * w2 * w2)
        tau[valid] = zone.beta0 * integral
        return tau
    ts = mid[:, None] + h[:, None] * _GL_X[None, :]                     # (M, 5)
    u2 = (Av[:, None] * ts + Bv[:, None]) * ts + C
    beta = zone.beta0 * np.maximum(0.0, 1.0 - u2) ** zone.gamma
    tau[valid] = h * (beta @ _GL_W)
    return tau


def ray_ellipsoid(origin, dirs, zone):
    """Tram (t_in, t_out) de cada raig dins l'el·lipsoide; NaN si no el toca.

    origin (3,), dirs (N, 3) unitàries, en ENU. t pot ser negatiu (darrere del sensor).
    """
    return _interval(*_ray_quadratic(origin, dirs, zone))


def optical_depth(origin, dirs, t0, t1, zone):
    """tau = ∫_{t0}^{t1} beta(o + t·d) dt per raig (es retalla al tram dins el fum). 0 si buit."""
    A, B, C = _ray_quadratic(origin, dirs, zone)
    t_in, t_out = _interval(A, B, C)
    a = np.maximum(np.asarray(t0, dtype=float), t_in)   # fora de l'el·lipsoide beta = 0
    b = np.minimum(np.asarray(t1, dtype=float), t_out)  # (NaN si no el toca: tau 0)
    return _tau(A, B, C, a, b, zone)


# ------------------------------------------------------------------ degradació

def degrade_scan(ranges, dirs_lidar, R_map_lidar, origin_map, zones, params, rng):
    """Aplica el fum a un escaneig. Tot vectoritzat (0 bucles per raig).

    ranges (N,): distància de cada raig (inf = sense impacte); dirs_lidar (N, 3) unitàries (FLU
    del LiDAR); R_map_lidar (3, 3): gir LiDAR -> 'map'; origin_map (3,): posició del LiDAR a 'map'.
    Retorna (ranges_nous (N,) amb inf = perdut, intensitat (N,), codi (N,) NET/ATENUAT/RETRO/PERDUT,
    tau (N,)).
    """
    p = params
    r = np.asarray(ranges, dtype=float)
    n = len(r)
    dirs_map = np.asarray(dirs_lidar, dtype=float) @ np.asarray(R_map_lidar, dtype=float).T
    o = np.asarray(origin_map, dtype=float).reshape(3)
    i0 = rng.uniform(p['i0_min'], p['i0_max'], n)                       # D1
    out_r = r.copy()
    inten = i0.copy()
    codi = np.full(n, NET, dtype=np.uint8)

    # 1) Profunditat òptica. Només es treballa amb els rajos que toquen cada el·lipsoide
    #    (subconjunt `k`): a 10 Hz el cost el fan les operacions sobre els 5.760 rajos.
    tau = np.zeros(n)
    bs_lo = np.full(n, np.nan)       # tram de la PRIMERA zona travessada (on neix el retorn fals)
    bs_hi = np.full(n, np.nan)
    bs_beta = np.zeros(n)
    for z in zones:
        if z.beta0 <= 0:
            continue
        A, B, C = _ray_quadratic(o, dirs_map, z)
        k = np.flatnonzero(B * B - 4.0 * A * (C - 1.0) > 0)
        if not len(k):
            continue
        t_in, t_out = _interval(A[k], B[k], C)
        rk = r[k]
        r_eff = np.where(np.isfinite(rk), rk, p['max_range'])            # D5
        a = np.maximum(t_in, 0.0)
        b = np.minimum(t_out, r_eff)
        tz = _tau(A[k], B[k], C, a, b, z)
        tau[k] += tz
        nou = (tz > 0) & (np.isnan(bs_lo[k]) | (a < bs_lo[k]))
        kn = k[nou]
        bs_lo[kn], bs_hi[kn] = a[nou], b[nou]
        bs_beta[kn] = tz[nou] / (b[nou] - a[nou])

    s = np.flatnonzero(tau > 0)
    if not len(s):
        return out_r, inten, codi, tau

    # 2) Què li passa a cada raig amb fum (subconjunt `s`)
    ts, rs = tau[s], r[s]
    fin = np.isfinite(rs)
    T = np.exp(-2.0 * ts)
    p_bs = np.where(ts > p['tau_bs_min'], p['p_bs_max'] * (1.0 - T), 0.0)
    r_eff = np.where(fin, rs, p['max_range'])
    p_ret = np.clip(T * (1.0 - p['alpha_range'] * (r_eff / p['max_range']) ** 2), 0.0, 1.0)
    p_ret = np.where((T < p['t_min']) | ~fin, 0.0, p_ret)
    u = rng.random(len(s))
    retro = u < p_bs
    real = ~retro & (u < p_bs + (1.0 - p_bs) * p_ret)
    lo = np.maximum(bs_lo[s], p['min_range'])
    hi = bs_hi[s]
    possible = retro & (hi > lo)
    perdut = ~real & ~possible                   # inclou retrodispersió a < min_range

    # Retorn fals: on comença el fum + recorregut exponencial + soroll
    m = s[possible]
    if len(m):
        rb = (bs_lo[m] + rng.exponential(1.0, len(m)) / np.maximum(2.0 * bs_beta[m], 1e-6)
              + rng.normal(0.0, p['sigma_bs'], len(m)))
        out_r[m] = np.clip(rb, lo[possible], hi[possible])
        inten[m] = rng.uniform(p['i_bs_min'], p['i_bs_max'], len(m))
        codi[m] = RETRO
    sr = s[real]
    inten[sr] = i0[sr] * T[real]
    codi[sr] = ATENUAT
    sp = s[perdut]
    out_r[sp] = np.inf
    inten[sp] = 0.0
    codi[sp] = PERDUT
    return out_r, inten, codi, tau


# ------------------------------------------------------------------ núvol empaquetat

def degrade_cloud_bytes(data, point_step, offsets, grid_dirs, R_map_lidar, origin_map, zones,
                        params, rng):
    """Bytes del núvol amb el fum aplicat (mateixa mida, ordre i camps; anell i farciment intactes).

    offsets: {'x', 'y', 'z', 'intensity'} -> byte dins el punt (float32, múltiples de 4).
    Retorna (bytes, codi (N,)). Els rajos perduts queden (inf, inf, inf) com el cel de Gazebo.
    """
    raw = np.frombuffer(data, dtype=np.uint8)
    if raw.size % point_step or point_step % 4 or any(offsets[k] % 4 for k in ('x', 'y', 'z', 'intensity')):
        raise ValueError(f'{raw.size} bytes, point_step {point_step} i offsets {offsets}: '
                         f'cal múltiples de 4 i núvol sencer')
    f32 = raw.view(np.float32).reshape(-1, point_step // 4).copy()      # 1 còpia del núvol
    cx, cy, cz, ci = (offsets[k] // 4 for k in ('x', 'y', 'z', 'intensity'))
    xyz = f32[:, [cx, cy, cz]].astype(float)
    r, d = ranges_and_directions(xyz, grid_dirs)
    r2, inten, codi, _ = degrade_scan(r, d, R_map_lidar, origin_map, zones, params, rng)
    canvi = np.flatnonzero((codi == RETRO) | (codi == PERDUT))
    if len(canvi):
        r_c = r2[canvi]
        nou = np.full((len(canvi), 3), np.inf)          # perduts: (inf, inf, inf)
        fin = np.isfinite(r_c)
        nou[fin] = d[canvi[fin]] * r_c[fin, None]
        f32[canvi, cx], f32[canvi, cy], f32[canvi, cz] = nou[:, 0], nou[:, 1], nou[:, 2]
    f32[:, ci] = inten
    return f32.tobytes(), codi


# ------------------------------------------------------------------ marcadors RViz2

def smoke_marker_spheres(zones, max_spheres=25, seed=7):
    """Esferes per dibuixar el fum a RViz2: 3 halos niats per zona + volutes (D8: <= max_spheres).

    Retorna una llista de dicts {center (3,), scale (3,) diàmetres, yaw, alpha}.
    Les volutes es reparteixen dins l'el·lipsoide (més denses al centre) amb llavor fixa, i la
    transparència és proporcional a beta/beta0 al seu centre.
    """
    zones = [z for z in zones if z.beta0 > 0]
    out = []
    if not zones:
        return out
    halos = min(3, max_spheres // len(zones))
    for z in zones:
        for f, a in [(0.45, 0.28), (0.75, 0.16), (1.0, 0.08)][:halos]:
            out.append({'center': np.array([z.x, z.y, z.z]),
                        'scale': 2.0 * f * np.array([z.rx, z.ry, z.rz]), 'yaw': z.yaw,
                        'alpha': a})
    lliures = max(0, max_spheres - len(out))
    per_zona = lliures // len(zones)
    rng = np.random.default_rng(seed)
    for z in zones:
        n = 0
        while n < per_zona:
            q = rng.normal(0.0, 0.45, 3)              # densitat més alta al centre
            if (q ** 2).sum() >= 0.9:
                continue
            c, s = math.cos(z.yaw), math.sin(z.yaw)
            lx, ly, lz = q[0] * z.rx, q[1] * z.ry, q[2] * z.rz
            centre = np.array([z.x + c * lx - s * ly, z.y + s * lx + c * ly, z.z + lz])
            b = float(extinction(centre, z)) / z.beta0
            d = 2.0 * 0.35 * min(z.rx, z.ry, z.rz) * rng.uniform(0.7, 1.3)
            out.append({'center': centre, 'scale': np.array([d, d, d]), 'yaw': 0.0,
                        'alpha': 0.05 + 0.25 * b})
            n += 1
    return out[:max_spheres]
