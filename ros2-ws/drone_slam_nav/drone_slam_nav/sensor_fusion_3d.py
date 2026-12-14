"""Fusió LiDAR + radar mmWave en un mapa 3D de dues capes (Fita 5d, Fase 38). Funcions pures.

REGLA "CERVELL": res d'aquest fitxer llegeix config/smoke_zones.yaml ni /ground_truth. El fum
es DEDUEIX dels senyals que donaria un sensor real:
  - LiDAR (905 nm): els retorns de retrodispersió del fum tenen INTENSITAT BAIXA i són DISPERSOS
    (cada raig torna a una distància diferent dins el núvol), mentre que una paret dona
    intensitat alta i distàncies que varien suaument d'un raig al del costat.
  - Radar (77 GHz): travessa el fum. Si un raig del radar arriba a r_radar, l'espai d'abans és
    lliure: els vòxels del LiDAR SOSPITOSOS de fum que hi hagi pel camí es poden netejar.

Capes (mateixa graella de 0,25 m que VoxelMap3D, 144 × 144 × 32):
  L_lidar (VoxelMap3D de la 5c, l_hit +1,7 / l_miss −0,4, [−2, 3,5]). Pes de cada impacte:
          net o de baixa intensitat coherent -> 1;  sospitós de fum -> w_smoke = 0,05.
  L_radar (VoxelMap3D a part, l_hit +0,65 / l_miss −0,25, [−3, +4]): prudent, cal >= 2
          deteccions coherents per passar de L_confirm = 0,85 (un eco fals sol no bloqueja).
          Histèresi (DIARI §56): un vòxel confirmat només deixa de ser-ho quan L_radar < 0,0; sense
          ella, els vòxels de la vora parpellegen amb el soroll i el planificador replanifica
          sense parar (13 plans en 25 s, mesurat).
  S       (int8) comptador de sospita per vòxel: +1 per impacte LiDAR de baixa intensitat (fins a
          s_max); 0 en rebre un impacte NET (intensitat alta). Sospitós = S >= 1.

Classificació de cada punt del LiDAR (necessita el núvol ORDENAT 16 × 360 de Gazebo):
  CLEAN  intensitat >= i_smoke_th (45)
  LOW    intensitat < 45 però distància coherent amb els veïns (dispersió <= disp_th): pot ser
         una paret real vista a través del fum (I = I0 · T); compta com a impacte complet
  SMOKE  intensitat < 45 i dispersió > disp_th (0,30 m): retrodispersió -> pes 0,05
Dispersió local = mediana de |r − r_veí| amb els 4 veïns de la imatge de distàncies (azimut
circular, anells sense donar la volta); sense cap veí finit = infinita (punt aïllat).

els vòxels del raig fins a r_radar − clear_margin (1,0 m) que siguin SOSPITOSOS reben
L_lidar −= clear_step (1,2). Mai es toca un vòxel amb un impacte net recent (S = 0): els pilars
prims de building_frame_e (0,6 m) no es poden esborrar encara que el feix del radar (sigma 2,5° ×
4,5°, 0,44 × 0,79 m a 10 m) hi passi pel costat.

Fusió per al planificador (blueprint_5c_5d.md §3.3, amb D7 també a la segona branca):
  L_fused = max(L_lidar, L_radar)                         si L_radar > L_confirm i no hi ha veto
          = L_lidar + k_free · min(0, L_radar)            si el vòxel és sospitós
          = L_lidar                                       altrament
  Veto del LiDAR (DIARI §56): si el vòxel NO és sospitós i el LiDAR l'ha vist lliure clarament
  (L_lidar <= l_lidar_free_veto = −1,0, >= 3 rajos nets), el radar no el pot ocupar: el feix del
  radar (sigma_el 4,5°) "taca" per sobre dels obstacles i cap al terra. El LiDAR CEC (dins o
  darrere del fum, L_lidar ≈ 0) no veta res: allà mana el radar.

Filtres de les deteccions del radar abans d'integrar-les (només amb dades del "cervell": la fitxa
del sensor i la pròpia alçada; DIARI §56):
  - fora del FOV (|az| > 60°, |el| > 15°, a base_link): soroll d'angle, no fiable;
  - z < radar_z_min (0,3 m) o més enllà de 15 m;
  - ECO COMPATIBLE AMB EL TERRA: amb l'origen del radar a h sobre el terra (z = ground_z), un raig
    de longitud r toca el terra a l'elevació el_g = −asin(h / r). Si l'elevació mesurada és
    el < el_g + k · sigma_el (k = 2: 9°), l'eco pot ser el terra -> es descarta. Preu honest: a
    més de ~8 m el radar no distingeix el terra d'un obstacle BAIX (resolució d'elevació 10°).
A /map3d/grid_bytes tot ocupat surt amb el codi 2 (OCCUPIED): el planificador i el seguidor de la
5c no canvien. El que ha confirmat el radar es publica a part (/map3d/radar_occupied, cian).

Sense senyal d'intensitat (p. ex. el núvol cru de Gazebo, intensitat 0 a tot arreu, D1): si més
d'un 90 % dels punts són de baixa intensitat, l'escombrada s'integra SENSE classificar (tot pes 1,
cap sospita): millor no detectar fum que esborrar parets reals.
"""
import numpy as np

from .mmwave_core import RADAR_ORIGIN
from .voxel_map_3d import FREE, OCCUPIED, UNKNOWN, VoxelMap3D, logit

CLEAN, LOW, SMOKE = 0, 1, 2

DEFAULT_FUSION = {
    'i_smoke_th': 45.0,          # intensitat per sota de la qual un retorn és "feble"
    'disp_th': 0.30,             # m: dispersió local per sobre de la qual és fum
    'w_smoke': 0.05,             # pes d'un impacte SMOKE (l_hit · 0,05 = +0,085)
    'low_frac_max': 0.90,        # > 90 % de punts febles = sensor sense intensitat: no classificar
    's_max': 4,                  # sostre del comptador de sospita
    'l_hit_radar': 0.65,
    'l_miss_radar': -0.25,
    'l_min_radar': -3.0,
    'l_max_radar': 4.0,
    'l_radar_confirm': 0.85,     # p ≈ 0,70: confirmat pel radar
    'l_radar_release': 0.0,      # histèresi: un confirmat només es deixa anar per sota de 0
    'k_free_radar': 0.35,        # pes de l'espai lliure del radar sobre vòxels sospitosos
    'clear_step': 1.2,           # D7: L_lidar −= 1,2 ...
    'clear_margin': 1.0,         # D7: ... només fins a r_radar − 1,0 m
    'radar_z_min': 0.3,          # m (map): ecos del radar més baixos = terra, no obstacles
    'radar_max_range': 15.0,     # m
    'l_lidar_free_veto': -1.0,   # LiDAR net clarament lliure: el radar no hi pot ocupar
    'ground_z': 0.0,             # m (map): terra pla suposat (com el planificador, z_min 1,0)
    'ground_k_sigma': 2.0,       # ecos a menys de k·sigma_el de l'elevació del terra = terra
    'sigma_el_deg': 4.5,         # fitxa del radar (mmwave_core.DEFAULT_RADAR)
    'az_fov_deg': 60.0,
    'el_fov_deg': 15.0,
}


def merge_params(overrides=None):
    p = dict(DEFAULT_FUSION)
    for k, v in (overrides or {}).items():
        if k not in p:
            raise KeyError(f'paràmetre de fusió desconegut: {k}')
        p[k] = type(p[k])(v)
    return p


# ------------------------------------------------------------ LiDAR: detector de fum

def range_image(xyz, height, width):
    """Distàncies (height, width) d'un núvol ordenat (N = height·width, 3); inf si no és finit."""
    xyz = np.asarray(xyz, dtype=float).reshape(-1, 3)
    if len(xyz) != height * width:
        raise ValueError(f'{len(xyz)} punts no és un núvol ordenat {height}x{width}')
    r = np.linalg.norm(xyz, axis=1)
    r[~np.isfinite(r)] = np.inf
    return r.reshape(height, width)


def local_dispersion(r_img):
    """Mediana de |r − r_veí| amb els 4 veïns (esquerra/dreta circular, amunt/avall). (H, W).

    Només compten els veïns finits; si el punt no és finit o no en té cap: inf.
    """
    r = np.asarray(r_img, dtype=float)
    H, W = r.shape
    diffs = np.full((4, H, W), np.nan)
    with np.errstate(invalid='ignore'):
        diffs[0] = np.abs(r - np.roll(r, 1, axis=1))
        diffs[1] = np.abs(r - np.roll(r, -1, axis=1))
        diffs[2, 1:] = np.abs(r[1:] - r[:-1])
        diffs[3, :-1] = np.abs(r[:-1] - r[1:])
    diffs[~np.isfinite(diffs)] = np.nan
    n_ok = np.isfinite(diffs).sum(axis=0)
    out = np.full((H, W), np.inf)
    ok = (n_ok > 0) & np.isfinite(r)
    if ok.any():
        out[ok] = np.nanmedian(diffs[:, ok], axis=0)
    return out


def classify_points(intensity, dispersion, params):
    """Codis CLEAN / LOW / SMOKE (N,) a partir de la intensitat i la dispersió local."""
    i = np.asarray(intensity, dtype=float).reshape(-1)
    d = np.asarray(dispersion, dtype=float).reshape(-1)
    c = np.full(len(i), CLEAN, dtype=np.int8)
    feble = ~(i >= params['i_smoke_th'])             # NaN = feble
    c[feble] = LOW
    c[feble & ~(d <= params['disp_th'])] = SMOKE     # inf/NaN = dispers
    return c


def has_intensity_signal(intensity_finite, params):
    """False si gairebé tots els punts són febles (sensor sense intensitat, p. ex. Gazebo cru)."""
    i = np.asarray(intensity_finite, dtype=float).reshape(-1)
    if len(i) == 0:
        return False
    return float(np.mean(~(i >= params['i_smoke_th']))) <= params['low_frac_max']


def hit_weights(classes, params):
    """Pes de cada impacte: 1 per CLEAN i LOW, w_smoke per SMOKE."""
    c = np.asarray(classes).reshape(-1)
    return np.where(c == SMOKE, np.float32(params['w_smoke']), np.float32(1.0)).astype(np.float32)


def classify_cloud(xyz_lidar, intensity, height, width, params):
    """(classes (N,), ús de la classificació (bool)) per a un núvol ordenat al marc del LiDAR.

    Si el núvol no és ordenat o no té senyal d'intensitat, tot CLEAN i ús = False.
    """
    xyz = np.asarray(xyz_lidar, dtype=float).reshape(-1, 3)
    n = len(xyz)
    tot_net = np.full(n, CLEAN, dtype=np.int8)
    if intensity is None or height * width != n or height < 2:
        return tot_net, False
    i = np.asarray(intensity, dtype=float).reshape(-1)
    finit = np.isfinite(xyz).all(axis=1)
    if not has_intensity_signal(i[finit], params):
        return tot_net, False
    disp = local_dispersion(range_image(xyz, height, width)).reshape(-1)
    return classify_points(i, disp, params), True


# ------------------------------------------------------------ radar

def radar_to_map(xyz_base, R_map_body, p_map_body, origin_body=RADAR_ORIGIN):
    """Deteccions del radar (base_link FLU, ja amb +0,33 m en z, D3) -> 'map'; origen del radar.

        p_map = R · p_base + p_body,   origen = R · origin_body + p_body
    """
    R = np.asarray(R_map_body, dtype=float).reshape(3, 3)
    p = np.asarray(p_map_body, dtype=float).reshape(3)
    xyz = np.asarray(xyz_base, dtype=float).reshape(-1, 3)
    return xyz @ R.T + p, R @ np.asarray(origin_body, dtype=float).reshape(3) + p


def radar_fov_mask(xyz_base, params, origin_body=RADAR_ORIGIN):
    """Deteccions (base_link) dins del FOV del radar: |az| <= az_fov i |el| <= el_fov."""
    d = np.asarray(xyz_base, dtype=float).reshape(-1, 3) - np.asarray(origin_body, float)
    with np.errstate(invalid='ignore'):
        az = np.degrees(np.arctan2(d[:, 1], d[:, 0]))
        el = np.degrees(np.arctan2(d[:, 2], np.hypot(d[:, 0], d[:, 1])))
        return ((np.abs(az) <= params['az_fov_deg'] + 1e-9)
                & (np.abs(el) <= params['el_fov_deg'] + 1e-9))


def radar_ground_mask(pts_map, origin_map, params):
    """True = eco compatible amb el terra pla (vegeu la capçalera): el < −asin(h/r) + k·sigma_el."""
    pts = np.asarray(pts_map, dtype=float).reshape(-1, 3)
    o = np.asarray(origin_map, dtype=float).reshape(3)
    h = o[2] - params['ground_z']
    d = pts - o
    r = np.linalg.norm(d, axis=1)
    with np.errstate(invalid='ignore', divide='ignore'):
        el = np.arcsin(np.clip(d[:, 2] / r, -1.0, 1.0))
        toca = (h > 0) & (r >= h)
        el_g = -np.arcsin(np.clip(h / r, -1.0, 1.0))
        marge = params['ground_k_sigma'] * np.radians(params['sigma_el_deg'])
        return toca & (el < el_g + marge)


def radar_keep_mask(pts_map, origin_map, params):
    """Deteccions útils: finites, z >= radar_z_min, dins de l'abast i NO compatibles amb el terra."""
    pts = np.asarray(pts_map, dtype=float).reshape(-1, 3)
    dist = np.linalg.norm(pts - np.asarray(origin_map, dtype=float).reshape(3), axis=1)
    with np.errstate(invalid='ignore'):
        return (np.isfinite(pts).all(axis=1) & (pts[:, 2] >= params['radar_z_min'])
                & (dist > 1e-6) & (dist <= params['radar_max_range'])
                & ~radar_ground_mask(pts, origin_map, params))


# ------------------------------------------------------------ mapa de dues capes

class FusionMap3D:
    """L_lidar + L_radar + sospita de fum. Sense radar ni classes = exactament el VoxelMap3D 5c."""

    def __init__(self, params=None, **map_kwargs):
        self.p = merge_params(params)
        self.lidar = VoxelMap3D(**map_kwargs)
        kw = {k: v for k, v in map_kwargs.items() if k in ('x_lim', 'y_lim', 'z_lim', 'res')}
        self.radar = VoxelMap3D(l_hit=self.p['l_hit_radar'], l_miss=self.p['l_miss_radar'],
                                l_min=self.p['l_min_radar'], l_max=self.p['l_max_radar'], **kw)
        self.suspect = np.zeros(self.lidar.shape, dtype=np.int8)
        self.radar_conf = np.zeros(self.lidar.shape, dtype=bool)   # estat amb histèresi
        self._conf_dirty = False
        self.shape, self.origin, self.res = self.lidar.shape, self.lidar.origin, self.lidar.res
        self.n_cleared = 0           # vòxels netejats pel ray-clearing (acumulat)
        self.radar_used = False      # hi ha hagut com a mínim una escombrada de radar

    # ---------------------------------------------------- LiDAR

    def integrate_lidar(self, origin_map, pts_map, classes=None, max_range=20.0):
        """Escombrada del LiDAR ja a 'map'. classes None = 5c (tot pes 1, sense sospita)."""
        pts = np.asarray(pts_map, dtype=float).reshape(-1, 3)
        if classes is None:
            return self.lidar.update_rays(origin_map, pts, max_range=max_range)
        c = np.asarray(classes).reshape(-1)
        res = self.lidar.update_rays(origin_map, pts, max_range=max_range,
                                     hit_weight=hit_weights(c, self.p))
        o = np.asarray(origin_map, dtype=float).reshape(3)
        dist = np.linalg.norm(pts - o, axis=1)
        dins = np.isfinite(pts).all(axis=1) & (dist <= max_range)
        S = self.suspect.reshape(-1)
        f_feble = self.lidar._flat(pts[dins & (c != CLEAN)])
        f_net = self.lidar._flat(pts[dins & (c == CLEAN)])
        f_feble = np.unique(f_feble)
        S[f_feble] = np.minimum(S[f_feble] + 1, self.p['s_max']).astype(np.int8)
        S[f_net] = 0                 # un impacte net (intensitat alta) protegeix el vòxel (D7)
        return res

    # ---------------------------------------------------- radar

    def integrate_radar(self, origin_map, pts_map):
        """Escombrada del radar a 'map': capa L_radar + ray-clearing D7 sobre L_lidar.

        Retorna (n deteccions útils, n vòxels netejats).
        """
        pts = np.asarray(pts_map, dtype=float).reshape(-1, 3)
        o = np.asarray(origin_map, dtype=float).reshape(3)
        pts = pts[radar_keep_mask(pts, o, self.p)]
        self.radar_used = True
        if len(pts) == 0:
            return 0, 0
        self.radar.update_rays(o, pts, max_range=self.p['radar_max_range'])
        self._conf_dirty = True
        return len(pts), self.ray_clear(o, pts)

    def ray_clear(self, origin_map, pts_map):
        """D7: L_lidar −= clear_step als vòxels SOSPITOSOS de cada raig fins a r − clear_margin."""
        o = np.asarray(origin_map, dtype=float).reshape(3)
        pts = np.asarray(pts_map, dtype=float).reshape(-1, 3)
        d = pts - o
        r = np.linalg.norm(d, axis=1)
        llarg = r - self.p['clear_margin']
        ok = llarg > 0
        if not ok.any():
            return 0
        u = d[ok] / r[ok, None]
        f = np.unique(self.lidar._mostres_flat(o, u, llarg[ok]))
        f = f[self.suspect.reshape(-1)[f] >= 1]
        if len(f) == 0:
            return 0
        L = self.lidar.L.reshape(-1)
        L[f] = np.maximum(L[f] - np.float32(self.p['clear_step']), np.float32(self.lidar.l_min))
        self.lidar.version += 1
        self.n_cleared += len(f)
        return len(f)

    # ---------------------------------------------------- sortides

    def _update_conf_state(self):
        """Histèresi de la confirmació del radar (s'avalua un cop per consulta, després d'integrar)."""
        if not self._conf_dirty:
            return
        Lr = self.radar.L
        self.radar_conf |= Lr > np.float32(self.p['l_radar_confirm'])
        self.radar_conf &= Lr >= np.float32(self.p['l_radar_release'])
        self._conf_dirty = False

    def _radar_conf_idx(self):
        """Índexs plans dels vòxels confirmats pel radar i sense veto del LiDAR net."""
        self._update_conf_state()
        idx = np.flatnonzero(self.radar_conf.reshape(-1))
        Ll = self.lidar.L.reshape(-1)[idx]
        net = self.suspect.reshape(-1)[idx] < 1
        veto = (Ll <= np.float32(self.p['l_lidar_free_veto'])) & net
        return idx[~veto]

    def radar_confirmed_mask(self):
        """Vòxels on el radar ha confirmat obstacle i el LiDAR NET no ho contradiu (veto)."""
        m = np.zeros(self.shape, dtype=bool)
        m.reshape(-1)[self._radar_conf_idx()] = True
        return m

    def fused_L(self):
        """L_fused (float32, forma de la graella), vegeu la capçalera.

        Només es toquen els vòxels sospitosos i els confirmats pel radar (uns pocs milers dels
        663.552): 2,9 -> ~0,5 ms (mesurat, DIARI §56).
        """
        Ll = self.lidar.L
        if not self.radar_used:
            return Ll
        out = Ll.copy().reshape(-1)
        Lr = self.radar.L.reshape(-1)
        si = np.flatnonzero(self.suspect.reshape(-1) >= 1)
        out[si] += np.float32(self.p['k_free_radar']) * np.minimum(Lr[si], np.float32(0))
        ci = self._radar_conf_idx()
        out[ci] = np.maximum(Ll.reshape(-1)[ci], Lr[ci])
        return out.reshape(self.shape)

    def observed(self):
        return self.lidar.observed | self.radar.observed if self.radar_used else self.lidar.observed

    def occupied_mask(self, occ_th=0.65):
        return self.fused_L() >= np.float32(logit(occ_th))

    def to_grid_bytes(self, occ_th=0.65):
        """uint8 (nz, ny, nx): 0 desconegut, 1 lliure, 2 ocupat (fusionat). Igual que la 5c."""
        return self.outputs(occ_th)[0]

    def outputs(self, occ_th=0.65):
        """(graella uint8, centres ocupats (M, 3), centres confirmats pel radar (K, 3)) amb UN sol
        càlcul de L_fused (el node ho publica tot alhora a 1 Hz)."""
        occ = self.occupied_mask(occ_th)
        g = np.full(self.shape, UNKNOWN, dtype=np.uint8)
        g[self.observed()] = FREE
        g[occ] = OCCUPIED
        ci = self._radar_conf_idx() if self.radar_used else np.zeros(0, dtype=np.int64)
        iz, iy, ix = np.unravel_index(ci, self.shape)
        radar_pts = self.lidar.voxel_to_world(iz, iy, ix).astype(np.float32)
        return g, self._centres(occ), radar_pts

    def _centres(self, mask):
        iz, iy, ix = np.nonzero(mask)
        return self.lidar.voxel_to_world(iz, iy, ix).astype(np.float32)

    def occupied_points(self, occ_th=0.65):
        return self._centres(self.occupied_mask(occ_th))

    def radar_confirmed_points(self):
        return self.outputs()[2] if self.radar_used else np.zeros((0, 3), dtype=np.float32)

    def suspect_count(self):
        return int((self.suspect >= 1).sum())


def count_in_box(points, box_min, box_max):
    """Nombre de punts (M, 3) dins d'una caixa alineada [box_min, box_max] (per a l'A/B)."""
    c = np.asarray(points, dtype=float).reshape(-1, 3)
    lo, hi = np.asarray(box_min, float), np.asarray(box_max, float)
    return int(((c >= lo) & (c <= hi)).all(axis=1).sum())
