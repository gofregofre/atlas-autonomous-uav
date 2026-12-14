"""Mapa d'ocupació 3D dens en log-odds (Fita 5c, Fase 33). Funcions pures (NumPy/SciPy/OpenCV).

Per què una graella densa i no OctoMap (docs/PLA_FITA_5C.md §1.3, [DECISIÓ] 3): la zona de combat
fa 36 × 36 × 8 m; a 0,25 m són 144 × 144 × 32 = 663.552 vòxels × 4 B = 2,65 MB (float32), que
cap sencer a la memòria cau L3 (16 MB). Cap paquet nou al contenidor, cap TF2.

Convenció d'índexs (com GridMap2D, amb Z al davant):
    L[iz, iy, ix]   iz ↔ z (amunt), iy ↔ y (nord), ix ↔ x (est). Marc 'map' (ENU).
    ix = floor((x − x0) / res), igual per a y i z; (x0, y0, z0) = cantonada inferior del vòxel 0.

Log-odds (L = ln(p / (1 − p)), 0 = p 0,5 = no ho sé):
    impacte del LiDAR  L += l_hit  (+1,7 ≈ p 0,85)
    raig que hi passa  L += l_miss (−0,4 ≈ p 0,40)
    L sempre dins [l_min, l_max] = [−2,0, +3,5] (p 0,12 / 0,97, valors per defecte d'OctoMap):
    un vòxel ocupat del tot torna a lliure amb ceil((3,5 − 0,62) / 0,4) = 8 rajos que hi passin.

Codis de to_grid_bytes (uint8, 1 byte per vòxel): 0 = desconegut (mai observat),
1 = lliure (observat i p < occ_th), 2 = ocupat (p ≥ occ_th).
"""
import math

import cv2
import numpy as np
from scipy.ndimage import maximum_filter1d

UNKNOWN, FREE, OCCUPIED = 0, 1, 2

LIDAR_OFFSET = (0.0, 0.0, 0.33)   # m: lidar3d_link respecte de base_link (models/x500_lidar3d)


def logit(p):
    return math.log(p / (1.0 - p))


def lidar_to_map(xyz_lidar, R_map_body, p_map_body, offset=LIDAR_OFFSET):
    """Punts del LiDAR (N, 3) al marc 'map' i origen dels rajos.

    El LiDAR va muntat sense gir respecte de base_link, només desplaçat `offset` (FLU):
        p_map = R · (p_lidar + offset) + p_body,   origen = R · offset + p_body.
    R_map_body: rotació cos FLU -> ENU (stabilize.rot_enu_flu_from_px4_q); p_map_body: posició
    ENU de base_link (/px4/pose). Retorna (punts (N, 3), origen (3,)).
    """
    R = np.asarray(R_map_body, dtype=float).reshape(3, 3)
    p = np.asarray(p_map_body, dtype=float).reshape(3)
    off = np.asarray(offset, dtype=float).reshape(3)
    xyz = np.asarray(xyz_lidar, dtype=float).reshape(-1, 3)
    return (xyz + off) @ R.T + p, R @ off + p


class VoxelMap3D:

    def __init__(self, x_lim=(-18.0, 18.0), y_lim=(-18.0, 18.0), z_lim=(-0.5, 7.5), res=0.25,
                 l_hit=1.7, l_miss=-0.4, l_min=-2.0, l_max=3.5):
        self.res = float(res)
        self.origin = np.array([x_lim[0], y_lim[0], z_lim[0]], dtype=float)
        nx = int(round((x_lim[1] - x_lim[0]) / self.res))
        ny = int(round((y_lim[1] - y_lim[0]) / self.res))
        nz = int(round((z_lim[1] - z_lim[0]) / self.res))
        self.shape = (nz, ny, nx)
        self.l_hit, self.l_miss = float(l_hit), float(l_miss)
        self.l_min, self.l_max = float(l_min), float(l_max)
        self.L = np.zeros(self.shape, dtype=np.float32)
        self.observed = np.zeros(self.shape, dtype=bool)
        self.version = 0          # +1 a cada update_rays (el planificador només reinfla si canvia)

    # ------------------------------------------------------------ coordenades

    def world_to_voxel(self, pts_xyz):
        """(N, 3) xyz -> ((iz, iy, ix) arrays int, màscara de punts dins la graella)."""
        pts = np.asarray(pts_xyz, dtype=float).reshape(-1, 3)
        ijk = np.floor((pts - self.origin) / self.res)
        nz, ny, nx = self.shape
        dins = (np.isfinite(ijk).all(axis=1)
                & (ijk[:, 0] >= 0) & (ijk[:, 0] < nx)
                & (ijk[:, 1] >= 0) & (ijk[:, 1] < ny)
                & (ijk[:, 2] >= 0) & (ijk[:, 2] < nz))
        ijk = np.where(dins[:, None], ijk, 0).astype(np.int64)
        return (ijk[:, 2], ijk[:, 1], ijk[:, 0]), dins

    def voxel_to_world(self, iz, iy, ix):
        """Centre del vòxel (m): arrays (N,) -> (N, 3) xyz."""
        ijk = np.column_stack([np.asarray(ix), np.asarray(iy), np.asarray(iz)]).astype(float)
        return self.origin + (ijk + 0.5) * self.res

    def _flat(self, pts):
        (iz, iy, ix), dins = self.world_to_voxel(pts)
        nz, ny, nx = self.shape
        return ((iz * ny + iy) * nx + ix)[dins]

    # ------------------------------------------------------------ integració

    def update_rays(self, origin_xyz, hit_xyz, max_range=20.0, hit_weight=None, win_th=0.5):
        """Integra una escombrada: rajos des d'`origin_xyz` (3,) fins a cada punt de `hit_xyz` (N, 3).

        - Els vòxels travessats (mostres cada res/2 al llarg del raig) reben l_miss.
        - El vòxel de l'impacte rep l_hit, si l'impacte és a <= max_range.
        - Si l'impacte és més lluny de max_range, el raig es talla a max_range i NOMÉS allibera.
        Cada vòxel canvia com a molt UN cop per escombrada; si un vòxel és impacte d'un raig i
        travessat per un altre, guanya l'impacte. Punts no finits: s'ignoren.

        hit_weight (Fita 5d, opcional): pes (N,) de cada impacte; el vòxel rep l_hit · w (w = el
        MÀXIM dels impactes que hi cauen). Un impacte feble (w < win_th, p. ex. un punt sospitós de
        fum amb w = 0,05) NO guanya a un raig que travessi el mateix vòxel. Sense pesos (None) =
        tots 1, exactament el comportament de la Fita 5c.
        Retorna (n_rajos, n_vòxels_lliures, n_vòxels_ocupats) actualitzats.
        """
        o = np.asarray(origin_xyz, dtype=float).reshape(3)
        h = np.asarray(hit_xyz, dtype=float).reshape(-1, 3)
        w = (np.ones(len(h), dtype=np.float32) if hit_weight is None
             else np.asarray(hit_weight, dtype=np.float32).reshape(-1))
        if len(w) != len(h):
            raise ValueError(f'{len(w)} pesos per a {len(h)} punts')
        finit = np.isfinite(h).all(axis=1)
        h, w = h[finit], w[finit]
        d = h - o
        dist = np.linalg.norm(d, axis=1)
        ok = dist > 1e-6
        h, d, dist, w = h[ok], d[ok], dist[ok], w[ok]
        if len(h) == 0:
            return 0, 0, 0
        u = d / dist[:, None]
        es_impacte = dist <= max_range
        longitud = np.minimum(dist, max_range)

        n = self.L.size
        lliure = np.zeros(n, dtype=bool)
        lliure[self._mostres_flat(o, u, longitud)] = True
        (iz, iy, ix), dins = self.world_to_voxel(h[es_impacte])
        nz, ny, nx = self.shape
        f_hit = ((iz * ny + iy) * nx + ix)[dins]
        i_ocupat, inv = np.unique(f_hit, return_inverse=True)     # ordenats, sense repetits
        w_vox = np.zeros(len(i_ocupat), dtype=np.float32)
        np.maximum.at(w_vox, inv, w[es_impacte][dins])
        fort = w_vox >= np.float32(win_th)
        lliure[i_ocupat[fort]] = False                 # impacte fort guanya al raig lliure
        feble_ok = ~fort & ~lliure[i_ocupat]           # impacte feble: només si cap raig hi passa
        sel = fort | feble_ok
        i_ocupat, w_vox = i_ocupat[sel], w_vox[sel]
        i_lliure = np.flatnonzero(lliure)

        # Només es toquen (i es limiten a [l_min, l_max]) els vòxels d'aquesta escombrada.
        L = self.L.reshape(-1)
        L[i_lliure] = np.maximum(L[i_lliure] + np.float32(self.l_miss), np.float32(self.l_min))
        L[i_ocupat] = np.minimum(L[i_ocupat] + np.float32(self.l_hit) * w_vox,
                                 np.float32(self.l_max))
        obs = self.observed.reshape(-1)
        obs[i_lliure] = True
        obs[i_ocupat] = True
        self.version += 1
        return len(h), len(i_lliure), len(i_ocupat)

    def _mostres_flat(self, o, u, longitud):
        """Índexs plans dels vòxels de les mostres o + u·t, t = 0, res/2, ... < longitud.

        Optimitzat (2.500 rajos de 2–20 m: 29,6 -> 5,7 ms mesurats): float32 en unitats de vòxel,
        eix per eix, sense construir la matriu (M, 3) de punts en metres.
        """
        step = 0.5 * self.res
        n_max = int(math.ceil(longitud.max() / step)) + 1
        t = np.arange(n_max, dtype=np.float32) * np.float32(step)
        ri, si = np.nonzero(t[None, :] < longitud[:, None].astype(np.float32))
        ts = t[si]
        comptes = np.bincount(ri, minlength=len(u))           # mostres de cada raig (ri ordenat)
        q0 = ((o - self.origin) / self.res).astype(np.float32)
        v = (u / self.res).astype(np.float32)
        nz, ny, nx = self.shape
        flat = np.zeros(len(ts), dtype=np.int32)
        dins = np.ones(len(ts), dtype=bool)
        for eix, mida, mult in ((0, nx, 1), (1, ny, nx), (2, nz, nx * ny)):
            q = np.repeat(v[:, eix], comptes) * ts
            q += q0[eix]
            dins &= (q >= 0) & (q < mida)
            flat += q.astype(np.int32) * mult          # truncar = floor quan q >= 0
        return flat[dins]

    # ------------------------------------------------------------ consultes

    def occupied_mask(self, occ_th=0.65):
        return self.L >= np.float32(logit(occ_th))

    def inflate_cylinder(self, r_xy_m=0.90, r_z_m=0.70, occ_th=0.65):
        """Màscara bool (nz, ny, nx) dels vòxels a menys d'un cilindre (R_xy, R_z) d'un ocupat.

        Cilindre = segment en Z ⊗ disc en XY (separable):
          1) maximum_filter1d en Z amb mida 2·rz + 1,   rz = ceil(R_z / res)   (0,70 -> 3 = 0,75 m)
          2) cv2.dilate de cada capa amb un disc dx² + dy² <= rxy²,  rxy = ceil(R_xy / res) (0,90 -> 4)
        Arrodonim cap amunt: el marge real mai és més petit que el demanat.
        """
        rz = int(math.ceil(r_z_m / self.res - 1e-9))
        rxy = int(math.ceil(r_xy_m / self.res - 1e-9))
        occ = self.occupied_mask(occ_th).astype(np.uint8)
        if rz > 0:
            occ = maximum_filter1d(occ, size=2 * rz + 1, axis=0, mode='constant', cval=0)
        if rxy > 0:
            kernel = disc_kernel(rxy)
            occ = np.stack([cv2.dilate(occ[k], kernel) for k in range(occ.shape[0])])
        return occ.astype(bool)

    def to_grid_bytes(self, occ_th=0.65):
        """uint8 (nz, ny, nx): 0 = desconegut, 1 = lliure, 2 = ocupat."""
        g = np.full(self.shape, UNKNOWN, dtype=np.uint8)
        g[self.observed] = FREE
        g[self.occupied_mask(occ_th)] = OCCUPIED
        return g

    @staticmethod
    def from_grid_bytes(buf, shape, origin, res):
        """Mapa nou a partir de to_grid_bytes (bytes, array.array('B') o ndarray uint8).

        Lliure -> L = l_min, ocupat -> L = l_max, desconegut -> L = 0 i no observat. Així
        to_grid_bytes() i inflate_cylinder() del mapa nou donen el mateix que l'original.
        """
        nz, ny, nx = (int(v) for v in shape)
        g = np.frombuffer(buf, dtype=np.uint8) if not isinstance(buf, np.ndarray) else buf
        if g.size != nz * ny * nx:
            raise ValueError(f'{g.size} bytes per a una graella {nz}x{ny}x{nx}')
        g = g.reshape(nz, ny, nx)
        ox, oy, oz = (float(v) for v in origin)
        m = VoxelMap3D(x_lim=(ox, ox + nx * res), y_lim=(oy, oy + ny * res),
                       z_lim=(oz, oz + nz * res), res=res)
        m.L[g == FREE] = m.l_min
        m.L[g == OCCUPIED] = m.l_max
        m.observed[:] = g != UNKNOWN
        return m

    def occupied_points(self, occ_th=0.65):
        """Centres (M, 3) float32 dels vòxels ocupats (per a PointCloud2 a RViz2)."""
        iz, iy, ix = np.nonzero(self.occupied_mask(occ_th))
        return self.voxel_to_world(iz, iy, ix).astype(np.float32)


def disc_kernel(r):
    """Element estructurant uint8 (2r+1, 2r+1): 1 on dx² + dy² <= r²."""
    a = np.arange(-r, r + 1)
    return ((a[:, None] ** 2 + a[None, :] ** 2) <= r * r).astype(np.uint8)


# ------------------------------------------------- metadades per a /map3d/grid_bytes

def encode_grid_meta(shape, origin, res):
    """Les 3 dimensions de MultiArrayLayout.dim com a tuples (label, size, stride).

    UInt8MultiArray només té enters sense signe a size/stride: l'origen i la resolució viatgen
    dins del text de label, p. ex. 'x|origin=-18.0|res=0.25'. Ordre: z, y, x (com L[iz, iy, ix]).
    """
    nz, ny, nx = (int(v) for v in shape)
    ox, oy, oz = (float(v) for v in origin)
    return [(f'z|origin={oz!r}|res={float(res)!r}', nz, nz * ny * nx),
            (f'y|origin={oy!r}|res={float(res)!r}', ny, ny * nx),
            (f'x|origin={ox!r}|res={float(res)!r}', nx, nx)]


def decode_grid_meta(dims):
    """Inversa d'encode_grid_meta: [(label, size, stride)] -> (shape, origin, res)."""
    vals = {}
    for label, size, _stride in dims:
        nom, *camps = label.split('|')
        kv = dict(c.split('=') for c in camps)
        vals[nom] = (int(size), float(kv['origin']), float(kv['res']))
    if set(vals) != {'x', 'y', 'z'}:
        raise ValueError(f'dimensions inesperades: {sorted(vals)}')
    shape = (vals['z'][0], vals['y'][0], vals['x'][0])
    origin = (vals['x'][1], vals['y'][1], vals['z'][1])
    return shape, origin, vals['x'][2]
