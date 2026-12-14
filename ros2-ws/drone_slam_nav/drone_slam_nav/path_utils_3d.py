"""Funcions pures del seguidor 3D (Fase 35): pastanaga 3D i "mirar abans d'avançar" al mapa 3D.

Tot en ENU, frame 'map'.
- Camí: (N, 3) punts de /plan (planner_3d_node: un punt cada ~0,4 m, ja suavitzat i verificat).
- Mapa: /map3d/grid_bytes descodificat, uint8 (nz, ny, nx): 0 desconegut, 1 lliure, 2 ocupat
  (VoxelMap3D.to_grid_bytes). Índexs ijk = (iz, iy, ix), com a planner_3d.
"""
import math

import numpy as np

from .planner_3d import densify_path
from .voxel_map_3d import FREE, OCCUPIED, UNKNOWN

# Desviació màxima (m) entre la recta projecció -> pastanaga i el camí (no tallar cantonades): la mateixa tolerància que el
# suavitzat del P34 (mig vòxel). No és al pla: proposta del P35 (pas 8).
MAX_DEV = 0.125

# Gir quiet (DIARI §48): prop de ±180° d'error, el sentit de gir ja triat NO s'inverteix si l'error
# canvia de costat per menys d'aquest marge (soroll del pla / replanificació); i el pas de temps es
# retalla a TURN_DT_MAX s (un cicle perdut o una parada no fan saltar la consigna).
TURN_KEEP_DIR = math.radians(20.0)
TURN_DT_MAX = 0.1

# Columna sota el dron (DIARI §50): el LiDAR 3D no hi veu (files de -15° a +15°); el làser 1D cap
# avall sí. Es dona per lliure fins a RNG_MARGIN m per sobre del que mesura (mai el vòxel del terra).
RNG_MARGIN = 0.30


def closest_segment_3d(path_xyz, pos_xyz):
    """(i, t): tram path[i] -> path[i+1] més proper a pos (3D) i fracció t de la projecció.

    En cas d'empat, el tram més avançat (com closest_segment del 2D). Amb 1 punt: (0, 0.0).
    """
    P = np.asarray(path_xyz, dtype=float).reshape(-1, 3)
    if len(P) < 2:
        return 0, 0.0
    p = np.asarray(pos_xyz, dtype=float)
    A, V = P[:-1], np.diff(P, axis=0)
    l2 = np.einsum('ij,ij->i', V, V)
    t = np.where(l2 > 0, np.einsum('ij,ij->i', p - A, V) / np.where(l2 > 0, l2, 1.0), 0.0)
    t = np.clip(t, 0.0, 1.0)
    d = np.linalg.norm(A + t[:, None] * V - p, axis=1)
    i = int(np.flatnonzero(d <= d.min() + 1e-9)[-1])
    return i, float(t[i])


def _tros(Q, llargada):
    """Primers punts de la polilínia Q que cobreixen `llargada` m (per no densificar-la sencera)."""
    s = np.cumsum(np.linalg.norm(np.diff(Q, axis=0), axis=1))
    return Q[:int(np.searchsorted(s, llargada)) + 2]


def _cami_endavant(P, i, t, llargada, pas):
    """Mostres del camí cada `pas` m, des de la projecció (tram i, fracció t) fins a `llargada` m
    endavant o fins al final. La mostra 0 és la projecció."""
    proj = P[i] + t * (P[i + 1] - P[i])
    M = densify_path(_tros(np.vstack([proj, P[i + 1:]]), llargada), pas)
    s = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(M, axis=0), axis=1))])
    fins = int(np.searchsorted(s, llargada + 1e-9, side='right'))
    if fins < len(M) and s[fins - 1] < llargada - 1e-9:
        # l'última mostra exactament a `llargada` (interpolada dins del tram)
        u = (llargada - s[fins - 1]) / (s[fins] - s[fins - 1])
        return np.vstack([M[:fins], M[fins - 1] + u * (M[fins] - M[fins - 1])])
    return M[:fins]


def _distancia_a_segment(Q, a, b):
    """Distància de cada punt de Q (N, 3) al segment a-b."""
    v = b - a
    l2 = float(v @ v)
    if l2 == 0.0:
        return np.linalg.norm(Q - a, axis=1)
    t = np.clip((Q - a) @ v / l2, 0.0, 1.0)
    return np.linalg.norm(a + t[:, None] * v - Q, axis=1)


def _desviacio(Q, a, b):
    """Distància màxima dels punts Q (pot ser buit) al segment a-b."""
    return float(_distancia_a_segment(Q, a, b).max()) if len(Q) else 0.0


def carrot_point_3d(path_xyz, pos_xyz, lookahead, max_dz_step, z_min=1.0, z_max=5.5,
                    max_dev=MAX_DEV, step=0.0625):
    """Pastanaga 3D per seguir el camí: (punt (3,), i, d_final).

    1. Es projecta el dron sobre el tram més proper i (3D).
    2. La pastanaga avança `lookahead` m PEL CAMÍ, passant d'un punt al següent (el camí del P34
       té un punt cada ~0,4 m: si es quedés dins del tram, com al 2D, el dron aniria a < 0,4 m/s).
    3. S'atura abans (sense sortir mai del camí) a la primera mostra que trencaria alguna regla:
       a) |z_pastanaga - z_dron| > max_dz_step (s'atura al punt exacte on |dz| = max_dz_step): PX4 fa v_z ≈ MPC_Z_P · dz (1,0 per defecte), així
          que max_dz_step = 0,6 m limita la velocitat vertical a ~0,6 m/s. Si només es retallés la
          z, el dron avançaria en horitzontal per sota del camí, cap a l'obstacle que el fa pujar;
       b) el tros de camí entre la projecció i la pastanaga deixa de ser gairebé recte (algun
          punt a més de `max_dev` m de la recta projecció -> pastanaga): no talla cantonades, la
          pastanaga espera just després de la cantonada fins que el dron hi arriba. (L'error del
          dron respecte del camí no compta aquí: el corregeix el controlador de PX4.)
       Les mostres són cada `step` m (res/4).
    4. Si el dron ja és més de max_dz_step per sota o per sobre del camí (s'ha quedat enrere en
       una pujada), la pastanaga és la projecció amb la z limitada a z_dron ± max_dz_step.
    5. z limitada a [z_min, z_max] (les capes on planifica el P34).
    i: tram de la projecció (per al yaw: path_yaws_3d(camí)[i]). d_final: distància 3D del dron
    a l'últim punt del camí.
    """
    P = np.asarray(path_xyz, dtype=float).reshape(-1, 3)
    pos = np.asarray(pos_xyz, dtype=float).reshape(3)
    d_final = float(np.linalg.norm(P[-1] - pos))
    if len(P) < 2:
        c = P[0].copy()
        i = 0
    else:
        i, t = closest_segment_3d(P, pos)
        M = _cami_endavant(P, i, t, lookahead, step)
        # Regla b) per a totes les mostres k alhora: desviació màxima de les mostres 1..k-1
        # respecte de la recta M[0] -> M[k] (matriu k x j, vectoritzat: ~0,1 ms).
        V = M[1:] - M[0]
        W = M[1:] - M[0]
        l2 = np.maximum(np.einsum('kd,kd->k', V, V), 1e-18)
        tt = np.clip(W @ V.T / l2, 0.0, 1.0).T                                # [k, j]
        dist = np.linalg.norm(tt[:, :, None] * V[:, None, :] - W[None, :, :], axis=2)
        dist[np.triu_indices(len(V))] = 0.0                                   # només j < k
        dev = dist.max(axis=1) if len(V) else np.zeros(0)
        dz = M[:, 2] - pos[2]
        dolenta = np.flatnonzero((np.abs(dz[1:]) > max_dz_step + 1e-9) | (dev > max_dev + 1e-9))
        k = len(M) if len(dolenta) == 0 else int(dolenta[0]) + 1   # primera mostra que falla
        c = M[k - 1].copy()
        if k < len(M) and abs(dz[k]) > max_dz_step + 1e-9 >= abs(dz[k - 1]) - 1e-9:
            # a): punt exacte del camí on |dz| = max_dz_step (entre dues mostres el camí és recte)
            u = (np.copysign(max_dz_step, dz[k]) - dz[k - 1]) / (dz[k] - dz[k - 1])
            cand = M[k - 1] + u * (M[k] - M[k - 1])
            if _desviacio(M[1:k], M[0], cand) <= max_dev + 1e-9:
                c = cand
    c[2] = min(max(c[2], pos[2] - max_dz_step), pos[2] + max_dz_step)
    c[2] = min(max(c[2], z_min), z_max)
    return c, i, d_final


def unseen_ahead_3d(grid_bytes, origin, res, path_xyz, pos_xyz, clear_ahead, step=None):
    """Primer vòxel NO lliure dels propers `clear_ahead` m del camí: (d, tipus, punt) o None.

    tipus: 'desconegut' (també fora de la graella) o 'ocupat'. El recorregut és
    dron -> path[i + 1] -> path[i + 2] -> ... (i = tram més proper al dron; amb 1 sol punt,
    dron -> path[0]), mostrejat cada `step`
    m (per defecte res/4, com path_clear_3d), a la z de cada punt: detecta el que hi ha en una
    pujada o una baixada, no només a l'alçada del dron. None = "he vist que puc passar".
    """
    G = np.asarray(grid_bytes)
    P = np.asarray(path_xyz, dtype=float).reshape(-1, 3)
    pos = np.asarray(pos_xyz, dtype=float).reshape(3)
    i, _ = closest_segment_3d(P, pos)
    # amb 1 sol punt (camí retallat al tram final), el recorregut és dron -> objectiu
    M = densify_path(_tros(np.vstack([pos, P if len(P) == 1 else P[i + 1:]]), clear_ahead),
                     res / 4.0 if step is None else step)
    s = np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(M, axis=0), axis=1))])
    M, s = M[s <= clear_ahead + 1e-9], s[s <= clear_ahead + 1e-9]
    q = np.floor((M - np.asarray(origin, dtype=float)) / res).astype(np.int64)
    ix, iy, iz = q[:, 0], q[:, 1], q[:, 2]
    nz, ny, nx = G.shape
    dins = (ix >= 0) & (ix < nx) & (iy >= 0) & (iy < ny) & (iz >= 0) & (iz < nz)
    v = np.full(len(M), UNKNOWN, dtype=np.uint8)
    v[dins] = G[iz[dins], iy[dins], ix[dins]]
    dolent = np.flatnonzero((v == UNKNOWN) | (v == OCCUPIED))
    if len(dolent) == 0:
        return None
    k = int(dolent[0])
    return float(s[k]), ('ocupat' if v[k] == OCCUPIED else 'desconegut'), M[k]


# ------------------------------------------------------------ decisions del seguidor (P35, pas 9)
# Decisions tancades (LEDGER §0): mai volar a cegues dins del desconegut.
STOP_UNSEEN = 1.0   # m: distància mínima a la frontera desconeguda (>= R_xy 0,90 m > 0,70 m)


def lookahead_unseen(davant, lookahead, stop_unseen=STOP_UNSEEN):
    """Lookahead efectiu (m) segons el resultat d'unseen_ahead_3d. 0.0 = parada (hold).

    - None (camí vist i lliure): `lookahead`.
    - 'ocupat' a qualsevol distància: 0.0 (parada immediata, com al 2D).
    - 'desconegut' a d: min(lookahead, max(0, d - stop_unseen)) -> frenada suau: només avança per
      vòxels ja lliures fins a `stop_unseen` m de la frontera; amb d <= stop_unseen, 0.0.
    """
    if davant is None:
        return float(lookahead)
    d, tipus = float(davant[0]), davant[1]
    if tipus == 'ocupat':
        return 0.0
    return float(min(lookahead, max(0.0, d - stop_unseen)))


def unseen_progressa(davant, stop_unseen=STOP_UNSEEN, histeresi=0.25):
    """True si el dron pot avançar "de debò": camí lliure, o frontera desconeguda a més de
    stop_unseen + histeresi m (1 vòxel). Entre stop_unseen i stop_unseen + histeresi avança tan
    a poc a poc (v <= ~0,24 m/s) que compta com a encallat: així el rellotge no es reinicia cada
    cop que el soroll fa passar d per sobre i per sota de stop_unseen."""
    if davant is None:
        return True
    return davant[1] == 'desconegut' and float(davant[0]) > stop_unseen + histeresi + 1e-9


def stall_since(t_inici, ara, parat):
    """Rellotge d'encallament: None si el dron avança; si està parat, l'instant en què es va parar
    (el conserva mentre segueixi parat)."""
    if not parat:
        return None
    return ara if t_inici is None else t_inici


def stall_action(t_inici, ara, warn_s, land_s, land_enabled):
    """Què cal fer amb un encallament que va començar a t_inici: None, 'avis' o 'land'.

    'avis' a partir de warn_s s (WARN al log, NO avança a cegues); 'land' a partir de land_s s
    només si land_enabled (land_after >= 0): aterra net en lloc de quedar-se penjat per sempre.
    """
    if t_inici is None:
        return None
    t = ara - t_inici
    if land_enabled and t >= land_s:
        return 'land'
    if t >= warn_s:
        return 'avis'
    return None


def turn_yaw_step(yaw_cmd, yaw_target, rate, dt, sentit=0, keep=TURN_KEEP_DIR,
                  dt_max=TURN_DT_MAX):
    """Un pas del gir quiet: (yaw nou, sentit). Angles en rad; resultat dins (-pi, pi].

    Avança la consigna ACTUAL `yaw_cmd` cap a `yaw_target` com a molt rate * min(dt, dt_max) rad
    (dt < 0 compta com 0), pel camí més curt, sense passar-se. A diferència d'una rampa des d'un
    angle inicial fix (path_utils.ramp_angle), si l'objectiu canvia a mig gir (replanificació) la
    consigna continua des d'on és: MAI salta.
    `sentit` (+1 esquerra/antihorari en el marc de l'angle, -1 dreta, 0 cap) és el del pas anterior:
    si l'error és a menys de `keep` de ±pi i el camí curt aniria al revés, es manté el sentit (el
    gir llarg és com a molt pi + keep). Sentit retornat: el del pas fet (0 si ja és a l'objectiu).
    rate <= 0 vol dir "de cop" (com ramp_angle).
    """
    diff = math.atan2(math.sin(yaw_target - yaw_cmd), math.cos(yaw_target - yaw_cmd))
    if sentit and abs(diff) > math.pi - keep and diff * sentit < 0.0:
        diff += math.copysign(2.0 * math.pi, sentit)
    if diff == 0.0:
        return math.atan2(math.sin(yaw_target), math.cos(yaw_target)), 0
    pas = rate * min(max(dt, 0.0), dt_max)
    if rate <= 0.0 or pas >= abs(diff):
        a, sentit_nou = yaw_target, 0
    else:
        a, sentit_nou = yaw_cmd + math.copysign(pas, diff), (1 if diff > 0.0 else -1)
    return math.atan2(math.sin(a), math.cos(a)), sentit_nou


def clear_column_below(grid_bytes, origin, res, pos_xyz, dist_bottom, margin=RNG_MARGIN):
    """(graella, n): la graella amb la columna de vòxels del dron donada per VISTA I LLIURE de z del
    dron fins a z - dist_bottom + margin (el làser cap avall diu que fins allà no hi ha res).

    Només es marca un vòxel si és sencer per sobre de z_terra + margin (fins al vòxel on és el dron,
    inclòs: el dron hi és) i només si era DESCONEGUT (un ocupat del mapa no es toca mai). Només la columna on és el dron (el
    raig és una línia). n = vòxels canviats. La graella d'entrada no es modifica: si cal canviar
    res, es retorna una còpia; si no, la mateixa. dist_bottom <= 0 o no finit -> sense canvis.
    """
    g = np.asarray(grid_bytes)
    if not np.isfinite(dist_bottom) or dist_bottom <= 0.0:
        return g, 0
    o = np.asarray(origin, dtype=float)
    x, y, z = (float(v) for v in pos_xyz)
    nz, ny, nx = g.shape
    ix, iy = int(np.floor((x - o[0]) / res)), int(np.floor((y - o[1]) / res))
    if not (0 <= ix < nx and 0 <= iy < ny):
        return g, 0
    z_baix = z - float(dist_bottom) + margin
    k0 = int(np.ceil((z_baix - o[2]) / res - 1e-9))              # 1r vòxel sencer per sobre
    k1 = int(np.floor((z - o[2]) / res)) + 1                     # fins al vòxel del dron inclòs
    k0, k1 = max(k0, 0), min(k1, nz)
    if k0 >= k1:
        return g, 0
    col = g[k0:k1, iy, ix]
    canvi = col == UNKNOWN
    n = int(canvi.sum())
    if n == 0:
        return g, 0
    g = g.copy()
    g[k0:k1, iy, ix][canvi] = FREE
    return g, n
