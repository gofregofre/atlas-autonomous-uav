"""Planificador 3D (Fita 5c, Fase 34): Weighted A* 3D + string-pulling 3D + B-spline verificada.

Funcions pures (NumPy/SciPy, sense ROS). Les fa servir planner_3d_node. Pla: docs/PLA_FITA_5C.md
§2.1 [DECISIÓ] 5 i §2.2 P34; cost i benchmark: presentacio_wow/blueprint_5c_5d.md §2.2.

Convenció d'índexs: ijk = (iz, iy, ix), el mateix ordre que grid[iz, iy, ix] i que
VoxelMap3D.world_to_voxel. Marc 'map' (ENU). Graella de /map3d/grid_bytes: 0 desconegut,
1 lliure, 2 ocupat.

Cost d'un pas cap a un vòxel veí (26 veïns), en vòxels:
    c = sqrt(dx² + dy² + (w_z·dz)²) · (1 + K_unk·p)
    p = 0,119 si és lliure (L = l_min = −2,0, el que posa VoxelMap3D.from_grid_bytes) -> ×1,36
    p = 0,5   si és desconegut                                                       -> ×2,5
    w_z = 1,4: pujar un vòxel en diagonal costa sqrt(1 + 1,96) = 1,72 en lloc d'1, així que el dron
    prefereix mantenir la cota si la volta horitzontal és semblant.
Prohibits: vòxels inflats (cilindre R_xy 0,90 m / R_z 1,00 m) i capes fora de z ∈ [1,0, 5,5] m.
Cantonades: un pas en diagonal només val si tots els vòxels que toca per l'aresta o el vèrtex són
lliures (el mateix criteri que line_of_sight_3d: el camí simplificat mai és pitjor que el de l'A*).

Heurística: d = octile_3d, la distància EXACTA de la graella de 26 veïns sense obstacles (amb la
mètrica de w_z). És l'"octil" de l'A* en graella 2D portat a 3D: admissible i consistent, i més
ajustada que l'euclidiana (mesurat: 2,7× menys expansions per sobrevolar hesco_w, DIARI §44).

Dues passades (DIARI §44, 2026-12-08), mateix cost, límit de temps compartit:
  1a: h = w · 1,36 · d. És el cost d'un vòxel lliure: camí ≤ 1,3 × l'òptim i prefereix el conegut,
      com l'A* 2D de planner.py. Màx. 2.500 expansions.
  2a: només si la 1a s'esgota: h = w · 2,5 · d (el cost d'un vòxel desconegut): més directa dins
      del desconegut, on la 1a es torna gairebé un Dijkstra. Màx. 2.500 expansions més.
"""
import functools
import heapq
import itertools
import math
import time

import cv2
import numpy as np
from scipy.interpolate import splev, splprep

from .voxel_map_3d import OCCUPIED, UNKNOWN, VoxelMap3D

P_FREE = 1.0 / (1.0 + math.exp(2.0))     # 0,119: p d'un vòxel lliure (L = l_min = −2,0)
P_UNKNOWN = 0.5
SMOOTH_TOL_VOX = 0.5                     # desviació mitjana admesa del suavitzat: mig vòxel
NEAREST_R_MAX = 8                        # vòxels (2,0 m) per buscar el vòxel lliure més proper

# Un tram només dona el rumb si és prou horitzontal (DIARI §59): la B-spline interpolant (s = 0) es
# passa uns mil·límetres en xy a les baixades verticals i, amb un llindar d'1e-6 m, aquests trams
# minúsculs giraven el rumb 180° (vol d1, 4 girs quiets de ~180° sobre l'objectiu).
YAW_MIN_XY = 0.05                        # m: tram xy mínim per definir el rumb
YAW_MAX_DZ_RATIO = 0.5                   # i xy > 0,5·|dz| (tram de menys de ~63° de pendent)
PASSADES = ('', 'cost de lliure', 'cost de desconegut')   # nom de cada passada, per als logs


# ------------------------------------------------------------ coordenades i màscares

def xyz_to_ijk(xyz, origin, res):
    """Punt (x, y, z) en metres -> (iz, iy, ix) del vòxel que el conté (pot ser fora de la graella)."""
    q = np.floor((np.asarray(xyz, dtype=float).reshape(3) - np.asarray(origin, dtype=float)) / res)
    return int(q[2]), int(q[1]), int(q[0])


def ijk_to_xyz(ijk_list, origin, res):
    """Llista de (iz, iy, ix) -> (N, 3) centres dels vòxels en metres."""
    a = np.asarray(ijk_list, dtype=float).reshape(-1, 3)
    return np.asarray(origin, dtype=float) + (a[:, ::-1] + 0.5) * res


def z_limits_k(origin_z, res, z_min=1.0, z_max=5.5):
    """Capes permeses [z_min_k, z_max_k): els vòxels sencers dins de [z_min, z_max] m.

    Origen −0,5 m i 0,25 m -> (6, 24): capes 6..23, centres de 1,125 a 5,375 m.
    """
    k0 = int(math.ceil((z_min - origin_z) / res - 1e-9))
    k1 = int(math.floor((z_max - origin_z) / res + 1e-9))
    return k0, k1


def planning_mask(inflated, z_min_k, z_max_k):
    """Vòxels prohibits per al camí: inflats o fora de les capes [z_min_k, z_max_k)."""
    m = np.array(inflated, dtype=bool, copy=True)
    m[:max(z_min_k, 0)] = True
    m[max(z_max_k, 0):] = True
    return m


# ------------------------------------------------------------ A* 3D

def octile_3d(dx, dy, dz, w_z=1.4):
    """Cost mínim (en vòxels) d'anar a (dx, dy, dz) amb els 26 passos i cap obstacle.

    Passos i cost: vèrtex (1,1,1) sqrt(2 + w_z²), aresta vertical (1,0,1) sqrt(1 + w_z²),
    aresta horitzontal (1,1,0) √2, cara horitzontal 1, cara vertical w_z. Amb a ≥ b les dues
    components horitzontals i c la vertical (valors absoluts), primer es gasten els passos que
    avancen més eixos alhora. Un test ho compara amb un Dijkstra sobre la graella buida.
    """
    a, b, c = abs(dx), abs(dy), abs(dz)
    if a < b:
        a, b = b, a
    if c <= b:
        return c * math.sqrt(2.0 + w_z * w_z) + (b - c) * math.sqrt(2.0) + (a - b)
    if c <= a:
        return b * math.sqrt(2.0 + w_z * w_z) + (c - b) * math.sqrt(1.0 + w_z * w_z) + (a - c)
    return b * math.sqrt(2.0 + w_z * w_z) + (a - b) * math.sqrt(1.0 + w_z * w_z) + (c - a) * w_z


@functools.lru_cache(maxsize=8)
def _neighbours(NX, NXY, w_z):
    """Els 26 veïns: (salt en índex pla, longitud del pas en vòxels, salts dels vòxels de cantonada).

    Vòxels de cantonada d'un pas en diagonal: els que s'obtenen avançant NOMÉS en una part dels eixos
    del pas (2 per a un pas d'aresta, 6 per a un de vèrtex). Si algun és prohibit, el pas no val.
    """
    veins = []
    for dz, dy, dx in itertools.product((-1, 0, 1), repeat=3):
        if dz == dy == dx == 0:
            continue
        eixos = [(v, salt) for v, salt in ((dz, NXY), (dy, NX), (dx, 1)) if v]
        cantonades = tuple(sum(v * salt for v, salt in sub)
                           for r in range(1, len(eixos))
                           for sub in itertools.combinations(eixos, r))
        veins.append((dz * NXY + dy * NX + dx,
                      math.sqrt(dx * dx + dy * dy + (w_z * dz) ** 2), cantonades))
    return tuple(veins)


def _search(c, segur, S, G, veins, veins_rapids, mult, hw, w_z, NX, NXY, max_expansions,
            deadline):
    """Un Weighted A* sobre els codis plans `c` (0 prohibit, 1 lliure, 2 desconegut).

    segur[n] = 1 si cap dels 26 veïns de n és prohibit: aleshores cap pas en diagonal no toca cap
    cantonada prohibida i es fan servir els veïns sense comprovació (`veins_rapids`). Mateix
    resultat, ~35 % menys de temps dins del desconegut (mesurat, DIARI §44).
    Retorna (pares, motiu, expansions); pares = None si no arriba a l'objectiu.
    """
    gz, r = divmod(G, NXY)
    gy, gx = divmod(r, NX)
    push, pop, ara = heapq.heappush, heapq.heappop, time.perf_counter
    inf = math.inf
    # octile_3d escrit aquí dins (cridar una funció per veí costaria ~30 % més de temps)
    c3, c2z, c2 = math.sqrt(2.0 + w_z * w_z), math.sqrt(1.0 + w_z * w_z), math.sqrt(2.0)
    g_millor = {S: 0.0}
    pares = {S: -1}
    obert = bytearray(c)              # còpia dels codis: 0 = prohibit o ja tancat (1 sola consulta)
    oberts = [(0.0, 0.0, S)]          # (f, −g, node): a igual f, primer el més profund
    n_exp = 0
    while oberts:
        n = pop(oberts)[2]
        if not obert[n]:
            continue
        if n == G:
            return pares, 'trobat', n_exp
        if n_exp >= max_expansions:
            return None, 'max_expansions', n_exp
        if not (n_exp & 31) and ara() > deadline:
            return None, 'temps', n_exp
        obert[n] = 0
        n_exp += 1
        gn = g_millor[n]
        for d, pas, cantonades in (veins_rapids if segur[n] else veins):
            m = n + d
            codi = obert[m]
            if not codi:
                continue
            if cantonades:
                bloquejat = False
                for e in cantonades:
                    if not c[n + e]:
                        bloquejat = True
                        break
                if bloquejat:
                    continue
            g_nou = gn + pas * mult[codi]
            if g_nou < g_millor.get(m, inf):
                g_millor[m] = g_nou
                pares[m] = n
                z, r = divmod(m, NXY)
                y, x = divmod(r, NX)
                a, b, cz = abs(x - gx), abs(y - gy), abs(z - gz)
                if a < b:
                    a, b = b, a
                if cz <= b:
                    h = cz * c3 + (b - cz) * c2 + (a - b)
                elif cz <= a:
                    h = b * c3 + (cz - b) * c2z + (a - cz)
                else:
                    h = b * c3 + (a - b) * c2z + (cz - a) * w_z
                push(oberts, (g_nou + hw * h, -g_nou, m))
    return None, 'sense_cami', n_exp


def a_star_3d(grid_bytes, inflated, start_ijk, goal_ijk, weight=1.3, w_z=1.4, k_unknown=3.0,
              z_min_k=6, z_max_k=24, max_expansions=2500, time_budget_ms=60.0, stats=None):
    """Camí de vòxels [(iz, iy, ix), ...] de start a goal (tots dos inclosos), o [] si no n'hi ha.

    grid_bytes: ndarray uint8 (nz, ny, nx) amb els codis de /map3d/grid_bytes.
    inflated:   ndarray bool (nz, ny, nx) de VoxelMap3D.inflate_cylinder (prohibits).
    Capes permeses: [z_min_k, z_max_k). Dues passades (vegeu la capçalera del mòdul).
    stats (dict opcional) s'omple amb: motiu ('trobat', 'sense_cami', 'max_expansions', 'temps',
    'inici_bloquejat', 'objectiu_bloquejat'), passada (1, 2 o 0), expansions_1, expansions_2,
    expansions (total) i ms.
    """
    t0 = time.perf_counter()
    deadline = t0 + time_budget_ms / 1000.0
    info = {'motiu': '', 'passada': 0, 'expansions_1': 0, 'expansions_2': 0}

    def acaba(cami, motiu):
        info['motiu'] = motiu
        info['expansions'] = info['expansions_1'] + info['expansions_2']
        info['ms'] = (time.perf_counter() - t0) * 1000.0
        if stats is not None:
            stats.update(info)
        return cami

    g = np.asarray(grid_bytes, dtype=np.uint8)
    nz, ny, nx = g.shape
    z_min_k, z_max_k = max(0, int(z_min_k)), min(nz, int(z_max_k))
    lz = max(0, z_max_k - z_min_k)

    # Codis només de les capes permeses, amb una vora d'1 vòxel prohibit a cada costat: així un
    # salt en índex pla mai surt de la graella ni dona la volta a la fila següent.
    NX, NY = nx + 2, ny + 2
    NXY = NX * NY
    codis = np.zeros((lz + 2, NY, NX), dtype=np.uint8)
    if lz > 0:
        capes = g[z_min_k:z_max_k]
        dins = codis[1:-1, 1:-1, 1:-1]
        dins[...] = np.where(capes == UNKNOWN, 2, 1)
        dins[np.asarray(inflated, dtype=bool)[z_min_k:z_max_k] | (capes == OCCUPIED)] = 0
    c = codis.tobytes()
    # segur: cap dels 26 veïns és prohibit (dilatació 3 × 3 de cada capa + capes de dalt i de baix)
    prohibit = np.stack([cv2.dilate((capa == 0).astype(np.uint8), np.ones((3, 3), np.uint8))
                         for capa in codis])
    a_prop = prohibit.copy()
    a_prop[1:] |= prohibit[:-1]
    a_prop[:-1] |= prohibit[1:]
    segur = (a_prop == 0).tobytes()

    def pla(ijk):
        iz, iy, ix = (int(v) for v in ijk)
        if not (z_min_k <= iz < z_max_k and 0 <= iy < ny and 0 <= ix < nx):
            return None
        q = (iz - z_min_k + 1) * NXY + (iy + 1) * NX + ix + 1
        return q if c[q] else None

    S, G = pla(start_ijk), pla(goal_ijk)
    if S is None:
        return acaba([], 'inici_bloquejat')
    if G is None:
        return acaba([], 'objectiu_bloquejat')
    if S == G:
        return acaba([tuple(int(v) for v in start_ijk)], 'trobat')

    veins = _neighbours(NX, NXY, float(w_z))
    veins_rapids = tuple((d, pas, ()) for d, pas, _ in veins)
    mult = (0.0, 1.0 + k_unknown * P_FREE, 1.0 + k_unknown * P_UNKNOWN)
    passades = [(1, mult[1])] + ([(2, mult[2])] if mult[2] > mult[1] else [])
    pares, motiu = None, 'sense_cami'
    for passada, mult_h in passades:
        pares, motiu, n_exp = _search(c, segur, S, G, veins, veins_rapids, mult, weight * mult_h,
                                      float(w_z), NX, NXY, max_expansions, deadline)
        info[f'expansions_{passada}'] = n_exp
        if pares is not None:
            info['passada'] = passada
            break
        if motiu != 'max_expansions':      # sense camí o sense temps: la 2a passada no ajudaria
            break
    if pares is None:
        return acaba([], motiu)

    cami = []
    n = G
    while n != -1:
        z, r = divmod(n, NXY)
        y, x = divmod(r, NX)
        cami.append((z - 1 + z_min_k, y - 1, x - 1))
        n = pares[n]
    return acaba(cami[::-1], 'trobat')


# ------------------------------------------------------------ línia de visió i simplificació

def line_voxels_3d(p0_ijk, p1_ijk):
    """Recorre el segment de centre a centre de p0 a p1 (Amanatides-Woo 3D, enters exactes).

    Retorna (voxels, cantonades): els vòxels per on passa el segment, en ordre, i els vòxels que
    només toca per una aresta o un vèrtex (quan travessa 2 o 3 cares alhora). Sense coma flotant:
    el pas k-èsim per l'eix a passa a t = (2k + 1) / (2·n_a), i es comparen amb productes d'enters.
    """
    p = [int(v) for v in p0_ijk]
    d = [int(b) - a for a, b in zip(p, p1_ijk)]
    n = [abs(v) for v in d]
    s = [1 if v > 0 else -1 for v in d]
    k = [0, 0, 0]
    eixos = [a for a in range(3) if n[a]]
    voxels = [tuple(p)]
    cantonades = []
    pendents = sum(n)
    while pendents:
        empat = []
        for a in eixos:
            if k[a] >= n[a]:
                continue
            if not empat:
                empat = [a]
                continue
            b = empat[0]
            esq, dre = (2 * k[a] + 1) * n[b], (2 * k[b] + 1) * n[a]
            if esq < dre:
                empat = [a]
            elif esq == dre:
                empat.append(a)
        for r in range(1, len(empat)):
            for sub in itertools.combinations(empat, r):
                q = list(p)
                for a in sub:
                    q[a] += s[a]
                cantonades.append(tuple(q))
        for a in empat:
            p[a] += s[a]
            k[a] += 1
        pendents -= len(empat)
        voxels.append(tuple(p))
    return voxels, cantonades


def line_of_sight_3d(inflated, p0_ijk, p1_ijk):
    """True si el segment p0 -> p1 no toca cap vòxel prohibit, ni tan sols per una aresta o vèrtex.

    Fora de la graella compta com a prohibit. Criteri conservador ("no talla cantonades"), el mateix
    que fa servir l'A* per als passos en diagonal.
    """
    nz, ny, nx = inflated.shape
    voxels, cantonades = line_voxels_3d(p0_ijk, p1_ijk)
    for z, y, x in itertools.chain(voxels, cantonades):
        if not (0 <= z < nz and 0 <= y < ny and 0 <= x < nx) or inflated[z, y, x]:
            return False
    return True


def simplify_path_3d(inflated, path_ijk):
    """Estira la corda en 3D: des de cada vèrtex, salta al punt MÉS LLUNYÀ del camí que es veu recte.

    El primer i l'últim punt sempre es mantenen (com simplify_path del 2D).
    """
    cami = [tuple(int(v) for v in c) for c in path_ijk]
    if len(cami) <= 2:
        return cami
    sortida = [cami[0]]
    i = 0
    while i < len(cami) - 1:
        j = len(cami) - 1
        while j > i + 1 and not line_of_sight_3d(inflated, cami[i], cami[j]):
            j -= 1
        sortida.append(cami[j])
        i = j
    return sortida


# ------------------------------------------------------------ suavitzat

def path_length_3d(pts_xyz):
    P = np.asarray(pts_xyz, dtype=float).reshape(-1, 3)
    return float(np.linalg.norm(np.diff(P, axis=0), axis=1).sum()) if len(P) > 1 else 0.0


def horizontal_mask_3d(pts, min_xy=YAW_MIN_XY, max_dz_ratio=YAW_MAX_DZ_RATIO):
    """Màscara (M-1,) dels trams "horitzontals", els únics que donen rumb.

    Un tram és horitzontal si el seu desplaçament xy supera min_xy I max_dz_ratio·|dz|: els trams
    verticals, els gairebé verticals (baixada final, pas de sortida) i els minúsculs no en donen.
    """
    P = np.asarray(pts, dtype=float).reshape(-1, 3)
    if len(P) < 2:
        return np.zeros(0, dtype=bool)
    d = np.diff(P, axis=0)
    dxy = np.hypot(d[:, 0], d[:, 1])
    return dxy > np.maximum(min_xy, max_dz_ratio * np.abs(d[:, 2]))


def path_yaws_3d(pts):
    """Yaw ENU (rad) de cada punt: el del tram horitzontal que en surt (l'últim repeteix l'anterior).

    Trams no horitzontals (horizontal_mask_3d: verticals, gairebé verticals o minúsculs) hereten el
    yaw del tram horitzontal següent; els del final, el de l'anterior. Sense cap tram horitzontal: 0.
    """
    P = np.asarray(pts, dtype=float).reshape(-1, 3)
    d = np.diff(P[:, :2], axis=0)
    horitzontal = horizontal_mask_3d(P)
    yaws = np.arctan2(d[:, 1], d[:, 0])
    if not horitzontal.any():
        return [0.0] * len(P)
    for k in range(len(yaws) - 2, -1, -1):          # cap enrere: verticals agafen el següent
        if not horitzontal[k] and horitzontal[k + 1:].any():
            yaws[k] = yaws[k + 1]
    for k in range(1, len(yaws)):                   # cap endavant: verticals finals, l'anterior
        if not horitzontal[k] and not horitzontal[k:].any():
            yaws[k] = yaws[k - 1]
    return [float(y) for y in yaws] + [float(yaws[-1])]


def densify_path(pts_xyz, max_step):
    """Polilínia amb punts intermedis: cap tram més llarg que max_step (vèrtexs conservats)."""
    P = np.asarray(pts_xyz, dtype=float).reshape(-1, 3)
    if len(P) < 2:
        return P.copy()
    # Vectoritzat (sense bucle per tram): el tram k es divideix en n_k parts iguals i se'n donen
    # els punts 1..n_k (el 0 és el final del tram anterior). Sota càrrega, el bucle per tram
    # costava ~5 ms per pla (prova 7a, DIARI §45).
    v = np.diff(P, axis=0)
    n = np.maximum(1, np.ceil(np.linalg.norm(v, axis=1) / max_step - 1e-9).astype(np.int64))
    tram = np.repeat(np.arange(len(v)), n)
    k = np.arange(len(tram)) - np.repeat(np.cumsum(n) - n, n) + 1
    return np.vstack([P[:1], P[tram] + (k / n[tram])[:, None] * v[tram]])


def path_clear_3d(blocked, pts_xyz, origin, res, step=None):
    """True si la polilínia (mostrejada cada `step`, per defecte res/4) no toca cap vòxel prohibit.

    Fora de la graella compta com a prohibit. És la comprovació del suavitzat i del node.
    """
    P = densify_path(pts_xyz, res / 4.0 if step is None else step)
    if len(P) == 0:
        return False
    q = np.floor((P - np.asarray(origin, dtype=float)) / res).astype(np.int64)
    nz, ny, nx = blocked.shape
    ix, iy, iz = q[:, 0], q[:, 1], q[:, 2]
    if not ((ix >= 0) & (ix < nx) & (iy >= 0) & (iy < ny) & (iz >= 0) & (iz < nz)).all():
        return False
    return not blocked[iz, iy, ix].any()


def _permes(blocked, xyz, origin, res):
    iz, iy, ix = xyz_to_ijk(xyz, origin, res)
    return (0 <= iz < blocked.shape[0] and 0 <= iy < blocked.shape[1] and 0 <= ix < blocked.shape[2]
            and not blocked[iz, iy, ix])


def pending_path_clear_3d(blocked, pending_xyz, drone_xyz, origin, res):
    """El tros de camí que queda (a partir del punt més proper al dron) és lliure al mapa actual?

    És la comprovació del node a cada tic, per decidir si cal replanificar.
    - Es comprova també el tram dron -> primer punt pendent (el dron es pot haver desviat).
    - Si el dron és dins d'un vòxel prohibit (a terra, o massa a prop d'un obstacle), el seu tram de
      sortida és prohibit per definició (com el pas de sortida de plan_path_3d): es comprova a partir
      del primer punt pendent, i si aquest també és prohibit, a partir del segon.
    - L'últim punt (l'objectiu) es comprova sempre, encara que només en quedi 1.
    - Si no queda res per comprovar (dron i únic punt pendent prohibits) -> False: que es replanifiqui.
    """
    P = np.asarray(pending_xyz, dtype=float).reshape(-1, 3)
    if _permes(blocked, drone_xyz, origin, res):
        P = np.vstack([np.asarray(drone_xyz, dtype=float).reshape(1, 3), P])
    elif len(P) and not _permes(blocked, P[0], origin, res):
        P = P[1:]
    return len(P) > 0 and path_clear_3d(blocked, P, origin, res)


def _sense_repetits(P):
    keep = np.ones(len(P), dtype=bool)
    keep[1:] = np.linalg.norm(np.diff(P, axis=0), axis=1) > 1e-9
    return P[keep]


def smooth_path_3d(inflated, pts_xyz, origin, res, ds=0.4, tol=None):
    """B-spline cúbica sobre la polilínia, verificada contra la màscara. Retorna (punts, mode).

    inflated: màscara de vòxels prohibits (planning_mask: inflat + capes fora de z).
    1. La polilínia es densifica cada ds (així la corba segueix els trams rectes i només arrodoneix
       les cantonades) i s'hi ajusta una B-spline cúbica (scipy splprep, paràmetre = longitud).
    2. Primer amb suavitzat s = n·tol² (tol = mig vòxel); si la corba toca algun vòxel prohibit
       (mostrejada cada res/4), amb s = 0 (interpola tots els punts); si encara en toca, es torna la
       polilínia densificada: té col·lisió zero per construcció (ve de line_of_sight_3d).
    Sortida mostrejada cada ~ds, començant i acabant exactament als extrems.
    mode: 'bspline', 'bspline_s0', 'poligonal' o 'recte' (2 punts: no hi ha res a suavitzar).
    """
    P = _sense_repetits(np.asarray(pts_xyz, dtype=float).reshape(-1, 3))
    if len(P) <= 2:
        return densify_path(P, ds), 'recte'
    D = densify_path(P, ds)
    trams = np.linalg.norm(np.diff(D, axis=0), axis=1)
    L = float(trams.sum())
    u = np.concatenate([[0.0], np.cumsum(trams) / L])
    tol = SMOOTH_TOL_VOX * res if tol is None else tol
    grau = min(3, len(D) - 1)
    n_chk = int(math.ceil(L / (res / 4.0))) + 1
    n_out = max(2, int(math.ceil(L / ds)) + 1)
    for s, mode in ((len(D) * tol * tol, 'bspline'), (0.0, 'bspline_s0')):
        try:
            tck, _ = splprep(D.T, u=u, k=grau, s=s)
        except (ValueError, TypeError):
            continue
        corba = np.column_stack(splev(np.linspace(0.0, 1.0, n_chk), tck))
        corba[0], corba[-1] = P[0], P[-1]
        sortida = np.column_stack(splev(np.linspace(0.0, 1.0, n_out), tck))
        sortida[0], sortida[-1] = P[0], P[-1]
        if (np.isfinite(corba).all() and path_clear_3d(inflated, corba, origin, res)
                and path_clear_3d(inflated, sortida, origin, res)):
            return sortida, mode
    return D, 'poligonal'


# ------------------------------------------------------------ inici/objectiu i camí complet

def nearest_free_voxel_3d(inflated, ijk, z_min_k, z_max_k, r_max=NEAREST_R_MAX):
    """Vòxel lliure més proper a ijk dins de les capes [z_min_k, z_max_k), o None (a > r_max).

    Primer es porta iz dins de les capes (un dron a terra -> capa z_min_k just a sobre) i després
    es busca el lliure més proper (distància euclidiana en vòxels) en una esfera de radi r_max.
    """
    nz, ny, nx = inflated.shape
    iz, iy, ix = (int(v) for v in ijk)
    z_min_k, z_max_k = max(0, z_min_k), min(nz, z_max_k)
    if z_min_k >= z_max_k or not (0 <= iy < ny and 0 <= ix < nx):
        return None
    iz = min(max(iz, z_min_k), z_max_k - 1)
    if not inflated[iz, iy, ix]:
        return iz, iy, ix
    z0, z1 = max(z_min_k, iz - r_max), min(z_max_k, iz + r_max + 1)
    y0, y1 = max(0, iy - r_max), min(ny, iy + r_max + 1)
    x0, x1 = max(0, ix - r_max), min(nx, ix + r_max + 1)
    zz, yy, xx = np.nonzero(~np.asarray(inflated[z0:z1, y0:y1, x0:x1], dtype=bool))
    if len(zz) == 0:
        return None
    zz, yy, xx = zz + z0, yy + y0, xx + x0
    d2 = (zz - iz) ** 2 + (yy - iy) ** 2 + (xx - ix) ** 2
    k = int(np.argmin(d2))
    if d2[k] > r_max * r_max:
        return None
    return int(zz[k]), int(yy[k]), int(xx[k])


def plan_path_3d(grid_bytes, origin, res, start_xyz, goal_xyz, r_xy=0.90, r_z=1.0,
                 z_min=1.0, z_max=5.5, inflated=None, weight=1.3, w_z=1.4, k_unknown=3.0,
                 max_expansions=2500, time_budget_ms=60.0, ds=0.4):
    """A* 3D + simplificació + suavitzat -> punts en metres. Retorna (punts (M, 3), info) o (None, info).

    - grid_bytes: ndarray uint8 (nz, ny, nx). inflated: el de inflate_cylinder(r_xy, r_z) si ja el
      tens (el node el reutilitza mentre el mapa no canvia); si és None, es calcula aquí.
    - Si el dron o l'objectiu cauen en un vòxel prohibit (inflat o fora de z ∈ [z_min, z_max]; p. ex.
      el dron a terra), es fa servir el vòxel lliure més proper. El camí comença a la posició REAL
      del dron: si ha calgut moure'l, el primer tram és un PAS DE SORTIDA recte (sense suavitzar).
    - Acaba exactament a l'objectiu demanat, o al vòxel lliure on s'ha mogut (info['objectiu_mogut']).
    info: motiu (None si hi ha camí), astar (stats d'a_star_3d), celes, vertexs (m), suavitzat,
          sortida, objectiu_mogut, llargada (m) i ms (temps total).
    """
    t0 = time.perf_counter()
    g = np.asarray(grid_bytes, dtype=np.uint8)
    if g.ndim != 3:
        raise ValueError(f'grid_bytes ha de ser (nz, ny, nx), no {g.shape}')
    origin = np.asarray(origin, dtype=float).reshape(3)
    nz, ny, nx = g.shape
    info = {'motiu': None, 'astar': {}, 'celes': [], 'vertexs': None, 'suavitzat': None,
            'sortida': False, 'objectiu_mogut': None, 'llargada': 0.0, 'ms': 0.0}

    def resultat(punts, motiu=None):
        info['motiu'] = motiu
        info['ms'] = (time.perf_counter() - t0) * 1000.0
        return punts, info

    if inflated is None:
        inflated = VoxelMap3D.from_grid_bytes(g, g.shape, origin, res).inflate_cylinder(r_xy, r_z)
    z_min_k, z_max_k = z_limits_k(origin[2], res, z_min, z_max)
    bloq = planning_mask(inflated, z_min_k, z_max_k)

    start_xyz = np.asarray(start_xyz, dtype=float).reshape(3)
    goal_xyz = np.asarray(goal_xyz, dtype=float).reshape(3)
    s_ijk, g_ijk = xyz_to_ijk(start_xyz, origin, res), xyz_to_ijk(goal_xyz, origin, res)
    for nom, (_, iy, ix) in (('el dron', s_ijk), ("l'objectiu", g_ijk)):
        if not (0 <= iy < ny and 0 <= ix < nx):
            return resultat(None, f'{nom} és fora del mapa')
    s_lliure = nearest_free_voxel_3d(bloq, s_ijk, z_min_k, z_max_k)
    g_lliure = nearest_free_voxel_3d(bloq, g_ijk, z_min_k, z_max_k)
    if s_lliure is None or g_lliure is None:
        return resultat(None, f'dron o objectiu enmig d\'un obstacle (cap vòxel lliure a '
                              f'<= {NEAREST_R_MAX * res:.1f} m)')

    cami = a_star_3d(g, inflated, s_lliure, g_lliure, weight=weight, w_z=w_z, k_unknown=k_unknown,
                     z_min_k=z_min_k, z_max_k=z_max_k, max_expansions=max_expansions,
                     time_budget_ms=time_budget_ms, stats=info['astar'])
    if not cami:
        return resultat(None, f"l'A* no troba camí ({info['astar']['motiu']})")
    info['celes'] = cami

    vertexs = simplify_path_3d(bloq, cami)
    punts = ijk_to_xyz(vertexs, origin, res)
    if len(punts) == 1:
        punts = np.vstack([punts, punts])
    # El camí surt d'on és el dron de veritat i acaba a l'objectiu demanat. Tots dos són dins del
    # seu vòxel lliure, però a fins a 0,18 m del centre: si el tram canviat frega un vòxel prohibit
    # (passa: containers_e), es conserva el centre com a vèrtex extra (tram curt dins del vòxel).
    sortida = s_lliure != s_ijk
    if not sortida:
        if path_clear_3d(bloq, [start_xyz, punts[1]], origin, res):
            punts[0] = start_xyz
        else:
            punts = np.vstack([start_xyz, punts])
    if g_lliure == g_ijk:
        if path_clear_3d(bloq, [punts[-2], goal_xyz], origin, res):
            punts[-1] = goal_xyz
        else:
            punts = np.vstack([punts, goal_xyz])
    else:
        info['objectiu_mogut'] = tuple(float(v) for v in punts[-1])
    info['vertexs'] = punts.copy()

    suau, info['suavitzat'] = smooth_path_3d(bloq, punts, origin, res, ds)
    if sortida:
        suau = np.vstack([start_xyz, suau])
    info['sortida'] = sortida
    info['llargada'] = path_length_3d(suau)
    return resultat(suau)
