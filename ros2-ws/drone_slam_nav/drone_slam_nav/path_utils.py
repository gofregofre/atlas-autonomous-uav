"""Funcions pures per planificar sobre /map (nav_msgs/OccupancyGrid) amb l'A* de planner.py.

Convenció d'índexs (la mateixa que grid_map.py i OccupancyGrid):
  matriu[cy, cx], data[cy * amplada + cx], cel·la (0, 0) = cantonada `origin` del mapa.
Tot en ENU, frame 'map'.
"""
import math

import numpy as np

from .grid_map import prob_to_logodds
from .planner import a_star

P_DESCONEGUDA = 0.5
P_MAX = 0.99   # 100 % es retalla aquí perquè log(p / (1 - p)) no sigui infinit
P_MIN = 0.01


# ------------------------------------------------------------ OccupancyGrid -> matrius

def occupancy_to_prob(data, amplada, alcada):
    """OccupancyGrid.data (0..100, -1 = desconeguda) -> matriu de probabilitats [cy, cx]."""
    valors = np.asarray(data, dtype=np.float64).reshape(alcada, amplada)
    prob = np.clip(valors / 100.0, P_MIN, P_MAX)
    prob[valors < 0] = P_DESCONEGUDA
    return prob


def occupancy_to_logodds(data, amplada, alcada):
    """OccupancyGrid.data -> matriu de log-odds [cy, cx], l'entrada que vol planner.a_star."""
    return prob_to_logodds(occupancy_to_prob(data, amplada, alcada))


# ------------------------------------------------------------ inflat d'obstacles

def disk_offsets(radi_celes):
    """Desplaçaments (dx, dy) de totes les cel·les a distància <= radi_celes del centre."""
    r = int(math.floor(radi_celes))
    return [(dx, dy) for dx in range(-r, r + 1) for dy in range(-r, r + 1)
            if dx * dx + dy * dy <= radi_celes * radi_celes]


def inflate(ocupada, radi_celes):
    """Dilata una màscara booleana [cy, cx] amb un disc de radi `radi_celes` cel·les.

    Una cel·la queda "inflada" si té algun obstacle a <= radi_celes cel·les (centre a centre).
    Planificar amb el dron com un PUNT sobre el mapa inflat equival a planificar amb el dron
    com un DISC de radi radi_celes sobre el mapa original (espai de configuracions).
    """
    ocupada = np.asarray(ocupada, dtype=bool)
    alcada, amplada = ocupada.shape
    sortida = ocupada.copy()
    for dx, dy in disk_offsets(radi_celes):
        # sortida[cy, cx] |= ocupada[cy - dy, cx - dx], amb les vores retallades
        ys_dst = slice(max(dy, 0), alcada + min(dy, 0))
        xs_dst = slice(max(dx, 0), amplada + min(dx, 0))
        ys_src = slice(max(-dy, 0), alcada + min(-dy, 0))
        xs_src = slice(max(-dx, 0), amplada + min(-dx, 0))
        sortida[ys_dst, xs_dst] |= ocupada[ys_src, xs_src]
    return sortida


def planning_logodds(prob, radi_celes, llindar_ocupat=0.65):
    """Log-odds per a l'A*: obstacles (p >= llindar) inflats, la resta igual.

    Les cel·les inflades reben P_MAX, és a dir, l'A* no hi pot passar.
    """
    prob = np.asarray(prob, dtype=np.float64)
    inflada = inflate(prob >= llindar_ocupat, radi_celes)
    prob_plan = np.where(inflada, P_MAX, prob)
    return prob_to_logodds(prob_plan), inflada


# ------------------------------------------------------------ cel·les <-> món

def world_to_cell(x, y, origen_xy, resolucio):
    """Punt del món (m) -> cel·la (cx, cy). origen_xy = cantonada de la cel·la (0, 0)."""
    return (int(math.floor((x - origen_xy[0]) / resolucio)),
            int(math.floor((y - origen_xy[1]) / resolucio)))


def cell_to_world(cx, cy, origen_xy, resolucio):
    """Cel·la (cx, cy) -> CENTRE de la cel·la al món (m)."""
    return (origen_xy[0] + (cx + 0.5) * resolucio,
            origen_xy[1] + (cy + 0.5) * resolucio)


# ------------------------------------------------------------ línia de visió i simplificació

def _traverse(a, b):
    """Recorre el segment de centre a centre de a=(cx, cy) a b (Amanatides-Woo, enters).

    Retorna (celes, cantonades): les cel·les per on passa el segment i, per a cada punt on
    passa EXACTAMENT per un vèrtex de la graella, la parella de cel·les que només toca per la punta.
    """
    x0, y0 = a
    x1, y1 = b
    dx, dy = abs(x1 - x0), abs(y1 - y0)
    sx = 1 if x1 > x0 else -1
    sy = 1 if y1 > y0 else -1
    celes = [(x0, y0)]
    cantonades = []
    x, y = x0, y0
    # err > 0: la propera vora que es travessa és la vertical (pas en x); < 0: l'horitzontal;
    # = 0: totes dues alhora (vèrtex).
    n = dx + dy
    err = dx - dy
    while n > 0:
        if err > 0:
            x += sx
            err -= 2 * dy
            n -= 1
        elif err < 0:
            y += sy
            err += 2 * dx
            n -= 1
        else:
            cantonades.append(((x + sx, y), (x, y + sy)))
            x += sx
            y += sy
            err += 2 * dx - 2 * dy
            n -= 2
        celes.append((x, y))
    return celes, cantonades


def line_cells(a, b):
    """Cel·les per on passa el segment a->b, en ordre (en un vèrtex, salt en diagonal)."""
    return _traverse(a, b)[0]


def line_of_sight(bloquejada, a, b):
    """True si el segment a->b no travessa cap cel·la bloquejada (màscara [cy, cx]).

    En un vèrtex, el segment només queda tallat si les DUES cel·les que toca per la punta
    estan bloquejades (dos obstacles que es toquen per la cantonada fan paret). Si només n'hi ha
    una, el segment la frega en un punt: el mateix que fa un pas diagonal de l'A*.
    """
    alcada, amplada = bloquejada.shape

    def bloq(c):
        return not (0 <= c[0] < amplada and 0 <= c[1] < alcada) or bloquejada[c[1], c[0]]

    celes, cantonades = _traverse(a, b)
    return not any(bloq(c) for c in celes) and not any(bloq(p) and bloq(q) for p, q in cantonades)


def simplify_path(cami, bloquejada):
    """Redueix un camí de cel·les als vèrtexs imprescindibles (estirar la corda).

    Des de cada vèrtex, salta al punt MÉS LLUNYÀ del camí que encara es veu en línia recta.
    El primer i l'últim punt sempre es mantenen.
    """
    if len(cami) <= 2:
        return list(cami)
    sortida = [cami[0]]
    i = 0
    while i < len(cami) - 1:
        j = len(cami) - 1
        while j > i + 1 and not line_of_sight(bloquejada, cami[i], cami[j]):
            j -= 1
        sortida.append(cami[j])
        i = j
    return sortida


# ------------------------------------------------------------ waypoints

def segment_yaws(punts_xy):
    """Yaw ENU (rad) de cada tram: yaw[k] = atan2 del tram punts[k] -> punts[k+1].

    Retorna len(punts) - 1 valors (el dron mira cap on va).
    """
    return [math.atan2(b[1] - a[1], b[0] - a[0]) for a, b in zip(punts_xy[:-1], punts_xy[1:])]


def path_length(punts_xy):
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(punts_xy[:-1], punts_xy[1:]))


def nearest_free_cell(bloquejada, cela, radi_max=10):
    """Cel·la lliure més propera a `cela` (anells creixents), o None si no n'hi ha fins a radi_max.

    Serveix quan el dron (o l'objectiu) cau dins de la zona inflada: l'A* no pot sortir
    d'una cel·la bloquejada, així que s'arrenca des de la lliure més propera.
    """
    alcada, amplada = bloquejada.shape
    cx0, cy0 = cela
    millor, d_millor = None, math.inf
    for r in range(0, radi_max + 1):
        for dx in range(-r, r + 1):
            for dy in range(-r, r + 1):
                if max(abs(dx), abs(dy)) != r:
                    continue
                cx, cy = cx0 + dx, cy0 + dy
                if 0 <= cx < amplada and 0 <= cy < alcada and not bloquejada[cy, cx]:
                    d = math.hypot(dx, dy)
                    if d < d_millor:
                        millor, d_millor = (cx, cy), d
        # Els anells següents són a distància >= r + 1: ja no en pot sortir cap de més propera.
        if millor is not None and d_millor <= r + 1:
            return millor
    return millor


def closest_segment(punt, waypoints):
    """Índex i del tram waypoints[i] -> waypoints[i+1] més proper a `punt` (empat: el més avançat)."""
    millor, d_millor = 0, math.inf
    px, py = punt
    for i, (a, b) in enumerate(zip(waypoints[:-1], waypoints[1:])):
        vx, vy = b[0] - a[0], b[1] - a[1]
        l2 = vx * vx + vy * vy
        t = 0.0 if l2 == 0 else max(0.0, min(1.0, ((px - a[0]) * vx + (py - a[1]) * vy) / l2))
        d = math.hypot(a[0] + t * vx - px, a[1] + t * vy - py)
        if d <= d_millor + 1e-9:
            millor, d_millor = i, d
    return millor


def carrot_point(punt, waypoints, lookahead, tol_vertex):
    """Pastanaga per seguir un camí: (x, y, índex del tram, distància al final).

    1. Es projecta `punt` (el dron) sobre el tram més proper i.
    2. Si el dron ja és a < tol_vertex del final del tram, es passa al tram següent.
    3. La pastanaga és `lookahead` m més enllà de la projecció, SENSE passar del final del tram:
       el dron no talla la cantonada (cap a l'obstacle que l'ha creada) fins que hi arriba.
    El yaw a aplicar és el del tram retornat (segment_yaws(waypoints)[i]).
    Amb un sol punt, la pastanaga és aquest punt (i = 0).
    """
    if len(waypoints) < 2:
        x, y = waypoints[0]
        return x, y, 0, math.hypot(x - punt[0], y - punt[1])
    i = closest_segment(punt, waypoints)
    while i < len(waypoints) - 2 and math.hypot(waypoints[i + 1][0] - punt[0],
                                                waypoints[i + 1][1] - punt[1]) < tol_vertex:
        i += 1
    (ax, ay), (bx, by) = waypoints[i], waypoints[i + 1]
    vx, vy = bx - ax, by - ay
    llarg = math.hypot(vx, vy)
    if llarg < 1e-9:
        return bx, by, i, math.hypot(bx - punt[0], by - punt[1])
    ux, uy = vx / llarg, vy / llarg
    s = max(0.0, min(llarg, (punt[0] - ax) * ux + (punt[1] - ay) * uy))
    s_carrot = min(llarg, s + lookahead)
    final = waypoints[-1]
    return (ax + s_carrot * ux, ay + s_carrot * uy, i,
            math.hypot(final[0] - punt[0], final[1] - punt[1]))


def plan_path(prob, log_plan, bloquejada, origen_xy, resolucio, inici_xy, objectiu_xy,
              llindar_ocupat=0.65, K=5.0):
    """A* + simplificació -> waypoints en metres. Retorna (punts, info) o (None, motiu).

    - Si el dron o l'objectiu cauen dins la zona inflada, s'usa la cel·la lliure més propera.
    - El camí comença a la posició REAL del dron. Si el dron és dins la zona inflada, el primer
      tram és un PAS DE SORTIDA recte cap a la cel·la lliure més propera (no directament cap al
      vèrtex següent, que podria fregar l'obstacle).
    - Acaba exactament a l'objectiu demanat (o a la cel·la lliure on s'ha mogut).
    info: {'celes': camí A* en cel·les, 'sortida': bool, 'objectiu_mogut': (x, y) o None}
    """
    alcada, amplada = bloquejada.shape
    inici = world_to_cell(*inici_xy, origen_xy, resolucio)
    final = world_to_cell(*objectiu_xy, origen_xy, resolucio)
    for nom, (cx, cy) in (('el dron', inici), ('l\'objectiu', final)):
        if not (0 <= cx < amplada and 0 <= cy < alcada):
            return None, f'{nom} és fora del mapa'
    inici_lliure = nearest_free_cell(bloquejada, inici)
    final_lliure = nearest_free_cell(bloquejada, final)
    if inici_lliure is None or final_lliure is None:
        return None, 'dron o objectiu enmig d\'un obstacle (>1 m de zona lliure)'

    cami = a_star(log_plan, inici_lliure, final_lliure, llindar_ocupat=llindar_ocupat, K=K)
    if not cami:
        return None, 'l\'A* no troba camí'
    punts = [cell_to_world(*c, origen_xy, resolucio) for c in simplify_path(cami, bloquejada)]
    sortida = inici_lliure != inici
    if sortida:
        punts = [tuple(inici_xy)] + punts        # dron -> cel·la lliure -> ...
    else:
        punts[0] = tuple(inici_xy)               # el camí surt d'on és el dron de veritat
    objectiu_mogut = None
    if final_lliure == final:
        punts[-1] = tuple(objectiu_xy)
    else:
        objectiu_mogut = punts[-1]
    if len(punts) == 1:
        punts.append(punts[0])
    return punts, {'celes': cami, 'sortida': sortida, 'objectiu_mogut': objectiu_mogut}


def unseen_ahead(valors, origen_xy, resolucio, punt, waypoints, i_tram, distancia,
                 llindar_ocupat=65):
    """Primera cel·la NO lliure dels propers `distancia` m del camí: (d, 'desconeguda'|'ocupada').

    valors: matriu [cy, cx] de /map (OccupancyGrid: -1 desconeguda, 0..100 % d'ocupació).
    El recorregut és dron -> waypoints[i_tram + 1] -> waypoints[i_tram + 2] -> ...
    Retorna None si tot el tram és lliure i conegut ("he vist que puc passar").
    Fora del mapa compta com a desconeguda.
    """
    alcada, amplada = valors.shape
    poligonal = [tuple(punt)] + [tuple(w) for w in waypoints[i_tram + 1:]]
    pas = resolucio / 2.0
    recorregut = 0.0
    for a, b in zip(poligonal[:-1], poligonal[1:]):
        llarg = math.hypot(b[0] - a[0], b[1] - a[1])
        n = max(1, int(math.ceil(llarg / pas)))
        for k in range(n + 1):
            d = recorregut + llarg * k / n
            if d > distancia:
                return None
            x = a[0] + (b[0] - a[0]) * k / n
            y = a[1] + (b[1] - a[1]) * k / n
            cx, cy = world_to_cell(x, y, origen_xy, resolucio)
            if not (0 <= cx < amplada and 0 <= cy < alcada) or valors[cy, cx] < 0:
                return d, 'desconeguda'
            if valors[cy, cx] >= llindar_ocupat:
                return d, 'ocupada'
        recorregut += llarg
    return None


def ramp_point(p0, p1, speed, t):
    """Punt de la recta p0 -> p1 a distància min(speed·t, |p1 - p0|) de p0.

    Consigna que avança a velocitat constant: amb t <= 0 retorna p0, i un cop
    recorreguda tota la distància retorna p1 (no passa mai de l'objectiu).
    """
    dx, dy = p1[0] - p0[0], p1[1] - p0[1]
    d = math.hypot(dx, dy)
    if d < 1e-9 or speed * t >= d:
        return float(p1[0]), float(p1[1])
    if t <= 0.0:
        return float(p0[0]), float(p0[1])
    f = speed * t / d
    return float(p0[0] + f * dx), float(p0[1] + f * dy)


def ramp_angle(a0, a1, rate, t):
    """Angle que gira de a0 cap a a1 pel camí MÉS CURT a velocitat constant `rate` (rad/s).

    Amb t <= 0 retorna a0; un cop girat tot el que cal retorna a1 (no passa mai de l'objectiu).
    rate <= 0 vol dir "de cop": retorna a1. Resultat dins (-pi, pi].
    Serveix per no fer girar el dron més ràpid del que el LiDAR pot seguir (DIARI_ERRORS §11).
    """
    diff = math.atan2(math.sin(a1 - a0), math.cos(a1 - a0))     # (-pi, pi]
    if rate <= 0.0 or rate * t >= abs(diff):
        a = a1
    elif t <= 0.0:
        a = a0
    else:
        a = a0 + math.copysign(rate * t, diff)
    return math.atan2(math.sin(a), math.cos(a))


def landing_due(t_arribada, ara, espera):
    """True si ja toca aterrar: han passat `espera` s des que es va assolir l'objectiu.

    espera < 0 vol dir "no aterris mai" (el comportament de la Fita 4: quedar-se a sobre).
    t_arribada None = encara no s'ha assolit l'objectiu. Serveix perquè el path_follower aterri
    ell mateix, sense engegar cap procés nou en ple vol (DIARI_ERRORS §24 i §25).
    """
    if espera < 0.0 or t_arribada is None:
        return False
    return ara - t_arribada >= espera
