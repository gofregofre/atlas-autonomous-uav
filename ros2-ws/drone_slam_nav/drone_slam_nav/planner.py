"""Planificador A* 8-connectat sobre un mapa en log-odds."""
import heapq
import math

from .grid_map import logodds_to_prob

VEINS = [(dx, dy) for dx in (-1, 0, 1) for dy in (-1, 0, 1) if (dx, dy) != (0, 0)]


def heuristic(a, b):
    """Distància euclidiana (admissible: cada pas costa com a mínim la seva longitud)."""
    return math.hypot(b[0] - a[0], b[1] - a[1])


def transition_cost(prob_desti, dx, dy, llindar_ocupat=0.65, K=5.0):
    """Cost de moure's a una cel·la veïna. inf si la cel·la es considera obstacle.

    Les cel·les desconegudes (p = 0.5) són transitables però penalitzades.
    """
    if prob_desti >= llindar_ocupat:
        return math.inf
    distancia = math.sqrt(2.0) if (dx and dy) else 1.0
    return distancia * (1.0 + K * prob_desti)


def a_star(grid_logodds, start, goal, llindar_ocupat=0.65, K=5.0):
    """Retorna la llista de cel·les (cx, cy) des de start fins a goal (ambdues incloses).

    Retorna [] si no hi ha cap ruta possible.
    """
    files, columnes = grid_logodds.shape
    start, goal = tuple(start), tuple(goal)

    def dins(c):
        return 0 <= c[0] < columnes and 0 <= c[1] < files

    if not dins(start) or not dins(goal):
        return []

    prob = logodds_to_prob(grid_logodds)
    if prob[goal[1], goal[0]] >= llindar_ocupat:
        return []

    g = {start: 0.0}
    pare = {start: None}
    oberts = [(heuristic(start, goal), 0.0, start)]
    tancats = set()

    while oberts:
        _, g_act, actual = heapq.heappop(oberts)
        if actual in tancats:
            continue
        if actual == goal:
            cami = []
            while actual is not None:
                cami.append(actual)
                actual = pare[actual]
            return cami[::-1]
        tancats.add(actual)

        for dx, dy in VEINS:
            vei = (actual[0] + dx, actual[1] + dy)
            if not dins(vei) or vei in tancats:
                continue
            pas = transition_cost(prob[vei[1], vei[0]], dx, dy, llindar_ocupat, K)
            if math.isinf(pas):
                continue
            g_nou = g_act + pas
            if g_nou < g.get(vei, math.inf):
                g[vei] = g_nou
                pare[vei] = actual
                heapq.heappush(oberts, (g_nou + heuristic(vei, goal), g_nou, vei))

    return []
