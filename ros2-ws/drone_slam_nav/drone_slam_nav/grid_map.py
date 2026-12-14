"""Mapa d'ocupació 2D en log-odds.

Convenció d'índexs: grid[fila, columna] = grid[cy, cx].
"""
import math

import numpy as np


def prob_to_logodds(p):
    return np.log(p / (1.0 - p))


def logodds_to_prob(l):
    return 1.0 - 1.0 / (1.0 + np.exp(l))


class GridMap2D:

    def __init__(self, files=100, columnes=100, resolucio=0.1, origen_cela=(50, 50),
                 p_lliure=0.15, p_ocupada=0.85, l_min=-10.0, l_max=10.0):
        self.files = files
        self.columnes = columnes
        self.res = resolucio
        self.origen = origen_cela
        self.l0 = prob_to_logodds(0.5)
        self.l_lliure = prob_to_logodds(p_lliure) - self.l0
        self.l_ocupada = prob_to_logodds(p_ocupada) - self.l0
        self.l_min = l_min
        self.l_max = l_max
        self.grid_logodds = np.full((files, columnes), self.l0)

    def world_to_cell(self, x, y):
        return (math.floor(x / self.res) + self.origen[0],
                math.floor(y / self.res) + self.origen[1])

    def cell_to_world(self, cx, cy):
        """Centre de la cel·la en metres."""
        return ((cx - self.origen[0] + 0.5) * self.res,
                (cy - self.origen[1] + 0.5) * self.res)

    def in_bounds(self, cx, cy):
        return 0 <= cx < self.columnes and 0 <= cy < self.files

    def probabilities(self):
        return logodds_to_prob(self.grid_logodds)

    def update(self, x, y, theta, observacions_Z, max_range=None):
        """Integra mesures range-bearing preses des de la pose (x, y, theta).

        max_range: si es dona, una mesura amb r >= max_range vol dir "res fins a max_range":
        les cel·les del raig es marquen lliures (fins a max_range) i NO se'n marca cap d'ocupada.
        """
        celes_lliures = set()
        celes_ocupades = set()

        for z in observacions_Z:
            r = z[0, 0] if np.ndim(z) == 2 else z[0]
            phi = z[1, 0] if np.ndim(z) == 2 else z[1]
            angle_global = theta + phi
            sense_retorn = max_range is not None and r >= max_range
            if sense_retorn:
                r = max_range

            for pas in range(math.floor(r / self.res)):
                d = pas * self.res
                celes_lliures.add(self.world_to_cell(x + d * math.cos(angle_global),
                                                     y + d * math.sin(angle_global)))

            if sense_retorn:
                continue
            celes_ocupades.add(self.world_to_cell(x + r * math.cos(angle_global),
                                                  y + r * math.sin(angle_global)))

        celes_lliures.difference_update(celes_ocupades)

        for (cx, cy) in celes_lliures:
            if self.in_bounds(cx, cy):
                self.grid_logodds[cy, cx] += self.l_lliure
        for (cx, cy) in celes_ocupades:
            if self.in_bounds(cx, cy):
                self.grid_logodds[cy, cx] += self.l_ocupada

        np.clip(self.grid_logodds, self.l_min, self.l_max, out=self.grid_logodds)


# ------------------------------------------------- cap a nav_msgs/OccupancyGrid

def occupancy_values(grid):
    """Valors per a OccupancyGrid.data: 0..100 (% d'ocupació) o -1 (cel·la mai observada).

    Ordre "row-major" començant per la cel·la (0, 0): data[cy * columnes + cx],
    que és exactament grid_logodds[cy, cx].ravel() (mateixa convenció que OccupancyGrid).
    """
    valors = np.rint(grid.probabilities() * 100.0).astype(np.int8)
    valors[grid.grid_logodds == grid.l0] = -1
    return valors.ravel()


def grid_origin_xy(grid):
    """Posició al món (m) de la CANTONADA inferior esquerra de la cel·la (0, 0)."""
    return (-grid.origen[0] * grid.res, -grid.origen[1] * grid.res)
