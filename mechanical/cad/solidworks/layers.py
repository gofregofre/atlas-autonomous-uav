"""Descomposició de cada peça en CAPES (croquis + extrusió) en coordenades LOCALS amb z >= 0 (mm).
Mateixes dades per (a) reconstruir amb CadQuery i provar-les contra les peces i (b) generar la macro de SolidWorks.
Desplaçament local -> acoblament: deck +SPIGOT_H, underplate +(T_FRAME+T_UNDER), mast -(T_DECK+BOSS_H).
Contorns: ("rrect", cx, cy, w, h, r) · ("rect", cx, cy, w, h) · ("circle", cx, cy, d) · ("hex", cx, cy, af)
Rol: "add" (contorn exterior, material) o "cut" (forat dins de la capa)."""
from __future__ import annotations

import math
from dataclasses import dataclass, field

import cadquery as cq

from cad import params as P


@dataclass
class Layer:
    name: str
    z0: float
    z1: float
    items: list = field(default_factory=list)   # [(role, contour)]


def deck_layers() -> list[Layer]:
    s, t = P.SPIGOT_H, P.T_DECK
    base = [("add", ("rrect", 0, 0, 2 * P.DECK_X, 2 * P.DECK_Y, P.DECK_R)),
            ("cut", ("rect", 0, 25.0, 32.0, 14.0)), ("cut", ("rect", 0, -25.0, 32.0, 14.0)),
            ("cut", ("rect", 0, 0, P.CABLE_WIN, P.CABLE_WIN))]
    base += [("cut", ("circle", x, y, P.M3_CLEAR)) for x, y in P.CLAMP_BOLTS]
    base += [("cut", ("hex", x, y, P.M3_NUT_AF)) for x, y in P.MAST_COLS]
    bosses = []
    for x, y in P.MAST_COLS:
        bosses += [("add", ("circle", x, y, P.BOSS_D)), ("cut", ("circle", x, y, P.M3_CLEAR))]
    return [Layer("Espiga", 0.0, s, [("add", ("rect", 0, 0, P.SPIGOT, P.SPIGOT)),
                                     ("cut", ("rect", 0, 0, P.CABLE_WIN, P.CABLE_WIN))]),
            Layer("Base coberta", s, s + t, base),
            Layer("Bosses mast", s + t, s + t + P.BOSS_H, bosses)]


def underplate_layers() -> list[Layer]:
    common = [("add", ("rrect", 0, 0, 2 * P.UNDER_X, 2 * P.UNDER_Y, 6.0)),
              ("cut", ("rect", 0, 0, P.CABLE_WIN, P.CABLE_WIN)),
              ("cut", ("rect", 0, 21.0, 26.0, 18.0)), ("cut", ("rect", 0, -21.0, 26.0, 18.0))]
    common += [("cut", ("rect", x, y, 1.8, 4.0)) for x in (18.0, -18.0) for y in (20.0, -20.0)]
    nuts = common + [("cut", ("hex", x, y, P.M3_NUT_AF)) for x, y in P.CLAMP_BOLTS]
    holes = common + [("cut", ("circle", x, y, P.M3_CLEAR)) for x, y in P.CLAMP_BOLTS]
    return [Layer("Nous M3", 0.0, P.M3_NUT_H, nuts), Layer("Forats M3", P.M3_NUT_H, P.T_UNDER, holes)]


def mast_layers() -> list[Layer]:
    cols = []
    for x, y in P.MAST_COLS:
        cols += [("add", ("circle", x, y, P.COL_D)), ("cut", ("circle", x, y, P.COL_BORE))]
    w, l = P.LD_FOOT_W + 18.0, 2 * 32.0 + 2 * 6.0
    wx, wy, ww, wh = P.MAST_WINDOW
    plate = [("add", ("rrect", 0, 0, w, l, 4.0))]
    plate += [("cut", ("circle", x, y, P.COL_BORE)) for x, y in P.MAST_COLS]
    plate += [("cut", ("circle", x, y, P.M2_CLEAR)) for x, y in P.LD_HOLES]
    plate += [("cut", ("rect", wx, wy, ww, wh))]
    return [Layer("Columnes", 0.0, P.H_MAST, cols), Layer("Placa LD19", P.H_MAST, P.H_MAST + P.T_PLATE, plate)]


LAYERS = {"deck": deck_layers, "underplate": underplate_layers, "mast": mast_layers}


def _prism(c, z0: float, z1: float) -> cq.Workplane:
    kind = c[0]
    wp = cq.Workplane("XY").workplane(offset=z0).center(c[1], c[2])
    h = z1 - z0
    if kind == "rrect":
        return wp.rect(c[3], c[4]).extrude(h).edges("|Z").fillet(c[5])
    if kind == "rect":
        return wp.rect(c[3], c[4]).extrude(h)
    if kind == "circle":
        return wp.circle(c[3] / 2).extrude(h)
    if kind == "hex":
        return wp.polygon(6, c[3] / math.cos(math.pi / 6)).extrude(h)
    raise ValueError(kind)


def build_from_layers(layers: list[Layer]) -> cq.Workplane:
    total = None
    for ly in layers:
        solid = None
        for role, c in ly.items:
            if role == "add":
                p = _prism(c, ly.z0, ly.z1)
                solid = p if solid is None else solid.union(p)
        for role, c in ly.items:
            if role == "cut":
                solid = solid.cut(_prism(c, ly.z0, ly.z1))
        total = solid if total is None else total.union(solid)
    return total
