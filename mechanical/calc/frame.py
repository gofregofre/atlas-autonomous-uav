"""Braç REAL del Lil-Hopper i massa del frame d'una peça (tests: calc/tests/test_frame.py).

Dades: placa de CF de T_FRAME = 3.3 mm (mesurada al taller, 2026-12-10) amb els braços retallats de la mateixa
placa (confirmat al taller); planta de `mides_dron.jpg` (braç 10.25 mm, motors a (±79, ±79), cercles Ø110,
costat recte del cos a x = 20.05 mm; HIPÒTESI ±3 mm, LEDGER).

Model del braç (conservador): voladís de secció CONSTANT b × h, encastat on la vora del braç surt del costat recte del
cos (s = √2·x_cos − b/2 al llarg de la diagonal) i carregat al centre del motor (s = √2·79). Entre aquest punt i
s ≈ 60 mm l'altra vora encara té material (arrodoniment gran de l'arc Ø110): la secció real hi és més ampla, per tant
σ i δ calculats són cotes superiors. La càrrega es posa a l'EXTREM del braç (cota 158 de la foto entre cantonades),
no al centre del motor (desconegut): també conservador.
"""
from __future__ import annotations

import math

from cad import params as P
from calc import beam

_SQ2 = math.sqrt(2.0)


def _pos(name: str, v: float) -> None:
    if not (v > 0) or math.isnan(v):
        raise ValueError(f"{name} ha de ser > 0 (rebut {v})")


# ---------------- geometria (mm, coordenades de la diagonal: s al llarg del braç, t perpendicular) ----------------
def arm_root_s(body_x: float = P.BODY_X_MAX, arm_w: float = P.ARM_W) -> float:
    """Posició s [mm] on la vora del braç (t = −b/2) creua el costat recte del cos x = body_x."""
    _pos("body_x", body_x)
    _pos("arm_w", arm_w)
    return _SQ2 * body_x - arm_w / 2


def arm_tip_s(motor_xy: float = P.MOTOR_XY) -> float:
    _pos("motor_xy", motor_xy)
    return _SQ2 * motor_xy


def arm_end_s(motor_xy: float = P.MOTOR_XY, arm_w: float = P.ARM_W) -> float:
    """Extrem del braç: la cota 158 de la foto va entre cantonades exteriors, (s_end − b/2)/√2 = 79."""
    _pos("arm_w", arm_w)
    return arm_tip_s(motor_xy) + arm_w / 2


def arm_free_length_m() -> float:
    """Encastament -> extrem del braç (càrrega a l'extrem: conservador; el centre del motor és a arm_tip_s, HIPÒTESI)."""
    return (arm_end_s() - arm_root_s()) * 1e-3


def arc_edge_penetration_mm() -> float:
    """Quant entra la vora t = +b/2 dins del cercle Ø110 (≈ 0: la vora és tangent a l'arc)."""
    t = P.ARM_W / 2
    d = abs(0.0 - P.GAP_CY + _SQ2 * t) / _SQ2        # distància del centre (0, GAP_CY) a la recta y = x + √2·t
    return max(P.GAP_R - d, 0.0)


# ---------------- flexió ----------------
def cantilever(F: float, L: float, b: float, h: float, E: float) -> dict:
    """Voladís de secció rectangular constant, força puntual a l'extrem (SI). σ màx a l'encastament, δ a l'extrem."""
    if F < 0 or math.isnan(F):
        raise ValueError("F >= 0")
    for name, v in (("L", L), ("b", b), ("h", h), ("E", E)):
        _pos(name, v)
    if L > 2.0 or b > 1.0 or h > 1.0:
        raise ValueError("unitats: L, b, h en metres")
    I, c = beam.section_rect(b, h)
    return {"I_m4": I, "sigma_Pa": F * L * c / I, "delta_m": F * L**3 / (3 * E * I)}


def real_arm(F: float, E: float, sigma_c: float, rho: float, m_motor: float,
             b_mm: float = P.ARM_W, h_mm: float = P.T_FRAME) -> dict:
    L = arm_free_length_m()
    b, h = b_mm * 1e-3, h_mm * 1e-3
    r = cantilever(F, L, b, h, E)
    m_beam = rho * b * h * L
    r.update({"b_mm": b_mm, "h_mm": h_mm, "L_m": L, "s_root_mm": arm_root_s(), "s_end_mm": arm_end_s(),
              "m_beam_kg": m_beam, "FS_vs_sigma_c": sigma_c / r["sigma_Pa"],
              "f1_Hz": beam.natural_freq_tip_mass(E, r["I_m4"], L, m_motor, m_beam)})
    return r


def real_arm_sensitivity_h(F: float, E: float, rel: float = 0.10) -> dict:
    """Sensibilitat al gruix mesurat (±10 %)."""
    L = arm_free_length_m()
    b = P.ARM_W * 1e-3
    return {k: cantilever(F, L, b, P.T_FRAME * 1e-3 * f, E)
            for k, f in (("minus", 1 - rel), ("nominal", 1.0), ("plus", 1 + rel))}


# ---------------- massa del frame ----------------
def frame_area_mm2() -> float:
    """Àrea en planta del frame [mm²]: cos (|x| ≤ BODY_X_MAX) + 4 braços fins a l'extrem − cercles Ø110 −
    forat quadrat. NO resta els retalls petits del costat esquerre de la foto (cota superior, HIPÒTESI)."""
    import cadquery as cq

    s_tip = arm_end_s()
    body = cq.Workplane("XY").rect(2 * P.BODY_X_MAX, 2 * P.GAP_CY).extrude(1.0)
    for ang in (45, 135, 225, 315):
        arm = (cq.Workplane("XY").transformed(rotate=(0, 0, ang)).center(s_tip / 2, 0)
               .rect(s_tip, P.ARM_W).extrude(1.0))
        body = body.union(arm)
    for cy in (P.GAP_CY, -P.GAP_CY):
        body = body.cut(cq.Workplane("XY").center(0, cy).circle(P.GAP_R).extrude(1.0))
    body = body.cut(cq.Workplane("XY").rect(P.SQ_HOLE, P.SQ_HOLE).extrude(1.0))
    return body.val().Volume()          # gruix 1 mm -> volum = àrea


def frame_mass_g(t_mm: float = P.T_FRAME, rho: float = 1407.0) -> float:
    _pos("t_mm", t_mm)
    _pos("rho", rho)
    return frame_area_mm2() * t_mm * 1e-9 * rho * 1e3
