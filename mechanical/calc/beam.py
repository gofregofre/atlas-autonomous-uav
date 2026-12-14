"""Model analític del braç (biga en voladís, Euler-Bernoulli). Unitats SI: N, m, Pa, kg.

Guardes d'unitats: les funcions públiques rebutgen valors no físics i també valors que
delaten un error d'unitats típic (E en GPa/MPa, longituds en mm) dins del domini d'un dron petit.
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Callable

# Rangs de plausibilitat (domini: braços de drons < 1 m, materials estructurals)
_L_MAX = 1.0        # m
_E_MIN = 1e8        # Pa  (0.1 GPa: per sota no és un material estructural; detecta E en GPa/MPa)


def _pos(name: str, v: float, upper: float | None = None) -> None:
    if not (isinstance(v, (int, float)) and math.isfinite(v) and v > 0):
        raise ValueError(f"{name} ha de ser > 0 (rebut {v!r})")
    if upper is not None and v > upper:
        raise ValueError(f"{name}={v} fora de rang (> {upper}); revisa unitats (SI: m)")


def _nonneg(name: str, v: float) -> None:
    if not (isinstance(v, (int, float)) and math.isfinite(v) and v >= 0):
        raise ValueError(f"{name} ha de ser >= 0 (rebut {v!r})")


def _E(E: float) -> None:
    _pos("E", E)
    if E < _E_MIN:
        raise ValueError(f"E={E} Pa massa petit: probablement en GPa/MPa. Usa Pa.")


def section_rect(b: float, h: float) -> tuple[float, float]:
    """Secció rectangular, flexió segons h. Retorna (I [m^4], c [m])."""
    _pos("b", b, _L_MAX)
    _pos("h", h, _L_MAX)
    if b > 0.5 or h > 0.5:
        raise ValueError("secció > 0.5 m: revisa unitats (SI: m)")
    return b * h**3 / 12.0, h / 2.0


def _bending_stress_raw(F: float, a: float, I: float, c: float) -> float:
    """sigma = M c / I amb M = F a. Sense guardes (unitats coherents qualssevol)."""
    return F * a * c / I


def bending_stress(F: float, a: float, I: float, c: float) -> float:
    """Tensió normal màxima de flexió [Pa] a una secció a distància a [m] del punt de càrrega."""
    _nonneg("F", F)
    _pos("a", a, _L_MAX)
    _pos("I", I)
    _pos("c", c, _L_MAX)
    return _bending_stress_raw(F, a, I, c)


def tip_deflection(F: float, L: float, E: float, I: float) -> float:
    """delta = F L^3 / (3 E I) [m] (voladís, càrrega puntual a l'extrem)."""
    _nonneg("F", F)
    _pos("L", L, _L_MAX)
    _E(E)
    _pos("I", I)
    return F * L**3 / (3.0 * E * I)


def deflection_variable_width(F: float, L: float, E: float, h: float,
                              width: Callable[[float], float], n: int = 4000) -> float:
    """Fletxa al punt de càrrega per a secció rectangular d'amplada variable b(x), x des de l'encastament.
    Teorema de Mohr / treball virtual: delta = ∫ M(x) m(x) / (E I(x)) dx, M = F (L-x), m = (L-x).
    Integració per regla de Simpson (n parell)."""
    _nonneg("F", F)
    _pos("L", L, _L_MAX)
    _E(E)
    _pos("h", h, _L_MAX)
    if n % 2:
        n += 1
    dx = L / n
    acc = 0.0
    for i in range(n + 1):
        x = i * dx
        b = width(x)
        _pos("b(x)", b, _L_MAX)
        I = b * h**3 / 12.0
        f = (L - x) ** 2 / I
        w = 1 if i in (0, n) else (4 if i % 2 else 2)
        acc += w * f
    return F / E * acc * dx / 3.0


@dataclass(frozen=True)
class ArmGeometry:
    """Geometria del braç mesurada a inputs/brac.STEP (CadQuery, veure calc/run_all.py i LEDGER).
    x = distància des de la cara encastada (y_STEP = -62.5 mm)."""
    L: float              # encastament -> centre del seient del motor [m]
    h: float              # gruix (direcció de flexió) [m]
    b: float              # amplada del tram recte [m]
    b_root: float         # amplada a l'encastament [m]
    r_fillet: float       # radi dels arrodoniments de la base [m]
    x_fillet_end: float   # on acaba l'arrodoniment [m]

    @classmethod
    def from_step_measurements(cls) -> "ArmGeometry":
        # Valors llegits del STEP (mm): cara fixa y=-62.5; centre motor y=+62.5; tram recte b=15 (x=±7.5),
        # gruix z 0..5; arrodoniments R12.5 centrats a (±20, -56.088) -> acaben a y=-56.088.
        return cls(L=0.125, h=0.005, b=0.015, b_root=0.0185404, r_fillet=0.0125,
                   x_fillet_end=0.0064120)

    def width(self, x: float) -> float:
        """Amplada b(x) del tram encastament -> motor (el seient del motor, més ample, s'ignora:
        a prop de la càrrega M≈0, contribució negligible i conservadora)."""
        if x < self.x_fillet_end:
            dy = self.x_fillet_end - x            # distància vertical al centre de l'arc
            half = (self.b / 2 + self.r_fillet) - math.sqrt(max(self.r_fillet**2 - dy**2, 0.0))
            return 2 * half
        return self.b


def stress_profile(F: float, arm: ArmGeometry, n: int = 1001) -> tuple[list[float], list[float]]:
    """sigma_max(x) a la fibra extrema al llarg del braç [Pa]."""
    xs, sig = [], []
    for i in range(n):
        x = arm.L * i / (n - 1) * 0.999  # evita a=0 al punt de càrrega
        I, c = section_rect(arm.width(x), arm.h)
        xs.append(x)
        sig.append(bending_stress(F, arm.L - x, I, c))
    return xs, sig


def natural_freq_tip_mass(E: float, I: float, L: float, m_tip: float, m_beam: float) -> float:
    """Primer mode de flexió (Rayleigh): k = 3EI/L^3, massa efectiva m_tip + 0.2357 m_beam. [Hz]"""
    _E(E)
    _pos("I", I)
    _pos("L", L, _L_MAX)
    _nonneg("m_beam", m_beam)
    _pos("m_tip", m_tip) if m_beam == 0 else _nonneg("m_tip", m_tip)
    k = 3 * E * I / L**3
    return math.sqrt(k / (m_tip + 0.2357 * m_beam)) / (2 * math.pi)


def sensitivity(func: Callable[..., float], base: dict, param: str, rel: float = 0.10) -> dict:
    """Avalua func amb param a (1-rel), 1, (1+rel)."""
    out = {}
    for tag, k in (("minus", 1 - rel), ("nominal", 1.0), ("plus", 1 + rel)):
        kw = dict(base)
        kw[param] = base[param] * k
        out[tag] = func(**kw)
    return out


def rotation_variable_width(F: float, L: float, E: float, h: float,
                            width: Callable[[float], float], n: int = 4000) -> float:
    """Gir al punt de càrrega [rad]: theta = ∫ M(x)·1 / (E I(x)) dx, M = F (L-x) (Simpson)."""
    _nonneg("F", F)
    _pos("L", L, _L_MAX)
    _E(E)
    _pos("h", h, _L_MAX)
    if n % 2:
        n += 1
    dx = L / n
    acc = 0.0
    for i in range(n + 1):
        x = i * dx
        I = width(x) * h**3 / 12.0
        w = 1 if i in (0, n) else (4 if i % 2 else 2)
        acc += w * (L - x) / I
    return F / E * acc * dx / 3.0


def overhang_tip_deflection(F: float, L: float, E: float, h: float,
                            width: Callable[[float], float], overhang: float) -> float:
    """Fletxa a l'extrem lliure situat 'overhang' m més enllà del punt de càrrega (tram sense moment:
    es mou com a sòlid rígid): delta_tip = delta(L) + theta(L)·overhang."""
    _nonneg("overhang", overhang)
    return (deflection_variable_width(F, L, E, h, width)
            + rotation_variable_width(F, L, E, h, width) * overhang)
