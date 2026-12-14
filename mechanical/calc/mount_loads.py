"""Càrregues de xoc del suport 4.1 (mast LiDAR). Unitats SI (N, m, Pa, kg).

Model: la massa del LiDAR + placa superior rep una acceleració lateral a (en g) en un aterratge dur;
les n columnes buides repartiran el tallant i treballen encastades-guiades (inflexió a H/2).
Les hipòtesis (a_shock, resistència del PETG en Z) són al LEDGER.
"""
from __future__ import annotations

import math

from calc.loads import G0


def inertial_force(mass_kg: float, accel_g: float) -> float:
    if mass_kg <= 0:
        raise ValueError("la massa ha de ser > 0")
    if accel_g < 0:
        raise ValueError("l'acceleració no pot ser negativa")
    return mass_kg * accel_g * G0


def column_bending_stress(F: float, H: float, D: float, d: float, n: int) -> float:
    """σ = (V·H/2)·(D/2)/I amb V = F/n i I = π/64·(D⁴ − d⁴) (tub buit)."""
    if F < 0:
        raise ValueError("F >= 0")
    if H <= 0 or D <= 0 or d <= 0 or d >= D or n < 1:
        raise ValueError("geometria no física")
    I = math.pi / 64.0 * (D**4 - d**4)
    return (F / n) * H / 2.0 * (D / 2.0) / I


def column_axial_from_overturning(F: float, h_cg: float, L: float) -> float:
    """Força axial per columna del parell de bolcada M = F·h_cg repartit en una parella separada L."""
    if F < 0 or h_cg < 0:
        raise ValueError("F, h_cg >= 0")
    if L <= 0:
        raise ValueError("L > 0")
    return F * h_cg / (2.0 * L)


def safety_factor(strength: float, stress: float) -> float:
    if strength <= 0:
        raise ValueError("resistència > 0")
    if stress <= 0:
        raise ValueError("tensió > 0 (amb tensió 0 el FS no està definit)")
    return strength / stress
