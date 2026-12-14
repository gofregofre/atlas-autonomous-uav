"""Càrregues (empenta) i relació empenta/pes. Unitats SI.

Font de l'empenta: assaig de banc Tyto Robotics 4x94 (Flywoo NIN 1404 V2 2750KV + Gemfan 4024x2, 16 V),
desat a calc/data/. Veure LEDGER.
"""
from __future__ import annotations

import csv
import math
from pathlib import Path

G0 = 9.80665  # m/s^2 (gravetat estàndard, definició CGPM)
DATA = Path(__file__).parent / "data" / "tyto_4x94_nin1404v2_2750kv_gf4024x2_16V.csv"


def kgf_to_N(kgf: float) -> float:
    return kgf * G0


def load_thrust_csv(path: Path = DATA) -> dict:
    lines = path.read_text(encoding="utf-8").splitlines()
    url = next(l.split("# ", 1)[1].split(" ")[0] for l in lines if l.startswith("# https://"))
    rows = list(csv.DictReader(l for l in lines if not l.startswith("#")))
    col = lambda k: [float(r[k]) for r in rows]
    return {"source_url": url, "throttle_us": col("throttle"), "rpm": col("rotation_speed"),
            "thrust_kgf": col("thrust"), "voltage_V": col("voltage"), "current_A": col("current"),
            "epower_W": col("epower")}


def extrapolate_linear(xs, ys, x_target: float, n_last: int = 3) -> float:
    """Recta de mínims quadrats pels n_last últims punts, avaluada a x_target (> max(xs))."""
    if x_target <= max(xs):
        raise ValueError("x_target ha d'estar fora (per sobre) del rang mesurat")
    x, y = xs[-n_last:], ys[-n_last:]
    mx, my = sum(x) / len(x), sum(y) / len(y)
    m = sum((a - mx) * (b - my) for a, b in zip(x, y)) / sum((a - mx) ** 2 for a in x)
    return my + m * (x_target - mx)


def full_throttle_thrust_N(data: dict, full_us: float = 2000.0) -> float:
    """L'assaig s'atura a 1900 us (~90 %). HIPÒTESI: extrapolació lineal dels 3 últims punts a 2000 us."""
    return kgf_to_N(extrapolate_linear(data["throttle_us"], data["thrust_kgf"], full_us, n_last=3))


def design_load(F: float, fs: float) -> float:
    if not (math.isfinite(F) and F >= 0):
        raise ValueError("F ha de ser >= 0")
    if not (math.isfinite(fs) and fs >= 1.0):
        raise ValueError("factor de seguretat ha de ser >= 1")
    return F * fs


def thrust_to_weight(total_thrust_N: float, mass_kg: float) -> float:
    if not (mass_kg > 0):
        raise ValueError("massa ha de ser > 0")
    if total_thrust_N < 0:
        raise ValueError("empenta ha de ser >= 0")
    return total_thrust_N / (mass_kg * G0)


def hover_throttle_us(data: dict, per_motor_N: float) -> float:
    """Interpolació lineal (sense extrapolar) del senyal d'acceleració necessari per a una empenta."""
    th = [kgf_to_N(t) for t in data["thrust_kgf"]]
    us = data["throttle_us"]
    if not (th[1] <= per_motor_N <= th[-1]):
        raise ValueError("empenta fora del rang mesurat: no s'extrapola")
    for (t0, u0), (t1, u1) in zip(zip(th[1:], us[1:]), zip(th[2:], us[2:])):
        if t0 <= per_motor_N <= t1:
            return u0 + (per_motor_N - t0) * (u1 - u0) / (t1 - t0)
    raise ValueError("no trobat")


def hover_current_A(data: dict, per_motor_N: float) -> float:
    """Corrent d'un motor per a una empenta (interpolació lineal sobre l'assaig; no s'extrapola)."""
    th = [kgf_to_N(t) for t in data["thrust_kgf"]]
    cur = data["current_A"]
    if not (th[1] <= per_motor_N <= th[-1]):
        raise ValueError("empenta fora del rang mesurat: no s'extrapola")
    for i in range(1, len(th) - 1):
        if th[i] <= per_motor_N <= th[i + 1]:
            return cur[i] + (per_motor_N - th[i]) * (cur[i + 1] - cur[i]) / (th[i + 1] - th[i])
    raise ValueError("no trobat")


def flight_time_min(capacity_mAh: float, usable_frac: float, current_A: float) -> float:
    if capacity_mAh <= 0 or not (0 < usable_frac <= 1) or current_A <= 0:
        raise ValueError("capacitat > 0, 0 < fracció <= 1, corrent > 0")
    return capacity_mAh / 1000.0 * usable_frac / current_A * 60.0
