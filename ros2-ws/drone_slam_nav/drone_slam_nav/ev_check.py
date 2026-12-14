"""Jutge de la visió externa (Fita 5a, Fase 24): funcions pures.

Què compara: la mesura que enviem a PX4 (/fmu/in/vehicle_visual_odometry, NED) amb el que
l'EKF2 creu en aquell mateix instant (/fmu/out/vehicle_odometry, 100 Hz, NED).

INNOVACIÓ (el que l'EKF2 veuria si la fusionés):
    ν = z_mesura − h(x̂)            (aquí h(x̂) = posició / yaw de l'EKF2 a timestamp_sample)
    S = var_mesura + var_estat        (variància de la innovació, per eix)
    test ratio = ν² / (porta² · S)    (EKF2_EVP_GATE = 5 σ per defecte; > 1 = REBUTJADA)
És la mateixa fórmula que fa servir l'EKF2 (estimator_aid_src_*: test_ratio).
Amb EKF2_EV_CTRL = 0 l'EKF2 no la calcula: la calculem des de fora amb el seu estat.
"""
from bisect import bisect_left
import math


def angle_diff(a, b):
    """a − b dins [-pi, pi)."""
    return (a - b + math.pi) % (2.0 * math.pi) - math.pi


def interp_at(times, values, t):
    """Interpolació lineal de `values` (llistes de floats) a l'instant t.

    times ha d'estar ordenat. Retorna None si t cau fora de [times[0], times[-1]]
    (no extrapolem: millor no mesurar que inventar).
    """
    if not times or t < times[0] or t > times[-1]:
        return None
    k = bisect_left(times, t)
    if times[k] == t:
        return list(values[k])
    t0, t1 = times[k - 1], times[k]
    a = (t - t0) / (t1 - t0)
    return [v0 + a * (v1 - v0) for v0, v1 in zip(values[k - 1], values[k])]


def nearest_index(times, t):
    """Índex de l'instant més proper a t (times ordenat, no buit)."""
    k = bisect_left(times, t)
    if k == 0:
        return 0
    if k == len(times):
        return len(times) - 1
    return k if times[k] - t < t - times[k - 1] else k - 1


def innovation_test_ratio(innov, var_obs, var_state, gate):
    """ν² / (porta² · (var_mesura + var_estat)). > 1 vol dir que l'EKF2 la rebutjaria."""
    S = float(var_obs) + float(var_state)
    return float(innov) ** 2 / (float(gate) ** 2 * S)


def effective_variance(msg_var, param_noise, floor=0.01):
    """Variància que farà servir l'EKF2 (EKF2_EV_NOISE_MD = 0):
    max(variància del missatge, EKF2_EV*_NOISE², 0,01²); si el missatge porta NaN, la del
    paràmetre (EKF2.cpp UpdateExtVisionSample + ev_pos_control.cpp)."""
    p2 = float(param_noise) ** 2
    v = p2 if (msg_var is None or math.isnan(msg_var)) else max(float(msg_var), p2)
    return max(v, floor ** 2)


def percentile(values, p):
    """Percentil p (0–100) pel mètode del rang més proper; None si no hi ha valors."""
    if not values:
        return None
    s = sorted(values)
    k = min(len(s) - 1, max(0, int(math.ceil(p / 100.0 * len(s))) - 1))
    return s[k]


def fit_rotation_2d(a, b):
    """Gir (rad) que millor porta els desplaçaments `a` sobre `b` (Procrustes 2D, mínims quadrats).

    a, b: llistes de punts (x, y) del mateix instant (p. ex. mesura i EKF2, en NED). Es treu el
    centre de cadascuna (només interessa el gir del marc, no l'origen). L'angle és positiu
    en el sentit de x cap a y (en NED: horari vist des de dalt).
    Retorna (angle, rms_abans, rms_després) en m, o None si hi ha < 3 punts o no hi ha moviment
    (< 1 m de recorregut: el gir no és observable).
    """
    if len(a) < 3 or len(a) != len(b):
        return None
    if max(math.hypot(x - a[0][0], y - a[0][1]) for x, y in a) < 1.0:
        return None
    n = len(a)
    ax0, ay0 = sum(p[0] for p in a) / n, sum(p[1] for p in a) / n
    bx0, by0 = sum(p[0] for p in b) / n, sum(p[1] for p in b) / n
    A = [(x - ax0, y - ay0) for x, y in a]
    B = [(x - bx0, y - by0) for x, y in b]
    s_cos = sum(ax * bx + ay * by for (ax, ay), (bx, by) in zip(A, B))
    s_sin = sum(ax * by - ay * bx for (ax, ay), (bx, by) in zip(A, B))
    ang = math.atan2(s_sin, s_cos)
    c, s = math.cos(ang), math.sin(ang)
    abans = math.sqrt(sum((bx - ax) ** 2 + (by - ay) ** 2 for (ax, ay), (bx, by) in zip(A, B)) / n)
    despres = math.sqrt(sum((bx - (c * ax - s * ay)) ** 2 + (by - (s * ax + c * ay)) ** 2
                            for (ax, ay), (bx, by) in zip(A, B)) / n)
    return ang, abans, despres
