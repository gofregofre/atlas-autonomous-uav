"""Paràmetres del conjunt 4.1 (mm). Totes les dades del frame venen de `mides_dron.jpg`
(captura de SolidWorks d'un company) i són HIPÒTESI fins que es mesurin al taller (LEDGER).

Sistema de coordenades de la imatge: origen al centre del quadrat central, x cap a la dreta, y amunt.
"""
from __future__ import annotations

import math

# ---------------- frame (imatge) ----------------
MOTOR_XY = 79.0          # 158 mm entre punts d'arm d'un mateix costat -> motors a (±79, ±79)
ARM_W = 10.25            # amplada de braç a la imatge; braç real = mateixa placa que el frame (usuari 2026-12-10). brac.STEP (15×5) NO és el braç real
SQ_HOLE = 23.7           # forat quadrat central
BODY_X_MAX = SQ_HOLE / 2 + 8.2   # vora dreta del cos (cota 8.2 de la imatge) = 20.05
GAP_R = 55.0             # cercles Ø110 que buiden el cos entre braços
GAP_CY = 85.0            # centre dels cercles (±85, estimat per píxels, ±3 mm)
T_FRAME = 3.3            # gruix de la placa: MESURAT al taller (2026-12-10). Els braços són de la mateixa placa
PROP_R = 101.6 / 2       # hèlix 4" (Gemfan 4024: Ø 4.0 in)
PROP_TOP_ABOVE_FRAME = 20.0   # HIPÒTESI: cota superior del conjunt motor+hèlix sobre la cara superior del frame

# ---------------- components ----------------
PIX_X, PIX_Y, PIX_Z = 44.0, 84.0, 12.0   # Pixhawk 4 (docs PX4); eix llarg al llarg de y
FOAM_T = 3.0             # HIPÒTESI: espuma antivibració (PX4 vibration_isolation)
LD_FOOT_W, LD_FOOT_L = 54.0, 46.29       # LD19 (datasheet V2.5)
LD_HOLE_DX, LD_HOLE_DY = 46.80, 31.92
LD_SCAN_Z = 34.80 - 7.80                 # centre de la finestra òptica sobre la base del LD19

# ---------------- materials (HIPÒTESI, LEDGER) ----------------
PETG_G_CM3 = 1.27
PETG_SIGMA_Z_MPA = 20.0  # HIPÒTESI conservadora: tracció interlaminar FDM

# ---------------- disseny ----------------
SPIGOT = 23.2            # espiga que entra al forat quadrat (joc 0.25 mm/costat)
SPIGOT_H = T_FRAME
CABLE_WIN = 17.0         # finestra quadrada de pas de cables (espiga buida)
CLAMP_BOLTS = [(14.0, 38.0), (-14.0, 38.0), (14.0, -38.0), (-14.0, -38.0)]   # M3, a l'aire
M3_CLEAR, M3_CS_D, M3_NUT_AF, M3_NUT_H = 3.2, 6.4, 5.7, 2.5
M2_CLEAR = 2.4

DECK_X, DECK_Y = 38.0, 52.0   # semi-mides coberta
DECK_R = 14.0                 # radi de cantonada
T_DECK = 2.5
T_UNDER = 3.5
UNDER_X, UNDER_Y = 22.0, 50.0

MAST_COLS = [(31.0, 32.0), (-31.0, 32.0), (31.0, -32.0), (-31.0, -32.0)]
COL_D, COL_BORE = 7.0, 3.2
H_MAST = 20.0
T_PLATE = 2.5
BOSS_D, BOSS_H = 10.0, 2.0    # reforç sota/sobre la coberta a les columnes


# ---------------- funcions geomètriques (provades a test_cad.py) ----------------
def bolt_margin_to_body(x: float, y: float, r_bolt: float = M3_CLEAR / 2) -> float:
    """Marge (mm) entre la paret d'un cargol M3 a (x,y) i el material del frame més proper.
    El material és fora dels cercles Ø110 (centres (0,±85)) i dins de l'ample dels braços (45°)."""
    d_circle = GAP_R - min(math.hypot(x, y - GAP_CY), math.hypot(x, y + GAP_CY))   # >0: a l'aire
    d_arm = abs(abs(x) - abs(y)) / math.sqrt(2) - ARM_W / 2                         # distància a la línia de braç
    d_side = (BODY_X_MAX - x) if x > 0 else math.inf
    # el cargol és a l'aire si és dins d'un cercle; el marge és la distància a la vora d'aquest cercle
    return min(d_circle, d_arm) - r_bolt if d_circle > 0 else -1.0


def deck_prop_clearance() -> float:
    """Distància mínima en planta entre el contorn de la coberta i els discs d'hèlix (mm)."""
    cx, cy = DECK_X - DECK_R, DECK_Y - DECK_R
    return math.hypot(MOTOR_XY - cx, MOTOR_XY - cy) - DECK_R - PROP_R


M3_STD_LENGTHS = (6.0, 8.0, 10.0, 12.0, 16.0, 20.0, 25.0, 30.0)   # llargades comercials habituals (ISO 10642)


def clamp_bolt_len() -> float:
    """Cargol avellanat de la pinça: el més curt que travessa coberta + frame + placa inferior (femella encastada)."""
    stack = T_DECK + T_FRAME + T_UNDER
    return next(L for L in M3_STD_LENGTHS if L >= stack)


def mast_base_above_deck() -> float:
    return H_MAST


def scan_plane_above_frame() -> float:
    return T_DECK + BOSS_H + H_MAST + T_PLATE + LD_SCAN_Z


# forats del LD19 (triangle centrat al centroide) i finestra d'alleugeriment de la placa del mast
_yc = LD_HOLE_DY / 3.0
LD_HOLES = [(-LD_HOLE_DX / 2, LD_HOLE_DY - _yc), (LD_HOLE_DX / 2, LD_HOLE_DY - _yc), (0.0, -_yc)]
MAST_WINDOW = (0.0, 9.5, 32.0, 33.0)   # (cx, cy, ample, alt)
