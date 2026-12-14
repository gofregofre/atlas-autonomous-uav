"""Càlcul d'esforços del mast LiDAR (4.1) -> calc/results/mount.json.  .venv/Scripts/python -m calc.mount_report"""
import json
from pathlib import Path

from calc import mount_loads as ml
from cad import mount_set as ms
from cad import params as P

A_SHOCK_G = 20.0   # HIPÒTESI: aterratge dur / xoc lateral (LEDGER)


def main() -> dict:
    s = ms.summary()
    m_kg = (47.0 + s["mast"]["mass_g"]) / 1000.0           # LD19 (datasheet) + mast
    F = ml.inertial_force(m_kg, A_SHOCK_G)
    H = P.H_MAST / 1000
    sig = ml.column_bending_stress(F, H, P.COL_D / 1000, P.COL_BORE / 1000, 4)
    hcg = (P.H_MAST + P.T_PLATE + 17.0) / 1000             # CG del LD19 ~ mig cos (33.5/2 = 17)
    L = 2 * 31.0 / 1000                                    # separació de columnes en x
    N = ml.column_axial_from_overturning(F, hcg, L)
    out = {"a_shock_g": A_SHOCK_G, "m_kg": m_kg, "F_N": F, "sigma_bending_MPa": sig / 1e6,
           "FS_vs_PETG_Z": ml.safety_factor(P.PETG_SIGMA_Z_MPA * 1e6, sig),
           "axial_per_column_N": N,
           "sensitivity_FS_strength_pm10": [ml.safety_factor(0.9 * P.PETG_SIGMA_Z_MPA * 1e6, sig),
                                            ml.safety_factor(1.1 * P.PETG_SIGMA_Z_MPA * 1e6, sig)]}
    Path(__file__).parent.joinpath("results", "mount.json").write_text(json.dumps(out, indent=2), encoding="utf-8")
    return out


if __name__ == "__main__":
    print(json.dumps(main(), indent=2))
