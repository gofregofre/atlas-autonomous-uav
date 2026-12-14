"""Genera tots els números de l'informe (calc/results/analytic.json). Executar:
    .venv/Scripts/python calc/run_all.py
Cada valor d'entrada té entrada al LEDGER.md.
"""
from __future__ import annotations

import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from calc import beam, loads  # noqa: E402

# ------------------------------------------------------------------ entrades (veure LEDGER)
MAT = {
    "nom": "CF 3K 2x2 twill T300/epoxi (laminat 200T, 42% resina)",
    "E_tension_Pa": 55.2e9,      # FONT: Customised Composites TDS (200T-3K-T300-42%RW)
    "E_flex_Pa": 60.1e9,         # FONT: idem, BS EN ISO 14125
    "sigma_t_Pa": 645e6,         # FONT: idem, resistència a tracció
    "sigma_c_Pa": 615e6,         # FONT: idem, BS EN ISO 14126 (compressió)
    "sigma_flex_Pa": 882e6,      # FONT: idem, BS EN ISO 14125
    "nu": 0.10,                  # HIPÒTESI (no publicat al TDS); influència negligible en flexió de biga
    "rho_kg_m3": 4.22 / 3.0e-3,  # FONT: Easy Composites TDS, full 3 mm = 4.22 kg/m2 -> 1407 kg/m3
}
FS = 2.0          # DECISIÓ: factor de seguretat sobre l'empenta a 100 % (veure LEDGER)
OVERHANG = (88.0951 - 62.5) * 1e-3  # m, punta del braç (bbox STEP y_max) - centre motor
M_MOTOR = 9.5e-3  # kg, HIPÒTESI/FONT parcial: retailer (inclou cables)


def arm_volume_m3() -> float:
    try:
        import cadquery as cq
        return cq.importers.importStep(str(ROOT / "inputs" / "brac.STEP")).val().Volume() * 1e-9
    except Exception:  # sense CadQuery: valor mesurat el 2026-12-10
        return 11164.267e-9


def main() -> dict:
    d = loads.load_thrust_csv()
    F_meas = loads.kgf_to_N(max(d["thrust_kgf"]))
    F100 = loads.full_throttle_thrust_N(d)
    Fd = loads.design_load(F100, FS)

    arm = beam.ArmGeometry.from_step_measurements()
    I, c = beam.section_rect(arm.b, arm.h)
    I_root, _ = beam.section_rect(arm.b_root, arm.h)
    E = MAT["E_tension_Pa"]

    def sig_at(F, x):  # x des de l'encastament
        Ix, cx = beam.section_rect(arm.width(x), arm.h)
        return beam.bending_stress(F, arm.L - x, Ix, cx)

    xs, prof = beam.stress_profile(Fd, arm, n=4001)
    i_pk = max(range(len(prof)), key=prof.__getitem__)

    V = arm_volume_m3()
    m_arm = V * MAT["rho_kg_m3"]

    out = {
        "empenta": {
            "F_max_mesurada_N": F_meas, "F_max_mesurada_gf": F_meas / loads.G0 * 1000,
            "throttle_max_assaig_us": max(d["throttle_us"]),
            "corrent_max_A": max(d["current_A"]), "tensio_V": d["voltage_V"][-1],
            "F_100_extrapolada_N": F100, "F_100_gf": F100 / loads.G0 * 1000,
            "FS": FS, "F_disseny_N": Fd,
        },
        "geometria": {"L_m": arm.L, "b_m": arm.b, "h_m": arm.h, "b_root_m": arm.b_root,
                      "I_m4": I, "I_root_m4": I_root, "c_m": c,
                      "volum_braç_mm3": V * 1e9, "massa_braç_g": m_arm * 1e3},
        "material": MAT,
    }
    res = {}
    for tag, F in (("F100", F100), ("Fdisseny", Fd)):
        res[tag] = {
            "F_N": F,
            "sigma_encastament_MPa": sig_at(F, 0.0) / 1e6,
            "sigma_final_arrodoniment_MPa": sig_at(F, arm.x_fillet_end) / 1e6,
            "sigma_max_perfil_MPa": max(beam.stress_profile(F, arm, n=4001)[1]) / 1e6,
            "sigma_x10mm_MPa": sig_at(F, 0.010) / 1e6,
            "sigma_x20mm_MPa": sig_at(F, 0.020) / 1e6,
            "delta_seccio_const_mm": beam.tip_deflection(F, arm.L, E, I) * 1e3,
            "delta_seccio_var_mm": beam.deflection_variable_width(F, arm.L, E, arm.h, arm.width) * 1e3,
            "delta_seccio_var_Eflex_mm": beam.deflection_variable_width(
                F, arm.L, MAT["E_flex_Pa"], arm.h, arm.width) * 1e3,
            "delta_punta_braç_mm": beam.overhang_tip_deflection(
                F, arm.L, E, arm.h, arm.width, overhang=OVERHANG) * 1e3,
            "FS_real_vs_sigma_c": MAT["sigma_c_Pa"] / (max(beam.stress_profile(F, arm, 4001)[1])),
        }
    res["x_pic_mm"] = xs[i_pk] * 1e3
    out["resultats"] = res

    # freqüència pròpia (1r mode flexió) vs freqüència de rotació
    f1 = beam.natural_freq_tip_mass(E, I, arm.L, M_MOTOR, m_arm)
    out["dinamica"] = {"f1_Hz": f1, "rpm_max": max(d["rpm"]), "f_rot_max_Hz": max(d["rpm"]) / 60,
                       "m_motor_kg": M_MOTOR}

    # sensibilitat ±10 % (E i empenta) sobre sigma màx i delta
    s_E = beam.sensitivity(lambda E: beam.deflection_variable_width(Fd, arm.L, E, arm.h, arm.width) * 1e3,
                           {"E": E}, "E")
    s_F_sig = beam.sensitivity(lambda F: max(beam.stress_profile(F, arm, 2001)[1]) / 1e6, {"F": Fd}, "F")
    s_F_del = beam.sensitivity(lambda F: beam.deflection_variable_width(F, arm.L, E, arm.h, arm.width) * 1e3,
                               {"F": Fd}, "F")
    out["sensibilitat"] = {"delta_mm_vs_E": s_E, "sigma_MPa_vs_F": s_F_sig, "delta_mm_vs_F": s_F_del}
    # Braç REAL (frame d'una peça, placa 3.3 mm mesurada, braç 10.25 mm): calc/frame.py. L'Ansys (brac.STEP) valida el mètode.
    from calc import frame
    ra = frame.real_arm(Fd, E, MAT["sigma_c_Pa"], MAT["rho_kg_m3"], M_MOTOR)
    sh = frame.real_arm_sensitivity_h(Fd, E)
    out["braç_real"] = {
        "b_mm": ra["b_mm"], "h_mm": ra["h_mm"], "L_mm": ra["L_m"] * 1e3, "s_encastament_mm": ra["s_root_mm"],
        "s_extrem_mm": ra["s_end_mm"], "F_N": Fd, "sigma_MPa": ra["sigma_Pa"] / 1e6, "delta_extrem_mm": ra["delta_m"] * 1e3,
        "FS_vs_sigma_c": ra["FS_vs_sigma_c"], "f1_Hz": ra["f1_Hz"], "m_braç_lliure_g": ra["m_beam_kg"] * 1e3,
        "massa_frame_g": frame.frame_mass_g(), "area_frame_mm2": frame.frame_area_mm2(),
        "sensibilitat_h": {k: {"h_mm": ra["h_mm"] * f, "sigma_MPa": v["sigma_Pa"] / 1e6, "delta_mm": v["delta_m"] * 1e3}
                           for (k, v), f in zip(sh.items(), (0.9, 1.0, 1.1))},
    }

    p = ROOT / "calc" / "results" / "analytic.json"
    p.parent.mkdir(exist_ok=True)
    p.write_text(json.dumps(out, indent=2, ensure_ascii=False), encoding="utf-8")
    return out


if __name__ == "__main__":
    o = main()
    print(json.dumps({k: o[k] for k in ("empenta", "resultats", "dinamica", "sensibilitat")}, indent=1,
                     ensure_ascii=False))
    print("massa braç [g]:", round(o["geometria"]["massa_braç_g"], 2))
