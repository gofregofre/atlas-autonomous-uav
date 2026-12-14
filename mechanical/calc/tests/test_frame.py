"""TDD — braç REAL del frame d'una peça (placa CF 3.3 mm mesurada, braç 10.25 mm de mides_dron.jpg) i massa del frame.
Model: voladís de secció constant b × h des d'on la vora del braç surt del cos (x = BODY_X_MAX) fins al centre del motor."""
import math

import pytest

from cad import params as P
from calc import beam
from calc import frame as fr

E = 55.2e9
F = 3.567


# ---------------- geometria ----------------
def test_root_point_lies_on_body_side_line():
    s = fr.arm_root_s()
    t = -P.ARM_W / 2                      # vora del braç que mira cap al costat recte del cos
    x = (s - t) / math.sqrt(2)
    assert x == pytest.approx(P.BODY_X_MAX, abs=1e-12)


def test_tip_is_motor_centre_on_diagonal():
    assert fr.arm_tip_s() == pytest.approx(math.hypot(P.MOTOR_XY, P.MOTOR_XY), rel=1e-12)


def test_arm_end_corner_matches_photo_dimension_158():
    # la cota 158 de la foto va entre les cantonades exteriors dels extrems: y_cantonada = (s_end − b/2)/√2 = 79
    s_end = fr.arm_end_s()
    assert (s_end - P.ARM_W / 2) / math.sqrt(2) == pytest.approx(P.MOTOR_XY, rel=1e-12)
    assert s_end > fr.arm_tip_s()


def test_free_length_is_end_minus_root_and_plausible():
    L = fr.arm_free_length_m()
    assert L == pytest.approx((fr.arm_end_s() - fr.arm_root_s()) * 1e-3, rel=1e-12)
    assert 0.085 < L < 0.100


@pytest.mark.parametrize("bad", [0.0, -1.0])
def test_geometry_rejects_non_positive(bad):
    with pytest.raises(ValueError):
        fr.arm_root_s(body_x=bad)
    with pytest.raises(ValueError):
        fr.arm_root_s(arm_w=bad)


def test_arc_side_edge_is_tangent_to_gap_circle_within_photo_tolerance():
    # la vora oposada gairebé toca el cercle Ø110 (arrodoniment gran): penetració < 1 mm (cercles ±3 mm, LEDGER)
    pen = fr.arc_edge_penetration_mm()
    assert 0.0 <= pen < 1.0


# ---------------- flexió (analític) ----------------
def test_book_case_stress_and_deflection():
    r = fr.cantilever(F=F, L=0.0885, b=0.01025, h=0.0033, E=E)
    I = 0.01025 * 0.0033**3 / 12
    assert r["sigma_Pa"] == pytest.approx(6 * F * 0.0885 / (0.01025 * 0.0033**2), rel=1e-12)
    assert r["delta_m"] == pytest.approx(F * 0.0885**3 / (3 * E * I), rel=1e-12)


def test_cross_check_with_existing_beam_module():
    r = fr.cantilever(F=1.0, L=0.125, b=0.015, h=0.005, E=E)
    I, c = beam.section_rect(0.015, 0.005)
    assert r["delta_m"] == pytest.approx(beam.tip_deflection(1.0, 0.125, E, I), rel=1e-12)
    assert r["sigma_Pa"] == pytest.approx(beam.bending_stress(1.0, 0.125, I, c), rel=1e-12)


def test_zero_force_gives_zero():
    r = fr.cantilever(F=0.0, L=0.0885, b=0.01025, h=0.0033, E=E)
    assert r["sigma_Pa"] == 0.0 and r["delta_m"] == 0.0


def test_linearity_and_scaling_laws():
    base = fr.cantilever(F=F, L=0.08, b=0.01, h=0.003, E=E)
    assert fr.cantilever(F=2 * F, L=0.08, b=0.01, h=0.003, E=E)["delta_m"] == pytest.approx(2 * base["delta_m"])
    assert fr.cantilever(F=F, L=0.16, b=0.01, h=0.003, E=E)["delta_m"] == pytest.approx(8 * base["delta_m"])   # δ ∝ L³
    assert fr.cantilever(F=F, L=0.08, b=0.01, h=0.006, E=E)["delta_m"] == pytest.approx(base["delta_m"] / 8)  # δ ∝ 1/h³
    assert fr.cantilever(F=F, L=0.08, b=0.01, h=0.006, E=E)["sigma_Pa"] == pytest.approx(base["sigma_Pa"] / 4)  # σ ∝ 1/h²


@pytest.mark.parametrize("kw", [dict(F=-1.0), dict(L=0.0), dict(b=-0.01), dict(h=0.0), dict(E=0.0)])
def test_cantilever_rejects_bad_inputs(kw):
    args = dict(F=F, L=0.08, b=0.01, h=0.003, E=E)
    args.update(kw)
    with pytest.raises(ValueError):
        fr.cantilever(**args)


def test_cantilever_rejects_mm_instead_of_m():
    with pytest.raises(ValueError):
        fr.cantilever(F=F, L=88.5, b=0.01, h=0.003, E=E)   # L en mm per error


def test_real_arm_results_consistent():
    r = fr.real_arm(F=F, E=E, sigma_c=615e6, rho=1407.0, m_motor=0.0095)
    assert r["b_mm"] == P.ARM_W and r["h_mm"] == P.T_FRAME
    assert r["FS_vs_sigma_c"] == pytest.approx(615e6 / r["sigma_Pa"], rel=1e-12)
    assert r["FS_vs_sigma_c"] > 10                                   # lluny de trencar
    m_beam = 1407.0 * P.ARM_W * P.T_FRAME * r["L_m"] * 1e3 * 1e-6 * 1e-3
    assert r["m_beam_kg"] == pytest.approx(m_beam, rel=1e-9)
    I = P.ARM_W * 1e-3 * (P.T_FRAME * 1e-3) ** 3 / 12
    assert r["f1_Hz"] == pytest.approx(beam.natural_freq_tip_mass(E, I, r["L_m"], 0.0095, m_beam), rel=1e-9)


def test_real_arm_sensitivity_thickness_pm10():
    s = fr.real_arm_sensitivity_h(F=F, E=E)
    assert s["minus"]["sigma_Pa"] > s["nominal"]["sigma_Pa"] > s["plus"]["sigma_Pa"]
    assert s["minus"]["sigma_Pa"] / s["nominal"]["sigma_Pa"] == pytest.approx(1 / 0.9**2, rel=1e-9)
    assert s["minus"]["delta_m"] / s["nominal"]["delta_m"] == pytest.approx(1 / 0.9**3, rel=1e-9)


# ---------------- massa del frame d'una peça ----------------
def test_frame_area_bounds():
    A = fr.frame_area_mm2()
    strips = 4 * P.ARM_W * fr.arm_end_s()          # 4 franges del centre al motor (cota grollera)
    assert 0.8 * strips < A < 2 * P.MOTOR_XY * 2 * P.MOTOR_XY


def test_frame_mass_proportional_to_thickness_and_plausible():
    m1 = fr.frame_mass_g(t_mm=3.3, rho=1407.0)
    assert fr.frame_mass_g(t_mm=6.6, rho=1407.0) == pytest.approx(2 * m1, rel=1e-12)
    assert 20 < m1 < 60
    with pytest.raises(ValueError):
        fr.frame_mass_g(t_mm=0.0, rho=1407.0)


def test_run_all_writes_real_arm_block_consistent_with_frame_module():
    import json
    from pathlib import Path
    from calc import run_all
    out = run_all.main()
    ra = out["braç_real"]
    ref = fr.real_arm(out["empenta"]["F_disseny_N"], run_all.MAT["E_tension_Pa"], run_all.MAT["sigma_c_Pa"],
                      run_all.MAT["rho_kg_m3"], run_all.M_MOTOR)
    assert ra["sigma_MPa"] == pytest.approx(ref["sigma_Pa"] / 1e6, rel=1e-12)
    assert ra["delta_extrem_mm"] == pytest.approx(ref["delta_m"] * 1e3, rel=1e-12)
    assert ra["FS_vs_sigma_c"] == pytest.approx(ref["FS_vs_sigma_c"], rel=1e-12)
    assert ra["f1_Hz"] == pytest.approx(ref["f1_Hz"], rel=1e-12)
    assert set(ra["sensibilitat_h"]) == {"minus", "nominal", "plus"}
    disk = json.loads((Path(run_all.ROOT) / "calc" / "results" / "analytic.json").read_text(encoding="utf-8"))
    assert disk["braç_real"]["sigma_MPa"] == pytest.approx(ra["sigma_MPa"])
