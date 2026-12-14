"""Tests (escrits ABANS del codi) del model analític del braç en voladís.

Unitats: tot en SI (N, m, Pa, kg). Les funcions rebutgen entrades no físiques.
"""
import math

import pytest

from calc import beam


# ---------------------------------------------------------------- secció
def test_section_rect_known_values():
    I, c = beam.section_rect(b=0.015, h=0.005)
    assert I == pytest.approx(0.015 * 0.005**3 / 12)
    assert c == pytest.approx(0.0025)


@pytest.mark.parametrize("b,h", [(0, 0.005), (0.015, 0), (-0.015, 0.005), (0.015, -0.005)])
def test_section_rejects_nonpositive(b, h):
    with pytest.raises(ValueError):
        beam.section_rect(b, h)


# ---------------------------------------------------------------- tensió
def test_zero_force_gives_zero_stress_and_deflection():
    I, c = beam.section_rect(0.015, 0.005)
    assert beam.bending_stress(F=0.0, a=0.125, I=I, c=c) == 0.0
    assert beam.tip_deflection(F=0.0, L=0.125, E=55.2e9, I=I) == 0.0


def test_linearity_in_force():
    I, c = beam.section_rect(0.015, 0.005)
    s1 = beam.bending_stress(F=1.7, a=0.12, I=I, c=c)
    s2 = beam.bending_stress(F=3.4, a=0.12, I=I, c=c)
    assert s2 == pytest.approx(2 * s1)
    d1 = beam.tip_deflection(F=1.7, L=0.125, E=55.2e9, I=I)
    d2 = beam.tip_deflection(F=3.4, L=0.125, E=55.2e9, I=I)
    assert d2 == pytest.approx(2 * d1)


def test_deflection_scales_with_L_cubed():
    I, _ = beam.section_rect(0.015, 0.005)
    d1 = beam.tip_deflection(F=2.0, L=0.10, E=55.2e9, I=I)
    d2 = beam.tip_deflection(F=2.0, L=0.20, E=55.2e9, I=I)
    assert d2 / d1 == pytest.approx(8.0)


def test_textbook_case_steel_cantilever():
    """Cas clàssic calculat a mà: voladís d'acer L=1 m, F=1 kN, secció 50x100 mm (h=100 en flexió).
    I = 0.05*0.1^3/12 = 4.1667e-6 m^4 ; sigma = F*L*c/I = 12 MPa ; delta = F L^3/(3EI) = 0.4 mm (E=200 GPa)."""
    I, c = beam.section_rect(b=0.05, h=0.10)
    assert beam.bending_stress(F=1000.0, a=1.0, I=I, c=c) == pytest.approx(12e6, rel=1e-9)
    assert beam.tip_deflection(F=1000.0, L=1.0, E=200e9, I=I) == pytest.approx(0.4e-3, rel=1e-9)


@pytest.mark.parametrize("kw", [
    dict(F=-1.0, a=0.1), dict(F=1.0, a=0.0), dict(F=1.0, a=-0.1),
])
def test_stress_rejects_bad_inputs(kw):
    I, c = beam.section_rect(0.015, 0.005)
    with pytest.raises(ValueError):
        beam.bending_stress(I=I, c=c, **kw)


@pytest.mark.parametrize("kw", [
    dict(F=1.0, L=0.0, E=55e9), dict(F=1.0, L=-0.1, E=55e9), dict(F=1.0, L=0.1, E=0.0),
    dict(F=-1.0, L=0.1, E=55e9),
])
def test_deflection_rejects_bad_inputs(kw):
    I, _ = beam.section_rect(0.015, 0.005)
    with pytest.raises(ValueError):
        beam.tip_deflection(I=I, **kw)


def test_units_guard_catches_E_in_GPa_and_L_in_mm():
    """Adversari d'unitats: si algú passa E en GPa (55.2) o L en mm (125) ha de petar, no donar un número."""
    I, c = beam.section_rect(0.015, 0.005)
    with pytest.raises(ValueError):
        beam.tip_deflection(F=1.0, L=0.125, E=55.2, I=I)
    with pytest.raises(ValueError):
        beam.tip_deflection(F=1.0, L=125.0, E=55.2e9, I=I)
    with pytest.raises(ValueError):
        beam.section_rect(b=15.0, h=5.0)


def test_dimensional_consistency_SI_vs_N_mm_MPa():
    """Mateix problema en N-mm-MPa ha de donar la mateixa tensió (MPa) que en SI (Pa)/1e6:
    comprova que la fórmula és dimensionalment homogènia (sense factors amagats)."""
    I_si, c_si = beam.section_rect(0.015, 0.005)
    s_si = beam.bending_stress(F=3.0, a=0.1186, I=I_si, c=c_si)
    s_mm = beam._bending_stress_raw(F=3.0, a=118.6, I=15 * 5**3 / 12, c=2.5)  # N, mm -> MPa
    assert s_si / 1e6 == pytest.approx(s_mm)


# ---------------------------------------------------------------- secció variable
def test_variable_section_reduces_to_closed_form_for_constant_width():
    E, h, L, F = 55.2e9, 0.005, 0.125, 2.0
    d_num = beam.deflection_variable_width(F=F, L=L, E=E, h=h, width=lambda x: 0.015, n=4000)
    I, _ = beam.section_rect(0.015, h)
    assert d_num == pytest.approx(beam.tip_deflection(F=F, L=L, E=E, I=I), rel=1e-4)


def test_wider_root_is_stiffer():
    E, h, L, F = 55.2e9, 0.005, 0.125, 2.0
    d_const = beam.deflection_variable_width(F=F, L=L, E=E, h=h, width=lambda x: 0.015)
    d_wide = beam.deflection_variable_width(F=F, L=L, E=E, h=h,
                                            width=lambda x: 0.0185 if x < 0.006 else 0.015)
    assert d_wide < d_const


def test_stress_profile_peak_at_end_of_root_fillet():
    """Al braç real la base s'eixampla (b: 18.5 -> 15 mm en 6.4 mm). El màxim analític NO és a
    l'encastament (x=0) sinó dins l'últim tram de l'arrodoniment, on b'(x) = -b/(L-x) (d/dx[(L-x)/b]=0).
    [CANVI 2026-12-10: la 1a versió exigia x_peak = final de l'arrodoniment; el codi va demostrar que
    el màxim és ~0.8 mm abans perquè l'arc és tangent (b'->0). Veure LEDGER.]"""
    arm = beam.ArmGeometry.from_step_measurements()
    xs, sig = beam.stress_profile(F=1.0, arm=arm, n=4001)
    i_pk = max(range(len(sig)), key=sig.__getitem__)
    x_peak = xs[i_pk]
    assert 0.004 < x_peak <= arm.x_fillet_end
    i_end = min(range(len(xs)), key=lambda i: abs(xs[i] - arm.x_fillet_end))
    assert sig[i_pk] / sig[i_end] < 1.01      # pic gairebé igual al valor de secció recta
    assert sig[i_pk] > 1.10 * sig[0]          # i clarament superior al de l'encastament


# ---------------------------------------------------------------- freqüència pròpia
def test_natural_frequency_scales_with_sqrt_E():
    I, _ = beam.section_rect(0.015, 0.005)
    f1 = beam.natural_freq_tip_mass(E=55e9, I=I, L=0.125, m_tip=0.009, m_beam=0.015)
    f2 = beam.natural_freq_tip_mass(E=4 * 55e9, I=I, L=0.125, m_tip=0.009, m_beam=0.015)
    assert f2 / f1 == pytest.approx(2.0)


def test_natural_frequency_textbook_massless_beam():
    """Massa puntual a l'extrem d'una biga sense massa: k = 3EI/L^3, f = sqrt(k/m)/(2π)."""
    I, _ = beam.section_rect(0.05, 0.10)
    k = 3 * 200e9 * I / 1.0**3
    assert beam.natural_freq_tip_mass(E=200e9, I=I, L=1.0, m_tip=10.0, m_beam=0.0) == pytest.approx(
        math.sqrt(k / 10.0) / (2 * math.pi))


# ---------------------------------------------------------------- sensibilitat ±10 %
def test_sensitivity_E_only_affects_deflection():
    I, c = beam.section_rect(0.015, 0.005)
    base = dict(F=3.5, L=0.125, E=55.2e9, I=I)
    s = beam.sensitivity(beam.tip_deflection, base, "E", rel=0.10)
    assert s["minus"] == pytest.approx(base_d := beam.tip_deflection(**base) / 0.9)
    assert s["plus"] == pytest.approx(base_d * 0.9 / 1.1)
    sig = beam.sensitivity(lambda F, I, c, a: beam.bending_stress(F=F, a=a, I=I, c=c),
                           dict(F=3.5, I=I, c=c, a=0.1186), "F", rel=0.10)
    assert sig["plus"] / sig["nominal"] == pytest.approx(1.10)
    assert sig["minus"] / sig["nominal"] == pytest.approx(0.90)


# ---------------------------------------------------------------- gir i punta (comparació amb u_z màx. d'Ansys)
def test_rotation_constant_section_closed_form():
    """theta = F L^2 / (2 E I) per a secció constant."""
    E, h, L, F = 55.2e9, 0.005, 0.125, 2.0
    I, _ = beam.section_rect(0.015, h)
    th = beam.rotation_variable_width(F=F, L=L, E=E, h=h, width=lambda x: 0.015)
    assert th == pytest.approx(F * L**2 / (2 * E * I), rel=1e-4)


def test_overhang_tip_deflection_adds_rigid_rotation():
    E, h, L, F, a = 55.2e9, 0.005, 0.125, 2.0, 0.0256
    d = beam.deflection_variable_width(F, L, E, h, lambda x: 0.015)
    th = beam.rotation_variable_width(F, L, E, h, lambda x: 0.015)
    assert beam.overhang_tip_deflection(F, L, E, h, lambda x: 0.015, overhang=a) == pytest.approx(d + th * a)
    with pytest.raises(ValueError):
        beam.overhang_tip_deflection(F, L, E, h, lambda x: 0.015, overhang=-0.01)
