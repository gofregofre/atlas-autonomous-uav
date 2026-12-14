"""Tests (escrits ABANS del codi) de les càrregues de xoc del suport 4.1. SI (N, m, Pa, kg)."""
import math

import pytest

from calc import mount_loads as ml


def test_inertial_force_book_case():
    assert ml.inertial_force(0.059, 20.0) == pytest.approx(0.059 * 20.0 * 9.80665, rel=1e-12)


def test_zero_acceleration_gives_zero_everything():
    assert ml.inertial_force(0.059, 0.0) == 0.0
    assert ml.column_bending_stress(0.0, 0.02, 0.007, 0.0032, 4) == 0.0


def test_stress_is_linear_in_force_and_height():
    s1 = ml.column_bending_stress(5.0, 0.020, 0.007, 0.0032, 4)
    assert ml.column_bending_stress(10.0, 0.020, 0.007, 0.0032, 4) == pytest.approx(2 * s1, rel=1e-12)
    assert ml.column_bending_stress(5.0, 0.040, 0.007, 0.0032, 4) == pytest.approx(2 * s1, rel=1e-12)


def test_stress_book_case_fixed_fixed_columns():
    # V = F/n ; M = V*H/2 (columna encastada-guiada, punt d'inflexió a H/2) ; sigma = M*c/I
    F, H, D, d, n = 8.0, 0.020, 0.007, 0.0032, 4
    I = math.pi / 64 * (D**4 - d**4)
    expected = (F / n) * H / 2 * (D / 2) / I
    assert ml.column_bending_stress(F, H, D, d, n) == pytest.approx(expected, rel=1e-12)


def test_more_columns_less_stress():
    a = ml.column_bending_stress(8.0, 0.02, 0.007, 0.0032, 3)
    b = ml.column_bending_stress(8.0, 0.02, 0.007, 0.0032, 4)
    assert b < a


def test_thicker_wall_less_stress():
    assert ml.column_bending_stress(8, 0.02, 0.009, 0.0032, 4) < ml.column_bending_stress(8, 0.02, 0.007, 0.0032, 4)


@pytest.mark.parametrize("args", [(-1, .02, .007, .0032, 4), (5, 0, .007, .0032, 4), (5, .02, 0, .0032, 4),
                                  (5, .02, .007, 0, 4), (5, .02, .003, .0032, 4), (5, .02, .007, .0032, 0)])
def test_stress_rejects_invalid(args):
    with pytest.raises(ValueError):
        ml.column_bending_stress(*args)


@pytest.mark.parametrize("m,a", [(0, 10), (-1, 10), (0.05, -1)])
def test_inertial_force_rejects_invalid(m, a):
    with pytest.raises(ValueError):
        ml.inertial_force(m, a)


def test_safety_factor_and_sensitivity():
    assert ml.safety_factor(20e6, 2e6) == pytest.approx(10.0)
    with pytest.raises(ValueError):
        ml.safety_factor(20e6, 0.0)
    # ±10 % en la resistència -> FS ±10 % (lineal)
    assert ml.safety_factor(22e6, 2e6) == pytest.approx(1.1 * ml.safety_factor(20e6, 2e6))


def test_bolt_pull_out_overturning_couple():
    # parell de bolcada M = F*hcg repartit en parella de columnes separades L: N = M/(2L)
    assert ml.column_axial_from_overturning(8.0, 0.035, 0.064) == pytest.approx(8.0 * 0.035 / (2 * 0.064))
    assert ml.column_axial_from_overturning(0.0, 0.035, 0.064) == 0.0
    with pytest.raises(ValueError):
        ml.column_axial_from_overturning(8.0, 0.035, 0.0)
