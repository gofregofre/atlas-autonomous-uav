"""Tests (escrits ABANS del codi) de càrrega de disseny i pressupost de massa / T/W."""
import pytest

from calc import loads


def test_kgf_to_newton():
    assert loads.kgf_to_N(1.0) == pytest.approx(9.80665)
    assert loads.kgf_to_N(0.0) == 0.0


def test_load_tyto_csv_has_monotonic_thrust_and_source():
    data = loads.load_thrust_csv()
    assert data["source_url"].startswith("https://database.tytorobotics.com/tests/4x94")
    th = data["thrust_kgf"]
    assert all(b >= a for a, b in zip(th[1:], th[2:]))  # creixent (ignorant el soroll del zero)
    assert max(th) == pytest.approx(0.15546, rel=1e-3)


def test_linear_extrapolation_exact_on_a_line():
    xs, ys = [1, 2, 3, 4], [2, 4, 6, 8]
    assert loads.extrapolate_linear(xs, ys, x_target=10, n_last=3) == pytest.approx(20)


def test_extrapolation_rejects_target_inside_range():
    with pytest.raises(ValueError):
        loads.extrapolate_linear([1, 2, 3], [1, 2, 3], x_target=2.5, n_last=3)


def test_full_throttle_thrust_above_measured_max():
    data = loads.load_thrust_csv()
    f100 = loads.full_throttle_thrust_N(data)
    assert f100 > loads.kgf_to_N(max(data["thrust_kgf"]))
    assert f100 < 1.5 * loads.kgf_to_N(max(data["thrust_kgf"]))  # extrapolació "suau", no absurda


@pytest.mark.parametrize("F,fs", [(-1, 2), (1, 0.9), (1, 0)])
def test_design_load_rejects_bad(F, fs):
    with pytest.raises(ValueError):
        loads.design_load(F, fs)


def test_design_load_linear():
    assert loads.design_load(2.0, 1.5) == pytest.approx(3.0)


def test_thrust_to_weight():
    assert loads.thrust_to_weight(total_thrust_N=4 * 1.77, mass_kg=0.36) == pytest.approx(
        4 * 1.77 / (0.36 * 9.80665))
    with pytest.raises(ValueError):
        loads.thrust_to_weight(total_thrust_N=7.0, mass_kg=0.0)


def test_hover_throttle_interpolation_monotonic():
    data = loads.load_thrust_csv()
    lo = loads.hover_throttle_us(data, per_motor_N=0.3)
    hi = loads.hover_throttle_us(data, per_motor_N=0.9)
    assert 1000 < lo < hi < 1900
    with pytest.raises(ValueError):
        loads.hover_throttle_us(data, per_motor_N=5.0)  # fora del rang mesurat: no extrapolar
