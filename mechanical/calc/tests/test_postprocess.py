"""Tests (abans del codi) del postprocés dels resultats d'Ansys."""
import pytest

from calc import postprocess as pp


def test_pct_error():
    assert pp.pct_error(fem=110.0, ref=100.0) == pytest.approx(10.0)
    assert pp.pct_error(fem=90.0, ref=100.0) == pytest.approx(-10.0)
    with pytest.raises(ValueError):
        pp.pct_error(fem=1.0, ref=0.0)


def test_parse_path_file_tab_separated(tmp_path):
    f = tmp_path / "sigmaY_path_h1.00.txt"
    f.write_text("Length [mm]\tNormal Stress (MPa)\n0.\t5.5\n10.\t6.0\n20.\t5.0\n", encoding="utf-8")
    s, v = pp.parse_path_file(f)
    assert s == [0.0, 10.0, 20.0] and v == [5.5, 6.0, 5.0]


def test_parse_path_file_with_xyz_columns_and_units_in_Pa(tmp_path):
    f = tmp_path / "p.txt"
    f.write_text("Length [m]\tX [m]\tY [m]\tZ [m]\tNormal Stress (Pa)\n0.\t0\t-0.062\t0\t5.5e6\n"
                 "0.01\t0\t-0.052\t0\t6.0e6\n", encoding="utf-8")
    s, v = pp.parse_path_file(f)
    assert s == pytest.approx([0.0, 10.0]) and v == pytest.approx([5.5, 6.0])  # -> mm i MPa


def test_interp_at():
    assert pp.interp_at([0, 10, 20], [0, 10, 40], 15) == pytest.approx(25)
    with pytest.raises(ValueError):
        pp.interp_at([0, 10], [0, 1], 11)


def test_parse_path_file_decimal_comma_locale_real_ansys(tmp_path):
    """Format real exportat a la uni (locale ES): tab + coma decimal + coma final, S en m."""
    f = tmp_path / "p.txt"
    f.write_text(
        "S (m)\tX Coordinate (m)\tY Coordinate (m)\tZ Coordinate (m)\tNormal Stress (Pa)\n"
        "0,\t0,\t-6,2e-002\t0,\t6,8167e+006\n"
        "9,8246e-004\t0,\t-6,1018e-002\t0,\t6,6127e+006\n", encoding="utf-8")
    s, v = pp.parse_path_file(f)
    assert s == pytest.approx([0.0, 0.98246], rel=1e-9)   # mm
    assert v == pytest.approx([6.8167, 6.6127], rel=1e-9)  # MPa
