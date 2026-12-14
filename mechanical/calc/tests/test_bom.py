"""Tests del BOM (TDD, fase vermella primer). Dades i fonts: LEDGER.md."""
import json
import math
from pathlib import Path

import pytest
from openpyxl import load_workbook

from calc import loads
from bom import bom_model as bm

ROOT = Path(__file__).resolve().parents[2]


# ---------- loads: corrent de hover i autonomia ----------
def test_hover_current_interpolates_between_measured_points():
    d = loads.load_thrust_csv()
    th = [loads.kgf_to_N(t) for t in d["thrust_kgf"]]
    i = 10
    mid = 0.5 * (th[i] + th[i + 1])
    expected = 0.5 * (d["current_A"][i] + d["current_A"][i + 1])
    assert loads.hover_current_A(d, mid) == pytest.approx(expected, rel=1e-9)


def test_hover_current_exact_at_measured_point_and_rejects_extrapolation():
    d = loads.load_thrust_csv()
    th = loads.kgf_to_N(d["thrust_kgf"][8])
    assert loads.hover_current_A(d, th) == pytest.approx(d["current_A"][8], rel=1e-9)
    with pytest.raises(ValueError):
        loads.hover_current_A(d, 100.0)
    with pytest.raises(ValueError):
        loads.hover_current_A(d, 0.0)


def test_current_monotonic_in_thrust():
    d = loads.load_thrust_csv()
    a = loads.hover_current_A(d, 0.5)
    b = loads.hover_current_A(d, 1.0)
    assert 0 < a < b


def test_flight_time_book_case_and_scaling():
    # 650 mAh, 80 % utilitzable, 10 A -> 0.65*0.8/10 h = 3.12 min
    assert loads.flight_time_min(650, 0.8, 10.0) == pytest.approx(3.12, rel=1e-9)
    # doble corrent -> meitat de temps (linealitat inversa)
    assert loads.flight_time_min(650, 0.8, 20.0) == pytest.approx(1.56, rel=1e-9)


@pytest.mark.parametrize("cap,frac,i", [(0, .8, 1), (-1, .8, 1), (650, 0, 1), (650, 1.1, 1), (650, .8, 0), (650, .8, -2)])
def test_flight_time_rejects_invalid(cap, frac, i):
    with pytest.raises(ValueError):
        loads.flight_time_min(cap, frac, i)


# ---------- model del BOM ----------
def test_usd_to_eur_uses_ecb_rate():
    assert bm.usd_to_eur(103.99) == pytest.approx(103.99 / 1.0880, rel=1e-12)
    with pytest.raises(ValueError):
        bm.usd_to_eur(-1)


def test_items_are_valid():
    for it in bm.ITEMS:
        assert it.qty_board >= 0 and it.qty_buy >= 0
        assert it.mass_g >= 0
        assert it.mass_basis in ("FONT", "HIPÒTESI", "CALCULAT")
        assert it.action in ("REUTILITZA", "NOU", "RETIRA")


def test_item_rejects_negative():
    with pytest.raises(ValueError):
        bm.Item("x", "NOU", -1, 0, 1.0, "HIPÒTESI", 1.0, "n")
    with pytest.raises(ValueError):
        bm.Item("x", "NOU", 1, 0, -1.0, "HIPÒTESI", 1.0, "n")


def test_total_mass_is_sum_of_onboard_and_matches_handover_estimate():
    tot = bm.total_mass_g()
    assert tot == pytest.approx(sum(i.qty_board * i.mass_g for i in bm.ITEMS), rel=1e-12)
    assert 330 < tot < 370  # sessió 5b: frame d'una peça 3.3 mm (25.9 g) substitueix 4 braços brac.STEP + placa (87.8 g) (CANVI al LEDGER)


def test_removed_camera_and_spare_do_not_weigh():
    cam = next(i for i in bm.ITEMS if "FX nano" in i.name)
    assert cam.qty_board == 0
    spare = next(i for i in bm.ITEMS if "recanvi" in i.name.lower() and "Motor" in i.name)
    assert spare.qty_board == 0 and spare.qty_buy == 1


def test_printed_parts_mass_from_cad_json_times_petg_density():
    info = json.loads((ROOT / "cad" / "mount_set.json").read_text(encoding="utf-8"))
    for key, label in (("deck", "Coberta"), ("underplate", "Placa inferior"), ("mast", "Mast LiDAR")):
        it = next(i for i in bm.ITEMS if i.name.startswith(label))
        assert it.mass_g == pytest.approx(info[key]["volume_mm3"] * 1e-3 * bm.PETG_G_CM3, rel=1e-9)  # mm3->cm3
        assert it.mass_basis == "CALCULAT" and it.qty_board == 1 and it.qty_buy == 1


def test_printed_parts_cost_is_mass_times_filament_price():
    for label in ("Coberta", "Placa inferior", "Mast LiDAR"):
        it = next(i for i in bm.ITEMS if i.name.startswith(label))
        assert it.unit_eur == pytest.approx(it.mass_g / 1000.0 * bm.PETG_EUR_PER_KG, rel=1e-12)
    assert bm.PETG_EUR_PER_KG == pytest.approx(28.04)   # Prusament PETG 1 kg, amb IVA, 2026-12-10


def test_printed_set_cost_is_small_vs_lidar():
    tot = sum(i.unit_eur * i.qty_buy for i in bm.ITEMS if i.name.startswith(("Coberta", "Placa inferior", "Mast LiDAR")))
    assert 0 < tot < 3.0


def test_frame_mass_is_calculated_from_measured_plate():
    from calc import frame as fr
    it = next(i for i in bm.ITEMS if i.name.startswith("Frame CF"))
    assert it.qty_board == 1 and it.mass_basis == "CALCULAT"
    assert it.mass_g == pytest.approx(fr.frame_mass_g(), rel=1e-9)
    assert not any(i.name.startswith(("Braç", "Placa central")) for i in bm.ITEMS)   # no es compta dues vegades


def test_motor_c_ok_so_four_reused_motors_and_no_replacement():
    reused = next(i for i in bm.ITEMS if i.name.startswith("Motor Flywoo") and i.action == "REUTILITZA")
    assert reused.qty_board == 4
    assert not any("substitueix" in i.name for i in bm.ITEMS)
    assert sum(i.qty_board for i in bm.ITEMS if "Motor" in i.name) == 4


def test_cost_only_counts_purchases_and_tracks_pending():
    cost, n_pend = bm.total_cost_eur()
    known = sum(i.qty_buy * i.unit_eur for i in bm.ITEMS if i.unit_eur is not None)
    assert cost == pytest.approx(known, rel=1e-12)
    assert n_pend == sum(1 for i in bm.ITEMS if i.qty_buy > 0 and i.unit_eur is None)
    assert cost > 100  # LiDAR ~95.6 EUR + bateria + Pi + motors


def test_reused_items_cost_zero():
    for i in bm.ITEMS:
        if i.action in ("REUTILITZA", "RETIRA"):
            assert i.qty_buy == 0


def test_performance_sensitivity_plus_minus_10pct_mass():
    base = bm.performance(1.0)
    heavy = bm.performance(1.10)
    light = bm.performance(0.90)
    assert light["tw"] > base["tw"] > heavy["tw"]
    assert base["tw"] == pytest.approx(heavy["tw"] * 1.10, rel=1e-9)  # T/W ∝ 1/m


def test_performance_values_physically_sane():
    p = bm.performance()
    assert 1.5 < p["tw"] < 3.0
    assert p["hover_N_per_motor"] == pytest.approx(p["mass_kg"] * loads.G0 / 4, rel=1e-12)
    assert 1000 < p["hover_us"] < 2000
    assert p["hover_I_total_A"] > 0 and 0 < p["flight_min"] < 15


# ---------- Excel ----------
@pytest.fixture(scope="module")
def xlsx(tmp_path_factory):
    p = tmp_path_factory.mktemp("bom") / "bom.xlsx"
    bm.write_workbook(p)
    return load_workbook(p)  # fórmules sense avaluar


def test_workbook_totals_are_excel_formulas(xlsx):
    ws = xlsx["BOM"]
    vals = [c.value for row in ws.iter_rows() for c in row if isinstance(c.value, str) and c.value.startswith("=")]
    assert any("SUMPRODUCT" in v or "SUM(" in v for v in vals)
    calc = xlsx["Càlcul"]
    f = [c.value for row in calc.iter_rows() for c in row if isinstance(c.value, str) and c.value.startswith("=")]
    assert len(f) >= 4  # T/W, hover, temps de vol... són fórmules


def test_workbook_rows_match_items(xlsx):
    ws = xlsx["BOM"]
    names = [r[0].value for r in ws.iter_rows(min_row=2) if r[0].value and not str(r[0].value).startswith("TOTAL")]
    assert names[:len(bm.ITEMS)] == [i.name for i in bm.ITEMS]


def test_workbook_has_sources_and_hypothesis_flags(xlsx):
    ws = xlsx["BOM"]
    txt = " ".join(str(c.value) for row in ws.iter_rows() for c in row if c.value is not None)
    assert "HIPÒTESI" in txt and "https://" in txt and "PENDENT" in txt


# --- Sessió 5 (2026-12-10): preus PENDENT resolts amb font -------------------------------------------
def _item(prefix):
    return next(i for i in bm.ITEMS if i.name.startswith(prefix))


def test_microsd_price_has_source_bechtle():
    it = _item("microSD")
    assert it.unit_eur == pytest.approx(16.79)          # preu brut amb IVA (Bechtle AT, 4550885)
    assert "bechtle.com" in it.url and it.avail


def test_pm06_price_is_indicative_usd_converted_with_ecb():
    it = _item("Mòdul potència")
    assert it.unit_eur == pytest.approx(20.99 / 1.0880)  # USD → EUR amb F-BCE
    assert "INDICATIU" in it.note                        # pàgina oficial no llegida (HTTP 429)


def test_only_bec_and_hardware_remain_pending():
    pend = [i.name for i in bm.ITEMS if i.qty_buy > 0 and i.unit_eur is None]
    assert len(pend) == 2
    assert any(n.startswith("BEC") for n in pend) and any(n.startswith("Ferreteria") for n in pend)
