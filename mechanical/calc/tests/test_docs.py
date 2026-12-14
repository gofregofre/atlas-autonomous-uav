"""Tests de l'informe (docs/build_docs.py). Regla d'auditoria 2: cap número clau a l'informe que no surti d'un script.
Comproven que els números del text coincideixen amb calc/results/*.json, ansys/results/ i bom/bom_model.py."""
import csv
import json
import re
from pathlib import Path

import pytest

from bom import bom_model as bm
from cad import params as P
from docs import build_docs as bd

ROOT = Path(__file__).resolve().parents[2]


@pytest.fixture(scope="module")
def txt():
    return bd.assemble()


def c(x: float, nd: int) -> str:
    """Format català (coma decimal), com a l'informe."""
    return f"{x:.{nd}f}".replace(".", ",")


def test_fmt_uses_decimal_comma_and_rejects_bad_digits():
    assert bd.fmt(1.7813, 2) == "1,78"
    assert bd.fmt(201.749, 2) == "201,75"
    with pytest.raises(ValueError):
        bd.fmt(1.0, -1)


def test_sections_present_in_statement_order(txt):
    heads = [l for l in txt.splitlines() if l.startswith("# ")]
    keys = ["# F1", "# F2", "# 4.1", "# 4.2", "# 4.3"]
    idx = [next(i for i, h in enumerate(heads) if h.startswith(k)) for k in keys]
    assert idx == sorted(idx)


def test_markers_replaced_and_4_1_included(txt):
    assert "<!-- INCLUDE" not in txt and "<!-- BOM_TAULA" not in txt
    assert "Conjunt «capa d'autonomia»" in txt
    assert txt.count("# 4.1 ") == 1


def test_bom_table_lists_every_item_and_totals(txt):
    for it in bm.ITEMS:
        assert it.name in txt
    cost, pend = bm.total_cost_eur()
    assert c(cost, 2) + " €" in txt
    assert c(bm.total_mass_g(), 1) + " g" in txt
    assert pend == 2


def test_performance_numbers_match_model(txt):
    p = bm.performance()
    assert f"T/W = **{c(p['tw'], 2)}**" in txt
    assert f"**≈ {c(p['flight_min'], 1)} min**" in txt
    assert c(p["hover_I_total_A"], 1) + " A" in txt
    assert f"≈ {p['hover_us']:.0f} µs" in txt
    assert c(bm.performance(0.9)["tw"], 2) in txt and c(bm.performance(1.1)["tw"], 2) in txt


def test_arm_numbers_match_analytic_json(txt):
    an = json.loads((ROOT / "calc" / "results" / "analytic.json").read_text(encoding="utf-8"))
    fd = an["resultats"]["Fdisseny"]
    assert c(an["empenta"]["F_disseny_N"], 3) + " N" in txt
    assert c(an["empenta"]["F_100_extrapolada_N"], 3) + " N" in txt
    assert c(fd["sigma_max_perfil_MPa"], 2) + " MPa" in txt
    assert c(fd["delta_punta_braç_mm"], 3) + " mm" in txt
    assert c(an["resultats"]["x_pic_mm"], 1) + " mm" in txt
    assert f"≈ **{fd['FS_real_vs_sigma_c']:.0f}**" in txt
    assert f"≈ {an['dinamica']['f1_Hz']:.0f} Hz" in txt


def test_fem_numbers_match_ansys_results(txt):
    conv = list(csv.DictReader((ROOT / "ansys" / "results" / "convergencia.csv").open(encoding="utf-8")))
    fin = conv[-1]
    assert c(float(fin["def_total_max_mm"]), 4) + " mm" in txt
    assert c(float(fin["vm_max_MPa"]), 2) + " MPa" in txt
    for r in conv:
        assert c(float(r["def_total_max_mm"]), 5) in txt
    comp = (ROOT / "ansys" / "results" / "comparacio.md").read_text(encoding="utf-8")
    for pct in re.findall(r"\| ([+-]\d+\.\d) % \|", comp):
        v = pct.replace(".", ",") + " %"
        assert v in txt or v.replace("-", "−") in txt   # signe menys ASCII o tipogràfic


def test_mount_numbers_match_mount_json(txt):
    m = json.loads((ROOT / "calc" / "results" / "mount.json").read_text(encoding="utf-8"))
    assert "FS = " + c(m["FS_vs_PETG_Z"], 1) in txt
    assert c(m["sigma_bending_MPa"], 2) + " MPa" in txt


def test_every_image_reference_exists_after_figures(txt):
    bd.build_figures()
    refs = re.findall(r"!\[[^\]]*\]\(([^)]+)\)", txt)
    assert len(refs) >= 5
    for r in refs:
        assert (ROOT / "docs" / r).is_file(), r


def test_no_placeholder_or_todo_left(txt):
    for bad in ("TODO", "XXX", "TBD", "nan", "TESTS_N"):
        assert re.search(rf"\b{bad}\b", txt) is None, bad


def test_real_arm_numbers_match_analytic_json(txt):
    ra = json.loads((ROOT / "calc" / "results" / "analytic.json").read_text(encoding="utf-8"))["braç_real"]
    assert c(ra["sigma_MPa"], 2) + " MPa" in txt
    assert c(ra["delta_extrem_mm"], 3) + " mm" in txt
    assert f"≈ **{ra['FS_vs_sigma_c']:.0f}**" in txt
    assert f"≈ {ra['f1_Hz']:.0f} Hz" in txt
    assert "L = " + c(ra["L_mm"], 1) + " mm" in txt
    assert c(ra["s_encastament_mm"], 1) + " mm" in txt and c(ra["s_extrem_mm"], 1) + " mm" in txt
    sh = ra["sensibilitat_h"]
    assert " / ".join(c(sh[k]["sigma_MPa"], 2) for k in ("minus", "nominal", "plus")) in txt
    assert " / ".join(c(sh[k]["delta_mm"], 3) for k in ("minus", "nominal", "plus")) in txt
    assert c(ra["massa_frame_g"], 1) + " g" in txt
    assert c(ra["h_mm"], 1) + " mm" in txt


def test_mount_set_masses_match_cad_json(txt):
    ms = json.loads((ROOT / "cad" / "mount_set.json").read_text(encoding="utf-8"))
    assert "Total **" + c(ms["total_mass_g"], 1) + " g**" in txt
    assert c(ms["deck"]["mass_g"], 1) + " g" in txt
    assert f"M3×{P.clamp_bolt_len():g}" in txt


def test_test_count_in_report_matches_collected_tests(txt):
    import subprocess, sys
    out = subprocess.run([sys.executable, "-m", "pytest", "calc", "--collect-only", "-q"], cwd=ROOT,
                         capture_output=True, text=True).stdout
    n = int(re.search(r"(\d+) tests? collected", out).group(1))
    assert f"**{n} tests**" in txt
