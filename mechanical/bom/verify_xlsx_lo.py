"""Verifica les fórmules de bom/bom.xlsx recalculant-les amb LibreOffice (headless) i comparant-les amb bom_model.

    .venv/Scripts/python bom/verify_xlsx_lo.py

Cal `soffice` al PATH (Ubuntu). Surt amb codi 1 si algun total no quadra.
"""
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from bom import bom_model as bm  # noqa: E402


def recalc(xlsx: Path) -> dict:
    exe = shutil.which("soffice") or shutil.which("libreoffice")
    if not exe:
        raise SystemExit("No hi ha LibreOffice (soffice) en aquest ordinador")
    from openpyxl import load_workbook
    with tempfile.TemporaryDirectory() as td:
        subprocess.run([exe, "--headless", "--calc", "--convert-to", "xlsx:Calc MS Excel 2007 XML", "--outdir", td, str(xlsx)],
                       check=True, capture_output=True)
        wb = load_workbook(Path(td) / xlsx.name, data_only=True)
        bom, calc = wb["BOM"], wb["Càlcul"]
        return {"massa_g": bom["L22"].value, "cost_eur": bom["M23"].value, "pendents": bom["M24"].value,
                "tw": calc["B6"].value, "autonomia_min": calc["B11"].value}


def main() -> int:
    xlsx = Path(__file__).parent / "bom.xlsx"
    lo = recalc(xlsx)
    cost, pend = bm.total_cost_eur()
    p = bm.performance()
    ref = {"massa_g": p["mass_kg"] * 1000, "cost_eur": cost, "pendents": pend, "tw": p["tw"], "autonomia_min": p["flight_min"]}
    ok = True
    for k, v in ref.items():
        good = lo[k] is not None and abs(lo[k] - v) <= 1e-6 * max(1.0, abs(v))
        ok &= good
        print(f"{k:14s} LibreOffice={lo[k]!s:22s} model={v!s:22s} {'OK' if good else 'NO QUADRA'}")
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
