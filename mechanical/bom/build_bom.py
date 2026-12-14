"""Genera bom/bom.xlsx.   .venv/Scripts/python bom/build_bom.py"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from bom import bom_model as bm  # noqa: E402

if __name__ == "__main__":
    out = Path(__file__).parent / "bom.xlsx"
    bm.write_workbook(out)
    cost, pend = bm.total_cost_eur()
    p = bm.performance()
    print(out)
    print(f"massa={bm.total_mass_g():.1f} g  cost={cost:.2f} EUR (+{pend} PENDENT)  T/W={p['tw']:.2f}  "
          f"hover={p['hover_us']:.0f} us  I={p['hover_I_total_A']:.1f} A  autonomia={p['flight_min']:.1f} min")
