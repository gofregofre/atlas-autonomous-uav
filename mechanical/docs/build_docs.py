"""Genera l'informe final.   .venv/Scripts/python docs/build_docs.py
1. Copia les figures (Ansys, SolidWorks) a docs/figures/ i genera la gràfica FEM vs analític.
2. Munta docs/informe.md: inclou docs/informe_4_1.md i la taula del BOM generada de bom/bom_model.py.
3. Escriu docs/out/informe_complet.md i docs/out/informe.docx (pandoc via pypandoc_binary)."""
from __future__ import annotations

import re
import shutil
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

DOCS = ROOT / "docs"
FIG = DOCS / "figures"
OUT = DOCS / "out"
COPY_FIGS = [
    ROOT / "ansys" / "results" / "deformacio_total_h1.00.png",
    ROOT / "ansys" / "results" / "vonmises_h1.00.png",
    ROOT / "cad" / "solidworks" / "intent_assembly.jpeg",
]
INCLUDE = re.compile(r"<!-- INCLUDE: ([\w.\-]+) -->")
BOM_MARK = "<!-- BOM_TAULA -->"


def fmt(x: float, nd: int) -> str:
    """Número amb coma decimal (català)."""
    if nd < 0:
        raise ValueError("nd >= 0")
    return f"{x:.{nd}f}".replace(".", ",")


def bom_table() -> str:
    from bom import bom_model as bm

    rows = ["| Component | Acció | Qt bord / compra | Massa a bord [g] | Cost [€] | Base de la massa |",
            "|---|---|---|---|---|---|"]
    for it in bm.ITEMS:
        cost = "PENDENT" if it.unit_eur is None else fmt(it.qty_buy * it.unit_eur, 2)
        rows.append(f"| {it.name} | {it.action} | {it.qty_board} / {it.qty_buy} | {fmt(it.qty_board * it.mass_g, 1)} | "
                    f"{cost} | {it.mass_basis} |")
    cost, pend = bm.total_cost_eur()
    rows.append(f"| **TOTAL** | | | **{fmt(bm.total_mass_g(), 1)} g** | **{fmt(cost, 2)} €** (+{pend} PENDENT) | |")
    return "\n".join(rows)


def assemble() -> str:
    txt = (DOCS / "informe.md").read_text(encoding="utf-8")

    def inc(m: re.Match) -> str:
        return (DOCS / m.group(1)).read_text(encoding="utf-8").strip()

    txt = INCLUDE.sub(inc, txt)
    if BOM_MARK not in txt:
        raise ValueError("falta el marcador de la taula del BOM")
    return txt.replace(BOM_MARK, bom_table())


def build_figures() -> list[Path]:
    from docs import plot_fem

    FIG.mkdir(parents=True, exist_ok=True)
    out = []
    for src in COPY_FIGS:
        dst = FIG / src.name
        shutil.copy2(src, dst)
        out.append(dst)
    out.append(plot_fem.main())
    return out


def build() -> Path:
    import pypandoc

    build_figures()
    OUT.mkdir(parents=True, exist_ok=True)
    md = OUT / "informe_complet.md"
    md.write_text(assemble(), encoding="utf-8")
    docx = OUT / "informe.docx"
    pypandoc.convert_file(str(md), "docx", outputfile=str(docx),
                          extra_args=["--toc", "--toc-depth=2", f"--resource-path={DOCS}"])
    return docx


if __name__ == "__main__":
    print(build())
