"""Postprocés dels resultats d'Ansys (ansys/results/) i comparació amb l'analític.
    .venv/Scripts/python calc/postprocess.py  -> ansys/results/comparacio.md
"""
from __future__ import annotations

import csv
import json
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
RES = ROOT / "ansys" / "results"
PATH_Y0_MM = -62.0      # inici del path (veure 2_mechanical_brac.py)
ROOT_Y_MM = -62.5       # cara encastada


def pct_error(fem: float, ref: float) -> float:
    if ref == 0:
        raise ValueError("referència zero")
    return (fem - ref) / ref * 100.0


def _scale(header: str, kind: str) -> float:
    u = re.search(r"[\[(]\s*([A-Za-z]+)\s*[\])]", header)
    u = u.group(1) if u else ""
    if kind == "len":
        return {"m": 1e3, "mm": 1.0}.get(u, 1.0)
    return {"Pa": 1e-6, "MPa": 1.0, "kPa": 1e-3, "GPa": 1e3}.get(u, 1.0)


def _split(line: str) -> list[str]:
    """Amb tabuladors -> columnes per tab (coma = decimal, locale ES d'Ansys); sinó , o ;."""
    sep = r"\t" if "\t" in line else r",|;"
    return [x.strip() for x in re.split(sep, line) if x.strip()]


def parse_path_file(p: Path) -> tuple[list[float], list[float]]:
    """Fitxer exportat per Mechanical (ExportToTextFile): 1a col = Length, última = valor."""
    lines = [l for l in Path(p).read_text(encoding="utf-8", errors="replace").splitlines() if l.strip()]
    hdr = _split(lines[0])
    ks, kv = _scale(hdr[0], "len"), _scale(hdr[-1], "stress")
    s, v = [], []
    for l in lines[1:]:
        parts = _split(l)
        try:
            s.append(float(parts[0].replace(",", ".")) * ks)
            v.append(float(parts[-1].replace(",", ".")) * kv)
        except (ValueError, IndexError):
            continue
    return s, v


def interp_at(xs, ys, x):
    if not (xs[0] <= x <= xs[-1]):
        raise ValueError("fora de rang")
    for (x0, y0), (x1, y1) in zip(zip(xs, ys), zip(xs[1:], ys[1:])):
        if x0 <= x <= x1:
            return y0 if x1 == x0 else y0 + (x - x0) * (y1 - y0) / (x1 - x0)
    return ys[-1]


def main() -> str:
    sys.path.insert(0, str(ROOT))
    from calc import beam
    an = json.loads((ROOT / "calc" / "results" / "analytic.json").read_text(encoding="utf-8"))
    F = an["empenta"]["F_disseny_N"]
    arm = beam.ArmGeometry.from_step_measurements()
    conv = list(csv.DictReader((RES / "convergencia.csv").open(encoding="utf-8")))
    out = ["| h [mm] | nodes | VM màx [MPa] | def. total màx [mm] | Fz reacció [N] | M reacció [N·mm] |",
           "|---|---|---|---|---|---|"]
    for r in conv:
        out.append("| {h_mm} | {nodes} | {vm:.3f} | {d:.5f} | {fz} | {m} |".format(
            vm=float(r["vm_max_MPa"]), d=float(r["def_total_max_mm"]),
            fz=r["Fz_reaccio_N"], m=r["M_reaccio_Nmm"], **r))
    fin = conv[-1]
    d_an = an["resultats"]["Fdisseny"]["delta_punta_braç_mm"]
    rows = [("Deformació màx. (punta del braç)", float(fin["def_total_max_mm"]), d_an, "mm")]
    for x_mm in (10.0, 20.0, 40.0):
        I, c = beam.section_rect(arm.width(x_mm / 1e3), arm.h)
        ref = beam.bending_stress(F, arm.L - x_mm / 1e3, I, c) / 1e6
        pf = RES / ("sigmaY_path_h%.2f.txt" % float(fin["h_mm"]))
        if pf.exists():
            s, v = parse_path_file(pf)
            s_root = [si + (PATH_Y0_MM - ROOT_Y_MM) for si in s]
            rows.append((f"σ_y cara inferior a x={x_mm:.0f} mm de l'encastament", interp_at(s_root, v, x_mm), ref,
                         "MPa"))
    out += ["", "| Magnitud | FEM (malla més fina) | Analític | Error % |", "|---|---|---|---|"]
    for name, fem, ref, u in rows:
        out.append(f"| {name} [{u}] | {fem:.4g} | {ref:.4g} | {pct_error(fem, ref):+.1f} % |")
    txt = "\n".join(out) + "\n"
    (RES / "comparacio.md").write_text(txt, encoding="utf-8")
    return txt


if __name__ == "__main__":
    print(main())
