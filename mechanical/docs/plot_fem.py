"""Figura 4.2: σ_y al llarg del braç, FEM (Ansys, path a la cara inferior) vs analític (Euler-Bernoulli, b(x) variable).
   .venv/Scripts/python -m docs.plot_fem   ->  docs/figures/fem_vs_analitic.png
Dades: ansys/results/sigmaY_path_h1.00.txt i calc/beam.py (mateixa conversió de coordenades que calc/postprocess.py)."""
from __future__ import annotations

import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

import matplotlib  # noqa: E402

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

from calc import beam, postprocess  # noqa: E402

OUT = ROOT / "docs" / "figures" / "fem_vs_analitic.png"
BLUE, ORANGE, INK, INK2 = "#257de0", "#f47230", "#191919", "#666666"   # paleta validada (dataviz, mode clar)


def data():
    an = json.loads((ROOT / "calc" / "results" / "analytic.json").read_text(encoding="utf-8"))
    F = an["empenta"]["F_disseny_N"]
    arm = beam.ArmGeometry.from_step_measurements()
    xs, sig = beam.stress_profile(F, arm, n=2001)
    x_an = [x * 1e3 for x in xs]
    s_an = [s / 1e6 for s in sig]
    s, v = postprocess.parse_path_file(ROOT / "ansys" / "results" / "sigmaY_path_h1.00.txt")
    x_fem = [si + (postprocess.PATH_Y0_MM - postprocess.ROOT_Y_MM) for si in s]
    return x_an, s_an, x_fem, v


def main() -> Path:
    x_an, s_an, x_fem, s_fem = data()
    fig, ax = plt.subplots(figsize=(6.4, 3.6), dpi=200)
    ax.plot(x_an, s_an, color=BLUE, lw=2, label="Analític (Euler-Bernoulli, b(x))")
    ax.plot(x_fem, s_fem, color=ORANGE, lw=0, marker="o", ms=3, label="FEM Ansys, malla h = 1,0 mm")
    for side in ("top", "right"):
        ax.spines[side].set_visible(False)
    for side in ("left", "bottom"):
        ax.spines[side].set_color(INK2)
    ax.tick_params(colors=INK2, labelsize=8)
    ax.grid(axis="y", color="#e5e5e5", lw=0.6)
    ax.set_xlabel("x des de l'encastament [mm]", color=INK, fontsize=9)
    ax.set_ylabel("σ_y cara inferior [MPa]", color=INK, fontsize=9)
    ax.set_xlim(0, 125)
    ax.set_ylim(0, None)
    ax.set_title("Tensió de flexió al llarg del braç, F = 3,567 N", color=INK, fontsize=10, loc="left")
    ax.legend(frameon=False, fontsize=8, loc="upper right")
    fig.text(0.01, 0.01, "Path FEM fins a x = 112,5 mm; a prop de l'encastament (x < 1 mm) hi ha la singularitat numèrica.",
             color=INK2, fontsize=6.5)
    fig.tight_layout(rect=(0, 0.03, 1, 1))
    OUT.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(OUT)
    plt.close(fig)
    return OUT


if __name__ == "__main__":
    print(main())
