"""Planta de comprovació visual de l'acoblament (dades: cad/params.py) -> docs/figures/layout_planta.png"""
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, FancyBboxPatch, Polygon, Rectangle

from cad import params as P


def main():
    fig, ax = plt.subplots(figsize=(8, 8))
    M = P.MOTOR_XY
    for sx in (-1, 1):
        for sy in (-1, 1):
            ax.add_patch(Circle((sx * M, sy * M), P.PROP_R, fc="none", ec="tab:blue", ls="--", lw=1))
            ax.plot([0, sx * M], [0, sy * M], color="0.6", lw=P.ARM_W * 1.6, solid_capstyle="butt", zorder=0)
            ax.plot(sx * M, sy * M, "k.", ms=4)
    for cy in (P.GAP_CY, -P.GAP_CY):
        ax.add_patch(Circle((0, cy), P.GAP_R, fc="white", ec="0.5", lw=0.8, zorder=1))
    ax.add_patch(Rectangle((-P.SQ_HOLE / 2, -P.SQ_HOLE / 2), P.SQ_HOLE, P.SQ_HOLE, fc="white", ec="k", zorder=2))
    ax.add_patch(FancyBboxPatch((-P.DECK_X + P.DECK_R, -P.DECK_Y + P.DECK_R), 2 * (P.DECK_X - P.DECK_R),
                                2 * (P.DECK_Y - P.DECK_R), boxstyle=f"round,pad={P.DECK_R}", fc="tab:orange",
                                alpha=0.25, ec="tab:orange", zorder=3))
    ax.add_patch(Rectangle((-P.UNDER_X, -P.UNDER_Y), 2 * P.UNDER_X, 2 * P.UNDER_Y, fc="none", ec="tab:green", ls=":", zorder=3))
    ax.add_patch(Rectangle((-P.PIX_X / 2, -P.PIX_Y / 2), P.PIX_X, P.PIX_Y, fc="none", ec="tab:red", zorder=4))
    ax.add_patch(Rectangle((-P.LD_FOOT_W / 2, -P.LD_FOOT_L / 2), P.LD_FOOT_W, P.LD_FOOT_L, fc="none", ec="tab:purple", ls="-.", zorder=4))
    for (x, y) in P.CLAMP_BOLTS:
        ax.add_patch(Circle((x, y), 1.6, fc="k", zorder=5))
    for (x, y) in P.MAST_COLS:
        ax.add_patch(Circle((x, y), P.COL_D / 2, fc="none", ec="tab:purple", zorder=5))
    ax.set_xlim(-135, 135); ax.set_ylim(-135, 135); ax.set_aspect("equal"); ax.grid(alpha=0.2)
    ax.set_title("Planta (mm): coberta (taronja), placa inf. (verd), Pixhawk 4 (vermell), LD19 (lila), hèlixs (blau)\n"
                 "Frame segons mides_dron.jpg (HIPÒTESI)", fontsize=9)
    out = Path(__file__).parents[1] / "docs" / "figures" / "layout_planta.png"
    fig.savefig(out, dpi=130, bbox_inches="tight")
    return out


if __name__ == "__main__":
    print(main())
