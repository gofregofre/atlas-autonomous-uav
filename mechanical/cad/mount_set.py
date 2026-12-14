"""Tasca 4.1 — Conjunt "capa d'autonomia" del Lil-Hopper (PETG, FDM).

    .venv/Scripts/python -m cad.mount_set    -> cad/out/{deck,underplate,mast}.{step,stl} + cad/mount_set.json

Peces (origen al centre del quadrat del frame, z=0 a la cara superior del frame):
  deck       coberta que va SOBRE el frame: espiga quadrada al forat central, llit per a la Pixhawk 4
             (sobre espuma), 4 cargols M3 de subjecció (cap avall) i 4 punts per al mast.
  underplate placa SOTA el frame: nous M3 dels 4 cargols de subjecció, finestra de cables,
             ranures de brida per a la Pi Zero 2 W. Frame (CF) queda entre les dues: NO es foradal'CF.
  mast       placa superior amb forats del LD19 + 4 columnes buides (cargol M3 per dins).
"""
from __future__ import annotations

import json
from pathlib import Path

import cadquery as cq

from cad import params as P

OUT = Path(__file__).parent / "out"


def _hex_nut(wp: cq.Workplane, pts, depth: float) -> cq.Workplane:
    return wp.pushPoints(pts).polygon(6, P.M3_NUT_AF / 0.8660254).cutBlind(-depth)


def build_deck() -> cq.Workplane:
    t = P.T_DECK
    d = (cq.Workplane("XY").workplane(offset=0).rect(2 * P.DECK_X, 2 * P.DECK_Y)
         .extrude(t).edges("|Z").fillet(P.DECK_R))        # z de 0 a t  (la cara inferior queda sobre el frame)
    # nota: z=0 de la peça = cara inferior de la coberta; en l'acoblament es col·loca a z = 0 (damunt del frame)
    # bosses d'enduriment sota les columnes del mast
    d = d.union(cq.Workplane("XY").pushPoints(P.MAST_COLS).circle(P.BOSS_D / 2).extrude(t + P.BOSS_H))
    # espiga quadrada (cap avall, dins del forat del frame) + finestra de cables
    spigot = cq.Workplane("XY").rect(P.SPIGOT, P.SPIGOT).extrude(-P.SPIGOT_H)
    d = d.union(spigot)
    d = d.cut(cq.Workplane("XY").workplane(offset=-P.SPIGOT_H).rect(P.CABLE_WIN, P.CABLE_WIN).extrude(P.SPIGOT_H + t))
    # forats avellanats per als 4 cargols de subjecció (cap des de dalt)
    d = d.cut(cq.Workplane("XY").pushPoints(P.CLAMP_BOLTS).circle(P.M3_CLEAR / 2).extrude(t))
    for (bx, by) in P.CLAMP_BOLTS:
        cone = cq.Solid.makeCone(P.M3_CLEAR / 2, P.M3_CS_D / 2, 1.7,
                                 pnt=cq.Vector(bx, by, t - 1.7), dir=cq.Vector(0, 0, 1))
        d = d.cut(cq.Workplane("XY").add(cone))
    # finestres d'alleugeriment (el llit de la Pixhawk manté vores laterals de suport)
    d = d.cut(cq.Workplane("XY").pushPoints([(0, 25.0), (0, -25.0)]).rect(32.0, 14.0).extrude(t))
    # nous del mast sota la coberta i pas del cargol
    top = t + P.BOSS_H
    d = d.cut(cq.Workplane("XY").pushPoints(P.MAST_COLS).circle(P.M3_CLEAR / 2).extrude(top))
    d = d.cut(cq.Workplane("XY").pushPoints(P.MAST_COLS).polygon(6, P.M3_NUT_AF / 0.8660254).extrude(P.M3_NUT_H))
    return d


def build_underplate() -> cq.Workplane:
    t = P.T_UNDER
    # z de -t a 0: cara superior toca la cara inferior del frame; espiga de la coberta arriba fins a z=0
    u = (cq.Workplane("XY").workplane(offset=-t).rect(2 * P.UNDER_X, 2 * P.UNDER_Y).extrude(t)
         .edges("|Z").fillet(6.0))
    u = u.cut(cq.Workplane("XY").workplane(offset=-t).rect(P.CABLE_WIN, P.CABLE_WIN).extrude(t))
    u = u.cut(cq.Workplane("XY").workplane(offset=-t).pushPoints([(0, 21.0), (0, -21.0)]).rect(26.0, 18.0).extrude(t))
    # nous M3 dels cargols de subjecció (pocket des de baix)
    u = u.cut(cq.Workplane("XY").workplane(offset=-t).pushPoints(P.CLAMP_BOLTS)
              .polygon(6, P.M3_NUT_AF / 0.8660254).extrude(P.M3_NUT_H))
    u = u.cut(cq.Workplane("XY").workplane(offset=-t).pushPoints(P.CLAMP_BOLTS).circle(P.M3_CLEAR / 2).extrude(t))
    # ranures per a brides (Pi Zero 65x30 amb marge)
    slots = [(18.0, 20.0), (-18.0, 20.0), (18.0, -20.0), (-18.0, -20.0)]
    u = u.cut(cq.Workplane("XY").workplane(offset=-t).pushPoints(slots).rect(1.8, 4.0).extrude(t))
    return u.translate((0, 0, -P.T_FRAME))   # coordenades d'acoblament: sota el frame


def build_mast() -> cq.Workplane:
    """Placa superior (z de H_MAST a H_MAST+T_PLATE, sobre el cap de les columnes) + columnes buides.
    Coordenades locals relatives a la cara superior de la coberta (z=0 = cara superior de la coberta)."""
    w = P.LD_FOOT_W + 18.0 + 0.0
    l = 2 * 32.0 + 2 * 6.0 + 0.0
    plate = (cq.Workplane("XY").workplane(offset=P.H_MAST).rect(w, l).extrude(P.T_PLATE)
             .edges("|Z").fillet(4.0))
    ld = P.LD_HOLES
    plate = plate.cut(cq.Workplane("XY").workplane(offset=P.H_MAST).pushPoints(ld).circle(P.M2_CLEAR / 2).extrude(P.T_PLATE))
    plate = plate.cut(cq.Workplane("XY").workplane(offset=P.H_MAST).center(P.MAST_WINDOW[0], P.MAST_WINDOW[1]).rect(P.MAST_WINDOW[2], P.MAST_WINDOW[3]).extrude(P.T_PLATE))
    cols = cq.Workplane("XY").pushPoints(P.MAST_COLS).circle(P.COL_D / 2).extrude(P.H_MAST + P.T_PLATE)
    m = plate.union(cols)
    m = m.cut(cq.Workplane("XY").pushPoints(P.MAST_COLS).circle(P.COL_BORE / 2).extrude(P.H_MAST + P.T_PLATE))
    return m.translate((0, 0, P.T_DECK + P.BOSS_H))   # sobre el cap de les bosses de la coberta


def build_all() -> dict:
    return {"deck": build_deck(), "underplate": build_underplate(), "mast": build_mast()}


def build_assembly() -> cq.Assembly:
    """Acoblament amb 3 components amb nom, ja a la seva posició (origen comú; z=0 = cara superior del frame)."""
    asm = cq.Assembly(name="capa_autonomia")
    colors = {"deck": cq.Color(1.0, 0.6, 0.2), "underplate": cq.Color(0.3, 0.7, 0.3), "mast": cq.Color(0.6, 0.4, 0.8)}
    for k, w in build_all().items():
        asm.add(w, name=k, color=colors[k])
    return asm


def export_assembly(path) -> None:
    build_assembly().save(str(path), exportType="STEP")


def summary() -> dict:
    parts = build_all()
    info = {}
    for k, w in parts.items():
        v = w.val().Volume()
        info[k] = {"volume_mm3": v, "mass_g": v * 1e-3 * P.PETG_G_CM3}
    info["total_mass_g"] = sum(info[k]["mass_g"] for k in parts)
    info["scan_plane_above_frame_mm"] = P.scan_plane_above_frame()
    info["deck_prop_clearance_mm"] = P.deck_prop_clearance()
    return info


def main() -> dict:
    OUT.mkdir(exist_ok=True)
    parts = build_all()
    for k, w in parts.items():
        cq.exporters.export(w, str(OUT / f"{k}.step"))
        cq.exporters.export(w, str(OUT / f"{k}.stl"))
    export_assembly(OUT / "conjunt_capa_autonomia.step")
    info = summary()
    (Path(__file__).parent / "mount_set.json").write_text(json.dumps(info, indent=2), encoding="utf-8")
    return info


if __name__ == "__main__":
    print(json.dumps(main(), indent=2))
