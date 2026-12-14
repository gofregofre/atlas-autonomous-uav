"""Tests (escrits ABANS del codi) del conjunt 4.1: coberta + placa inferior + mast LiDAR.

Dades del frame: mides_dron.jpg (company, SolidWorks) -> cad/params.py (HIPÒTESI fins a mesurar al taller).
"""
import json
import math

import pytest

from cad import params as P
from cad import mount_set as ms


# ---- geometria del frame (derivada de la imatge)
def test_wheelbase_from_image():
    assert P.MOTOR_XY == 79.0
    assert math.hypot(2 * P.MOTOR_XY, 2 * P.MOTOR_XY) == pytest.approx(223.4, abs=0.1)


# ---- ajust de l'espiga al forat quadrat (tolerància FDM 0.2-0.5 mm per costat)
def test_spigot_clearance_in_square_hole():
    c = (P.SQ_HOLE - P.SPIGOT) / 2
    assert 0.2 <= c <= 0.5


# ---- cargols de subjecció: a l'aire (fora del cos del frame) amb marge
def test_clamp_bolts_clear_of_frame_body():
    for (x, y) in P.CLAMP_BOLTS:
        m = P.bolt_margin_to_body(x, y)
        assert m >= 3.0, (x, y, m)   # >= 3 mm entre la paret del cargol i la vora del cos


def test_clamp_bolts_are_symmetric():
    xs = sorted(P.CLAMP_BOLTS)
    assert {(-x, y) for x, y in xs} == set(xs) and {(x, -y) for x, y in xs} == set(xs)


# ---- la Pixhawk 4 hi cap, i no xoca amb columnes del mast ni amb els cargols
def test_pixhawk_fits_on_deck_and_clear_of_columns():
    assert P.PIX_X / 2 <= P.DECK_X - 2 and P.PIX_Y / 2 <= P.DECK_Y - 2   # semi-mides
    for (cx, cy) in P.MAST_COLS:
        assert abs(cx) - P.COL_D / 2 - P.PIX_X / 2 >= 3.0   # >= 3 mm lliure respecte la FC (espuma inclosa)


def test_scan_plane_above_pixhawk_and_props_hypothesis():
    assert P.mast_base_above_deck() >= P.PIX_Z + P.FOAM_T + 4.0
    assert P.scan_plane_above_frame() >= P.PROP_TOP_ABOVE_FRAME + 15.0   # marge sobre l'hèlix


# ---- la coberta no toca les hèlixs en planta
def test_deck_clear_of_prop_discs_in_plan():
    assert P.deck_prop_clearance() >= 2.0


# ---- el conjunt s'ha de poder construir i ser sòlids vàlids d'un sol cos
@pytest.fixture(scope="module")
def parts():
    return ms.build_all()


@pytest.mark.parametrize("name", ["deck", "underplate", "mast"])
def test_each_part_single_valid_solid(parts, name):
    s = parts[name].val()
    assert s.isValid()
    assert len(parts[name].solids().vals()) == 1
    assert s.Volume() > 1000.0


def test_parts_bounding_boxes_match_params(parts):
    bb = parts["deck"].val().BoundingBox()
    assert bb.xlen == pytest.approx(2 * P.DECK_X, abs=0.05)
    assert bb.ylen == pytest.approx(2 * P.DECK_Y, abs=0.05)


def test_spigot_height_equals_frame_thickness():
    # l'espiga entra al forat del frame tota la seva gruixa (no sobresurt per sota: deixa pla l'underplate)
    assert P.SPIGOT_H == P.T_FRAME


def test_mass_uses_density_times_volume():
    info = ms.summary()
    for k in ("deck", "underplate", "mast"):
        assert info[k]["mass_g"] == pytest.approx(info[k]["volume_mm3"] * 1e-3 * P.PETG_G_CM3, rel=1e-9)
    assert info["total_mass_g"] == pytest.approx(sum(info[k]["mass_g"] for k in ("deck", "underplate", "mast")), rel=1e-12)


def test_total_mass_reasonable_for_printed_set():
    assert 15 < ms.summary()["total_mass_g"] < 60


def test_light_mass_tpu_not_counted_as_geometry():
    # els coixinets d'espuma/TPU són material de compra, no peces CAD
    assert "foam" not in ms.summary()


# ---- ACOBLAMENT (coordenades comunes: z=0 = cara superior del frame; el frame ocupa z in [-T_FRAME, 0])
def _inter_vol(a, b):
    return a.intersect(b).val().Volume() if a.intersect(b).vals() else 0.0


def test_assembly_no_interference_between_parts(parts):
    assert _inter_vol(parts["deck"], parts["underplate"]) == pytest.approx(0.0, abs=1e-6)
    assert _inter_vol(parts["deck"], parts["mast"]) == pytest.approx(0.0, abs=1e-6)
    assert _inter_vol(parts["underplate"], parts["mast"]) == pytest.approx(0.0, abs=1e-6)


def test_underplate_sits_below_frame_and_deck_on_top(parts):
    u, d = parts["underplate"].val().BoundingBox(), parts["deck"].val().BoundingBox()
    assert u.zmax == pytest.approx(-P.T_FRAME, abs=1e-6)          # cara superior toca la inferior del frame
    assert d.zmin == pytest.approx(-P.SPIGOT_H, abs=1e-6)        # l'espiga arriba a la placa inferior
    assert d.zmax == pytest.approx(P.T_DECK + P.BOSS_H, abs=1e-6)


def test_mast_stands_on_boss_tops(parts):
    m = parts["mast"].val().BoundingBox()
    assert m.zmin == pytest.approx(P.T_DECK + P.BOSS_H, abs=1e-6)
    assert m.zmax == pytest.approx(P.T_DECK + P.BOSS_H + P.H_MAST + P.T_PLATE, abs=1e-6)


def test_scan_plane_height_matches_assembly(parts):
    m = parts["mast"].val().BoundingBox()
    assert P.scan_plane_above_frame() == pytest.approx(m.zmax + P.LD_SCAN_Z, abs=1e-6)


def test_mast_plate_clears_pixhawk_top(parts):
    m = parts["mast"].val().BoundingBox()
    plate_bottom = m.zmax - P.T_PLATE
    pix_top = P.T_DECK + P.FOAM_T + P.PIX_Z
    assert plate_bottom - pix_top >= 4.0


# ---- LD19: cada forat de cargol ha de tenir material al voltant a la placa del mast
def test_ld19_holes_have_wall_material_around():
    wx, wy, ww, wh = P.MAST_WINDOW
    for (hx, hy) in P.LD_HOLES:
        dx = max(abs(hx - wx) - ww / 2, 0.0)
        dy = max(abs(hy - wy) - wh / 2, 0.0)
        inside = abs(hx - wx) < ww / 2 and abs(hy - wy) < wh / 2
        assert not inside, (hx, hy)
        assert (dx**2 + dy**2) ** 0.5 - P.M2_CLEAR / 2 >= 2.0, (hx, hy)   # >= 2 mm de paret


def test_ld19_holes_match_datasheet_triangle():
    xs = sorted(h[0] for h in P.LD_HOLES)
    assert xs[-1] - xs[0] == pytest.approx(P.LD_HOLE_DX)
    ys = [h[1] for h in P.LD_HOLES]
    assert max(ys) - min(ys) == pytest.approx(P.LD_HOLE_DY)


def test_mast_solid_has_material_next_to_each_ld19_hole_and_hole_is_empty(parts):
    import cadquery as cq
    m = parts["mast"].val()
    zmid = m.BoundingBox().zmax - P.T_PLATE / 2
    for (hx, hy) in P.LD_HOLES:
        assert not m.isInside(cq.Vector(hx, hy, zmid))               # el forat és buit
        assert m.isInside(cq.Vector(hx + 1.8, hy, zmid))             # i té paret al voltant


# ---- STEP d'acoblament únic (3 components amb nom, ja col·locats)
def test_assembly_step_roundtrip_has_three_solids_with_same_total_volume(parts, tmp_path):
    import cadquery as cq
    path = tmp_path / "conjunt.step"
    ms.export_assembly(path)
    assert path.exists() and path.stat().st_size > 1000
    back = cq.importers.importStep(str(path))
    solids = back.solids().vals()
    assert len(solids) == 3
    total = sum(p.val().Volume() for p in parts.values())
    assert sum(s.Volume() for s in solids) == pytest.approx(total, rel=1e-6)
    # posicions conservades: la caixa envolvent global és la de les 3 peces juntes
    bb = back.val().BoundingBox()
    assert bb.zmin == pytest.approx(-(P.T_FRAME + P.T_UNDER), abs=1e-3)
    assert bb.zmax == pytest.approx(P.scan_plane_above_frame() - P.LD_SCAN_Z, abs=1e-3)


def test_assembly_has_named_components():
    asm = ms.build_assembly()
    assert sorted(c.name for c in asm.children) == ["deck", "mast", "underplate"]


# ---- Sessió 5b: llargada del cargol de la pinça derivada del gruix (frame mesurat 3.3 mm) ----
def test_clamp_bolt_is_shortest_standard_length_through_the_stack():
    stack = P.T_DECK + P.T_FRAME + P.T_UNDER
    L = P.clamp_bolt_len()
    assert L in P.M3_STD_LENGTHS and L >= stack
    assert all(s < stack for s in P.M3_STD_LENGTHS if s < L)        # cap estàndard més curt hi arriba
    assert L - stack < 3.0                                            # no sobresurt més de 3 mm


def test_frame_thickness_is_the_measured_value():
    assert P.T_FRAME == 3.3 and P.SPIGOT_H == P.T_FRAME
