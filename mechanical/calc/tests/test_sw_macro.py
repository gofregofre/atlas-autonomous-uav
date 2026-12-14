"""Tests (abans del codi) de la descomposició en capes que alimenta la macro de SolidWorks.
La macro no es pot executar aquí; el que sí es pot provar és que les capes (croquis+extrusió) reprodueixen les peces CadQuery."""
import math
import re
from pathlib import Path

import cadquery as cq
import pytest

from cad import mount_set as ms
from cad import params as P
from cad.solidworks import layers as L

MACRO = Path(__file__).resolve().parents[2] / "cad" / "solidworks" / "MacroLilHopper.bas"
SHIFT = {"deck": P.SPIGOT_H, "underplate": P.T_FRAME + P.T_UNDER, "mast": -(P.T_DECK + P.BOSS_H)}


@pytest.fixture(scope="module")
def parts():
    return ms.build_all()


def _cs_removed(r1=P.M3_CLEAR / 2, r2=P.M3_CS_D / 2, h=1.7):
    frustum = math.pi * h / 3 * (r1**2 + r1 * r2 + r2**2)
    return frustum - math.pi * r1**2 * h


@pytest.mark.parametrize("name", ["deck", "underplate", "mast"])
def test_all_layers_start_at_z_ge_0_and_are_contiguous(name):
    ls = L.LAYERS[name]()
    assert ls[0].z0 == pytest.approx(0.0)
    for a, b in zip(ls, ls[1:]):
        assert b.z0 >= a.z0 - 1e-9 and b.z0 <= a.z1 + 1e-9   # cada capa toca/solapa l'anterior (fusiona)
    assert all(l.z1 > l.z0 > -1e-9 for l in ls)


@pytest.mark.parametrize("name", ["deck", "underplate", "mast"])
def test_layers_reproduce_part_volume(name, parts):
    v = L.build_from_layers(L.LAYERS[name]()).val().Volume()
    expected = parts[name].val().Volume()
    if name == "deck":                       # l'avellanat no és a les capes (Assistent de forats)
        expected += len(P.CLAMP_BOLTS) * _cs_removed()
    assert v == pytest.approx(expected, rel=1e-4)


@pytest.mark.parametrize("name", ["deck", "underplate", "mast"])
def test_layers_reproduce_part_bbox_after_shift(name, parts):
    a = L.build_from_layers(L.LAYERS[name]()).val().BoundingBox()
    b = parts[name].val().BoundingBox()
    s = SHIFT[name]
    for u, w in ((a.xmin, b.xmin), (a.xmax, b.xmax), (a.ymin, b.ymin), (a.ymax, b.ymax),
                 (a.zmin, b.zmin + s), (a.zmax, b.zmax + s)):
        assert u == pytest.approx(w, abs=1e-6)


def test_layers_are_geometrically_identical_to_part_not_only_same_volume(parts):
    # diferència simètrica ~ 0 (sense l'avellanat del deck: es tolera la zona dels cons)
    for name in ("underplate", "mast"):
        a = L.build_from_layers(L.LAYERS[name]()).translate((0, 0, -SHIFT[name]))
        d = a.cut(parts[name]).val().Volume() + parts[name].cut(a).val().Volume()
        assert d < 1e-3 * parts[name].val().Volume()


# ---------------- la macro generada
def test_macro_uses_recorded_extrusion_signature():
    t = MACRO.read_text(encoding="utf-8")
    sig = "FeatureExtrusion2(True, False, False, 0, 0, depth, 0.01, False, False, False, False, 1.74532925199433E-02, 1.74532925199433E-02, False, False, False, False, True, True, True, startCond, startOff, False)"
    assert sig in t
    assert t.count("Sub ") == t.count("End Sub") and t.count("Function ") == t.count("End Function")


def test_macro_has_one_extrude_call_per_layer_and_no_negative_offsets():
    t = MACRO.read_text(encoding="utf-8")
    n_layers = sum(len(L.LAYERS[k]()) for k in L.LAYERS)
    calls = re.findall(r'^\s*If Not ExtrudeLayer\(p, "[^"]+", (-?[\d.]+), (-?[\d.]+)\)', t, flags=re.M)
    assert len(calls) == n_layers
    for z0, d in calls:
        assert float(z0) >= 0 and float(d) > 0


def test_macro_values_in_metres_match_params():
    t = MACRO.read_text(encoding="utf-8")
    assert f"{P.DECK_X * 2 / 1000:.6f}" in t.replace("e-", "e-")  # ample de la coberta en m


# ---------------- sessió 4: error 91 i robustesa de la macro (tests ABANS del canvi a gen_macro.py)
PROC_RE = re.compile(r"^(?P<vis>(?:Private|Public)\s+)?(?P<kind>Sub|Function)\s+(?P<name>\w+)\((?P<args>[^)]*)\)", re.M)
VBA_NAMES = {"deck": "BuildDeck", "underplate": "BuildUnderplate", "mast": "BuildMast"}


def _macro():
    return MACRO.read_text(encoding="utf-8")


def _procs(t):
    """[(nom, visibilitat, args, cos)] de cada Sub/Function."""
    out = []
    for m in PROC_RE.finditer(t):
        end = t.index(f"End {m['kind']}", m.end())
        out.append((m["name"], (m["vis"] or "").strip(), m["args"].strip(), t[m.end():end]))
    return out


def test_macro_file_is_regenerated_from_generator():
    from cad.solidworks import gen_macro
    assert _macro().replace("\r\n", "\n") == gen_macro.render()


def test_only_main_is_runnable_error91_regression():
    # Error 91: VBA/SolidWorks llisten tots els Sub públics sense arguments; 'BeginSketch' sortia el 1r (alfabètic)
    # i, executat sol, 'Part' era Nothing. Ara només 'main' és públic; la resta és Private i té arguments.
    ps = _procs(_macro())
    runnable = [n for n, vis, args, _ in ps if vis != "Private"]
    assert runnable == ["main"]
    for n, vis, args, _ in ps:
        if n != "main":
            assert args, f"{n} no té arguments: es podria executar sol amb F5"


def test_no_global_document_state():
    t = _macro()
    first = PROC_RE.search(t).start()
    module_level = t[:first]
    assert "As Object" not in module_level           # ni Part ni swApp globals
    assert "Option Explicit" in module_level
    for n, vis, args, body in _procs(t):
        if n != "main":
            assert "swApp" not in body and "ActiveDoc" not in body   # el document arriba per paràmetre


def test_option_explicit_every_assigned_variable_is_declared():
    t = _macro()
    module_level = t[:PROC_RE.search(t).start()]
    glob = set(re.findall(r"^(?:Dim|Const|Private Const)\s+(\w+)", module_level, re.M))
    for n, vis, args, body in _procs(t):
        declared = set(glob) | {n}
        declared |= {a.split()[-3] if " As " in a else a.split()[-1] for a in (x.strip() for x in args.split(",")) if a}
        for line in body.splitlines():
            line = line.split("'")[0]
            dm = re.match(r"\s*Dim\s+(.*)", line)
            if dm:
                declared |= {v.strip().split()[0] for v in dm.group(1).split(",")}
        for line in body.splitlines():
            code = line.split("'")[0]
            for stmt in code.split(":"):
                stmt = re.sub(r"^\s*(If .* Then\s*|Else\s*)", "", stmt)
                am = re.match(r"\s*(?:Set\s+)?([A-Za-z_]\w*)\s*=(?!=)", stmt)
                if am and am.group(1) not in ("If", "ElseIf", "Case"):
                    assert am.group(1) in declared, f"{n}: '{am.group(1)}' no declarada (Option Explicit)"


def test_every_layer_has_named_sketch_and_feature_in_order():
    t = _macro()
    procs = {n: body for n, _, _, body in _procs(t)}
    for key, vba in VBA_NAMES.items():
        names = re.findall(r'ExtrudeLayer\(p, "([^"]+)"', procs[vba])
        expected = [ly.name for ly in L.LAYERS[key]()]
        assert len(names) == len(expected) == len(set(names))
        assert all(a.lower()[:4] == b.lower()[:4] for a, b in zip(names, expected))
    assert '"Croquis " & nom' in t and "f.Name = nom" in t


def test_hexagon_drawn_with_explicit_lines_not_createpolygon():
    # CreatePolygon(..., Inscribed) té una convenció ambigua (vèrtex vs. punt mig de costat) -> 6 línies explícites
    assert "CreatePolygon" not in _macro()


def test_macro_reports_expected_volume_and_height_for_each_part():
    t = _macro()
    for key in L.LAYERS:
        ls = L.LAYERS[key]()
        v = L.build_from_layers(ls).val().Volume()
        assert f"{VBA_NAMES[key]}(p): vExp = {v:.1f}: zTop = {ls[-1].z1:.3f}" in t


def _replay(body):
    """Reconstrueix la peça a partir de les crides emeses al .bas, amb la regla de SolidWorks per a contorns niuats
    (parell/senar: cada contorn alterna material/forat) = XOR de tots els prismes de la capa."""
    conts, layers = [], []
    mm = lambda s: [float(x) * 1000 for x in s.split(",")]
    for line in body.splitlines():
        s = line.strip()
        m = re.match(r"(Circ|CRect|RoundRect|Hexa) p, (.*)$", s)
        if m:
            kind = {"Circ": "circle", "CRect": "rect", "RoundRect": "rrect", "Hexa": "hex"}[m.group(1)]
            conts.append((kind, *mm(m.group(2))))
        m = re.match(r'If Not ExtrudeLayer\(p, "[^"]+", ([-\d.]+), ([-\d.]+)\)', s)
        if m:
            z0, d = float(m.group(1)) * 1000, float(m.group(2)) * 1000
            layers.append((z0, z0 + d, conts))
            conts = []
    return layers


def _xor(a, b):
    if a is None:
        return b
    parts = [w for w in (a.cut(b), b.cut(a)) if w.solids().size() and w.val().Volume() > 1e-9]
    return parts[0] if len(parts) == 1 else parts[0].union(parts[1])


@pytest.mark.parametrize("key", ["deck", "underplate", "mast"])
def test_replayed_macro_with_even_odd_rule_reproduces_layers(key):
    procs = {n: body for n, _, _, body in _procs(_macro())}
    total = None
    for z0, z1, conts in _replay(procs[VBA_NAMES[key]]):
        lay = None
        for c in conts:
            lay = _xor(lay, L._prism(c, z0, z1))
        total = lay if total is None else total.union(lay)
    ref = L.build_from_layers(L.LAYERS[key]())
    d = total.cut(ref).val().Volume() + ref.cut(total).val().Volume()
    assert d < 1e-4 * ref.val().Volume()


@pytest.mark.parametrize("key", ["deck", "underplate", "mast"])
def test_contours_in_a_sketch_never_touch_or_cross(key):
    # SolidWorks no extrudeix (o interpreta malament) contorns que es tallen o es toquen: cal separació clara
    gap = 0.5
    big = cq.Workplane().box(400, 400, 1, centered=(True, True, False))   # mateixa z que els prismes (0->1)
    for ly in L.LAYERS[key]():
        ps = [L._prism(c, 0, 1).val() for _, c in ly.items]
        for i in range(len(ps)):
            for j in range(i + 1, len(ps)):
                a, b = ps[i], ps[j]
                inter = a.intersect(b).Volume()
                if inter < 1e-9:
                    assert a.distance(b) >= gap, f"{ly.name}: contorns {i},{j} massa a prop"
                else:
                    inner, outer = (b, a) if b.Volume() < a.Volume() else (a, b)
                    assert inner.cut(outer).Volume() < 1e-9, f"{ly.name}: contorns {i},{j} es creuen"
                    outside = big.val().cut(outer)
                    assert inner.distance(outside) >= gap, f"{ly.name}: contorn {i}/{j} toca la vora"
