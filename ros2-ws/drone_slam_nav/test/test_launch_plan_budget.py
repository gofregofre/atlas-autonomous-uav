"""Pressupost de l'A* als launch 3D (DIARI_ERRORS §58): la 5c continua amb 60 ms i la 5d en
fa servir 100 ms (amb la capa del radar l'A* necessita ~4.400-4.900 expansions)."""
import importlib.util
import os

from launch.actions import DeclareLaunchArgument

LAUNCH_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), 'launch')


def _defaults(nom):
    spec = importlib.util.spec_from_file_location(nom, os.path.join(LAUNCH_DIR, nom))
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    out = {}
    for e in mod.generate_launch_description().entities:
        if isinstance(e, DeclareLaunchArgument):
            dv = e.default_value
            out[e.name] = ''.join(getattr(s, 'text', '?') for s in dv) if dv else None
    return out, open(os.path.join(LAUNCH_DIR, nom)).read()


def test_5c_manté_60_ms():
    d, _ = _defaults('fita5c_nav3d.launch.py')
    assert float(d['plan_budget_ms']) == 60.0
    assert d['follower'] == 'false'


def test_5d_100_ms_i_el_reenvia():
    d, text = _defaults('fita5d_smoke.launch.py')
    assert float(d['plan_budget_ms']) == 100.0
    assert d['follower'] == 'false'          # D8: només calcular per defecte
    i = text.index('reenviats =')
    assert "'plan_budget_ms'" in text[i:text.index(']', i)]


def test_el_planner_rep_el_pressupost():
    _, text = _defaults('fita5c_nav3d.launch.py')
    assert "time_budget_ms=_float('plan_budget_ms')" in text
