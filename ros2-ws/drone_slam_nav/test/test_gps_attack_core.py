"""Tests del nucli d'atacs de GPS (gps_attack_core.py). Sense ROS: el temps és un número."""
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))

from drone_slam_nav.gps_attack_core import (ArmTrigger, GpsAttackModel, R_TERRA,  # noqa: E402
                                            latlon_to_ned, ned_offset_to_latlon,
                                            is_program, parse_command, parse_program)

LAT_BAYLANDS, LON_BAYLANDS = 37.4122, -121.9975
GPS = dict(lat=LAT_BAYLANDS, lon=LON_BAYLANDS, alt=488.0, vn=0.5, ve=-0.2, vu=0.1)


# ---------------------------------------------------------------- conversió metres <-> graus

def test_10m_nord_es_89932e_5_graus():
    lat, lon = ned_offset_to_latlon(LAT_BAYLANDS, LON_BAYLANDS, 10.0, 0.0)
    assert lat - LAT_BAYLANDS == pytest.approx(math.degrees(10.0 / R_TERRA))  # 8,9932e-5
    assert lon == LON_BAYLANDS


def test_10m_est_porta_el_factor_cos_lat():
    lat, lon = ned_offset_to_latlon(LAT_BAYLANDS, LON_BAYLANDS, 0.0, 10.0)
    assert lat == LAT_BAYLANDS
    esperat = math.degrees(10.0 / (R_TERRA * math.cos(math.radians(LAT_BAYLANDS))))
    assert lon - LON_BAYLANDS == pytest.approx(esperat)
    # a lat ~37° el factor 1/cos fa que 10 m siguin ~1,13e-4° (no 8,99e-5)
    assert lon - LON_BAYLANDS > math.degrees(10.0 / R_TERRA) * 1.2


@pytest.mark.parametrize('dn,de', [(0.0, 0.0), (10.0, 0.0), (0.0, -7.5), (4.2, 9.9),
                                   (-25.0, 13.0)])
def test_anada_tornada_exacta(dn, de):
    lat, lon = ned_offset_to_latlon(LAT_BAYLANDS, LON_BAYLANDS, dn, de)
    n, e = latlon_to_ned(lat, lon, LAT_BAYLANDS, LON_BAYLANDS)
    assert n == pytest.approx(dn, abs=1e-6)
    assert e == pytest.approx(de, abs=1e-6)


# ---------------------------------------------------------------- modes de l'atac

def test_none_es_transparent():
    m = GpsAttackModel()
    r = m.apply(1.0, **GPS)
    assert (r.lat, r.lon, r.alt, r.vn, r.ve, r.vu) == (
        GPS['lat'], GPS['lon'], GPS['alt'], GPS['vn'], GPS['ve'], GPS['vu'])
    assert r.dn == 0.0 and r.de == 0.0 and not r.drop_packet


def test_jamming_perd_el_paquet_sense_canviar_res():
    m = GpsAttackModel()
    m.set_attack('jamming', t_s=1.0)
    r = m.apply(2.0, **GPS)
    assert r.drop_packet
    assert (r.lat, r.lon, r.vn) == (GPS['lat'], GPS['lon'], GPS['vn'])
    assert r.dn == 0.0 and r.de == 0.0
    assert m.drop_packet


def test_step_exacte_i_constant_sense_tocar_velocitats():
    m = GpsAttackModel()
    m.set_attack('STEP', 10.0, 3.0, t_s=5.0)
    for t in (5.0, 5.1, 7.3):
        r = m.apply(t, **GPS)
        assert (r.dn, r.de) == pytest.approx((10.0, 3.0))
        n, e = latlon_to_ned(r.lat, r.lon, GPS['lat'], GPS['lon'])
        assert n == pytest.approx(10.0, abs=1e-6)
        assert e == pytest.approx(3.0, abs=1e-6)
        assert (r.vn, r.ve, r.vu, r.alt) == (GPS['vn'], GPS['ve'], GPS['vu'], GPS['alt'])
        assert not r.drop_packet


def test_drift_continu_a_t_attack_i_lineal():
    m = GpsAttackModel()
    m.set_attack('DRIFT', 0.40, 0.0, t_s=2.0)
    r0 = m.apply(2.0, **GPS)                    # just a l'inici: offset 0 (continuïtat)
    assert r0.dn == pytest.approx(0.0, abs=1e-12)
    r = m.apply(12.0, **GPS)                    # 10 s a 0,40 m/s -> 4,0 m exactes
    assert r.dn == pytest.approx(4.0, abs=1e-12)
    assert r.de == pytest.approx(0.0)


def test_drift_coherent_posicio_velocitat():
    """La derivada de l'offset és la velocitat afegida (com un receptor enganyat real)."""
    m = GpsAttackModel()
    m.set_attack('DRIFT', 0.40, -0.10, t_s=2.0)
    a = m.apply(5.0, **GPS)
    b = m.apply(5.1, **GPS)
    pendent = (b.dn - a.dn) / 0.1
    assert pendent == pytest.approx(0.40)
    assert b.vn == pytest.approx(GPS['vn'] + 0.40)
    assert b.ve == pytest.approx(GPS['ve'] - 0.10)
    assert b.vu == GPS['vu'] and b.alt == GPS['alt']        # vertical mai es toca


def test_t_attack_implicit_al_primer_apply():
    m = GpsAttackModel()
    m.set_attack('STEP', 10.0, 0.0)               # sense t_s: pendent
    r = m.apply(3.3, **GPS)                       # el primer apply el fixa
    assert m.t_attack == 3.3 and r.dn == pytest.approx(10.0)


def test_atac_programat_al_futur_sense_efecte():
    m = GpsAttackModel()
    m.set_attack('STEP', 10.0, 0.0, t_s=10.0)
    r = m.apply(7.0, **GPS)
    assert r.dn == 0.0 and r.lat == GPS['lat'] and not r.drop_packet
    m2 = GpsAttackModel()
    m2.set_attack('DRIFT', 0.4, 0.0, t_s=10.0)
    r2 = m2.apply(9.0, **GPS)
    assert r2.vn == GPS['vn']                      # velocitat tampoc abans de t_attack


def test_canvi_de_mode_reinicia_offset_i_drop():
    m = GpsAttackModel()
    m.set_attack('JAMMING', t_s=1.0)
    assert m.apply(2.0, **GPS).drop_packet
    m.set_attack('NONE', t_s=2.5)
    r = m.apply(3.0, **GPS)
    assert not r.drop_packet and r.dn == 0.0 and not m.drop_packet


def test_mode_desconegut_value_error():
    m = GpsAttackModel()
    with pytest.raises(ValueError):
        m.set_attack('teleport', 1.0, 0.0)


# ---------------------------------------------------------------- parse_command

def test_parse_command_basics():
    assert parse_command('none') == ('NONE', 0.0, 0.0)
    assert parse_command('  Jamming ') == ('JAMMING', 0.0, 0.0)
    assert parse_command('step 10.0 0.0') == ('STEP', 10.0, 0.0)
    assert parse_command('DRIFT   0.40   -0.1') == ('DRIFT', 0.40, -0.1)


@pytest.mark.parametrize('mal', ['', 'step 10.0', 'step 10.0 0.0 9', 'step a b',
                                 'step 10.0 nan', 'drift inf 0', 'none 1 2',
                                 'teleport 1 1', '  '])
def test_parse_command_dolents(mal):
    with pytest.raises(ValueError):
        parse_command(mal)


# ---------------------------------------------------------------- ArmTrigger

def test_arm_trigger_dispara_un_cop():
    t = ArmTrigger(5.0)
    assert not t.update(0.0, True)
    assert not t.update(4.9, True)
    assert t.update(5.0, True)                     # fa exactament 5 s armat
    assert not t.update(5.1, True)
    assert not t.update(100.0, True)               # mai més


def test_arm_trigger_reinicia_en_desarmar():
    t = ArmTrigger(5.0)
    t.update(0.0, True)
    assert not t.update(4.0, False)                # desarmat: compte a zero
    assert not t.update(5.0, True)                 # torna a començar
    assert t.update(10.0, True)


def test_arm_trigger_negatiu_mai_dispara():
    t = ArmTrigger(-1.0)
    assert not t.update(0.0, True)
    assert not t.update(1000.0, True)


# ---------------------------------------------------------------- parse_program

def test_programa_deriva():
    assert parse_program('after_arm 20 drift 0.40 0.0') == (20.0, 'DRIFT', 0.40, 0.0)


def test_programa_jamming_i_salt():
    assert parse_program('AFTER_ARM 24.5 jamming') == (24.5, 'JAMMING', 0.0, 0.0)
    assert parse_program('  after_arm 0 step 10 -3.5 ') == (0.0, 'STEP', 10.0, -3.5)


def test_is_program():
    assert is_program('after_arm 5 jamming')
    assert not is_program('drift 0.4 0')
    assert not is_program('')
    assert not is_program(None)


@pytest.mark.parametrize('text', [
    'after_arm', 'after_arm 20', 'after_arm x drift 0.4 0', 'after_arm -1 jamming',
    'after_arm inf jamming', 'after_arm 20 none', 'after_arm 20 drift 0.4',
    'after_arm 20 volar', 'drift 0.4 0'])
def test_programa_invalid(text):
    with pytest.raises(ValueError):
        parse_program(text)
