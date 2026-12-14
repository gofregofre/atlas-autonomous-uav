"""Tests del jutge de la Fase 5b (fdir_judge.py). Sense ROS: el temps és un número."""
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))

from drone_slam_nav.fdir_judge import Cronologia, Estadistica, inici_atac  # noqa: E402


def test_inici_atac_es_corregeix_amb_el_temps_de_simulacio():
    # l'estat arriba a t = 100,08 i diu que l'atac fa 0,07 s (de simulació) que dura
    assert inici_atac(100.08, 55.47, 55.40) == pytest.approx(100.01)


def test_inici_atac_sense_temps_de_simulacio():
    assert inici_atac(100.08, None, None) == 100.08
    assert inici_atac(100.08, 55.40, 55.47) == 100.08       # mai al futur


def test_estadistica():
    e = Estadistica()
    for v in (0.3, 0.4, 0.0):
        e.afegeix(v)
    assert (e.n, e.maxim) == (3, 0.4)
    assert e.mitjana == pytest.approx(0.7 / 3)
    assert e.rms == pytest.approx((0.25 / 3) ** 0.5)


def test_estadistica_buida_es_nan():
    e = Estadistica()
    assert e.rms != e.rms and e.mitjana != e.mitjana and e.maxim == 0.0


def _atac_deriva():
    c = Cronologia()
    c.fdir(0.0, 'ARRENCANT')
    c.fdir(10.0, 'NOMINAL')
    c.flags(10.0, True, False)
    c.atac(50.10, 'DRIFT', t_sim=30.10, t_attack=30.00)      # inici real: 50,00
    c.fdir(50.95, 'SOSPITA')
    c.fdir(51.52, 'ALARMA_GPS')
    c.porta(51.57, True)
    c.fdir(51.57, 'ISOLAT')
    c.flags(51.60, False, False)
    c.flags(51.80, False, True)
    c.fdir(51.80, 'RECUPERAT_SENSE_GPS')
    return c


def test_cronologia_dun_atac_de_deriva():
    r = _atac_deriva().resum()
    assert r['mode'] == 'DRIFT'
    assert r['dt_sospita'] == pytest.approx(0.95)
    assert r['dt_det'] == pytest.approx(1.52)
    assert r['dt_porta'] == pytest.approx(0.05)
    assert r['dt_gnss_fora'] == pytest.approx(0.08)
    assert r['dt_ev'] == pytest.approx(0.28)
    assert r['dt_total'] == pytest.approx(1.80)
    assert (r['falses_sospita'], r['falses_alarma']) == (0, 0)
    assert r['estats'] == ['ARRENCANT', 'NOMINAL', 'SOSPITA', 'ALARMA_GPS', 'ISOLAT',
                           'RECUPERAT_SENSE_GPS']


def test_sospita_abans_de_latac_es_un_fals_positiu():
    c = Cronologia()
    c.fdir(5.0, 'NOMINAL')
    c.fdir(20.0, 'SOSPITA')                                  # glitch sense atac
    c.fdir(21.0, 'NOMINAL')
    c.atac(50.0, 'STEP')
    c.fdir(50.1, 'SOSPITA')
    c.fdir(50.4, 'ALARMA_GPS')
    r = c.resum()
    assert r['falses_sospita'] == 1 and r['falses_alarma'] == 0
    assert r['dt_sospita'] == pytest.approx(0.1)             # la primera POSTERIOR a l'atac
    assert r['dt_det'] == pytest.approx(0.4)


def test_sospita_dins_la_incertesa_de_linici_no_es_fals():
    """Mesurat a terra (salt de 10 m): SOSPITA 22 ms abans de l'inici calculat pel jutge."""
    c = Cronologia()
    c.fdir(5.0, 'NOMINAL')
    c.fdir(49.978, 'SOSPITA')
    c.atac(50.05, 'STEP', t_sim=10.05, t_attack=10.00)       # inici corregit: 50,00
    c.fdir(50.275, 'ALARMA_GPS')
    r = c.resum()
    assert (r['falses_sospita'], r['falses_alarma']) == (0, 0)
    assert r['dt_sospita'] == pytest.approx(-0.022)
    assert r['dt_det'] == pytest.approx(0.275)


def test_sospita_mig_segon_abans_de_latac_si_que_es_falsa():
    c = Cronologia()
    c.fdir(5.0, 'NOMINAL')
    c.fdir(49.5, 'SOSPITA')
    c.atac(50.0, 'STEP')
    assert c.resum()['falses_sospita'] == 1


def test_estat_que_arriba_abans_que_lavis_de_latacant_no_es_fals():
    """El SOSPITA d'un salt pot arribar abans que l'estat (10 Hz) de l'atacant."""
    c = Cronologia()
    c.fdir(5.0, 'NOMINAL')
    c.fdir(50.06, 'SOSPITA')
    c.atac(50.09, 'STEP', t_sim=10.09, t_attack=10.00)       # inici corregit: 50,00
    r = c.resum()
    assert r['falses_sospita'] == 0
    assert r['dt_sospita'] == pytest.approx(0.06)


def test_vol_sense_atac_tot_el_que_salta_es_fals():
    c = Cronologia()
    c.fdir(5.0, 'NOMINAL')
    c.fdir(30.0, 'SOSPITA')
    c.fdir(30.4, 'ALARMA_GPS')
    r = c.resum()
    assert (r['falses_sospita'], r['falses_alarma']) == (1, 1)
    assert r['dt_det'] is None and r['mode'] is None


def test_vol_net_sense_res():
    c = Cronologia()
    c.fdir(5.0, 'NOMINAL')
    c.flags(5.0, True, False)
    c.flags(60.0, True, False)
    r = c.resum()
    assert all(r[k] is None for k in ('dt_sospita', 'dt_det', 'dt_porta', 'dt_gnss_fora',
                                      'dt_ev', 'dt_total'))
    assert (r['falses_sospita'], r['falses_alarma']) == (0, 0)


def test_flags_nomes_compten_els_canvis_i_el_primer():
    c = Cronologia()
    c.flags(1.0, False, True)        # ja estava així en començar: no és cap commutació
    assert c.t_gnss_fora is None and c.t_ev_dins is None
    c.flags(2.0, True, False)
    c.flags(3.0, False, True)
    c.flags(4.0, True, False)
    c.flags(5.0, False, True)        # una segona commutació no mou la primera
    assert (c.t_gnss_fora, c.t_ev_dins) == (3.0, 3.0)


def test_atac_i_porta_nomes_el_primer():
    c = Cronologia()
    c.atac(1.0, 'NONE')
    assert c.t_atac is None
    c.atac(2.0, 'JAMMING')
    c.atac(3.0, 'STEP')
    c.porta(4.0, False)
    c.porta(5.0, True)
    c.porta(6.0, True)
    assert (c.t_atac, c.mode_atac, c.t_porta) == (2.0, 'JAMMING', 5.0)
