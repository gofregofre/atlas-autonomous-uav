"""Tests del vigilant de seguretat (vigilant_core.py). Sense ROS: el temps és un número."""
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))

from drone_slam_nav.vigilant_core import (ALARMA, ARMING_ARMED, ARMING_DISARMED,  # noqa: E402
                                          ESPERANT, NAV_STATE_LAND, PREPARAT, VIGILANT,
                                          Persistencia, Vigilant, cal_enviar_land,
                                          desplacament, error_horitzontal, error_vertical,
                                          visio_ok)

EV_BE = (True, True, False)          # visió fusionada, GPS no


def pas(v, t, gt=(0.0, 0.0), px=(0.0, 0.0), valid=True, arm=ARMING_ARMED, ev=EV_BE,
        t_gt=None, t_px=None, gz=None, pz=None):
    """Una volta del vigilant amb dades fresques per defecte (gz/pz: alçada real i de PX4)."""
    return v.actualitza(t, gt, t if t_gt is None else t_gt, px, valid,
                        t if t_px is None else t_px, arm, ev, gz, pz)


def preparat(**kw):
    v = Vigilant(**kw)
    pas(v, 0.0, gt=(10.0, 5.0), px=(0.2, -0.1), arm=ARMING_DISARMED)
    return v


# ---------------------------------------------------------------- funcions soltes

def test_desplacament_i_error():
    off = desplacament((10.0, 5.0), (0.2, -0.1))
    assert off == pytest.approx((9.8, 5.1))
    assert error_horitzontal((10.0, 5.0), (0.2, -0.1), off) == pytest.approx(0.0)
    assert error_horitzontal((10.3, 5.4), (0.2, -0.1), off) == pytest.approx(0.5)   # 0,3-0,4-0,5


def test_visio_ok():
    assert visio_ok(EV_BE)
    assert not visio_ok(None)                       # encara no sabem res: no és "bé"
    assert not visio_ok((False, True, False))
    assert not visio_ok((True, False, False))
    assert not visio_ok((True, True, True))         # tornar a usar GPS també és alarma


def test_persistencia_estricta_i_reinici():
    p = Persistencia(1.0)
    assert not p.actualitza(True, 10.0)
    assert not p.actualitza(True, 11.0)             # exactament 1,0 s: encara no
    assert p.actualitza(True, 11.01)
    assert not p.actualitza(False, 11.02)           # un instant fals reinicia el compte
    assert not p.actualitza(True, 11.5)
    assert not p.actualitza(True, 12.4)


def test_cal_enviar_land_cada_2_s():
    assert cal_enviar_land(ALARMA, ARMING_ARMED, 14, 5.0, None)
    assert not cal_enviar_land(ALARMA, ARMING_ARMED, 14, 6.0, 5.0)
    assert cal_enviar_land(ALARMA, ARMING_ARMED, 14, 7.1, 5.0)
    assert not cal_enviar_land(ALARMA, ARMING_ARMED, NAV_STATE_LAND, 9.0, 5.0)  # ja aterra
    assert not cal_enviar_land(ALARMA, ARMING_DISARMED, 14, 9.0, 5.0)
    assert not cal_enviar_land(VIGILANT, ARMING_ARMED, 14, 9.0, None)


# ---------------------------------------------------------------- màquina d'estats

def test_no_es_prepara_sense_dades():
    v = Vigilant()
    assert v.actualitza(0.0, None, None, (0.0, 0.0), True, 0.0, ARMING_DISARMED, EV_BE) == \
        (None, None)
    assert v.estat == ESPERANT


def test_es_prepara_desarmat_i_fixa_desplacament():
    v = preparat()
    assert v.estat == PREPARAT
    assert v.offset == pytest.approx((9.8, 5.1))


def test_cas_diari_20_armat_en_arrencar_no_es_prepara_mai():
    v = Vigilant()
    for k in range(100):                            # 5 s de dades amb el dron ja armat
        assert pas(v, k * 0.05, gt=(3.0, 1.0), px=(0.0, 0.0)) == (None, None)
    assert v.estat == ESPERANT                      # l'eina de vol NO s'enlairarà
    assert v.offset is None


def test_error_gran_09_s_no_salta_11_s_si():
    v = preparat()
    gt_mou = (10.0 + 1.2, 5.0)                      # PX4 diu una cosa, la realitat és 1,2 m enllà
    pas(v, 1.0, gt=(10.0, 5.0), px=(0.2, -0.1))
    assert v.estat == VIGILANT
    assert pas(v, 2.0, gt=gt_mou, px=(0.2, -0.1))[1] is None
    assert pas(v, 2.9, gt=gt_mou, px=(0.2, -0.1))[1] is None      # 0,9 s
    assert v.estat == VIGILANT
    e, motiu = pas(v, 3.1, gt=gt_mou, px=(0.2, -0.1))              # 1,1 s
    assert e == pytest.approx(1.2)
    assert motiu is not None and 'error 1.20 m' in motiu
    assert v.estat == ALARMA


def test_error_intermitent_no_salta():
    v = preparat()
    for k in range(40):                             # 2 s alternant 1,2 m i 0,1 m cada 0,5 s
        dx = 1.2 if (k // 10) % 2 == 0 else 0.1
        assert pas(v, 1.0 + k * 0.05, gt=(10.0 + dx, 5.0), px=(0.2, -0.1))[1] is None


def test_xy_valid_fals_fa_saltar():
    v = preparat()
    pas(v, 1.0, gt=(10.0, 5.0), px=(0.2, -0.1), valid=False)
    _, motiu = pas(v, 2.1, gt=(10.0, 5.0), px=(0.2, -0.1), valid=False)
    assert motiu is not None and 'xy_valid False' in motiu


def test_visio_perduda_fa_saltar():
    v = preparat()
    pas(v, 1.0, gt=(10.0, 5.0), px=(0.2, -0.1), ev=(False, True, False))
    _, motiu = pas(v, 2.1, gt=(10.0, 5.0), px=(0.2, -0.1), ev=(False, True, False))
    assert motiu is not None and 'visió' in motiu


def test_desarmat_no_salta_mai():
    v = preparat()
    for k in range(60):                             # 3 s amb error enorme i sense visió, a terra
        assert pas(v, 1.0 + k * 0.05, gt=(50.0, 5.0), px=(0.2, -0.1), valid=False,
                   arm=ARMING_DISARMED, ev=None)[1] is None
    assert v.estat == PREPARAT


def test_vigilant_cec_dades_velles_fa_saltar():
    v = preparat()
    pas(v, 1.0, gt=(10.0, 5.0), px=(0.2, -0.1))
    # /ground_truth/pose deixa d'arribar a t = 1,0 s: l'última dada que tenim és bona (error 0)
    assert pas(v, 1.9, gt=(10.0, 5.0), px=(0.2, -0.1), t_gt=1.0)[1] is None   # 0,9 s d'edat
    _, motiu = pas(v, 2.1, gt=(10.0, 5.0), px=(0.2, -0.1), t_gt=1.0)          # 1,1 s d'edat
    assert motiu is not None and 'cec' in motiu


def test_alarma_un_sol_cop_i_torna_a_preparat_en_aterrar():
    v = preparat()
    gt_mou = (12.0, 5.0)
    pas(v, 1.0, gt=gt_mou, px=(0.2, -0.1))
    assert pas(v, 2.1, gt=gt_mou, px=(0.2, -0.1))[1] is not None
    assert pas(v, 2.2, gt=gt_mou, px=(0.2, -0.1))[1] is None      # no es repeteix
    assert v.estat == ALARMA
    pas(v, 20.0, gt=gt_mou, px=(0.2, -0.1), arm=ARMING_DISARMED)
    assert v.estat == PREPARAT
    assert v.offset == pytest.approx((9.8, 5.1))    # es manté el desplaçament de l'arrencada


def test_estadistica_nomes_armat():
    v = preparat()
    pas(v, 1.0, gt=(10.3, 5.0), px=(0.2, -0.1))     # 0,3 m
    pas(v, 1.1, gt=(10.0, 5.4), px=(0.2, -0.1))     # 0,4 m
    pas(v, 1.2, gt=(19.0, 5.0), px=(0.2, -0.1), arm=ARMING_DISARMED)   # a terra: no compta
    assert v.n == 2
    assert v.emax == pytest.approx(0.4)
    assert v.rms == pytest.approx(((0.09 + 0.16) / 2) ** 0.5)


# ---------------------------------------------------------------- alçada (B7, DIARI §26)

def preparat_z(**kw):
    """Preparat a terra amb alçada: real 0,10 m, PX4 -0,22 m -> desplaçament z +0,32 m."""
    v = Vigilant(**kw)
    pas(v, 0.0, gt=(10.0, 5.0), px=(0.2, -0.1), arm=ARMING_DISARMED, gz=0.10, pz=-0.22)
    return v


def test_error_vertical():
    assert error_vertical(2.0, 2.0, 0.0) == pytest.approx(0.0)
    assert error_vertical(0.47, 1.98 - 0.32, 0.32) == pytest.approx(1.51)   # cas b7c, t = 13 s
    assert error_vertical(2.41, 2.06, 0.0) == pytest.approx(0.35)           # el signe no compta


def test_alcada_fixa_desplacament_a_terra():
    v = preparat_z()
    assert v.estat == PREPARAT
    assert v.offset_z == pytest.approx(0.32)


def test_alcada_04_no_salta_06_si():
    v = preparat_z()
    for k in range(40):                              # 2 s amb 0,4 m d'error: per sota del límit
        assert pas(v, 1.0 + k * 0.05, gt=(10.0, 5.0), px=(0.2, -0.1),
                   gz=1.6, pz=1.68 + 0.32 - 0.32)[1] is None
    assert v.ez == pytest.approx(0.4)
    pas(v, 4.0, gt=(10.0, 5.0), px=(0.2, -0.1), gz=1.4, pz=1.68)   # 0,6 m (PX4 corregit 2,0)
    assert pas(v, 4.9, gt=(10.0, 5.0), px=(0.2, -0.1), gz=1.4, pz=1.68)[1] is None   # 0,9 s
    _, motiu = pas(v, 5.1, gt=(10.0, 5.0), px=(0.2, -0.1), gz=1.4, pz=1.68)          # 1,1 s
    assert motiu is not None and "alçada 0.60 m" in motiu
    assert v.estat == ALARMA


def test_alcada_desarmat_no_salta():
    v = preparat_z()
    for k in range(60):                              # error d'alçada gran, però a terra
        assert pas(v, 1.0 + k * 0.05, gt=(10.0, 5.0), px=(0.2, -0.1), arm=ARMING_DISARMED,
                   gz=0.1, pz=3.0)[1] is None


def test_sense_alcada_funciona_com_abans():
    v = preparat()                                   # preparat sense z (com els nodes antics)
    assert v.offset_z is None
    for k in range(60):
        assert pas(v, 1.0 + k * 0.05, gt=(10.0, 5.0), px=(0.2, -0.1), gz=0.0, pz=5.0)[1] is None
    assert v.ez is None and v.nz == 0


def test_estadistica_alcada_nomes_armat():
    v = preparat_z()
    pas(v, 1.0, gt=(10.0, 5.0), px=(0.2, -0.1), gz=2.0, pz=1.48)    # 0,2 m
    pas(v, 1.1, gt=(10.0, 5.0), px=(0.2, -0.1), gz=2.0, pz=1.98)    # 0,3 m
    pas(v, 1.2, gt=(10.0, 5.0), px=(0.2, -0.1), gz=0.0, pz=5.0, arm=ARMING_DISARMED)
    assert v.nz == 2
    assert v.ezmax == pytest.approx(0.3)
    assert v.rms_z == pytest.approx(((0.04 + 0.09) / 2) ** 0.5)



# ---------------------------------------------------------------- mode FDIR (Fita 5b)

from drone_slam_nav.vigilant_core import estimacio_ok  # noqa: E402
from drone_slam_nav.fdir_core import (ALARMA_GPS, ISOLAT, NOMINAL as FD_NOMINAL,  # noqa: E402
                                      RECUPERAT_SENSE_GPS, REINTEGRACIO, SOSPITA)

EV_VISIO = (True, True, False)       # ev_pos, ev_yaw, sense GPS (com la Fita 5a)
EV_GPS = (False, False, True)        # només GPS (vol amb GPS sa)
EV_AMBDOS = (True, True, True)       # visió + GPS (hot-standby)
EV_RES = (False, False, False)       # res


def pas_fdir(v, t, ev, fdir, arm=ARMING_ARMED, **kw):
    """Una volta del vigilant en mode FDIR amb flags `ev` i estat del detector `fdir`."""
    return v.actualitza(t, kw.get('gt', (0.0, 0.0)), t, kw.get('px', (0.0, 0.0)), True,
                        t, arm, ev, kw.get('gz'), kw.get('pz'), fdir_estat=fdir)


def test_estimacio_ok_sense_fdir_es_visio_ok():
    for flags in (EV_VISIO, EV_GPS, EV_AMBDOS, EV_RES, None):
        assert estimacio_ok(flags, False) == visio_ok(flags)


def test_estimacio_ok_amb_fdir():
    # GPS sa + FDIR en estats amb GPS -> vàlid (ev_yaw no cal, PRE_AUDITORIA C9)
    for estat in (FD_NOMINAL, SOSPITA, REINTEGRACIO):
        assert estimacio_ok(EV_GPS, True, estat)
        assert estimacio_ok(EV_AMBDOS, True, estat)
    # GPS però FDIR en ALARMA_GPS / ISOLAT / RECUPERAT / mut -> no vàlid
    for estat in (ALARMA_GPS, ISOLAT, RECUPERAT_SENSE_GPS, None):
        assert not estimacio_ok(EV_GPS, True, estat)
        assert not estimacio_ok(EV_AMBDOS, True, estat)
    # sense GPS: cal visió (ev_pos) fusionada
    assert estimacio_ok(EV_VISIO, True, FD_NOMINAL)
    assert not estimacio_ok(EV_RES, True, FD_NOMINAL)
    assert not estimacio_ok(None, True, FD_NOMINAL)


def preparat_fdir(**kw):
    v = Vigilant(fdir_mode=True, **kw)
    pas_fdir(v, 0.0, EV_GPS, FD_NOMINAL, arm=ARMING_DISARMED)
    pas_fdir(v, 0.05, EV_GPS, FD_NOMINAL)              # armat: PREPARAT -> VIGILANT
    return v


def test_fdir_vol_amb_gps_no_alarma():
    """Vol amb GPS sa i FDIR NOMINAL/SOSPITA: el vigilant no s'hi oposa (a diferència de
    la Fita 5a, on gnss_pos=True durant 1 s SÍ que fa ALARMA)."""
    v = preparat_fdir()
    for k in range(60):                              # 3 s: gnss_pos + FDIR sa -> res
        _, motiu = pas_fdir(v, 1.0 + k * 0.05, EV_GPS, FD_NOMINAL)
        assert motiu is None
        _, motiu = pas_fdir(v, 1.0 + k * 0.05, EV_AMBDOS, SOSPITA)
        assert motiu is None
    # contrast: el mateix vol SENSE mode FDIR salta (el comportament antic es conserva)
    v2 = preparat()
    for k in range(60):
        pas(v2, 1.0 + k * 0.05, gt=(10.0, 5.0), px=(0.2, -0.1), ev=EV_GPS)
    assert v2.estat == ALARMA


def test_fdir_transitoris_d_aillament_no_alarmen():
    """Seqüència d'aïllament real: NOMINAL -> ALARMA_GPS -> ISOLAT -> (ev_pos, no gnss)
    en < 1,5 s: el vigilant segueix VIGILANT."""
    v = preparat_fdir()
    assert v.estat == VIGILANT
    pas_fdir(v, 1.0, EV_GPS, FD_NOMINAL)
    pas_fdir(v, 1.1, EV_GPS, ALARMA_GPS)             # el detector aïlla el GPS
    for k in range(1, 20):                           # ~0,95 s d'ALARMA_GPS/ISOLAT: < 1,5 s
        _, motiu = pas_fdir(v, 1.1 + k * 0.05, EV_GPS, ALARMA_GPS)
        assert motiu is None
    pas_fdir(v, 2.05, EV_GPS, ISOLAT)
    _, motiu = pas_fdir(v, 2.10, EV_VISIO, ISOLAT)   # l'EKF2 ja viu de la visió
    assert motiu is None
    for k in range(40):                              # i es queda estable en visió
        _, motiu = pas_fdir(v, 2.15 + k * 0.05, EV_VISIO, RECUPERAT_SENSE_GPS)
        assert motiu is None
    assert v.estat == VIGILANT


def test_fdir_isolat_llarg_sense_visio_alarma():
    """ISOLAT però l'EKF2 no agafa la visió (ev_pos False): després de 1,5 s -> ALARMA."""
    v = preparat_fdir()
    for k in range(40):                              # 2 s amb gnss_pos i FDIR ALARMA_GPS
        pas_fdir(v, 1.0 + k * 0.05, EV_RES, ALARMA_GPS)
    assert v.estat == ALARMA
    assert 'FDIR' in v.motiu


def test_fdir_mut_amb_gps_alarma():
    """fdir_estat None (mut) + gnss_pos durant > 1,5 s -> ALARMA (vigilant cec)."""
    v = preparat_fdir()
    for k in range(30):                              # 1,5 s: encara no (> 1,5 estricte)
        _, motiu = pas_fdir(v, 1.0 + k * 0.05, EV_GPS, None)
        assert motiu is None
    _, motiu = pas_fdir(v, 1.0 + 31 * 0.05, EV_GPS, None)
    assert motiu is not None and v.estat == ALARMA


def test_fdir_ev_pos_sense_ev_yaw_es_ok():
    """En mode FDIR, ev_pos sense ev_yaw i sense GPS és vàlid (C9)."""
    v = preparat_fdir()
    for k in range(60):
        _, motiu = pas_fdir(v, 1.0 + k * 0.05, (True, False, False), ISOLAT)
        assert motiu is None
    assert v.estat == VIGILANT


def test_fdir_regla_alcada_continua():
    """El límit d'alçada de 0,5 m segueix saltant en mode FDIR."""
    v = Vigilant(fdir_mode=True)
    pas_fdir(v, 0.0, EV_GPS, FD_NOMINAL, arm=ARMING_DISARMED,
             gt=(10.0, 5.0), px=(0.2, -0.1), gz=0.10, pz=-0.22)   # desplaçament z +0,32
    for k in range(30):                              # error z 0,60 m durant > 1 s armat
        pas_fdir(v, 1.0 + k * 0.05, EV_GPS, FD_NOMINAL,
                 gt=(10.0, 5.0), px=(0.2, -0.1), gz=1.4, pz=1.68)
    assert v.estat == ALARMA and 'alçada' in v.motiu


def test_sense_arguments_el_vigilant_es_el_de_sempre():
    """Vigilant() sense els arguments nous: la regla de visió és la de la Fita 5a."""
    v = preparat()
    for k in range(30):
        pas(v, 1.0 + k * 0.05, gt=(10.0, 5.0), px=(0.2, -0.1), ev=EV_GPS)
    assert v.estat == ALARMA
    assert 'FDIR' not in v.motiu                     # text del motiu idèntic a l'antic
