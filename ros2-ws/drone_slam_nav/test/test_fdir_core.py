"""Tests del nucli FDIR del GPS (fdir_core.py). Sense ROS: el temps és un número.

Les sèries de residus dels tests de falsos positius són SINTÈTIQUES (gaussianes amb llavor)
reescalades per reproduir les xifres MESURADES a la Fita 5a: q5 (959 mostres, sigmaN 0,064 /
sigmaE 0,055, màxim 2D 0,284 m) i epica (1631 mostres, RMS 2D 0,087 m, màxim 0,257 m).
"""
import math
import os
import random
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))

from drone_slam_nav.fdir_core import (ALARMA_GPS, EPS_T, Fdir, FinestraTemporal,  # noqa: E402
                                      BufferGps, INTERP_ESPERA, INTERP_OK, INTERP_PERDUT,
                                      SEQ_ENVIANT, SEQ_MARGE, SEQ_OBERTA, SEQ_REPOS,
                                      SequenciaAillament, ISOLAT, MOTIU_R1_GAP, MOTIU_R1_SALUT,
                                      MOTIU_R2_SALT, MOTIU_R3_DERIVA, NOMINAL,
                                      NIS_SALT, RECUPERAT_SENSE_GPS, REINTEGRACIO,
                                      SOSPITA, PersistenciaTemps, gps_sa,
                                      llindar_chi2_2, nis_2d, residu_ne)

GPS_SA = (3, 10, 0.9)        # fix_type, sats, eph d'un GPS sa
GPS_MALALT = (0, 3, 100.0)   # fix_type 0, sats 3, eph 100 m (inhibidor)


def volta(f, t, gps=GPS_SA, residu=(0.0, 0.0)):
    """Un pas complet: mostra GPS + residu + tick, com faria el node."""
    f.mostra_gps(t, *gps)
    if residu is not None:
        f.mostra_residu(t, *residu)
    return f.tick(t)


def serie_sana(f, t0, durada, hz):
    """Alimenta el detector amb dades sanes durant `durada` s a `hz` Hz. Retorna t final."""
    dt = 1.0 / hz
    n = int(round(durada * hz))
    for k in range(n):
        volta(f, t0 + k * dt)
    return t0 + n * dt


def sorb_gaussia(n, sig_n, sig_e, max_2d, llavor=5):
    """n residus gaussians reescalats perquè el màxim 2D sigui exactament max_2d."""
    rng = random.Random(llavor)
    pts = [(rng.gauss(0, sig_n), rng.gauss(0, sig_e)) for _ in range(n)]
    m = max(math.hypot(*p) for p in pts)
    return [(p[0] * max_2d / m, p[1] * max_2d / m) for p in pts]


def ataca(f, t_atac, hz, durada, residu_fn, gps=GPS_SA):
    """Envia mostres durant `durada` s des de t_atac amb residu_fn(tau) -> (rn, re).

    Retorna (t_sospita_rel, t_alarma_rel, motiu): instants relatius a t_atac.
    """
    dt = 1.0 / hz
    t_sos = t_al = None
    motiu = ''
    for k in range(int(round(durada * hz)) + 1):
        t = t_atac + k * dt
        volta(f, t, gps=gps, residu=residu_fn(k * dt))
        if f.estat == SOSPITA and t_sos is None:
            t_sos = k * dt
        if f.estat == ALARMA_GPS and t_al is None:
            t_al, motiu = k * dt, f.motiu
    return t_sos, t_al, motiu


def ataca_silenci(f, t_atac, durada, tick_hz=50.0):
    """Deixa d'arribar GPS i residus a t_atac; només tick() a tick_hz. Retorna t_alarma rel."""
    dt = 1.0 / tick_hz
    for k in range(1, int(round(durada * tick_hz)) + 1):
        t = t_atac + k * dt
        f.tick(t)
        if f.estat == ALARMA_GPS:
            return k * dt
    return None


# ---------------------------------------------------------------- funcions soltes

def test_residu_i_nis():
    assert residu_ne((1.0, 2.0), (0.7, 1.9)) == pytest.approx((0.3, 0.1))
    assert nis_2d(0.367, 0.0) == pytest.approx(5.99, abs=0.01)      # llindar de sospita
    assert nis_2d(0.284, 0.0) == pytest.approx(3.58, abs=0.01)      # màxim mesurat (q5)


def test_llindar_chi2():
    assert llindar_chi2_2(0.05) == pytest.approx(5.99, abs=0.01)
    assert llindar_chi2_2(1e-4) == pytest.approx(18.42, abs=0.01)


def test_gps_sa():
    assert gps_sa(3, 10, 0.9, 3.0) and gps_sa(5, 20, 3.0, 3.0)
    assert not gps_sa(2, 10, 0.9, 3.0)     # sense fix 3D
    assert not gps_sa(3, 5, 0.9, 3.0)      # poques satèl·lits
    assert not gps_sa(3, 10, 3.1, 3.0)     # eph massa gran
    assert not gps_sa(3, 10, math.inf, 3.0)


# ---------------------------------------------------------------- utilitats de temps

def test_persistencia_temps():
    p = PersistenciaTemps(0.3)
    assert not p.actualitza(True, 0.0)
    assert not p.actualitza(True, 0.29)
    assert p.actualitza(True, 0.3)                    # >= (inclou l'exacte)
    p.actualitza(False, 0.4)
    assert not p.actualitza(True, 0.5)                # reiniciat
    assert not p.actualitza(True, 0.79)
    assert p.actualitza(True, 0.8)


def test_finestra_purga_per_temps():
    w = FinestraTemporal(1.0, 0.9)
    for k in range(15):                                # 15 mostres a 10 Hz (1,5 s)
        w.afegeix(k * 0.1, 1.0)
    t0, t1 = w._mostres[0][0], w._mostres[-1][0]
    assert t1 - t0 <= 1.0 and len(w._mostres) == 10    # (t-1, t]: 10 mostres a 10 Hz
    assert w.mitjana() == pytest.approx(1.0)


def test_finestra_plena_a_10_hz_i_31_hz():
    for hz in (10.0, 31.25):
        w = FinestraTemporal(1.0, 0.9)
        dt = 1.0 / hz
        w.afegeix(0.0, 1.0)
        assert not w.plena()                           # 1 mostra mai no és plena
        for k in range(1, int(1.5 * hz)):
            w.afegeix(k * dt, 1.0)
        assert w.plena()                               # finestra plena: 0,9 / 0,992 s
        assert w.amplada() == pytest.approx(dt * (len(w._mostres) - 1))


def test_finestra_una_mostra_mai_plena():
    w = FinestraTemporal(1.0, 0.9)
    w.afegeix(5.0, 3.0)
    assert not w.plena() and w.amplada() == 0.0 and w.mitjana() == 3.0
    w.buida()
    assert w.mitjana() is None and not w.plena()


def test_finestra_min_amplada_per_defecte_075():
    """Amb el defecte (0,75 s), 9 mostres a 10 Hz (amplada 0,8) ja omplen la finestra."""
    w = FinestraTemporal(1.0)
    for k in range(8):
        w.afegeix(k * 0.1, 1.0)
    assert not w.plena()                          # amplada 0,7 < 0,75
    w.afegeix(0.8, 1.0)
    assert w.plena()                              # amplada 0,8 >= 0,75


def test_finestra_forat_reinicia_la_plenitud():
    """Després d'un forat > T sense mostres, UNA sola mostra fresca NO és plena."""
    w = FinestraTemporal(1.0)
    for k in range(15):
        w.afegeix(k * 0.1, 1.0)
    assert w.plena()
    w.afegeix(3.0, 50.0)                          # forat de 1,6 s: tot el passat s'ha purgat
    assert not w.plena() and len(w._mostres) == 1


# ---------------------------------------------------------------- falsos positius

@pytest.mark.parametrize('hz', [10.0, 31.25])
def test_zero_falsos_positius_q5(hz):
    """Sèrie sintètica amb les xifres mesurades q5: màxim 2D 0,284 m -> NIS màx 3,58."""
    pts = sorb_gaussia(959, 0.064, 0.055, 0.284, llavor=5)
    f = Fdir()
    nis_max = 0.0
    for k, (rn, re) in enumerate(pts):
        volta(f, k / hz, residu=(rn, re))
        nis_max = max(nis_max, f.nis)
        assert f.estat == NOMINAL
    assert nis_max <= 3.58 + 0.05
    assert f.historial == []


@pytest.mark.parametrize('hz', [10.0, 31.25])
def test_zero_falsos_positius_epica(hz):
    """Sèrie sintètica amb les xifres mesurades èpica: RMS 0,087 m, màxim 0,257 m."""
    pts = sorb_gaussia(1631, 0.087, 0.087, 0.257, llavor=7)
    f = Fdir()
    nis_max = 0.0
    for k, (rn, re) in enumerate(pts):
        volta(f, k / hz, residu=(rn, re))
        nis_max = max(nis_max, f.nis)
        assert f.estat == NOMINAL
    assert nis_max <= 2.94 + 0.05
    assert f.historial == []


@pytest.mark.parametrize('hz', [10.0, 31.25])
def test_glitch_una_mostra_no_alarma(hz):
    """Glitch d'1 mostra de 2,0 m (NIS 177,8): SOSPITA, mai ALARMA, torna a NOMINAL ~1 s."""
    f = Fdir()
    t = serie_sana(f, 0.0, 3.0, hz)
    dt = 1.0 / hz
    volta(f, t, residu=(2.0, 0.0))
    assert f.estat == SOSPITA
    t_glitch = t
    t_nominal = None
    for k in range(1, int(2.5 * hz)):
        volta(f, t_glitch + k * dt)
        assert f.estat != ALARMA_GPS
        if f.estat == NOMINAL and t_nominal is None:
            t_nominal = k * dt - dt            # temps des de la 1a mostra sana
    assert t_nominal == pytest.approx(1.0, abs=dt)


# ---------------------------------------------------------------- atacs i detecció

@pytest.mark.parametrize('hz,esperat', [(10.0, 0.30), (31.25, 0.32)])
def test_jamming_per_salut(hz, esperat):
    """fix_type 0 / eph 100 / sats 3: SOSPITA a la 1a mostra dolenta, R1_SALUT als 0,3 s."""
    f = Fdir()
    t = serie_sana(f, 0.0, 3.0, hz)
    t_sos, t_al, motiu = ataca(f, t, hz, 1.0, lambda tau: (0.0, 0.0), gps=GPS_MALALT)
    assert t_sos == pytest.approx(0.0, abs=1.0 / hz)
    assert t_al == pytest.approx(esperat, abs=1e-6 if hz == 10.0 else 0.02)
    assert motiu == MOTIU_R1_SALUT


@pytest.mark.parametrize('gps_hz', [10.0, 31.25])
def test_jamming_per_silenci(gps_hz):
    """Deixen d'arribar mostres: R1_GAP als 0,30 s de l'última (±1 tick de 50 Hz)."""
    f = Fdir()
    t = serie_sana(f, 0.0, 3.0, gps_hz)
    t_al = ataca_silenci(f, t - 1.0 / gps_hz, 1.5)   # t_atac = instant de l'ultima mostra
    assert t_al == pytest.approx(0.30, abs=0.02 + 1e-6)
    assert f.motiu == MOTIU_R1_GAP


def test_gap_no_dispara_abans_del_primer_gps():
    f = Fdir()
    for k in range(200):                            # 4 s de ticks sense cap mostra GPS
        assert f.tick(k * 0.02) == NOMINAL


@pytest.mark.parametrize('hz,esperat', [(10.0, 0.30), (31.25, 0.32)])
@pytest.mark.parametrize('salt', [10.0, 3.5])
def test_step_r2_salt(hz, esperat, salt):
    """Salt de posició constant: SOSPITA a la 1a mostra, R2_SALT als 0,30/0,32 s."""
    f = Fdir()
    t = serie_sana(f, 0.0, 3.0, hz)
    t_sos, t_al, motiu = ataca(f, t, hz, 1.0, lambda tau: (salt, 0.0))
    assert t_sos == pytest.approx(0.0, abs=1.0 / hz)
    assert t_al == pytest.approx(esperat, abs=1e-6 if hz == 10.0 else 0.02)
    assert motiu == MOTIU_R2_SALT


def test_drift_040_a_10_hz():
    """Deriva 0,40 m/s: SOSPITA a 1,0 s (a 0,9 s el residu 0,36 m encara és < 0,367 m)."""
    f = Fdir()
    t = serie_sana(f, 0.0, 3.0, 10.0)
    t_sos, t_al, motiu = ataca(f, t, 10.0, 3.0, lambda tau: (0.4 * tau, 0.0))
    assert t_sos == pytest.approx(1.0, abs=0.1)
    assert motiu == MOTIU_R3_DERIVA
    assert t_al == pytest.approx(1.5, abs=1e-6)         # residu 0,60 m a 1,5 s


def test_drift_040_a_31_25_hz():
    f = Fdir()
    t = serie_sana(f, 0.0, 3.0, 31.25)
    t_sos, t_al, motiu = ataca(f, t, 31.25, 3.0, lambda tau: (0.4 * tau, 0.0))
    assert t_sos == pytest.approx(0.93, abs=0.05)
    assert motiu == MOTIU_R3_DERIVA
    assert 1.5 <= t_al <= 1.7


@pytest.mark.parametrize('pendent,limit', [(0.30, 2.0), (0.50, 1.4)])
def test_drift_altres_pendents(pendent, limit):
    f = Fdir()
    t = serie_sana(f, 0.0, 3.0, 10.0)
    _, t_al, motiu = ataca(f, t, 10.0, 3.0, lambda tau: (pendent * tau, 0.0))
    assert motiu == MOTIU_R3_DERIVA
    assert t_al < limit


def test_forat_de_residus_i_mostra_alta_no_alarma():
    """Forat d'1,5 s sense residus (GPS sa continua) + UNA mostra de 0,45 m (NIS 9):
    SOSPITA però NO ALARMA_GPS (la finestra torna a començar; una mostra sola no és R3)."""
    f = Fdir()
    t = serie_sana(f, 0.0, 3.0, 10.0)
    for k in range(15):                            # 1,5 s: arriba GPS però cap residu
        f.mostra_gps(t + k * 0.1, *GPS_SA)
        f.tick(t + k * 0.1)
        assert f.estat == NOMINAL
    t += 1.5
    volta(f, t, residu=(0.45, 0.0))
    assert f.estat == SOSPITA
    for k in range(1, 20):                         # 2 s de residus sans: mai ALARMA
        volta(f, t + k * 0.1)
        assert f.estat != ALARMA_GPS


def test_drift_amb_jitter_i_mostra_perduda():
    """Drift 0,40 m/s a 10 Hz amb jitter determinista de +-10 ms i una mostra perduda
    dins la finestra: R3_DERIVA entre 1,40 i 1,65 s (l'amplada baixa de 0,9 -> cal el 0,75)."""
    rng = random.Random(3)
    f = Fdir()
    t = serie_sana(f, 0.0, 3.0, 10.0)
    t_al = motiu = None
    for k in range(31):
        if k == 14:                                # una mostra perduda (tau ~1,4 s)
            continue
        tau = k * 0.1 + rng.uniform(-0.01, 0.01)
        volta(f, t + tau, residu=(0.4 * tau, 0.0))
        if f.estat == ALARMA_GPS and t_al is None:
            t_al, motiu = tau, f.motiu
    assert motiu == MOTIU_R3_DERIVA
    assert 1.40 <= t_al <= 1.65


# ---------------------------------------------------------------- equivalència de freqüències

def _temps_deteccio(hz, atac):
    """(t_deteccio, motiu) per a un tipus d'atac a la freqüència donada."""
    f = Fdir()
    t = serie_sana(f, 0.0, 3.0, hz)
    if atac == 'salut':
        _, t_al, motiu = ataca(f, t, hz, 1.0, lambda tau: (0.0, 0.0), gps=GPS_MALALT)
    elif atac == 'gap':
        t_al, motiu = ataca_silenci(f, t - 1.0 / hz, 1.5), MOTIU_R1_GAP
    elif atac == 'step10':
        _, t_al, motiu = ataca(f, t, hz, 1.0, lambda tau: (10.0, 0.0))
    elif atac == 'step35':
        _, t_al, motiu = ataca(f, t, hz, 1.0, lambda tau: (3.5, 0.0))
    else:                                            # drift 0.40
        _, t_al, motiu = ataca(f, t, hz, 3.0, lambda tau: (0.4 * tau, 0.0))
    return t_al, motiu


@pytest.mark.parametrize('atac', ['salut', 'gap', 'step10', 'step35', 'drift'])
def test_deteccio_independent_de_la_frequencia(atac):
    """El detector és per temps: |t(10 Hz) - t(31,25 Hz)| <= ~1 període de mostreig."""
    t10, m10 = _temps_deteccio(10.0, atac)
    t31, m31 = _temps_deteccio(31.25, atac)
    assert m10 == m31
    assert abs(t10 - t31) <= 0.045


# ---------------------------------------------------------------- màquina d'estats

def _porta_a_alarma(f):
    """Porta el detector fins a ALARMA_GPS amb un step a 10 Hz. Retorna l'instant."""
    t = serie_sana(f, 0.0, 3.0, 10.0)
    ataca(f, t, 10.0, 1.0, lambda tau: (10.0, 0.0))
    assert f.estat == ALARMA_GPS
    return f.t_alarma


def test_confirma_aillament_nomes_des_d_alarma():
    f = Fdir()
    assert f.confirma_aillament(0.0) == NOMINAL       # no fa res fora d'ALARMA_GPS
    _porta_a_alarma(f)
    f.confirma_aillament(10.0)
    assert f.estat == ISOLAT and f.t_isolat == 10.0


def test_isolat_a_recuperat_nomes_amb_ev_pos_sense_gnss():
    f = Fdir()
    _porta_a_alarma(f)
    f.confirma_aillament(10.0)
    f.actualitza_flags(10.1, cs_gnss_pos=True, cs_ev_pos=True)    # encara fusiona GPS: no
    assert f.estat == ISOLAT
    f.actualitza_flags(10.2, cs_gnss_pos=False, cs_ev_pos=False)  # res fusionant: no
    assert f.estat == ISOLAT
    f.actualitza_flags(10.3, cs_gnss_pos=False, cs_ev_pos=True)
    assert f.estat == RECUPERAT_SENSE_GPS and f.t_recuperat == 10.3


def test_recuperat_sense_reintegracio_per_defecte():
    """Sense allow_reintegration, 60 s de GPS perfecte no mouen RECUPERAT_SENSE_GPS."""
    f = Fdir()
    _porta_a_alarma(f)
    f.confirma_aillament(10.0)
    f.actualitza_flags(10.1, cs_gnss_pos=False, cs_ev_pos=True)
    t = serie_sana(f, 11.0, 60.0, 10.0)
    assert f.estat == RECUPERAT_SENSE_GPS
    f.tick(t + 1.0)
    assert f.estat == RECUPERAT_SENSE_GPS


def test_reintegracio_despres_de_10_s_impecables():
    f = Fdir(allow_reintegration=True)
    _porta_a_alarma(f)
    f.confirma_aillament(10.0)
    f.actualitza_flags(10.1, cs_gnss_pos=False, cs_ev_pos=True)
    # 9,9 s impecables: encara no; després de 10,0 s: REINTEGRACIO
    t = serie_sana(f, 11.0, 9.9, 10.0)
    assert f.estat == RECUPERAT_SENSE_GPS
    # una mostra amb NIS >= 3 reinicia el compte
    volta(f, t, residu=(0.3, 0.0))
    assert f.estat == RECUPERAT_SENSE_GPS
    t = serie_sana(f, t + 0.1, 10.2, 10.0)   # 10,0 s seguits despres del reinici
    assert f.estat == REINTEGRACIO
    f.confirma_reintegracio(t + 0.1)
    assert f.estat == NOMINAL and f.motiu == ''
    assert f.finestra.plena() is False               # finestres reiniciades


def test_historial_registra_transicions():
    f = Fdir()
    t = serie_sana(f, 0.0, 3.0, 10.0)
    ataca(f, t, 10.0, 1.0, lambda tau: (10.0, 0.0))
    f.confirma_aillament(f.t_alarma + 0.05)
    f.actualitza_flags(f.t_alarma + 0.1, cs_gnss_pos=False, cs_ev_pos=True)
    cami = [(h[1], h[2]) for h in f.historial]
    assert (NOMINAL, SOSPITA) in cami
    assert (SOSPITA, ALARMA_GPS) in cami
    assert (ALARMA_GPS, ISOLAT) in cami and (ISOLAT, RECUPERAT_SENSE_GPS) in cami
    motius = {h[2]: h[3] for h in f.historial}
    assert motius[ALARMA_GPS] == MOTIU_R2_SALT
    assert all(h[0] <= f.historial[-1][0] for h in f.historial)


# ---------------------------------------------------------------- BufferGps (alineació temporal)

def _buffer_recta(hz=31.25, n=40, v=0.7):
    """GPS d'un dron que va cap al nord a v m/s: n(t) = v·t, e = 2."""
    b = BufferGps()
    for k in range(n):
        t = k / hz
        b.afegeix(t, v * t, 2.0)
    return b


def test_buffer_interpola_entre_dues_mostres():
    b = _buffer_recta()
    estat, (n, e) = b.interpola(0.5)              # entre la mostra 15 (0,48) i la 16 (0,512)
    assert estat == INTERP_OK
    assert n == pytest.approx(0.35, abs=1e-9)     # recta exacta: cap error d'alineació
    assert e == pytest.approx(2.0)


def test_buffer_mostra_exacta():
    b = _buffer_recta()
    assert b.interpola(0.32) == (INTERP_OK, (pytest.approx(0.224), 2.0))


def test_buffer_no_extrapola_endavant():
    b = _buffer_recta(n=10)                       # última mostra a t = 0,288
    assert b.interpola(0.30) == (INTERP_ESPERA, None)
    b.afegeix(0.32, 0.224, 2.0)                   # arriba el GPS següent: ja es pot
    assert b.interpola(0.30)[0] == INTERP_OK


def test_buffer_buit_espera():
    assert BufferGps().interpola(1.0) == (INTERP_ESPERA, None)


def test_buffer_massa_vell_es_perd():
    b = BufferGps(durada_s=1.0)
    for k in range(100):
        b.afegeix(k * 0.032, 0.0, 0.0)            # 3,2 s: només es guarda l'últim segon
    assert b.interpola(0.5) == (INTERP_PERDUT, None)
    assert b.interpola(3.0)[0] == INTERP_OK


def test_buffer_no_interpola_a_traves_dun_forat():
    b = BufferGps(max_forat_s=0.15)
    b.afegeix(0.0, 0.0, 0.0)
    b.afegeix(0.032, 0.0, 0.0)
    b.afegeix(1.0, 10.0, 0.0)                     # 0,97 s de silenci i un salt de 10 m
    assert b.interpola(0.5) == (INTERP_PERDUT, None)
    assert b.interpola(0.02)[0] == INTERP_OK


def test_buffer_ignora_mostres_que_no_avancen():
    b = BufferGps()
    assert b.afegeix(1.0, 0.0, 0.0)
    assert not b.afegeix(1.0, 5.0, 5.0)
    assert not b.afegeix(0.9, 5.0, 5.0)
    assert len(b) == 1


def test_residu_alineat_no_veu_el_moviment():
    """A 1,5 m/s, fer servir l'últim GPS en comptes d'interpolar donaria fins a 0,05 m falsos."""
    b = _buffer_recta(v=1.5)
    t = 0.495
    _, (n, e) = b.interpola(t)
    rn, re = residu_ne((n, e), (1.5 * t, 2.0))    # el LiDAR veu el dron on és de debò
    assert math.hypot(rn, re) < 1e-9


# ---------------------------------------------------------------- SequenciaAillament (C1)

def test_sequencia_no_fa_res_en_repos():
    s = SequenciaAillament()
    assert s.estat == SEQ_REPOS
    assert s.tick(0.0) == (False, False)
    assert not s.ack(0.0, True)                   # un ACK sense haver demanat res no val
    assert not s.porta_oberta


def test_sequencia_envia_cada_50_ms_amb_la_porta_tancada():
    s = SequenciaAillament(periode_cmd_s=0.05, marge_ack_s=0.03)
    s.inicia(10.0)
    enviats = []
    for k in range(31):                           # 0,30 s a 100 Hz, sense cap ACK
        t = 10.0 + k * 0.01
        envia, obre = s.tick(t)
        assert not obre
        if envia:
            enviats.append(round(t - 10.0, 2))
    assert enviats == [0.0, 0.05, 0.1, 0.15, 0.2, 0.25, 0.3]
    assert s.estat == SEQ_ENVIANT and not s.porta_oberta and s.n_cmd == 7


def test_sequencia_obre_30_ms_despres_de_lack_i_mai_abans():
    s = SequenciaAillament(periode_cmd_s=0.05, marge_ack_s=0.03)
    s.inicia(0.0)
    assert s.tick(0.0) == (True, False)
    assert s.ack(0.012, True)                     # ACK als 12 ms
    assert s.estat == SEQ_MARGE and not s.porta_oberta
    assert s.tick(0.02) == (False, False)         # 8 ms després de l'ACK: encara no
    assert s.tick(0.04) == (False, False)         # 28 ms: encara no
    assert s.tick(0.042) == (False, True)         # 30 ms: obrir, UN sol cop
    assert s.tick(0.05) == (False, False)
    assert s.estat == SEQ_OBERTA and s.porta_oberta
    assert s.t_ack == 0.012 and s.t_porta == 0.042 and s.n_cmd == 1


def test_sequencia_ack_vell_latched_no_obre():
    """Un ACK que arriba després d'inicia() però abans d'enviar cap ordre és d'un altre."""
    s = SequenciaAillament()
    s.inicia(0.0)
    assert not s.ack(0.0, True)
    assert s.estat == SEQ_ENVIANT


def test_sequencia_ack_rebutjat_segueix_enviant():
    s = SequenciaAillament()
    s.inicia(0.0)
    s.tick(0.0)
    assert not s.ack(0.01, False)
    assert s.estat == SEQ_ENVIANT and s.n_rebutjos == 1
    assert s.tick(0.05) == (True, False)
    assert s.ack(0.06, True)


def test_sequencia_ack_perdut_costa_un_periode():
    s = SequenciaAillament(periode_cmd_s=0.05, marge_ack_s=0.03)
    s.inicia(0.0)
    s.tick(0.0)                                   # 1a ordre: el seu ACK es perd
    assert s.tick(0.05) == (True, False)          # 2a ordre
    s.ack(0.06, True)
    assert s.tick(0.09) == (False, True)          # 0,09 s en total en comptes de 0,04
    assert s.n_cmd == 2


def test_sequencia_inicia_dos_cops_no_reinicia():
    s = SequenciaAillament()
    s.inicia(0.0)
    s.tick(0.0)
    s.ack(0.01, True)
    s.inicia(0.02)                                # una segona alarma no torna enrere
    assert s.estat == SEQ_MARGE and s.t_inici == 0.0


# ---------------------------------------------------------------- residu sense tendència i R4

from drone_slam_nav.fdir_core import MOTIU_R4_ABSOLUT  # noqa: E402


def _fdir_net():
    """El detector tal com el configura fdir_node."""
    return Fdir(t_base_s=6.0, t_base_marge_s=1.5, r_abs_m=0.75)


def _corre(f, residu, t_fi, hz=10.0, t0=0.0):
    """Passa residu(t) -> (rn, re) pel detector fins a t_fi; torna [(t, estat)] dels canvis."""
    canvis, prev, k = [], f.estat, 0
    while True:
        t = t0 + k / hz
        if t > t_fi + 1e-9:
            return canvis
        f.mostra_gps(t, 3, 10, 0.9)
        f.mostra_residu(t, *residu(t))
        if f.estat != prev:
            canvis.append((round(t, 3), f.estat))
            prev = f.estat
        k += 1


def _error_lidar(t):
    """Error lent com el MESURAT al vol de control: puja a 0,45 m a 0,03 m/s i torna."""
    return (min(0.03 * t, 0.45, max(0.0, 0.45 - 0.03 * (t - 30.0))), 0.0)


def test_error_lent_del_lidar_fa_sospita_amb_el_residu_cru():
    canvis = _corre(Fdir(), _error_lidar, 50.0)
    assert SOSPITA in [e for _, e in canvis]            # 0,45 m -> NIS 9: el que va passar


def test_error_lent_del_lidar_no_molesta_sense_tendencia():
    f = _fdir_net()
    assert _corre(f, _error_lidar, 50.0) == []          # ni una sospita
    assert f.estat == NOMINAL


def test_la_base_no_es_resta_fins_que_te_2_s_de_dades():
    f = _fdir_net()
    _corre(f, lambda t: (0.10, 0.0), 3.4)               # base [t-6, t-1,5] abasta < 2 s
    assert f.base == (0.0, 0.0) and f.nis == pytest.approx(nis_2d(0.10, 0.0))
    _corre(f, lambda t: (0.10, 0.0), 6.0, t0=3.5)
    assert f.base[0] == pytest.approx(0.10) and f.nis == pytest.approx(0.0, abs=1e-9)


@pytest.mark.parametrize('salt', [10.0, 3.5, -3.5])
def test_salt_sense_tendencia_alarma_als_030_s(salt):
    f = _fdir_net()
    canvis = _corre(f, lambda t: (0.3 + (salt if t >= 20.0 else 0.0), 0.2), 21.0)
    assert canvis[-1] == (20.3, ALARMA_GPS) and f.motiu == MOTIU_R2_SALT


@pytest.mark.parametrize('previ', [(0.0, 0.0), (0.40, 0.0), (-0.40, 0.0), (0.0, 0.40)])
def test_deriva_040_sense_tendencia_no_depen_de_lerror_previ_del_lidar(previ):
    """Amb el residu cru, un error previ de 0,40 m avança o endarrereix l'alarma (calculat
    amb el vol de control: de 0,65 a 2,35 s). Sense tendència, sempre 1,5 s."""
    f = _fdir_net()

    def residu(t):
        k = min(1.0, t / 14.0)                           # l'error del LiDAR creix a poc a poc
        return (k * previ[0] + (0.40 * (t - 20.0) if t >= 20.0 else 0.0), k * previ[1])

    canvis = _corre(f, residu, 23.0)
    estats = dict((e, t) for t, e in reversed(canvis))
    assert estats[ALARMA_GPS] == pytest.approx(21.5, abs=0.11)
    assert 20.8 <= estats[SOSPITA] <= 21.1
    assert f.motiu == MOTIU_R3_DERIVA


def test_deriva_molt_lenta_la_para_r4():
    """0,05 m/s: el residu net queda a 0,05 · 3,75 = 0,19 m (NIS 1,6) i R3 no la veu mai;
    R4 salta quan el residu cru fa 1 s que passa de 0,75 m (15 s de deriva + 1 s)."""
    f = _fdir_net()
    canvis = _corre(f, lambda t: (0.05 * max(0.0, t - 10.0), 0.0), 40.0)
    assert canvis == [(pytest.approx(26.1, abs=0.11), ALARMA_GPS)]
    assert f.motiu == MOTIU_R4_ABSOLUT
    assert f.r_abs > 0.75


def test_glitch_de_10_m_duna_mostra_no_dispara_r4():
    f = _fdir_net()
    canvis = _corre(f, lambda t: ((10.0 if abs(t - 20.0) < 1e-6 else 0.05), 0.0), 30.0)
    assert [e for _, e in canvis] == [SOSPITA, NOMINAL]


def test_r4_desactivada_per_defecte():
    f = Fdir(t_base_s=6.0)                              # sense r_abs_m
    assert _corre(f, lambda t: (0.05 * max(0.0, t - 10.0), 0.0), 40.0) == []


def test_glitch_duna_mostra_sense_tendencia_no_alarma():
    f = _fdir_net()
    canvis = _corre(f, lambda t: ((2.0 if abs(t - 20.0) < 1e-6 else 0.05), 0.0), 30.0)
    assert [e for _, e in canvis] == [SOSPITA, NOMINAL]


@pytest.mark.parametrize('persist, mostres', [(0.30, 5), (0.25, 4)])
def test_persistencia_de_r2_amb_jitter_de_10_hz(persist, mostres):
    """Mostres cada 99,5 ms (jitter real): 3 intervals = 0,2985 s < 0,30 s -> cal una 5a
    mostra (mesurat en vol: 467 ms). Amb 0,25 s, sempre la 4a."""
    f = Fdir(t_persist_s=persist, t_base_s=6.0, r_abs_m=0.75)
    n = 0
    for k in range(400):
        t = k * 0.0995
        f.mostra_gps(t, 3, 10, 0.9)
        salt = t >= 20.0
        f.mostra_residu(t, 10.0 if salt else 0.02, 0.0)
        n += int(salt)
        if f.estat == ALARMA_GPS:
            break
    assert n == mostres and f.motiu == MOTIU_R2_SALT
