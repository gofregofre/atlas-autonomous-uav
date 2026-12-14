"""Jutge de la Fase 5b: cronologia d'un atac al GPS i estadístiques. Funcions pures, sense ROS.

El node fdir_monitor hi apunta el que VEU ARRIBAR (amb el seu propi rellotge, en segons) i
en acabar en treu les xifres del veredicte:

  inici de l'atac   el diu l'atacant (/gps_attack/status, 10 Hz) amb el temps de simulació:
                    inici = arribada - (t_sim - t_attack). Així l'error no és el període de
                    100 ms de l'estat sinó el d'una mostra de GPS (~33 ms).
  dt_sospita        inici -> primer SOSPITA posterior
  dt_det            inici -> primer ALARMA_GPS posterior         (temps de DETECCIÓ)
  dt_porta          ALARMA_GPS -> porta EV oberta
  dt_gnss_fora      ALARMA_GPS -> cs_gnss_pos passa de True a False   } tòpic a 5 Hz: el
  dt_ev             ALARMA_GPS -> cs_ev_pos passa de False a True     } valor vist pot dur
  dt_total          inici -> cs_ev_pos True                             fins a +200 ms de més
  falses            entrades a SOSPITA / ALARMA_GPS ABANS de l'inici de l'atac (o totes, si no
                    hi ha hagut atac): falsos positius. L'inici té una incertesa de TOL_INICI
                    (0,10 s): per això dt_sospita pot sortir lleugerament negatiu.
"""
import math

SOSPITA = 'SOSPITA'
ALARMA_GPS = 'ALARMA_GPS'
# Incertesa de l'inici de l'atac vist pel jutge (s): l'estat de l'atacant i el del FDIR viatgen
# per camins diferents. Mesurat a terra amb un salt: el SOSPITA va arribar 22 ms "abans" de
# l'inici calculat. Un estat dins d'aquest marge abans de l'inici és de l'atac, no un fals positiu.
TOL_INICI = 0.10


def inici_atac(t_arribada, t_sim, t_attack):
    """Hora (rellotge del jutge) en què ha començat l'atac, a partir d'un estat de l'atacant."""
    if t_sim is None or t_attack is None:
        return t_arribada
    return t_arribada - max(0.0, t_sim - t_attack)


class Estadistica:
    """Màxim, mitjana i RMS d'una sèrie, sense desar-la."""

    def __init__(self):
        self.n = 0
        self.maxim = 0.0
        self._s = 0.0
        self._s2 = 0.0

    def afegeix(self, v):
        self.n += 1
        self.maxim = max(self.maxim, v)
        self._s += v
        self._s2 += v * v

    @property
    def mitjana(self):
        return self._s / self.n if self.n else float('nan')

    @property
    def rms(self):
        return math.sqrt(self._s2 / self.n) if self.n else float('nan')


class Cronologia:
    """Apunta QUAN el jutge ha vist cada cosa; resum() en dona els intervals."""

    def __init__(self):
        self.transicions = []             # [(t, estat FDIR nou)]
        self.t_atac = None
        self.mode_atac = None
        self.t_porta = None
        self.t_gnss_fora = None           # primer cs_gnss_pos True -> False
        self.t_ev_dins = None             # primer cs_ev_pos False -> True
        self._fdir = None
        self._gnss = None
        self._ev = None

    def fdir(self, t, estat):
        if estat != self._fdir:
            self.transicions.append((t, estat))
            self._fdir = estat

    def atac(self, t, mode, t_sim=None, t_attack=None):
        if mode != 'NONE' and self.t_atac is None:
            self.t_atac = inici_atac(t, t_sim, t_attack)
            self.mode_atac = mode

    def porta(self, t, oberta):
        if oberta and self.t_porta is None:
            self.t_porta = t

    def flags(self, t, gnss_pos, ev_pos):
        if self._gnss is True and not gnss_pos and self.t_gnss_fora is None:
            self.t_gnss_fora = t
        if self._ev is False and ev_pos and self.t_ev_dins is None:
            self.t_ev_dins = t
        self._gnss, self._ev = bool(gnss_pos), bool(ev_pos)

    def _primer(self, estat, des_de):
        for t, e in self.transicions:
            if e == estat and (des_de is None or t >= des_de):
                return t
        return None

    def resum(self):
        def dt(a, b):
            return None if a is None or b is None else a - b

        des_de = None if self.t_atac is None else self.t_atac - TOL_INICI
        t_sosp = self._primer(SOSPITA, des_de)
        t_al = self._primer(ALARMA_GPS, des_de)
        falses = {SOSPITA: 0, ALARMA_GPS: 0}
        for t, e in self.transicions:
            if e in falses and (des_de is None or t < des_de):
                falses[e] += 1
        return {'mode': self.mode_atac,
                'dt_sospita': dt(t_sosp, self.t_atac),
                'dt_det': dt(t_al, self.t_atac),
                'dt_porta': dt(self.t_porta, t_al),
                'dt_gnss_fora': dt(self.t_gnss_fora, t_al),
                'dt_ev': dt(self.t_ev_dins, t_al),
                'dt_total': dt(self.t_ev_dins, self.t_atac),
                'falses_sospita': falses[SOSPITA],
                'falses_alarma': falses[ALARMA_GPS],
                'estats': [e for _, e in self.transicions]}
