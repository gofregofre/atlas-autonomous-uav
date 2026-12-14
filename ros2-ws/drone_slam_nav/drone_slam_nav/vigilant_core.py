"""Vigilant de seguretat per als vols sense GPS (Fita 5a, Fase 27): funcions pures.

Què vigila (el node `vigilant` hi posa els tòpics):
  1. Error horitzontal entre el que creu PX4 (vehicle_local_position, NED -> ENU) i la REALITAT
     (/ground_truth/pose), un cop restat el desplaçament fixat a terra amb el dron DESARMAT.
     Si error > límit (1 m) o xy_valid = False durant > 1 s amb el dron armat -> ALARMA.
  2. Que l'EKF2 continuï fusionant la visió: cs_ev_pos i cs_ev_yaw True, cs_gnss_pos False.
     Si no, durant > 1 s amb el dron armat -> ALARMA.
  3. (nova) Que les dades arribin: si la realitat o la posició de PX4 fan > 1 s que no arriben
     amb el dron armat -> ALARMA. Un vigilant cec no ha de semblar un vigilant tranquil (DIARI §20).
  4. (B7, DIARI §26) Error d'ALÇADA entre PX4 i la realitat (amb el seu desplaçament fixat a terra):
     si |error z| > limit_z_m (0,5 m) durant > 1 s amb el dron armat -> ALARMA. Motiu: a
     l'enlairament, la zona morta d'efecte terra de l'EKF2 pot deixar PX4 creient 2 m amb el dron
     real a 0,5 m.
  5. (Fita 5b) MODE FDIR (fdir_mode=True): la regla de visió passa a ser `estimacio_ok`
     amb l'estat del detector de GPS: val (gnss_pos i FDIR en NOMINAL/SOSPITA/REINTEGRACIO)
     o bé (ev_pos i no gnss_pos). ev_yaw NO s'exigeix en mode FDIR (PRE_AUDITORIA C9), i la
     persistència passa a durada_fdir_s (1,5 s): els transitoris ALARMA_GPS/ISOLAT de
     l'aïllament no han de fer saltar el vigilant. Un FDIR mut (fdir_estat None) amb GPS
     compta com a no vàlid: un vigilant cec no ha de semblar un vigilant tranquil (DIARI §20).

Màquina d'estats:
  ESPERANT --(dades + DESARMAT: fixa el desplaçament)--> PREPARAT --(armat)--> VIGILANT
  VIGILANT --(alguna regla)--> ALARMA --(desarmat, ja a terra)--> PREPARAT
Si el dron ja és armat quan el vigilant arrenca, es queda a ESPERANT: el desplaçament fixat en vol
inclouria l'error de l'EKF2 i el vigilant no veuria res (DIARI §20). L'eina de vol no s'enlaira
si no llegeix PREPARAT a /vigilant/estat.

El temps sempre entra com a número (segons), perquè tot es pugui provar sense rellotge.
"""
import math

from .fdir_core import ESTATS_AMB_GPS

ARMING_DISARMED = 1      # VehicleStatus.ARMING_STATE_DISARMED
ARMING_ARMED = 2         # VehicleStatus.ARMING_STATE_ARMED
NAV_STATE_LAND = 18      # VehicleStatus.NAVIGATION_STATE_AUTO_LAND

ESPERANT = 'ESPERANT'
PREPARAT = 'PREPARAT'
VIGILANT = 'VIGILANT'
ALARMA = 'ALARMA'


def desplacament(gt_xy, px4_xy):
    """Desplaçament realitat - PX4 (ENU, m) mesurat a terra."""
    return gt_xy[0] - px4_xy[0], gt_xy[1] - px4_xy[1]


def error_horitzontal(gt_xy, px4_xy, offset):
    """Distància horitzontal (m) entre PX4 corregit amb el desplaçament i la realitat."""
    return math.hypot(px4_xy[0] + offset[0] - gt_xy[0], px4_xy[1] + offset[1] - gt_xy[1])


def error_vertical(gt_z, px4_z, offset_z):
    """|z de PX4 corregida amb el desplaçament de terra - z real| (m)."""
    return abs(px4_z + offset_z - gt_z)


def visio_ok(flags):
    """flags = (cs_ev_pos, cs_ev_yaw, cs_gnss_pos) o None si encara no n'ha arribat cap."""
    if flags is None:
        return False
    ev_pos, ev_yaw, gnss_pos = flags
    return bool(ev_pos) and bool(ev_yaw) and not gnss_pos


def estimacio_ok(flags, fdir_mode=False, fdir_estat=None):
    """La font de posició de l'EKF2 és vàlida?

    Sense FDIR (Fita 5a): el mateix criteri que visio_ok(flags). Amb FDIR (Fita 5b): val
    (gnss_pos i el FDIR diu NOMINAL/SOSPITA/REINTEGRACIO) o bé (ev_pos i not gnss_pos).
    ev_yaw NO s'exigeix en mode FDIR (PRE_AUDITORIA C9). flags None -> False; fdir_estat
    None (FDIR mut) amb gnss_pos -> False.
    """
    if flags is None:
        return False
    if not fdir_mode:
        return visio_ok(flags)
    ev_pos, _, gnss_pos = flags
    if gnss_pos:
        return fdir_estat in ESTATS_AMB_GPS
    return bool(ev_pos)


class Persistencia:
    """Diu True quan una condició fa MÉS de `durada_s` segons seguits que és certa."""

    def __init__(self, durada_s):
        self.durada_s = durada_s
        self.t_inici = None

    def actualitza(self, condicio, t):
        if not condicio:
            self.t_inici = None
            return False
        if self.t_inici is None:
            self.t_inici = t
        return t - self.t_inici > self.durada_s


def cal_enviar_land(estat, arming_state, nav_state, t, t_ultim_land, periode_s=2.0):
    """Cal (re)enviar VEHICLE_CMD_NAV_LAND? Sí en ALARMA, armat, encara no en Land, cada 2 s."""
    return (estat == ALARMA and arming_state == ARMING_ARMED and nav_state != NAV_STATE_LAND
            and (t_ultim_land is None or t - t_ultim_land > periode_s))


class Vigilant:
    """Estat del vigilant. El node crida actualitza() a cada volta (~20 Hz)."""

    def __init__(self, limit_m=1.0, durada_s=1.0, max_edat_s=1.0, limit_z_m=0.5,
                 fdir_mode=False, durada_fdir_s=1.5):
        self.limit_m = limit_m
        self.limit_z_m = limit_z_m
        self.fdir_mode = fdir_mode
        self.offset_z = None            # desplaçament d'alçada realitat - PX4 fixat a terra
        self.ez = None                  # últim error d'alçada (m) o None
        self.p_alcada = Persistencia(durada_s)
        self.ezmax = 0.0
        self.nz = 0
        self.sez2 = 0.0
        self.max_edat_s = max_edat_s
        self.estat = ESPERANT
        self.offset = None
        self.motiu = ''                 # per què ha saltat l'última alarma
        self.p_error = Persistencia(durada_s)
        self.p_visio = Persistencia(durada_fdir_s if fdir_mode else durada_s)
        self.emax = 0.0                 # estadística de l'error amb el dron armat
        self.n = 0
        self.se2 = 0.0

    @property
    def rms(self):
        return math.sqrt(self.se2 / self.n) if self.n else 0.0

    @property
    def rms_z(self):
        return math.sqrt(self.sez2 / self.nz) if self.nz else 0.0

    def actualitza(self, t, gt_xy, t_gt, px4_xy, xy_valid, t_px4, arming_state, ev_flags,
                   gt_z=None, px4_z=None, fdir_estat=None):
        """Retorna (error_m o None, motiu_alarma_nova o None). L'error d'alçada queda a self.ez.

        gt_xy / px4_xy: (x, y) ENU o None si encara no n'ha arribat cap; t_gt / t_px4: quan van
        arribar (s). El motiu només es retorna la volta en què salta l'alarma (per actuar un cop).
        """
        armat = arming_state == ARMING_ARMED
        tenim_dades = gt_xy is not None and px4_xy is not None

        if self.estat == ESPERANT:
            if tenim_dades and arming_state == ARMING_DISARMED:
                self.offset = desplacament(gt_xy, px4_xy)
                if gt_z is not None and px4_z is not None:
                    self.offset_z = gt_z - px4_z
                self.estat = PREPARAT
            return None, None

        e = error_horitzontal(gt_xy, px4_xy, self.offset) if tenim_dades else None
        self.ez = (error_vertical(gt_z, px4_z, self.offset_z)
                   if tenim_dades and None not in (gt_z, px4_z, self.offset_z) else None)

        if self.estat == ALARMA:
            if arming_state == ARMING_DISARMED:      # aterrat: preparat per al següent vol
                self.estat = PREPARAT
                for p in (self.p_error, self.p_visio, self.p_alcada):
                    p.actualitza(False, t)
            return e, None

        self.estat = VIGILANT if armat else PREPARAT
        if armat and e is not None:
            self.emax = max(self.emax, e)
            self.n += 1
            self.se2 += e * e
        if armat and self.ez is not None:
            self.ezmax = max(self.ezmax, self.ez)
            self.nz += 1
            self.sez2 += self.ez * self.ez

        velles = (not tenim_dades or t - t_gt > self.max_edat_s or t - t_px4 > self.max_edat_s)
        massa_error = e is not None and (e > self.limit_m or not xy_valid)
        e_txt = f'{e:.2f}' if e is not None else '?'
        massa_alcada = self.ez is not None and self.ez > self.limit_z_m
        ez_txt = f'{self.ez:.2f}' if self.ez is not None else '?'
        if self.fdir_mode:
            motiu_visio = (f"l'EKF2 no té ni GPS vàlid ni visió (ev_pos, ev_yaw, "
                           f"gnss_pos) = {ev_flags}, FDIR {fdir_estat}")
        else:
            motiu_visio = f"l'EKF2 ja no fusiona la visió (ev_pos, ev_yaw, gnss_pos) = {ev_flags}"
        regles = (
            (armat and velles,          # l'edat ja és un temps: sense persistència extra
             f'dades velles o absents > {self.max_edat_s:.1f} s (realitat o PX4): vigilant cec'),
            (self.p_error.actualitza(armat and massa_error, t),
             f'error {e_txt} m (xy_valid {xy_valid}) > {self.limit_m} m durant 1 s'),
            (self.p_alcada.actualitza(armat and massa_alcada, t),
             f"error d'alçada {ez_txt} m > {self.limit_z_m} m durant 1 s"),
            (self.p_visio.actualitza(
                armat and not estimacio_ok(ev_flags, self.fdir_mode, fdir_estat), t),
             motiu_visio),
        )
        for salta, motiu in regles:
            if salta:
                self.estat = ALARMA
                self.motiu = motiu
                return e, motiu
        return e, None
