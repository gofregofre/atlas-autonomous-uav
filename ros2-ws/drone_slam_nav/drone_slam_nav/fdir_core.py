"""Nucli pur del detector FDIR del GPS (Fase 5b): funcions i màquina d'estats, sense ROS.

El detector compara el GPS amb l'odometria LiDAR i decideix si el GPS és sa. TOT ES FA PER
TEMPS EN SEGONS, mai per nombre de mostres: el GPS de Gazebo arriba a 31,25 Hz a SITL i el
d'un dron real a ~10 Hz; una regla comptada en mostres trigaria 3 cops més a detectar a
SITL que a la realitat (C3). El temps sempre entra com a número.

Residu i NIS (2D, horitzontal):
    residu = posicio_GPS - posicio_LiDAR                (metres, NE)
    NIS_k = (rn^2 + re^2) / sigma_r^2                    (sigma_r = 0,15 m)
    NIS_k > 5,99  -> punt fora del 95 %  (chi2 de 2 g.l.: -2·ln(0,05) = 5,99)
    NIS_k > 18,42 -> punt fora del 99,99 % (-2·ln(1e-4))

Les regles d'ALARMA (per ordre de prioritat si coincideixen):
    R1_GAP   : fa >= gap_alarma_s (0,30 s) que no arriba cap missatge GPS (jamming per
               silenci). El gap no compta fins que ha arribat la primera mostra.
    R1_SALUT : el GPS reporta malalt (fix_type < 3, sats < 6 o eph > eph_alarma_m)
               durant >= t_persist_s (0,30 s) seguits.
    R2_SALT  : un NIS_k > nis_salt (18,42) durant >= t_persist_s: salt instantani.
    R3_DERIVA: la MITJANA RETALLADA del NIS a la finestra d'1 s supera nis_mitja (8,0).
               Retallada vol dir que cada mostra hi entra com a min(NIS_k, nis_salt):
               un glitch d'UNA mostra (p. ex. 2 m -> NIS 177,8) hi pesa com a màxim 1,84
               en comptes d'enfilar la mitjana sola. Sense retallar, a 10 Hz un glitch
               isolat faria saltar R3; amb retall, R3 només veu deriva sostinguda.
               R3 necessita residus arribant a >= ~5 Hz efectius (finestra plena =
               0,75 s d'amplada real); a ritmes més lents cal baixar t_finestra_min_s.

    R4_ABSOLUT: (opcional, r_abs_m) el |residu CRU| supera r_abs_m (0,75 m al node) durant
               >= t_abs_s (1,0 s) seguits. És la xarxa de seguretat del residu sense
               tendència. Amb persistència i no amb una mitjana: un glitch d'UNA mostra de
               10 m pujaria la mitjana d'1 s a 1 m (mateix defecte que el DIARI §30).

RESIDU SENSE TENDÈNCIA (opcional, t_base_s > 0; el node el fa servir amb 6,0 / 1,5 s):
    L'odometria LiDAR té un error propi que canvia a poc a poc. MESURAT al vol de control de
    la Ruta E (7/12): LiDAR - realitat fins a 0,47 m, canviant a p50 0,03 m/s (p95 0,08). Amb
    sigma_r = 0,15 m això són NIS de fins a 9,5: 7 entrades falses a SOSPITA i la mitjana a
    6,9 d'un llindar de 8. Per això R2, R3 i la sospita miren el residu MENYS la seva línia
    de base = mitjana del residu cru a [t - t_base_s, t - t_base_marge_s]. La finestra
    s'acaba t_base_marge_s (1,5 s) abans d'ara: un salt o una deriva ràpida encara no hi han
    entrat quan salten R2 (0,30 s) i R3 (1,5 s a 0,40 m/s). Si la base no abasta
    t_base_min_s (2 s) de dades, no es resta res (residu cru).
    Què es perd (calculat): una deriva de v m/s deixa un residu net estacionari de
    v · 3,75 s; per sota de ~0,11 m/s (net < 0,42 m, NIS < 8) R3 no la veu mai. Aquestes
    derives lentes les para R4 quan el GPS ja fa 1 s que s'ha desviat més de 0,75 m.

Màquina d'estats:
    NOMINAL <-> SOSPITA -> ALARMA_GPS -> ISOLAT -> RECUPERAT_SENSE_GPS -> REINTEGRACIO -> NOMINAL
  - NOMINAL -> SOSPITA: sospita instantània (NIS_k > 5,99, GPS malalt amb eph 3 m,
    o gap >= 0,25 s).
  - SOSPITA -> NOMINAL: calma (NIS_k i mitjana <= 5,99, GPS sa, sense gap) durant >= t_calma_s.
  - ALARMA_GPS no en surt sola: el node ha de confirmar l'aïllament (ordre 43006 + EV oberta)
    amb confirma_aillament() -> ISOLAT, i després l'EKF2 ha de mostrar (ev_pos i no gnss_pos)
    amb actualitza_flags() -> RECUPERAT_SENSE_GPS.
  - RECUPERAT_SENSE_GPS: per defecte s'hi queda per sempre; amb allow_reintegration i
    t_reintegra_s (10 s) de GPS impecable -> REINTEGRACIO, i confirma_reintegracio() -> NOMINAL.

A ALARMA_GPS/ISOLAT/RECUPERAT/REINTEGRACIO es segueixen calculant nis i nis_mitja per als
logs, però les regles R1-R3 ja no canvien l'estat.
"""
import math

SIGMA_R = 0.15             # m, desviació típica del residu GPS-LiDAR (mesurada a la Fita 5a)
NIS_SOSPITA = 5.99         # chi2(2 g.l.) al 95 %: un punt més enllà sospitos
NIS_SALT = 18.42           # chi2(2 g.l.) al 99,99 %: salt instantani
NIS_MITJA = 8.0            # mitjana retallada a la finestra: deriva sostinguda
NIS_REINTEGRA = 3.0        # NIS per sota del qual el GPS torna a ser "impecable"
EPS_T = 1e-6               # tolerància de temps (evita perdre un llindar per 1 ulp)

NOMINAL = 'NOMINAL'
SOSPITA = 'SOSPITA'
ALARMA_GPS = 'ALARMA_GPS'
ISOLAT = 'ISOLAT'
RECUPERAT_SENSE_GPS = 'RECUPERAT_SENSE_GPS'
REINTEGRACIO = 'REINTEGRACIO'
# Estats en què l'EKF2 pot estar fusionant el GPS (l'usa el vigilant en mode FDIR)
ESTATS_AMB_GPS = frozenset({NOMINAL, SOSPITA, REINTEGRACIO})

MOTIU_R1_SALUT = 'R1_SALUT'
MOTIU_R1_GAP = 'R1_GAP'
MOTIU_R2_SALT = 'R2_SALT'
MOTIU_R3_DERIVA = 'R3_DERIVA'
MOTIU_R4_ABSOLUT = 'R4_ABSOLUT'


def residu_ne(gps_ne, lidar_ne):
    """Residu GPS - LiDAR (rn, re) en metres."""
    return gps_ne[0] - lidar_ne[0], gps_ne[1] - lidar_ne[1]


def nis_2d(rn, re, sigma_r=SIGMA_R):
    """Innovació normalitzada al quadrat: (rn^2 + re^2) / sigma_r^2."""
    return (rn * rn + re * re) / (sigma_r * sigma_r)


def llindar_chi2_2(alpha):
    """Llindar chi2 de 2 g.l. per a una probabilitat de cua alpha: -2·ln(alpha)."""
    return -2.0 * math.log(alpha)


def gps_sa(fix_type, sats, eph, eph_max):
    """El GPS diu que està sa? fix_type >= 3, sats >= 6, eph <= eph_max i tot finit."""
    return (fix_type >= 3 and sats >= 6 and math.isfinite(eph) and eph <= eph_max)


class PersistenciaTemps:
    """True quan la condició fa >= durada_s - EPS_T que és certa seguida.

    A diferència de vigilant_core.Persistencia (estricta, >), aquí el llindar es compleix
    quan s'hi arriba exactament: a 10 Hz, 0,30 s són 3 intervals i l'alarma ha de saltar a
    la 4a mostra, no a la 5a.
    """

    def __init__(self, durada_s):
        self.durada_s = durada_s
        self.t_inici = None

    def actualitza(self, cond, t):
        if not cond:
            self.t_inici = None
            return False
        if self.t_inici is None:
            self.t_inici = t
        return t - self.t_inici >= self.durada_s - EPS_T

    def reinicia(self):
        self.t_inici = None


class FinestraTemporal:
    """Mitjana d'un valor a la finestra (t - durada_s, t]: es purga per temps, no per compte.

    plena() = amplada() >= min_amplada_s - EPS_T: després d'un forat de mostres > durada_s,
    la finestra torna a començar de zero (una sola mostra fresca mai no és "plena", o R3
    dispararia amb una sola lectura alta). min_amplada_s = 0,75 perquè amb jitter de
    +-10 ms o una mostra perduda a 10 Hz l'amplada real baixa de 0,9 s.
    """

    def __init__(self, durada_s=1.0, min_amplada_s=0.75):
        self.durada_s = durada_s
        self.min_amplada_s = min_amplada_s
        self._mostres = []

    def afegeix(self, t, valor):
        self._mostres.append((t, valor))
        limit = t - self.durada_s + EPS_T
        while self._mostres and self._mostres[0][0] <= limit:
            self._mostres.pop(0)

    def mitjana(self):
        if not self._mostres:
            return None
        return sum(v for _, v in self._mostres) / len(self._mostres)

    def amplada(self):
        if len(self._mostres) < 2:
            return 0.0
        return self._mostres[-1][0] - self._mostres[0][0]

    def plena(self):
        return self.amplada() >= self.min_amplada_s - EPS_T

    def buida(self):
        self._mostres = []


class Fdir:
    """Detector/aïllador del GPS. El node crida mostra_gps/mostra_residu a cada dada i
    tick() periòdicament (p. ex. 50 Hz: el gap s'ha de poder mesurar sense mostres)."""

    def __init__(self, sigma_r=SIGMA_R, nis_sospita=NIS_SOSPITA, nis_salt=NIS_SALT,
                 nis_mitja=NIS_MITJA, t_persist_s=0.30, t_finestra_s=1.0,
                 t_finestra_min_s=0.75, gap_sospita_s=0.25, gap_alarma_s=0.30,
                 eph_sospita_m=3.0, eph_alarma_m=5.0, t_calma_s=1.0,
                 allow_reintegration=False, t_reintegra_s=10.0,
                 nis_reintegra=NIS_REINTEGRA, t_base_s=0.0, t_base_marge_s=1.5,
                 t_base_min_s=2.0, r_abs_m=None, t_abs_s=1.0):
        self.sigma_r = sigma_r
        self.nis_sospita = nis_sospita
        self.nis_salt = nis_salt
        self.nis_mitja_llindar = nis_mitja
        self.t_persist_s = t_persist_s
        self.gap_sospita_s = gap_sospita_s
        self.gap_alarma_s = gap_alarma_s
        self.eph_sospita_m = eph_sospita_m
        self.eph_alarma_m = eph_alarma_m
        self.t_calma_s = t_calma_s
        self.allow_reintegration = allow_reintegration
        self.t_reintegra_s = t_reintegra_s
        self.nis_reintegra = nis_reintegra
        self.t_base_s = t_base_s          # 0 = sense treure la tendència (residu cru)
        self.t_base_marge_s = t_base_marge_s
        self.t_base_min_s = t_base_min_s
        self.r_abs_m = r_abs_m            # None = sense regla R4

        self.estat = NOMINAL
        self.motiu = ''                   # MOTIU_* de l'alarma actual, o ''
        self.nis = None                   # últim NIS_k, o None
        self.nis_mitja = None             # mitjana retallada actual, o None
        self.t_sospita = None
        self.t_alarma = None
        self.t_isolat = None
        self.t_recuperat = None
        self.historial = []               # [(t, estat_vell, estat_nou, motiu)]

        self.finestra = FinestraTemporal(t_finestra_s, t_finestra_min_s)
        self.p_abs = PersistenciaTemps(t_abs_s)           # R4_ABSOLUT (a mostra_residu)
        self._r4_abs = False
        self.r_abs = None                 # últim |residu cru| (m)
        self.base = (0.0, 0.0)            # línia de base restada a l'últim residu (m)
        self._hist = []                   # [(t, rn, re)] residus crus per a la línia de base
        self.p_salut = PersistenciaTemps(t_persist_s)     # R1_SALUT (a mostra_gps)
        self.p_salt = PersistenciaTemps(t_persist_s)      # R2_SALT  (a mostra_residu)
        self.p_calma = PersistenciaTemps(t_calma_s)       # SOSPITA -> NOMINAL
        self.p_reintegra = PersistenciaTemps(t_reintegra_s)
        self._r1_salut = False            # últim resultat de p_salut
        self._r2_salt = False             # últim resultat de p_salt
        self._t_gps = None                # t de l'últim missatge GPS arribat
        self._gps = None                  # (fix_type, sats, eph) de l'últim missatge GPS

    # ------------------------------------------------------------ entrada de dades

    def mostra_gps(self, t, fix_type, sats, eph):
        """Cada missatge GPS que ARRIBA: salut del receptor i hora per al gap."""
        self._t_gps = t
        self._gps = (fix_type, sats, eph)
        self._r1_salut = self.p_salut.actualitza(
            not gps_sa(fix_type, sats, eph, self.eph_alarma_m), t)
        return self._avalua(t)

    def mostra_residu(self, t, rn, re):
        """Cada residu GPS - LiDAR (al ritme que sigui): NIS, finestra retallada i R2."""
        self.r_abs = math.hypot(rn, re)
        self._r4_abs = self.p_abs.actualitza(
            self.r_abs_m is not None and self.r_abs > self.r_abs_m, t)
        self.base = self._linia_base(t)
        if self.t_base_s > 0.0:
            self._hist.append((t, rn, re))
            while self._hist and self._hist[0][0] < t - self.t_base_s - EPS_T:
                self._hist.pop(0)
        rn, re = rn - self.base[0], re - self.base[1]
        nis = nis_2d(rn, re, self.sigma_r)
        self.nis = nis
        self.finestra.afegeix(t, min(nis, self.nis_salt))
        self.nis_mitja = self.finestra.mitjana()
        self._r2_salt = self.p_salt.actualitza(nis > self.nis_salt, t)
        return self._avalua(t)

    def tick(self, t):
        """Volta periòdica: només mesura el gap i els temporitzadors (sense mostres noves)."""
        return self._avalua(t)

    # ------------------------------------------------------------ confirmacions del node

    def confirma_aillament(self, t):
        """ACK de l'EKF2 (ordre 43006) + porta EV oberta: ALARMA_GPS -> ISOLAT."""
        if self.estat == ALARMA_GPS:
            self._transiciona(t, ISOLAT, 'aillament confirmat')
            self.t_isolat = t
        return self.estat

    def actualitza_flags(self, t, cs_gnss_pos, cs_ev_pos):
        """ISOLAT -> RECUPERAT_SENSE_GPS quan l'EKF2 ja viu de la visió (ev_pos i no gnss)."""
        if self.estat == ISOLAT and not cs_gnss_pos and cs_ev_pos:
            self._transiciona(t, RECUPERAT_SENSE_GPS, 'EKF2 en visio')
            self.t_recuperat = t
        return self.estat

    def confirma_reintegracio(self, t):
        """El node ha reactivat el GPS: REINTEGRACIO -> NOMINAL (reinicia finestres)."""
        if self.estat == REINTEGRACIO:
            self._transiciona(t, NOMINAL, 'reintegracio confirmada')
            self.motiu = ''
            self._reinicia()
        return self.estat

    # ------------------------------------------------------------ interior

    def _linia_base(self, t):
        """Mitjana del residu cru a [t - t_base_s, t - t_base_marge_s]; (0, 0) si en falta."""
        if self.t_base_s <= 0.0:
            return 0.0, 0.0
        m = [h for h in self._hist if h[0] <= t - self.t_base_marge_s + EPS_T]
        if len(m) < 2 or m[-1][0] - m[0][0] < self.t_base_min_s - EPS_T:
            return 0.0, 0.0
        return sum(h[1] for h in m) / len(m), sum(h[2] for h in m) / len(m)

    def _transiciona(self, t, nou, motiu):
        self.historial.append((t, self.estat, nou, motiu))
        self.estat = nou

    def _reinicia(self):
        self.finestra.buida()
        self._hist = []
        self.nis_mitja = None
        self.p_abs.reinicia()
        self._r4_abs = False
        for p in (self.p_salut, self.p_salt, self.p_calma, self.p_reintegra):
            p.reinicia()
        self._r1_salut = self._r2_salt = False

    def _gap(self, t):
        """Segons des de l'últim missatge GPS; 0 si encara no n'ha arribat cap."""
        return 0.0 if self._t_gps is None else t - self._t_gps

    def _sospitos(self, t):
        """Condició instantània de sospita: NIS alt, GPS malalt (llindar sospita) o gap."""
        if self.nis is not None and self.nis > self.nis_sospita:
            return True
        if self._gps is not None and not gps_sa(*self._gps, self.eph_sospita_m):
            return True
        return self._gap(t) >= self.gap_sospita_s - EPS_T

    def _calm(self, t):
        """Condició instantània de calma per tornar de SOSPITA a NOMINAL."""
        if self.nis is None or self.nis > self.nis_sospita:
            return False
        if self.nis_mitja is not None and self.nis_mitja > self.nis_sospita:
            return False
        if self._gps is None or not gps_sa(*self._gps, self.eph_sospita_m):
            return False
        return self._gap(t) < self.gap_sospita_s

    def _avalua(self, t):
        if self.estat in (NOMINAL, SOSPITA):
            motiu = None
            if self._gap(t) >= self.gap_alarma_s - EPS_T:
                motiu = MOTIU_R1_GAP                       # silenci: el més segur
            elif self._r1_salut:
                motiu = MOTIU_R1_SALUT
            elif self._r2_salt:
                motiu = MOTIU_R2_SALT
            elif self.finestra.plena() and self.nis_mitja is not None \
                    and self.nis_mitja > self.nis_mitja_llindar:
                motiu = MOTIU_R3_DERIVA
            elif self._r4_abs:
                motiu = MOTIU_R4_ABSOLUT
            if motiu is not None:
                vell = self.estat
                if vell == NOMINAL:
                    self.t_sospita = t                     # l'alarma ha vingut de cop
                self._transiciona(t, ALARMA_GPS, motiu)
                self.motiu = motiu
                self.t_alarma = t
                return self.estat
            if self.estat == NOMINAL:
                if self._sospitos(t):
                    self._transiciona(t, SOSPITA, 'sospita')
                    self.t_sospita = t
                    self.p_calma.reinicia()
            else:                                          # SOSPITA -> NOMINAL si calma
                if self.p_calma.actualitza(self._calm(t), t):
                    self._transiciona(t, NOMINAL, 'calma')
                    self.motiu = ''
        elif self.estat == RECUPERAT_SENSE_GPS and self.allow_reintegration:
            bo = (self.nis is not None and self.nis < self.nis_reintegra
                  and self._gps is not None and gps_sa(*self._gps, self.eph_sospita_m)
                  and self._gap(t) < self.gap_sospita_s)
            if self.p_reintegra.actualitza(bo, t):
                self._transiciona(t, REINTEGRACIO, 'GPS impecable')
        return self.estat


# ------------------------------------------------------------------ peces del node fdir_node

INTERP_OK = 'OK'             # hi ha GPS abans i després de t: valor interpolat
INTERP_ESPERA = 'ESPERA'     # t és més nou que l'últim GPS: cal esperar la mostra següent
INTERP_PERDUT = 'PERDUT'     # t és anterior al buffer, o cau dins d'un forat de GPS


class BufferGps:
    """Últimes posicions GPS (t, n, e) per avaluar el GPS a l'instant d'una mostra LiDAR.

    El GPS arriba a ~31 Hz i el LiDAR a 10 Hz: el residu s'ha de calcular amb el GPS
    INTERPOLAT al temps de la mostra LiDAR (C3). Mai s'extrapola: si t és més nou que
    l'últim GPS es torna INTERP_ESPERA (la mostra següent arriba en ~32 ms), i si les dues
    mostres que envolten t disten més de max_forat_s (silenci de GPS) es torna
    INTERP_PERDUT (interpolar a través d'un forat seria inventar-se el GPS).
    """

    def __init__(self, durada_s=2.0, max_forat_s=0.15):
        self.durada_s = durada_s
        self.max_forat_s = max_forat_s
        self._m = []                      # [(t, n, e)] ordenat per t

    def afegeix(self, t, n, e):
        """Afegeix una mostra; les que no avancen en el temps s'ignoren."""
        if self._m and t <= self._m[-1][0]:
            return False
        self._m.append((t, n, e))
        while self._m and self._m[0][0] < t - self.durada_s:
            self._m.pop(0)
        return True

    def buida(self):
        self._m = []

    def __len__(self):
        return len(self._m)

    def interpola(self, t):
        """(estat, (n, e) o None) del GPS a l'instant t."""
        m = self._m
        if not m or t > m[-1][0]:
            return INTERP_ESPERA, None
        if t < m[0][0]:
            return INTERP_PERDUT, None
        for k in range(len(m) - 1, -1, -1):          # el t buscat sol ser a prop del final
            if m[k][0] <= t:
                break
        t0, n0, e0 = m[k]
        if t0 == t:
            return INTERP_OK, (n0, e0)
        t1, n1, e1 = m[k + 1]
        if t1 - t0 > self.max_forat_s:
            return INTERP_PERDUT, None
        a = (t - t0) / (t1 - t0)
        return INTERP_OK, (n0 + a * (n1 - n0), e0 + a * (e1 - e0))


SEQ_REPOS = 'REPOS'
SEQ_ENVIANT = 'ENVIANT'      # ordre 43006 (GPS=0) cada periode_cmd_s, porta EV TANCADA
SEQ_MARGE = 'MARGE'          # ACK rebut: s'esperen marge_ack_s abans d'obrir
SEQ_OBERTA = 'OBERTA'        # porta EV oberta: la visió ja arriba a l'EKF2


class SequenciaAillament:
    """Seqüència anti-cursa de l'aïllament del GPS (PRE_AUDITORIA C1). MAI simultani.

    Si una sola mostra de visió entrés a l'EKF2 mentre encara fusiona el GPS atacat,
    l'estimador de biaix de la visió absorbiria l'error de l'atac per sempre. Per això:
      1. inicia(t): es comença a enviar l'ordre 43006 (GPS=0) cada periode_cmd_s, amb la
         porta EV tancada. tick() torna (True, False) cada cop que toca enviar-la.
      2. ack(t, acceptat): el primer ACK ACCEPTED (només compta si ja s'ha enviat alguna
         ordre: un ACK vell "latched" no val) atura els enviaments.
      3. marge_ack_s després de l'ACK (uns quants cicles de l'EKF2, perquè hagi aturat la
         fusió GNSS de debò), tick() torna (False, True) UN sol cop: obrir la porta EV.
    Com que cada reenviament genera el seu ACK, perdre'n un només costa periode_cmd_s.
    """

    def __init__(self, periode_cmd_s=0.05, marge_ack_s=0.03):
        self.periode_cmd_s = periode_cmd_s
        self.marge_ack_s = marge_ack_s
        self.estat = SEQ_REPOS
        self.t_inici = None               # quan s'ha demanat l'aïllament
        self.t_ack = None                 # quan ha arribat el primer ACK ACCEPTED
        self.t_porta = None               # quan s'ha manat obrir la porta
        self.n_cmd = 0                    # ordres enviades
        self.n_rebutjos = 0               # ACK no acceptats rebuts mentre s'enviava
        self._t_cmd = None

    @property
    def porta_oberta(self):
        return self.estat == SEQ_OBERTA

    def inicia(self, t):
        if self.estat == SEQ_REPOS:
            self.estat = SEQ_ENVIANT
            self.t_inici = t
        return self.estat

    def ack(self, t, acceptat):
        if self.estat != SEQ_ENVIANT or self.n_cmd == 0:
            return False
        if not acceptat:
            self.n_rebutjos += 1
            return False
        self.estat = SEQ_MARGE
        self.t_ack = t
        return True

    def tick(self, t):
        """(cal enviar l'ordre ara?, cal obrir la porta ara?)."""
        if self.estat == SEQ_ENVIANT:
            if self._t_cmd is None or t - self._t_cmd >= self.periode_cmd_s - EPS_T:
                self._t_cmd = t
                self.n_cmd += 1
                return True, False
        elif self.estat == SEQ_MARGE:
            if t - self.t_ack >= self.marge_ack_s - EPS_T:
                self.estat = SEQ_OBERTA
                self.t_porta = t
                return False, True
        return False, False
