"""Nucli pur dels atacs de GPS (Fase 5b): funcions i model, sense ROS ni rellotges.

El node `gps_attacker` s'interposa entre el sensor navsat de Gazebo (`/navsat_raw`) i PX4:
tot el que PX4 rep de GPS passa per aquí. Aquest mòdul només fa la matemàtica:

  - `ned_offset_to_latlon` / `latlon_to_ned`: conversió d'un desplaçament local en metres
    (Nord, Est) a graus de latitud/longitud, amb la terra esfèrica (R = 6 371 000 m).
    Són inverses exactes l'una de l'altra (a Baylands, 1° de latitud ≈ 111 km i
    1° de longitud ≈ 88 km).
  - `GpsAttackModel`: els 4 modes. NONE (transparent), JAMMING (els paquets es perden:
    el node no els reenvia), STEP (salt instantani constant en metres) i DRIFT (deriva
    lineal en m/s, que també s'afegeix a la velocitat perquè posició i velocitat siguin
    coherents, com faria un receptor enganyat). L'altura i la velocitat vertical no
    es toquen MAI.
  - `parse_command`: converteix ordres de text ("step 10.0 0.0") en (mode, paràmetres).
  - `parse_program`: "after_arm 20 drift 0.4 0" -> programa per al disparador intern.
  - `ArmTrigger`: disparador intern que activa l'atac programat quan el dron fa
    >= after_arm_s segons armat de seguida (així l'atac en vol no depèn de cap ordre
    externa: només d'aquest node, DIARI §25/§28).

El temps sempre entra com a número (segons de simulació): tot es prova sense rellotge.
"""
import math
from collections import namedtuple

R_TERRA = 6371000.0          # radi mitjà de la Terra (m)

MODES = ('NONE', 'JAMMING', 'STEP', 'DRIFT')

AttackResult = namedtuple('AttackResult',
                          'lat lon alt vn ve vu dn de drop_packet')


def ned_offset_to_latlon(lat_deg, lon_deg, dn_m, de_m):
    """Punt desplaçat (dn, de) metres (Nord, Est) des de (lat_deg, lon_deg), en graus."""
    lat = lat_deg + math.degrees(dn_m / R_TERRA)
    lon = lon_deg + math.degrees(de_m / (R_TERRA * math.cos(math.radians(lat_deg))))
    return lat, lon


def latlon_to_ned(lat_deg, lon_deg, ref_lat_deg, ref_lon_deg):
    """Metres (Nord, Est) des de (ref_lat, ref_lon) fins a (lat, lon). Inversa exacta."""
    n = math.radians(lat_deg - ref_lat_deg) * R_TERRA
    e = (math.radians(lon_deg - ref_lon_deg) * R_TERRA
         * math.cos(math.radians(ref_lat_deg)))
    return n, e


def parse_command(text):
    """Ordre de text -> (mode, param_n, param_e).

    "none" i "jamming" no porten paràmetres (0, 0); "step N E" i "drift N E" exigeixen
    exactament dos números finits (metres i m/s respectivament). No distingeix majúscules
    i tolera espais de més. Qualsevol altra cosa -> ValueError.
    """
    if not isinstance(text, str):
        raise ValueError(f'ordre no textual: {text!r}')
    parts = text.split()
    if not parts:
        raise ValueError('ordre buida')
    mode = parts[0].upper()
    if mode in ('NONE', 'JAMMING'):
        if len(parts) != 1:
            raise ValueError(f"{mode.lower()} no porta paràmetres: {text!r}")
        return mode, 0.0, 0.0
    if mode in ('STEP', 'DRIFT'):
        if len(parts) != 3:
            raise ValueError(f"{mode.lower()} vol exactament 2 números: {text!r}")
        try:
            n, e = float(parts[1]), float(parts[2])
        except ValueError:
            raise ValueError(f'paràmetres no numèrics: {text!r}')
        if not (math.isfinite(n) and math.isfinite(e)):
            raise ValueError(f'paràmetres no finits: {text!r}')
        return mode, n, e
    raise ValueError(f'mode desconegut: {parts[0]!r} (vàlids: none, jamming, step, drift)')


def is_program(text):
    """L'ordre és un programa per al disparador intern ("after_arm ...")?"""
    return isinstance(text, str) and text.split()[:1] != [] \
        and text.split()[0].lower() == 'after_arm'


def parse_program(text):
    """Programa d'atac "after_arm S <ordre>" -> (after_arm_s, mode, param_n, param_e).

    S = segons que el dron ha de portar armat de seguida (finit, >= 0); <ordre> = "jamming",
    "step N E" o "drift N E" (com parse_command). "none" no es pot programar: per anul·lar
    un programa s'envia l'ordre "none". Qualsevol altra cosa -> ValueError.
    """
    if not is_program(text):
        raise ValueError(f"un programa ha de començar per 'after_arm': {text!r}")
    parts = text.split()
    if len(parts) < 3:
        raise ValueError(f"after_arm vol els segons i l'atac: {text!r}")
    try:
        after_s = float(parts[1])
    except ValueError:
        raise ValueError(f'segons no numèrics: {text!r}')
    if not math.isfinite(after_s) or after_s < 0.0:
        raise ValueError(f'els segons han de ser finits i >= 0: {text!r}')
    mode, n, e = parse_command(' '.join(parts[2:]))
    if mode == 'NONE':
        raise ValueError(f"'none' no es pot programar: {text!r}")
    return after_s, mode, n, e


class GpsAttackModel:
    """Estat de l'atac de GPS. apply() retorna la mesura transformada (o marcada per perdre)."""

    def __init__(self):
        self.mode = 'NONE'
        self.param_n = 0.0
        self.param_e = 0.0
        self.t_attack = None        # instant (s) en què ha començat l'atac
        self.offset = (0.0, 0.0)    # últim desplaçament aplicat (dn, de) en m
        self.drop_packet = False    # l'última mesura s'hauria de perdre?

    def set_attack(self, mode, param_n=0.0, param_e=0.0, t_s=None):
        """Programa un atac. mode en majúscules i dins MODES (si no, ValueError).

        Si t_s és None, l'inici queda pendent i es fixa al t_s del primer apply()
        posterior (l'atac comença a la primera mesura que el node transformi).
        Reinicia l'offset i el drop acumulats.
        """
        mode = str(mode).upper()
        if mode not in MODES:
            raise ValueError(f'mode desconegut: {mode!r} (vàlids: {MODES})')
        self.mode = mode
        self.param_n = float(param_n)
        self.param_e = float(param_e)
        self.t_attack = t_s
        self.offset = (0.0, 0.0)
        self.drop_packet = False

    def apply(self, t_s, lat, lon, alt, vn, ve, vu):
        """Aplica l'atac a una mesura navsat (graus, m, m/s NED) a l'instant t_s (s)."""
        if self.t_attack is None and self.mode != 'NONE':
            self.t_attack = t_s

        dn = de = 0.0
        vn_o, ve_o = vn, ve
        drop = False
        actiu = self.t_attack is not None and t_s >= self.t_attack

        if self.mode == 'JAMMING' and actiu:
            drop = True                 # el paquet no s'hauria de reenviar mai
        elif self.mode == 'STEP' and actiu:
            dn, de = self.param_n, self.param_e
        elif self.mode == 'DRIFT' and actiu:
            tau = max(0.0, t_s - self.t_attack)
            dn, de = self.param_n * tau, self.param_e * tau
            vn_o, ve_o = vn + self.param_n, ve + self.param_e

        lat_o, lon_o = (ned_offset_to_latlon(lat, lon, dn, de) if dn or de else (lat, lon))
        self.offset = (dn, de)
        self.drop_packet = drop
        return AttackResult(lat_o, lon_o, alt, vn_o, ve_o, vu, dn, de, drop)


class ArmTrigger:
    """Disparador intern: True UN sol cop quan fa >= after_arm_s que el dron és armat seguit.

    Desarmar abans de disparar reinicia el compte; un cop disparat, mai més.
    after_arm_s < 0 -> desactivat (mai dispara).
    """

    def __init__(self, after_arm_s):
        self.after_arm_s = float(after_arm_s)
        self.t_inici = None
        self.disparat = False

    def update(self, t_s, armed):
        if self.disparat or self.after_arm_s < 0:
            return False
        if not armed:
            self.t_inici = None
            return False
        if self.t_inici is None:
            self.t_inici = t_s
        if t_s - self.t_inici >= self.after_arm_s:
            self.disparat = True
            return True
        return False
