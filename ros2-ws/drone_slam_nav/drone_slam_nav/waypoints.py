"""Funcions pures per analitzar, validar i seguir una ruta de punts (waypoints).

Convenció:
  - parse_waypoints / check_waypoints treballen amb els valors que escriu l'usuari (ENU, metres,
    yaw en graus).
  - La conversió ENU -> NED la fa el node abans d'entregar la ruta al seguidor.
"""
import math

from .path_utils import landing_due, ramp_angle, ramp_point


def parse_waypoints(text):
    """Analitza una ruta 'x,y[,yaw_deg];x,y[,yaw_deg];...' -> [(x, y, yaw_deg o None), ...].

    Tolera espais i un ';' final. Accepta enters com a float (DIARI §6).
    Llança ValueError si el text és buit, mal format o conté valors no finits (NaN/inf).
    """
    if not isinstance(text, str):
        raise ValueError('La ruta ha de ser un text')
    net = text.strip()
    if net.endswith(';'):
        net = net[:-1].strip()
    if not net:
        raise ValueError('La ruta és buida')

    punts = []
    for i, bloc in enumerate(net.split(';'), start=1):
        bloc = bloc.strip()
        if not bloc:
            raise ValueError(f'Punt {i} buit a la ruta')
        camps = [c.strip() for c in bloc.split(',')]
        if len(camps) not in (2, 3):
            raise ValueError(f'Punt {i} ({bloc!r}): calen 2 o 3 camps (x,y[,yaw_deg])')
        valors = []
        for camp in camps:
            try:
                v = float(camp)
            except ValueError as exc:
                raise ValueError(f'Punt {i} ({bloc!r}): valor no numèric {camp!r}') from exc
            if not math.isfinite(v):
                raise ValueError(f'Punt {i} ({bloc!r}): valor no finit {camp!r}')
            valors.append(v)
        yaw = valors[2] if len(valors) == 3 else None
        punts.append((valors[0], valors[1], yaw))
    return punts


def check_waypoints(punts, max_distance):
    """Comprova que la ruta no és buida i cap punt és a més de `max_distance` m de (0, 0).

    Llança ValueError si algun punt supera el límit.
    """
    if not punts:
        raise ValueError('La ruta és buida')
    if not math.isfinite(max_distance) or max_distance < 0.0:
        raise ValueError(f'max_distance no vàlid: {max_distance}')
    for i, (x, y, _) in enumerate(punts, start=1):
        if not (math.isfinite(x) and math.isfinite(y)):
            raise ValueError(f'Punt {i}: coordenades no finites ({x}, {y})')
        d = math.hypot(x, y)
        if d > max_distance:
            raise ValueError(
                f'Punt {i} ({x}, {y}) a {d:.2f} m de l\'origen (màxim {max_distance:.2f} m)'
            )


MAX_Z_TERRA = 1.0   # m: |z| màxima que pot creure PX4 tenir a terra (mesurat: -0,37 a +0,44, §37)


def consigna_z_relativa(z_terra_ned, altitude, max_z_terra=MAX_Z_TERRA):
    """z NED de la consigna per volar `altitude` m PER SOBRE del punt d'enlairament (DIARI §37).

    La z que PX4 creu tenir a terra (`z_terra_ned`, NED: amunt és negatiu) no és 0: l'origen
    vertical de l'EKF2 se'n va fins a ±0,44 m abans d'enlairar. Una consigna absoluta
    (-altitude) heretaria aquest error; la relativa el cancel·la: z_terra - altitude.
    Llança ValueError si z_terra no és finita o |z_terra| > max_z_terra (dron que no és a
    terra o estimació d'alçada dolenta: millor no enlairar).
    """
    if not math.isfinite(z_terra_ned):
        raise ValueError(f'z a terra no finita: {z_terra_ned}')
    if not (math.isfinite(altitude) and altitude > 0.0):
        raise ValueError(f'altitud no vàlida: {altitude}')
    if abs(z_terra_ned) > max_z_terra:
        raise ValueError(
            f'PX4 creu que el dron és a z {z_terra_ned:+.2f} m a terra (màxim ±{max_z_terra:.2f} m): '
            "no és a terra o l'alçada estimada és dolenta"
        )
    return z_terra_ned - altitude


class RouteTracker:
    """Estat d'una ruta per punts, SENSE ROS. Treballa en NED (el node converteix abans).

    Cada tram k va de l'objectiu del punt anterior (o d'`inici_xy` per a k = 0) fins a
    `punts_ned[k]`, avançant a `speed` m/s (`speed <= 0`: de cop) i girant cap al yaw del punt
    a `yaw_rate` rad/s (si el punt no té yaw, manté l'últim yaw demanat).

    Un punt es dona per assolit quan `z_ok` és True i la distància a `pos_xy` és < `tol_xy`.
    Un cop assolit, el rellotge de pausa (`pause` als punts intermedis, `hold` a l'últim)
    continua corrent encara que el dron surti momentàniament de la tolerància.
    """

    def __init__(self, punts_ned, inici_xy, inici_yaw, speed, yaw_rate, tol_xy, pause, hold):
        if not punts_ned:
            raise ValueError('La ruta ha de tenir com a mínim un punt')
        self._punts = [
            (float(x), float(y), None if yaw is None else float(yaw))
            for x, y, yaw in punts_ned
        ]
        self._origen = (float(inici_xy[0]), float(inici_xy[1]))
        self._yaw_inici = float(inici_yaw)
        self._speed = float(speed)
        self._yaw_rate = float(yaw_rate)
        self._tol_xy = float(tol_xy)
        self._pause = max(0.0, float(pause))
        self._hold = max(0.0, float(hold))

        self._index = 0
        self._t_tram = None
        self._t_assolit = None
        self._acabat = False

    @property
    def index(self):
        """Índex del punt actual (0 .. len(punts) - 1)."""
        return self._index

    def _consigna_tram(self, t):
        dt = t - self._t_tram
        tx, ty, tyaw = self._punts[self._index]
        if self._speed <= 0.0:
            x, y = tx, ty
        else:
            x, y = ramp_point(self._origen, (tx, ty), self._speed, dt)
        yaw_final = self._yaw_inici if tyaw is None else tyaw
        yaw = ramp_angle(self._yaw_inici, yaw_final, self._yaw_rate, dt)
        return x, y, yaw

    def update(self, t, pos_xy, z_ok):
        """Actualitza l'estat a l'instant `t` (s) i retorna `(x, y, yaw, esdeveniment)`.

        `esdeveniment`: None, `('ASSOLIT', k)`, `('TRAM', k)` o `('FI',)`.
        Després de `('FI',)` continua retornant la consigna de l'últim punt (cal un setpoint
        mentre PX4 no confirma el mode Land).
        """
        t = float(t)
        if self._t_tram is None:
            self._t_tram = t

        x, y, yaw = self._consigna_tram(t)
        if self._acabat:
            return x, y, yaw, None

        tx, ty, _ = self._punts[self._index]
        if self._t_assolit is None:
            if z_ok and math.hypot(pos_xy[0] - tx, pos_xy[1] - ty) < self._tol_xy:
                self._t_assolit = t
                return x, y, yaw, ('ASSOLIT', self._index)
            return x, y, yaw, None

        # Ja hem assolit el punt actual: esperem `pause` (intermedi) o `hold` (últim).
        ultim = self._index == len(self._punts) - 1
        if ultim:
            if landing_due(self._t_assolit, t, self._hold):
                self._acabat = True
                return x, y, yaw, ('FI',)
            return x, y, yaw, None

        if t - self._t_assolit >= self._pause:
            self._origen = (tx, ty)
            self._yaw_inici = yaw
            self._index += 1
            self._t_tram = t
            self._t_assolit = None
            x, y, yaw = self._consigna_tram(t)
            return x, y, yaw, ('TRAM', self._index)

        return x, y, yaw, None
