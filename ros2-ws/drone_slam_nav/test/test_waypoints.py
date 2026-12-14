"""Tests de waypoints.py (parseig, validació i seguiment de rutes sense ROS)."""
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))

from drone_slam_nav.waypoints import check_waypoints, parse_waypoints  # noqa: E402


# ------------------------------------------------------------ parse_waypoints i check_waypoints

def test_parse_single_waypoint():
    assert parse_waypoints('2,4.5') == [(2.0, 4.5, None)]


def test_parse_multiple_waypoints_with_optional_yaw():
    assert parse_waypoints('2,4.5;-4,4.5,90') == [(2.0, 4.5, None), (-4.0, 4.5, 90.0)]


def test_parse_tolerates_spaces_and_trailing_semicolon():
    assert parse_waypoints(' 2 , 4.5 ; 0,0 ; ') == [(2.0, 4.5, None), (0.0, 0.0, None)]


def test_parse_integers_become_floats():
    punts = parse_waypoints('4,0')
    assert punts == [(4.0, 0.0, None)]
    assert isinstance(punts[0][0], float) and isinstance(punts[0][1], float)


@pytest.mark.parametrize('text', [
    '',
    '   ',
    ';',
    ' ; ',
    '2',
    '2,3,4,5',
    'a,b',
    'nan,0',
    'inf,0',
    '-inf,0',
    '2,4.5,nan',
    '2,4.5;;0,0',
])
def test_parse_invalid_raises_value_error(text):
    with pytest.raises(ValueError):
        parse_waypoints(text)


def test_check_waypoints_distance_limit():
    check_waypoints([(14.0, 14.0, None)], 20.0)   # 19.80 m <= 20.0 m -> passa
    with pytest.raises(ValueError):
        check_waypoints([(15.0, 15.0, None)], 20.0)   # 21.21 m > 20.0 m -> falla
    with pytest.raises(ValueError):
        check_waypoints([], 20.0)


# ------------------------------------------------------------ RouteTracker

import math  # noqa: E402
from drone_slam_nav.path_utils import ramp_point  # noqa: E402
from drone_slam_nav.waypoints import RouteTracker  # noqa: E402


def _tracker(punts, inici=(0.0, 0.0), inici_yaw=0.0, speed=1.0,
             yaw_rate=math.radians(30.0), tol_xy=0.2, pause=3.0, hold=8.0):
    return RouteTracker(punts, inici, inici_yaw, speed, yaw_rate, tol_xy, pause, hold)


def test_tracker_t0_returns_start_pose_and_yaw():
    tr = _tracker([(4.0, 0.0, math.radians(90.0))], inici=(1.0, -2.0), inici_yaw=math.radians(15.0))
    x, y, yaw, ev = tr.update(0.0, (1.0, -2.0), True)
    assert (x, y) == pytest.approx((1.0, -2.0))
    assert yaw == pytest.approx(math.radians(15.0))
    assert ev is None and tr.index == 0


def test_tracker_mid_segment_matches_ramp_point():
    tr = _tracker([(3.0, 4.0, None)], inici=(0.0, 0.0), speed=1.0)
    tr.update(10.0, (0.0, 0.0), True)
    x, y, _, ev = tr.update(12.5, (1.0, 1.3), True)
    rx, ry = ramp_point((0.0, 0.0), (3.0, 4.0), 1.0, 2.5)
    assert (x, y) == pytest.approx((rx, ry))
    assert ev is None


def test_tracker_setpoint_never_overshoots_waypoint():
    tr = _tracker([(3.0, 4.0, None)], inici=(0.0, 0.0), speed=2.0)
    tr.update(0.0, (0.0, 0.0), True)
    x, y, _, ev = tr.update(100.0, (0.0, 0.0), True)
    assert (x, y) == pytest.approx((3.0, 4.0))
    assert ev is None


def test_tracker_requires_both_xy_tol_and_z_ok():
    tr = _tracker([(2.0, 0.0, None)], tol_xy=0.2)
    tr.update(0.0, (0.0, 0.0), True)
    # Massa lluny en xy, z bé -> no assolit
    assert tr.update(5.0, (1.7, 0.0), True)[3] is None
    # Dins xy, però z malament -> no assolit
    assert tr.update(6.0, (1.95, 0.0), False)[3] is None
    # Tots dos bé -> ASSOLIT
    assert tr.update(7.0, (1.95, 0.0), True)[3] == ('ASSOLIT', 0)


def test_tracker_pause_and_next_segment_starts_from_previous_target():
    tr = _tracker([(2.0, 0.0, None), (2.0, 4.0, None)], speed=1.0, tol_xy=0.2, pause=3.0)
    tr.update(0.0, (0.0, 0.0), True)
    # Assolit amb un petit error de posició (1.85, 0.05)
    assert tr.update(5.0, (1.85, 0.05), True)[3] == ('ASSOLIT', 0)
    # Abans de 3 s de pausa no avança
    assert tr.update(7.9, (1.85, 0.05), True)[3] is None
    assert tr.index == 0
    # Als 3 s comença el tram 1 DES DEL PUNT 0 (2.0, 0.0), no des de (1.85, 0.05)
    x, y, _, ev = tr.update(8.0, (1.85, 0.05), True)
    assert ev == ('TRAM', 1) and tr.index == 1
    assert (x, y) == pytest.approx((2.0, 0.0))
    # 1 s més tard ha avançat 1 m cap a (2.0, 4.0) des de (2.0, 0.0)
    x, y, _, _ = tr.update(9.0, (1.9, 0.9), True)
    assert (x, y) == pytest.approx((2.0, 1.0))


def test_tracker_no_yaw_keeps_previous_commanded_yaw():
    yaw0 = math.radians(40.0)
    tr = _tracker([(2.0, 0.0, None), (2.0, 2.0, None)], inici_yaw=yaw0, pause=1.0)
    assert tr.update(0.0, (0.0, 0.0), True)[2] == pytest.approx(yaw0)
    assert tr.update(3.0, (2.0, 0.0), True)[2] == pytest.approx(yaw0)
    _, _, yaw, ev = tr.update(4.0, (2.0, 0.0), True)
    assert ev == ('TRAM', 1)
    assert yaw == pytest.approx(yaw0)
    assert tr.update(5.0, (2.0, 1.0), True)[2] == pytest.approx(yaw0)


def test_tracker_yaw_turns_shortest_path_across_pi():
    r = math.radians
    tr = _tracker([(2.0, 0.0, r(-170.0))], inici_yaw=r(170.0), yaw_rate=r(30.0))
    assert tr.update(0.0, (0.0, 0.0), True)[2] == pytest.approx(r(170.0))
    # 0.5 s a 30°/s = +15° -> 185° == -175° (passa per 180°, no per 0°)
    assert tr.update(0.5, (0.5, 0.0), True)[2] == pytest.approx(r(-175.0))
    assert tr.update(1.0, (1.0, 0.0), True)[2] == pytest.approx(r(-170.0))


def test_tracker_last_point_waits_hold_and_emits_fi_once():
    tr = _tracker([(1.0, 0.0, None), (2.0, 0.0, None)], pause=1.0, hold=8.0)
    tr.update(0.0, (0.0, 0.0), True)
    assert tr.update(2.0, (1.0, 0.0), True)[3] == ('ASSOLIT', 0)
    assert tr.update(3.0, (1.0, 0.0), True)[3] == ('TRAM', 1)
    assert tr.update(5.0, (2.0, 0.0), True)[3] == ('ASSOLIT', 1)
    # 1 s (pause) no és prou: a l'últim punt espera hold (8 s)
    assert tr.update(6.5, (2.0, 0.0), True)[3] is None
    assert tr.update(12.9, (2.0, 0.0), True)[3] is None
    x, y, _, ev = tr.update(13.0, (2.0, 0.0), True)
    assert ev == ('FI',) and (x, y) == pytest.approx((2.0, 0.0))
    # Després de FI no torna a emetre FI i manté l'últim punt
    x2, y2, _, ev2 = tr.update(20.0, (2.0, 0.0), True)
    assert ev2 is None and (x2, y2) == pytest.approx((2.0, 0.0))


def test_tracker_speed_zero_jumps_to_target():
    tr = _tracker([(4.0, -3.0, None)], inici=(0.0, 0.0), speed=0.0)
    x, y, _, ev = tr.update(0.0, (0.0, 0.0), True)
    assert (x, y) == pytest.approx((4.0, -3.0))
    assert ev is None


def test_tracker_single_waypoint_route():
    tr = _tracker([(2.0, 0.0, None)], pause=2.0, hold=5.0)
    tr.update(0.0, (0.0, 0.0), True)
    assert tr.update(3.0, (2.0, 0.0), True)[3] == ('ASSOLIT', 0)
    assert tr.update(7.9, (2.0, 0.0), True)[3] is None
    assert tr.update(8.0, (2.0, 0.0), True)[3] == ('FI',)


def test_tracker_drift_out_during_pause_does_not_reset_timer():
    tr = _tracker([(2.0, 0.0, None), (4.0, 0.0, None)], tol_xy=0.2, pause=3.0)
    tr.update(0.0, (0.0, 0.0), True)
    assert tr.update(4.0, (2.0, 0.0), True)[3] == ('ASSOLIT', 0)
    # El dron surt fora de tol_xy i z_ok=False durant la pausa: el rellotge NO es reinicia
    assert tr.update(5.0, (0.0, 0.0), False)[3] is None
    assert tr.update(6.5, (5.0, 5.0), False)[3] is None
    assert tr.update(7.0, (5.0, 5.0), False)[3] == ('TRAM', 1)


# ------------------------------------------------------------ consigna_z_relativa (DIARI §37)

from drone_slam_nav.waypoints import consigna_z_relativa  # noqa: E402


def test_consigna_z_terra_zero_igual_que_absoluta():
    assert consigna_z_relativa(0.0, 2.0) == pytest.approx(-2.0)


@pytest.mark.parametrize('z_terra, esperat', [
    (0.35, -1.65),    # atac_jamming_v2: PX4 creia +0,35 m NED a terra (0,35 m per sota del terra)
    (-0.37, -2.37),   # atac_step35: PX4 creia -0,37 m NED (0,37 m per sobre)
    (0.44, -1.56),    # atac_jamming
])
def test_consigna_z_relativa_als_vols_mesurats(z_terra, esperat):
    # La consigna queda sempre 2,0 m per sobre de la z de terra: l'alçada real sobre el terra
    # és la mateixa a cada vol encara que l'origen de l'EKF2 estigui desplaçat.
    z = consigna_z_relativa(z_terra, 2.0)
    assert z == pytest.approx(esperat)
    assert z_terra - z == pytest.approx(2.0)


@pytest.mark.parametrize('z_terra', [1.01, -1.01, 5.0])
def test_consigna_z_refusa_dron_que_no_es_a_terra(z_terra):
    with pytest.raises(ValueError):
        consigna_z_relativa(z_terra, 2.0)


def test_consigna_z_limit_inclos():
    assert consigna_z_relativa(1.0, 2.0) == pytest.approx(-1.0)
    assert consigna_z_relativa(-1.0, 2.0) == pytest.approx(-3.0)


@pytest.mark.parametrize('z_terra, alt', [
    (math.nan, 2.0), (math.inf, 2.0), (0.0, math.nan), (0.0, 0.0), (0.0, -2.0),
])
def test_consigna_z_valors_no_valids(z_terra, alt):
    with pytest.raises(ValueError):
        consigna_z_relativa(z_terra, alt)
