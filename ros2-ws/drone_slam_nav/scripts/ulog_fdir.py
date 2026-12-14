"""Veredicte de PX4 per a la Fita 5b: què ha passat DINS de l'EKF2 en un aïllament del GPS.

Dona, amb el rellotge de PX4 (sense el límit de 5 Hz d'estimator_status_flags per DDS):
  - l'últim GPS abans d'un silenci (jamming), l'ordre 43006, el seu ACK, la caiguda de
    cs_gnss_pos, la 1a mostra de visió que arriba a PX4 i la pujada de cs_ev_pos;
  - la comprovació de la cursa (PRE_AUDITORIA C1): la 1a mostra de visió ha d'arribar DESPRÉS
    que cs_gnss_pos caigui;
  - xy_valid, resets de posició, error PX4 - realitat (respecte de l'inici), failsafes, modes,
    i forats de setpoints / QGC / visió si el dron ha estat armat.
Ús (dins del contenidor): PYTHONPATH=<scripts>/pylib python3 ulog_fdir.py <fitxer.ulg> [...]
"""
import sys

import numpy as np
from pyulog import ULog

TOPICS = ['vehicle_command', 'vehicle_command_ack', 'estimator_status_flags', 'vehicle_visual_odometry',
          'sensor_gps', 'vehicle_local_position', 'vehicle_local_position_groundtruth', 'vehicle_status',
          'failsafe_flags', 'offboard_control_mode', 'manual_control_setpoint', 'estimator_aid_src_ev_pos']
# vehicle_visual_odometry NO serveix per datar la 1a mostra de visió: el logger s'hi subscriu tard quan el
# tòpic neix a mig log (mesurat: +572 ms). estimator_aid_src_ev_pos el publica l'EKF2 a cada mostra que processa.


def canvis(t, v):
    """[(t, valor nou)] de cada canvi d'una sèrie (inclou el valor inicial)."""
    v = np.asarray(v).astype(int)
    k = np.concatenate([[0], np.nonzero(np.diff(v))[0] + 1])
    return [(int(t[i]), int(v[i])) for i in k]


def forat(x, a, b):
    x = np.asarray(x).astype(np.int64)
    x = x[(x >= a) & (x <= b)]
    return (len(x), float(np.diff(x).max()) / 1e3) if len(x) > 1 else (len(x), 0.0)


def analitza(path):
    u = ULog(path, TOPICS)
    d = {x.name: x.data for x in u.data_list if x.multi_id == 0}
    T0 = u.start_timestamp
    s = lambda t: f'{(t - T0) / 1e6:.3f} s'                                    # noqa: E731
    ms = lambda a, b: 'no vist' if a is None or b is None else f'{(a - b) / 1e3:+.0f} ms'  # noqa: E731
    print(f'== {path} ({(u.last_timestamp - T0) / 1e6:.1f} s)')

    t_cmd = t_ack = t_gnss = t_ev1 = t_evpos = t_gps_fi = None
    vc = d.get('vehicle_command')
    if vc is not None:
        w = (vc['command'] == 43006)
        off = w & (vc['param3'] < 0.5)
        print(f"  ordres 43006: {int(w.sum())} ({int(off.sum())} d'apagar el GPS, {int((w & ~off).sum())} d'encendre'l)")
        if off.any():
            t_cmd = int(vc['timestamp'][off][0])
    ack = d.get('vehicle_command_ack')
    if ack is not None and t_cmd is not None:
        w = (ack['command'] == 43006) & (ack['timestamp'] >= t_cmd)
        if w.any():
            t_ack = int(ack['timestamp'][w][0])
            print(f"  ACK de la 43006: {int(w.sum())}, resultats {sorted(set(ack['result'][w].tolist()))} (0 = ACCEPTED)")
    # Finestra d'anàlisi: un log pot començar en arrencar PX4 (proves a terra) i dur coses velles.
    A = t_cmd - 20_000_000 if t_cmd is not None else T0
    if t_cmd is not None:
        print(f"  finestra d'anàlisi: des de {s(A)} (20 s abans de l'ordre) fins al final")
    fl = d['estimator_status_flags']
    fl = {k: v[fl['timestamp'] >= A] for k, v in fl.items()}
    for camp in ('cs_gnss_pos', 'cs_ev_pos', 'cs_ev_yaw', 'cs_mag_hdg', 'cs_gnss_vel'):
        if camp in fl:
            c = canvis(fl['timestamp'], fl[camp])
            print(f'  {camp}: ' + ', '.join(f'{s(t)} -> {bool(v)}' for t, v in c[:8]))
    cg = canvis(fl['timestamp'], fl['cs_gnss_pos'])
    ce = canvis(fl['timestamp'], fl['cs_ev_pos'])
    t_gnss = next((t for t, v in cg[1:] if v == 0), None)
    t_evpos = next((t for t, v in ce[1:] if v == 1), None)
    ev = d.get('vehicle_visual_odometry')
    aid = d.get('estimator_aid_src_ev_pos')
    t_ev1s = None
    if aid is not None and len(aid['timestamp']):
        t_ev1 = int(aid['timestamp'][0])              # quan l'EKF2 PROCESSA la 1a mostra de visió
        t_ev1s = int(aid['timestamp_sample'][0])      # instant en què es va MESURAR aquella mostra
    g = d.get('sensor_gps')
    if g is not None and (g['timestamp'] >= A).sum() > 1:
        tg = g['timestamp'].astype(np.int64)
        fix = sorted(set(g['fix_type'][tg >= A].tolist()))
        tg = tg[tg >= A]
        dt_tipic = float(np.median(np.diff(tg))) / 1e3
        k = np.nonzero(np.diff(tg) > 250000)[0]
        if dt_tipic > 100:
            print(f'  GPS: al log només n\'hi ha una mostra cada {dt_tipic:.0f} ms: no serveix per datar un silenci; fix_type {fix}')
        elif len(k):
            t_gps_fi = int(tg[k[0]])
            print(f'  GPS: silenci de {(tg[k[0] + 1] - tg[k[0]]) / 1e6:.2f} s després de {s(t_gps_fi)}; fix_type {fix}')
        elif u.last_timestamp - tg[-1] > 250000:
            t_gps_fi = int(tg[-1])
            print(f'  GPS: última mostra a {s(t_gps_fi)} ({(u.last_timestamp - tg[-1]) / 1e6:.2f} s abans del final); fix_type {fix}')
        else:
            print(f'  GPS: sense silencis, interval màx {np.diff(tg).max() / 1e3:.0f} ms; fix_type {fix}')

    if t_cmd is not None:
        print(f'  CRONOLOGIA (PX4): ordre 43006 a {s(t_cmd)}'
              + (f' ({ms(t_cmd, t_gps_fi)} després de l\'últim GPS)' if t_gps_fi else '')
              + f' | ACK {ms(t_ack, t_cmd)} | cs_gnss_pos False {ms(t_gnss, t_cmd)} | 1a mostra de visió: mesurada {ms(t_ev1s, t_cmd)}, '
              f'processada per l\'EKF2 {ms(t_ev1, t_cmd)} | cs_ev_pos True {ms(t_evpos, t_cmd)}')
        if t_ev1 is not None and t_gnss is not None:
            ok = t_ev1s > t_gnss
            print(f"  CURSA C1: la 1a mostra de visió que veu l'EKF2 es va mesurar {ms(t_ev1s, t_gnss)} i es processa "
                  f"{ms(t_ev1, t_gnss)} respecte de la caiguda de cs_gnss_pos -> "
                  + ('OK (cap mostra de visió amb el GPS actiu)' if ok else 'MALAMENT: visió amb el GPS encara actiu'))
    else:
        print(f"  cap ordre d'aïllament | mostres de visió rebudes per PX4: {0 if aid is None else len(aid['timestamp'])} processades per l'EKF2")

    lp, gt = d['vehicle_local_position'], d.get('vehicle_local_position_groundtruth')
    lp = {k: v[lp['timestamp'] >= A] for k, v in lp.items()}
    t = lp['timestamp'].astype(np.int64)
    inval = t[lp['xy_valid'] == 0]
    print(f"  xy_valid False: {len(inval)} de {len(t)} mostres"
          + (f' (de {s(inval[0])} a {s(inval[-1])})' if len(inval) else '') + f" | resets de posició xy: "
          f"{int(lp['xy_reset_counter'][-1]) - int(lp['xy_reset_counter'][0])}"
          + ''.join(f' ({s(tt)})' for tt, _ in canvis(t, lp['xy_reset_counter'])[1:6]))
    if gt is not None:
        ex = lp['x'] - np.interp(t, gt['timestamp'], gt['x'])
        ey = lp['y'] - np.interp(t, gt['timestamp'], gt['y'])
        e = np.hypot(ex - ex[0], ey - ey[0])
        txt = f'  error PX4 - realitat (xy, respecte de l\'inici): màx {e.max():.3f} m a {s(t[e.argmax()])} (abans de la 43006: màx {e[t < (t_cmd or t[-1] + 1)].max():.3f} m), final {e[-1]:.3f} m'
        if t_evpos is not None:
            w = t >= t_evpos + 3e6
            if w.any():
                txt += f' | des de 3 s després de cs_ev_pos: mitjana {e[w].mean():.3f} m, màx {e[w].max():.3f} m'
        print(txt)

    vs = d['vehicle_status']
    tv = vs['timestamp'].astype(np.int64)
    arm = (vs['arming_state'] == 2)
    print(f"  armat: {'sí' if arm.any() else 'no'} | nav_state {sorted(set(vs['nav_state'].tolist()))} | failsafe màx {int(vs['failsafe'].max())}")
    if arm.any():
        a, b = int(tv[arm][0]), int(tv[arm][-1])
        land = tv[arm & (vs['nav_state'] == 18)]
        tl = int(land[0]) if len(land) else b
        n4, g4 = forat(d['offboard_control_mode']['timestamp'], a, tl)
        n5, g5 = forat(d['manual_control_setpoint']['timestamp'], a, b)
        ff = d['failsafe_flags']
        wf = (ff['timestamp'] >= a) & (ff['timestamp'] <= tl)
        wb = (ff['timestamp'] >= a) & (ff['timestamp'] <= b)
        print(f"  tram armat {s(a)}..{s(b)}: setpoints fins al LAND {n4}, màx {g4:.0f} ms | QGC màx {g5:.0f} ms | offboard_lost "
              f"{int(ff['offboard_control_signal_lost'][wf].sum())}, manual_lost {int(ff['manual_control_signal_lost'][wb].sum())}")
        if ev is not None:
            n1, g1 = forat(ev['timestamp'], a, b)
            txt = f'  visió arribada a PX4 (armat): {n1} mostres, interval màx {g1:.0f} ms'
            if aid is not None and t_evpos is not None:
                n3, g3 = forat(np.unique(aid['time_last_fuse']), t_evpos, b)
                w = (aid['timestamp'] >= t_evpos) & (aid['timestamp'] <= b)
                txt += (f" | EKF2: {n3} fusions, màx {g3:.0f} ms entre fusions, ràtio màx "
                        f"{max(aid['test_ratio[0]'][w].max(), aid['test_ratio[1]'][w].max()):.3f}")
            print(txt)


for f in sys.argv[1:]:
    analitza(f)
