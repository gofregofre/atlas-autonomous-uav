#!/usr/bin/env python3
"""Escriu ~/atlas_media_export/METRIQUES.md: valor del teaser | valor recalculat | diferència.

Llegeix metriques_g6.json (g6_dades.py, g6_fita4.py, g6_c2nou.py, g3_metriques.py). Els valors del teaser són
copiats a mà de teaser_atlas/TEASER_ATLAS_DRON_SLAM_NAV.md (§3–§8), amb la secció al costat.
"""
import json
import os
import sys

OUT = os.path.expanduser(sys.argv[1] if len(sys.argv) > 1 else '~/atlas_media_export')
M = json.load(open(os.path.join(OUT, 'metriques_g6.json')))


def fila(nom, teaser, recalc, unitat='', dec=3, nota=''):
    if teaser is None or recalc is None:
        dif = '—'
    else:
        d = recalc - teaser
        dif = f'{d:+.{dec}f} {unitat}'.strip()
    t = '—' if teaser is None else f'{teaser:.{dec}f} {unitat}'.strip()
    r = '—' if recalc is None else f'{recalc:.{dec}f} {unitat}'.strip()
    return f'| {nom} | {t} | {r} | {dif} | {nota} |'


CAP = '| Mètrica | Teaser | Recalculat | Diferència | Nota |\n|---|---|---|---|---|'
L = ['# METRIQUES — recalculades des dels CSV exportats (G6)', '',
     'Generat per `media_export/fer_metriques.py` a partir de `metriques_g6.json`. '
     'Totes les xifres «recalculat» surten dels CSV/rosbags d\'aquesta carpeta o dels logs dels vols reals '
     '(columna *Nota*). Criteris: mostres amb el dron **armat**; error xy = |PX4 (o EKF) − realitat| en planta; '
     'distància mínima = de la posició real a la superfície dels obstacles amb z ≥ 1,0 m (com `nav_monitor`).', '']

# ---------------- Fita 4
f4 = M.get('fita4')
L += ['## Fita 4 — `G6_fita4_traj.csv` (vol NOU, rosbag `fita4_g4`, 2026-12-11)', '',
      '> **Atenció:** NO és el vol de la captura 04 (d\'aquell vol no es va desar cap trajectòria). '
      'És un vol nou amb el mateix codi, el mateix objectiu (8,5; 8,5) i el mapa buit a l\'inici. '
      'Les xifres del teaser i les d\'aquest vol NO han de coincidir exactament.', '']
if f4:
    L += [CAP,
          fila('EKF 2D RMS xy (armat)', 0.027, f4['ekf_rms_xy_m_armat'], 'm', 3, f'{f4["mostres_ekf_armat"]} mostres /ekf/pose'),
          fila('EKF 2D màx xy (armat)', None, f4['ekf_max_xy_m_armat'], 'm'),
          fila('NEES mitjà (3 GL, armat)', 2.08, f4['nees_mitja_armat'], '', 2, f'{f4["nees_dins_95_pct_armat"]} % < 7,81'),
          fila('Distància mín. a superfície', 0.95, f4['dist_min_superficie_columna_m'], 'm', 2,
               f'{f4["dist_min_on"][0]}; marge s/hèlix {f4["marge_sobre_helix_m"]:+.2f} m (teaser +0,57)'),
          fila('Arribada a l\'objectiu (final)', 0.03, f4['objectiu_dist_final_m'], 'm', 2,
               f'mínim durant el vol {f4["objectiu_dist_min_m"]:.3f} m'),
          fila('Alçada real màx', None, f4['z_gt_max_m'], 'm', 2),
          fila('Distància 2D recorreguda', None, f4['dist_2d_armat_m'], 'm', 2, f'{f4["durada_armat_s"]} s armat'),
          '', f'Mapa final: {f4["mapa"]["cel_ocupades"]} cel·les ocupades, {f4["mapa"]["cel_lliures"]} lliures, '
          f'{f4["mapa"]["cel_desconegudes"]} desconegudes ({f4["mapa"]["mida"][0]}×{f4["mapa"]["mida"][1]} a '
          f'{f4["mapa"]["resolucio_m"]:.2f} m). `z_est_m` = {f4["z_est_font"]}.', '']

# ---------------- 5a
a = M['5a_rutaE']
L += ['## Fita 5a — `G6_5a_rutaE_traj.csv` (vol `v2c`, Ruta E, 0 % GPS)', '', CAP,
      fila('RMS xy PX4 vs real', 0.083, a['rms_xy_m'], 'm', 3, f'{a["mostres_armat"]} mostres a 20 Hz'),
      fila('Error xy màx', 0.235, a['max_xy_m'], 'm', 3),
      fila('Error d\'alçada màx', 0.082, a['max_err_z_m'], 'm', 3, 'teaser: «alçada 0,082 m» = error z'),
      fila('Alçada real màx (ENU)', None, a['z_gt_max_enu_m'], 'm', 2, f'{a["alcada_max_sobre_armat_m"]:.2f} m sobre el punt d\'armat'),
      fila('Distància mín. a superfície', None, a['dist_min_superficie_m'], 'm', 2, a['dist_min_obstacle'] + ' (HISTORIAL: 1,51 m)'),
      fila('Mesures EV rebutjades', 0, a['rebutjades_ratio_gt_1'], '', 0,
           f'**DISCREPÀNCIA de denominador:** el teaser diu 0/1.629, que és del vol `epica`; el vol `v2c` té '
           f'0/{a["mostres_ev_total"]} (`ev_v2c.csv`)'),
      fila('Distància 2D recorreguda (armat)', 43.4, a['dist_2d_armat_m'], 'm', 1,
           'el teaser dona la longitud PLANIFICADA (43,4 m); això és el recorregut real en planta'),
      '']

# ---------------- 5b
L += ['## Fita 5b — `G6_5b_<atac>_fdir.csv` + `_events.json` (4 vols reals amb atac)', '',
      'Temps de detecció segons el jutge `fdir_monitor` (línies VEREDICTE del log); comprovació independent '
      'amb el CSV a 20 Hz (resolució ~50 ms, sempre una mica més tard).', '',
      '| Atac | Mètrica | Teaser | Recalculat | Diferència | Nota |', '|---|---|---|---|---|---|']
TB = {'jamming': (256, 565, 0.227), 'salt10': (307, 638, 0.363), 'subporta': (327, 674, 0.377),
      'rana': (1465, 1796, 0.729)}
for k, (al, vis, emax) in TB.items():
    b = M['5b'][k]
    L.append(f'| {k} | alarma (ms) | {al} | {b["alarma_ms_jutge"]} (CSV {b["alarma_ms_csv20Hz"]}) | '
             f'{b["alarma_ms_jutge"] - al:+d} | jutge exacte; CSV a 20 Hz |')
    L.append(f'| {k} | atac → EKF2 en LiDAR (ms) | {vis} | {b["atac_a_ekf2_visio_ms_ulog"]} | '
             f'{b["atac_a_ekf2_visio_ms_ulog"] - vis:+d} | del veredicte (ulog); no recalculable des del CSV |')
    L.append(f'| {k} | error màx xy (m) | {emax:.3f} | {b["max_xy_m"]:.3f} | {b["max_xy_m"] - emax:+.3f} | '
             f'RMS {b["rms_xy_m"]:.3f} m ({b["mostres_armat"]} mostres) |')
L.append('')

# ---------------- 5c
c = M['5c_c2']
L += ['## Fita 5c — `G6_5c_c2_traj.csv` (vol `c2` de la captura 07, `teaser_atlas/logs_5c/`)', '', CAP,
      fila('RMS xy PX4 vs real', 0.072, c['rms_xy_m'], 'm', 3, f'{c["mostres_armat"]} mostres'),
      fila('Error xy màx', 0.176, c['max_xy_m'], 'm', 3),
      fila('Alçada real màx', 3.24, c['z_gt_max_enu_m'], 'm', 2,
           f'z ENU del món; sobre el punt d\'armat: {c["alcada_max_sobre_armat_m"]:.2f} m'),
      fila('Distància mín. a superfície', 0.89, c['dist_min_superficie_m'], 'm', 2, c['dist_min_obstacle']),
      fila('Mesures EV rebutjades', 0, c['rebutjades_ratio_gt_1'], '', 0, f'0/{c["mostres_ev_total"]} (teaser 0/1.026)'),
      fila('Error d\'alçada màx', None, c['max_err_z_m'], 'm', 3),
      '']
if 'c2_nou' in M:
    n = M['c2_nou']
    L += ['### Vol `c2m` NOU (rosbag `c2_g2`, 2026-12-11) — font de G2', '',
          '> G2 s\'ha gravat d\'un vol NOU (cal un rosbag i el vol de la captura 07 no en tenia). Mateix codi i objectiu '
          '(−9,125; −2,75; 2,0). **Atenció:** el dron va arribar a 0,20 m de l\'objectiu efectiu, però després el '
          'planificador va dir «sense camí» i el seguidor va aterrar per ENCALLAMENT als 25 s: l\'script el marca '
          '«el vol NO compta». L\'interval EV màxim va ser 209 ms (8,9 Hz; els vols nets fan 110–134 ms), '
          'i segueix per sota de 300 ms. (La hipòtesi «és la càrrega de la captura» queda feble: el vol `c2n`, SENSE captura '
          'però amb el mateix bag gran, dona 200 ms.)', '', CAP,
          fila('RMS xy PX4 vs real', 0.072, n.get('rms_xy_m'), 'm', 3, n.get('font', '')),
          fila('Error xy màx', 0.176, n.get('max_xy_m'), 'm', 3),
          fila('Alçada real màx', 3.24, n.get('z_gt_max_enu_m'), 'm', 2),
          fila('Distància mín. a superfície', 0.89, n.get('dist_min_superficie_m'), 'm', 2, n.get('dist_min_obstacle', '')),
          fila('Mesures EV rebutjades', 0, n.get('rebutjades_ratio_gt_1'), '', 0, f'0/{n.get("mostres_ev_total")}'),
          '']
if 'c2n' in M:
    n = M['c2n']
    L += ['### Vol `c2n` NOU (rosbag `c2_g2b`, 2026-12-11, sessió 2) — repetició de `c2m` per regravar G2: també ENCALLAT', '',
          '> Mateix codi i objectiu, simulació nova, **sense** captura de pantalla (bag amb `nice -n 10`). El dron arriba a '
          '0,19 m de l\'objectiu efectiu (−8,88; −2,62; 2,12), però el planificador continua movent l\'objectiu (8 cel·les '
          'diferents en 85 s, z 1,12–2,12 m) i el seguidor acaba aterrant per ENCALLAMENT («el vol NO compta»). Per això '
          '**G2 NO s\'ha regravat**: continua sortint de `c2m`. Anàlisi: `docs/DIARI_ERRORS.md` §63. La distància a '
          'l\'objectiu de la taula és la del `nav_monitor` a l\'objectiu DEMANAT.', '', CAP,
          fila('RMS xy PX4 vs real (vigilant)', 0.072, n['vigilant_rms_xy_m'], 'm', 3, n['font']),
          fila('Error xy màx', 0.176, n['vigilant_max_xy_m'], 'm', 3),
          fila('Alçada màx', 3.24, n['z_max_m'], 'm', 2, 'nav_monitor, z ENU'),
          fila('Distància mín. a superfície', 0.89, n['dist_min_superficie_m'], 'm', 2, n['dist_min_obstacle']),
          fila('Distància mín. a l\'objectiu demanat', None, n['objectiu_min_m'], 'm', 2),
          fila('Mesures EV rebutjades', 0, n['ev_ratio_gt_1'], '', 0,
               f'0/{n["ev_mesures"]}; interval EV màx {n["ev_interval_max_ms"]:.0f} ms (sense captura)'),
          '']
if 'g1_c2g1' in M:
    n = M['g1_c2g1']
    L += ['### Vol `c2g1` NOU (2026-12-11) — el que es veu a G1 (captura en directe de Gazebo)', '',
          '> Xifres copiades de les línies RESUM dels jutges (`vigilant`, `nav_monitor`, `odom_monitor`) del log; '
          'el vol ha aterrat a l\'objectiu (no encallat).', '', CAP,
          fila('RMS xy PX4 vs real (vigilant)', 0.072, n['vigilant_rms_xy_m'], 'm', 3, n['font']),
          fila('Error xy màx', 0.176, n['vigilant_max_xy_m'], 'm', 3),
          fila('Alçada màx', 3.24, n['z_max_m'], 'm', 2, 'nav_monitor, z ENU'),
          fila('Distància mín. a superfície', 0.89, n['dist_min_superficie_m'], 'm', 2, n['dist_min_obstacle']),
          fila('Distància mín. a l\'objectiu', None, n['objectiu_min_m'], 'm', 2),
          fila('Mesures EV rebutjades', 0, n['ev_ratio_gt_1'], '', 0,
               f'0/{n["ev_mesures"]}; interval EV màx {n["ev_interval_max_ms"]:.0f} ms (captura en marxa)'),
          '']

# ---------------- 5d
if 'g3' in M:
    g = M['g3']
    A, B, v = g['A_lidar_sol'], g['B_fusio'], g['vol_d1m']
    L += ['## Fita 5d — G3 (A = LiDAR sol / B = fusió LiDAR + radar 77 GHz), `sector_hesco`', '',
          '> **Mètode diferent del teaser.** El teaser (Fase 38a, `.nit_5d/fase38/`) va fer l\'A/B amb un dron QUIET a '
          '(0, 0, 2) i un LiDAR SINTÈTIC 16×360. Aquí l\'A/B és amb els nodes reals (`smoke_sim_node`, '
          '`mmwave_radar_node`, `mapper_3d`, `planner_3d_node`) alimentats pel rosbag d\'un VOL real `d1m` (Gazebo, '
          'LiDAR 3D del model), fins al mateix instant t*. Criteris de comptatge idèntics als de `ab38.py` '
          '(fals = ocupat, z ≥ 0,3 m i > 0,40 m de tota caixa real). ' + g['nota_temps'], '',
          '| Mètrica | Teaser A | Recalculat A | Teaser B | Recalculat B | Nota |', '|---|---|---|---|---|---|',
          f'| Fantasmes dins la cortina | 509 | {A["falsos_dins_cortina"]} | 32 | {B["falsos_dins_cortina"]} | '
          f'reducció recalculada {100 * (1 - B["falsos_dins_cortina"] / A["falsos_dins_cortina"]):.0f} % (teaser −94 %) |',
          f'| Falsos a tot el mapa | — | {A["falsos"]} | — | {B["falsos"]} | inclou terreny i vegetació de baylands que no són a obstacles.yaml |',
          f'| Vòxels `hesco_w` ocupats (≤ 0,20 m) | — | {A["hesco_w_ocupats"]} | 123/131 | {B["hesco_w_ocupats"]} | a t* hesco_w encara és darrere el fum |',
          f'| A* fora de línia tipus 38a: dist. mín. real | 0,55 m | {A["astar38_60ms"]["dist_min_real_m"]:.2f} m | 0,93 m | {B["astar38_60ms"]["dist_min_real_m"]:.2f} m | des de (0,0,2); B travessa {B["astar38_60ms"]["m_dins_cortina"]} m de cortina, A {A["astar38_60ms"]["m_dins_cortina"]} m |',
          f'| A* fora de línia: temps | — | {A["astar38_60ms"]["ms"]} ms | 31–49 ms | {B["astar38_60ms"]["ms"]} ms | mode 60 ms |',
          f'| `/plan` del node a t*: dist. mín. real | — | {A["pla_dist_min_real_m"]:.2f} m | — | {B["pla_dist_min_real_m"]:.2f} m | llargada {A["pla_long_m"]} / {B["pla_long_m"]} m |',
          '',
          '> **No coincideix amb el teaser, i no ho amago.** (1) La fusió sí que redueix els fantasmes de la cortina '
          f'({A["falsos_dins_cortina"]} → {B["falsos_dins_cortina"]}), però menys que al teaser (509 → 32). Hipòtesi NO comprovada: el LiDAR de Gazebo és més dens que el sintètic '
          'i el dron es mou. (2) El sentit de la distància del camí s\'inverteix: a t*, amb A el mur fantasma fa '
          'rodejar la cortina (camí a ~0,6–1,0 m d\'hesco_w); amb B la cortina queda "transparent" però hesco_w encara '
          f'no s\'ha confirmat darrere el fum ({B["hesco_w_ocupats"]} vòxels), i el pla d\'aquell instant passa a '
          f'{B["pla_dist_min_real_m"]:.2f} m d\'hesco_w. Al vol real `d1m` el planificador replanifica quan hesco_w apareix '
          f'(al vol en directe, el /plan passa de 0,25 m a t = 64 s a 0,93 m a t = 72 s) i el jutge mesura un mínim real de '
          f'**{v["dist_min_superficie_m"]:.2f} m** a {v["dist_min_obstacle"]} (marge +0,70 m). Comprovació de reproduïbilitat: la passada B fora de línia dona '
          f'{B["falsos_dins_cortina"]} fantasmes; el mapa del vol en directe en donava 234–243 en t = 60–64 s.', '',
          f'Vol `d1m` (font del bag): vigilant RMS {v["vigilant_rms_xy_m"]} m, màx {v["vigilant_max_xy_m"]} m; mínim a superfície '
          f'{v["dist_min_superficie_m"]} m ({v["dist_min_obstacle"]}); objectiu a {v["objectiu_min_m"]} m; z màx {v["z_max_m"]} m; '
          f'EV rebutjades {v["ev_ratio_gt_1"]}/{v["ev_mesures"]}, interval màx {v["ev_interval_max_ms"]:.0f} ms.', '']
    if 'g3_t72' in M:   # 2n instant (sessió 2): quan hesco_w ja s'ha confirmat darrere el fum
        A2, B2 = M['g3_t72']['A_lidar_sol'], M['g3_t72']['B_fusio']
        L += ['### G3, segon instant: t* = 72 s (`G3_fum_A_lidar_sol_t72.*`, `G3_fum_B_fusio_t72.*`)', '',
              '> ' + M['g3_t72']['nota_temps'] + ' Serveix per ensenyar el moment en què B es recupera: el LiDAR ja ha '
              'confirmat hesco_w darrere el fum i el pla s\'allunya del mur.', '',
              '| Mètrica | A t*=62 | A t*=72 | B t*=62 | B t*=72 |', '|---|---|---|---|---|',
              f'| Fantasmes dins la cortina | {A["falsos_dins_cortina"]} | {A2["falsos_dins_cortina"]} | {B["falsos_dins_cortina"]} | {B2["falsos_dins_cortina"]} |',
              f'| Reducció B vs A | — | — | {100 * (1 - B["falsos_dins_cortina"] / A["falsos_dins_cortina"]):.0f} % | {100 * (1 - B2["falsos_dins_cortina"] / A2["falsos_dins_cortina"]):.0f} % |',
              f'| Vòxels `hesco_w` ocupats (≤ 0,20 m) | {A["hesco_w_ocupats"]} | {A2["hesco_w_ocupats"]} | {B["hesco_w_ocupats"]} | {B2["hesco_w_ocupats"]} |',
              f'| A* fora de línia tipus 38a: dist. mín. real | {A["astar38_60ms"]["dist_min_real_m"]:.2f} m | {A2["astar38_60ms"]["dist_min_real_m"]:.2f} m | {B["astar38_60ms"]["dist_min_real_m"]:.2f} m | {B2["astar38_60ms"]["dist_min_real_m"]:.2f} m |',
              f'| `/plan` del node: dist. mín. real | {A["pla_dist_min_real_m"]:.2f} m | {A2["pla_dist_min_real_m"]:.2f} m | {B["pla_dist_min_real_m"]:.2f} m | {B2["pla_dist_min_real_m"]:.2f} m |',
              '',
              f'> A t* = 72 s el pla de B passa a {B2["pla_dist_min_real_m"]:.2f} m d\'hesco_w (passada fora de línia, graella a ~74 s). '
              'Al vol en directe el /plan era 0,93 m a t = 72 s i 1,12 m a t = 76 s: la xifra fora de línia hi cau al mig. '
              f'Els fantasmes de B es mantenen ({B["falsos_dins_cortina"]} → {B2["falsos_dins_cortina"]}) i els d\'A creixen '
              f'({A["falsos_dins_cortina"]} → {A2["falsos_dins_cortina"]}); la causa no s\'ha comprovat. Anàlisi del comportament: `docs/DIARI_ERRORS.md` §62.', '']

open(os.path.join(OUT, 'METRIQUES.md'), 'w').write('\n'.join(L) + '\n')
print('\n'.join(L))
