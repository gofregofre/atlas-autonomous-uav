> **Idioma:** [English](../METRICS.md) | **Català**

# METRIQUES — recalculades des dels CSV exportats (G6)

Generat per `media_export/fer_metriques.py` a partir de `metriques_g6.json`. Totes les xifres «recalculat» surten dels CSV/rosbags d'aquesta carpeta o dels logs dels vols reals (columna *Nota*). Criteris: mostres amb el dron **armat**; error xy = |PX4 (o EKF) − realitat| en planta; distància mínima = de la posició real a la superfície dels obstacles amb z ≥ 1,0 m (com `nav_monitor`).

## Fita 4 — `G6_fita4_traj.csv` (vol NOU, rosbag `fita4_g4`, 2026-12-11)

> **Atenció:** NO és el vol de la captura 04 (d'aquell vol no es va desar cap trajectòria). És un vol nou amb el mateix codi, el mateix objectiu (8,5; 8,5) i el mapa buit a l'inici. Les xifres del teaser i les d'aquest vol NO han de coincidir exactament.

| Mètrica | Teaser | Recalculat | Diferència | Nota |
|---|---|---|---|---|
| EKF 2D RMS xy (armat) | 0.027 m | 0.027 m | +0.000 m | 630 mostres /ekf/pose |
| EKF 2D màx xy (armat) | — | 0.070 m | — |  |
| NEES mitjà (3 GL, armat) | 2.08 | 1.96 | -0.12 | 98.7 % < 7,81 |
| Distància mín. a superfície | 0.95 m | 0.92 m | -0.03 m | beacon_0; marge s/hèlix +0.53 m (teaser +0,57) |
| Arribada a l'objectiu (final) | 0.03 m | 0.07 m | +0.04 m | mínim durant el vol 0.003 m |
| Alçada real màx | — | 1.92 m | — |  |
| Distància 2D recorreguda | — | 13.12 m | — | 41.96 s armat |

Mapa final: 10 cel·les ocupades, 18416 lliures, 71573 desconegudes (300×300 a 0.10 m). `z_est_m` = /ekf/pose z.

## Fita 5a — `G6_5a_rutaE_traj.csv` (vol `v2c`, Ruta E, 0 % GPS)

| Mètrica | Teaser | Recalculat | Diferència | Nota |
|---|---|---|---|---|
| RMS xy PX4 vs real | 0.083 m | 0.083 m | +0.000 m | 2268 mostres a 20 Hz |
| Error xy màx | 0.235 m | 0.235 m | -0.000 m |  |
| Error d'alçada màx | 0.082 m | 0.082 m | +0.000 m | teaser: «alçada 0,082 m» = error z |
| Alçada real màx (ENU) | — | 1.94 m | — | 2.04 m sobre el punt d'armat |
| Distància mín. a superfície | — | 1.51 m | — | building_frame_e (HISTORIAL: 1,51 m) |
| Mesures EV rebutjades | 0 | 0 | +0 | **DISCREPÀNCIA de denominador:** el teaser diu 0/1.629, que és del vol `epica`; el vol `v2c` té 0/1556 (`ev_v2c.csv`) |
| Distància 2D recorreguda (armat) | 43.4 m | 48.7 m | +5.3 m | el teaser dona la longitud PLANIFICADA (43,4 m); això és el recorregut real en planta |

## Fita 5b — `G6_5b_<atac>_fdir.csv` + `_events.json` (4 vols reals amb atac)

Temps de detecció segons el jutge `fdir_monitor` (línies VEREDICTE del log); comprovació independent amb el CSV a 20 Hz (resolució ~50 ms, sempre una mica més tard).

| Atac | Mètrica | Teaser | Recalculat | Diferència | Nota |
|---|---|---|---|---|---|
| jamming | alarma (ms) | 256 | 256 (CSV 290) | +0 | jutge exacte; CSV a 20 Hz |
| jamming | atac → EKF2 en LiDAR (ms) | 565 | 565 | +0 | del veredicte (ulog); no recalculable des del CSV |
| jamming | error màx xy (m) | 0.227 | 0.227 | +0.000 | RMS 0.081 m (2260 mostres) |
| salt10 | alarma (ms) | 307 | 307 (CSV 329) | +0 | jutge exacte; CSV a 20 Hz |
| salt10 | atac → EKF2 en LiDAR (ms) | 638 | 638 | +0 | del veredicte (ulog); no recalculable des del CSV |
| salt10 | error màx xy (m) | 0.363 | 0.363 | +0.000 | RMS 0.143 m (2281 mostres) |
| subporta | alarma (ms) | 327 | 327 (CSV 356) | +0 | jutge exacte; CSV a 20 Hz |
| subporta | atac → EKF2 en LiDAR (ms) | 674 | 674 | +0 | del veredicte (ulog); no recalculable des del CSV |
| subporta | error màx xy (m) | 0.377 | 0.377 | +0.000 | RMS 0.111 m (2283 mostres) |
| rana | alarma (ms) | 1465 | 1465 (CSV 1492) | +0 | jutge exacte; CSV a 20 Hz |
| rana | atac → EKF2 en LiDAR (ms) | 1796 | 1796 | +0 | del veredicte (ulog); no recalculable des del CSV |
| rana | error màx xy (m) | 0.729 | 0.729 | +0.000 | RMS 0.097 m (2266 mostres) |

## Fita 5c — `G6_5c_c2_traj.csv` (vol `c2` de la captura 07, `teaser_atlas/logs_5c/`)

| Mètrica | Teaser | Recalculat | Diferència | Nota |
|---|---|---|---|---|
| RMS xy PX4 vs real | 0.072 m | 0.072 m | +0.000 m | 1116 mostres |
| Error xy màx | 0.176 m | 0.176 m | -0.000 m |  |
| Alçada real màx | 3.24 m | 3.24 m | +0.00 m | z ENU del món; sobre el punt d'armat: 3.34 m |
| Distància mín. a superfície | 0.89 m | 0.89 m | +0.00 m | hesco_w |
| Mesures EV rebutjades | 0 | 0 | +0 | 0/1026 (teaser 0/1.026) |
| Error d'alçada màx | — | 0.245 m | — |  |

### Vol `c2m` NOU (rosbag `c2_g2`, 2026-12-11) — font de G2

> G2 s'ha gravat d'un vol NOU (cal un rosbag i el vol de la captura 07 no en tenia). Mateix codi i objectiu (−9,125; −2,75; 2,0). **Atenció:** el dron va arribar a 0,20 m de l'objectiu efectiu, però després el planificador va dir «sense camí» i el seguidor va aterrar per ENCALLAMENT als 25 s: l'script el marca «el vol NO compta». L'interval EV màxim va ser 209 ms (8,9 Hz; els vols nets fan 110–134 ms), i segueix per sota de 300 ms. (La hipòtesi «és la càrrega de la captura» queda feble: el vol `c2n`, SENSE captura però amb el mateix bag gran, dona 200 ms.)

| Mètrica | Teaser | Recalculat | Diferència | Nota |
|---|---|---|---|---|
| RMS xy PX4 vs real | 0.072 m | 0.101 m | +0.029 m | media_export/vols/c2m/vig_c2m.csv (vol NOU 2026-12-11, rosbag c2_g2) |
| Error xy màx | 0.176 m | 0.164 m | -0.012 m |  |
| Alçada real màx | 3.24 m | 3.21 m | -0.03 m |  |
| Distància mín. a superfície | 0.89 m | 0.84 m | -0.05 m | hesco_w |
| Mesures EV rebutjades | 0 | 0 | +0 | 0/1062 |

### Vol `c2n` NOU (rosbag `c2_g2b`, 2026-12-11, sessió 2) — repetició de `c2m` per regravar G2: també ENCALLAT

> Mateix codi i objectiu, simulació nova, **sense** captura de pantalla (bag amb `nice -n 10`). El dron arriba a 0,19 m de l'objectiu efectiu (−8,88; −2,62; 2,12), però el planificador continua movent l'objectiu (8 cel·les diferents en 85 s, z 1,12–2,12 m) i el seguidor acaba aterrant per ENCALLAMENT («el vol NO compta»). Per això **G2 NO s'ha regravat**: continua sortint de `c2m`. Anàlisi: [`docs/DIARI_ERRORS.md`](../../docs/ca/DIARI_ERRORS.md) §63. La distància a l'objectiu de la taula és la del `nav_monitor` a l'objectiu DEMANAT.

| Mètrica | Teaser | Recalculat | Diferència | Nota |
|---|---|---|---|---|
| RMS xy PX4 vs real (vigilant) | 0.072 m | 0.053 m | -0.019 m | media_export/vols/c2n/script_c2n.log |
| Error xy màx | 0.176 m | 0.126 m | -0.050 m |  |
| Alçada màx | 3.24 m | 3.21 m | -0.03 m | nav_monitor, z ENU |
| Distància mín. a superfície | 0.89 m | 0.79 m | -0.10 m | hesco_w |
| Distància mín. a l'objectiu demanat | — | 1.20 m | — |  |
| Mesures EV rebutjades | 0 | 0 | +0 | 0/1367; interval EV màx 200 ms (sense captura) |

### Vol `c2g1` NOU (2026-12-11) — el que es veu a G1 (captura en directe de Gazebo)

> Xifres copiades de les línies RESUM dels jutges (`vigilant`, `nav_monitor`, `odom_monitor`) del log; el vol ha aterrat a l'objectiu (no encallat).

| Mètrica | Teaser | Recalculat | Diferència | Nota |
|---|---|---|---|---|
| RMS xy PX4 vs real (vigilant) | 0.072 m | 0.089 m | +0.017 m | media_export/vols/c2g1/script_c2g1.log |
| Error xy màx | 0.176 m | 0.205 m | +0.029 m |  |
| Alçada màx | 3.24 m | 3.17 m | -0.07 m | nav_monitor, z ENU |
| Distància mín. a superfície | 0.89 m | 0.90 m | +0.01 m | hesco_w |
| Distància mín. a l'objectiu | — | 0.03 m | — |  |
| Mesures EV rebutjades | 0 | 0 | +0 | 0/990; interval EV màx 216 ms (captura en marxa) |

## Fita 5d — G3 (A = LiDAR sol / B = fusió LiDAR + radar 77 GHz), `sector_hesco`

> **Mètode diferent del teaser.** El teaser (Fase 38a, `.nit_5d/fase38/`) va fer l'A/B amb un dron QUIET a (0, 0, 2) i un LiDAR SINTÈTIC 16×360. Aquí l'A/B és amb els nodes reals (`smoke_sim_node`, `mmwave_radar_node`, `mapper_3d`, `planner_3d_node`) alimentats pel rosbag d'un VOL real `d1m` (Gazebo, LiDAR 3D del model), fins al mateix instant t*. Criteris de comptatge idèntics als de `ab38.py` (fals = ocupat, z ≥ 0,3 m i > 0,40 m de tota caixa real). t* = 62,0 s des del primer /ground_truth/pose del bag d1_g3 (16,5 s després d'armar; dron a (-1,12; -1,19; 1,60), a 4,6 m a l'est de la cortina, volant-hi). Les graelles analitzades són les últimes publicades després d'aturar el play a t* (t_graella ~64 s al bag de sortida).

| Mètrica | Teaser A | Recalculat A | Teaser B | Recalculat B | Nota |
|---|---|---|---|---|---|
| Fantasmes dins la cortina | 509 | 866 | 32 | 242 | reducció recalculada 72 % (teaser −94 %) |
| Falsos a tot el mapa | — | 2064 | — | 1490 | inclou terreny i vegetació de baylands que no són a obstacles.yaml |
| Vòxels `hesco_w` ocupats (≤ 0,20 m) | — | 134 | 123/131 | 96 | a t* hesco_w encara és darrere el fum |
| A* fora de línia tipus 38a: dist. mín. real | 0,55 m | 0.64 m | 0,93 m | 0.25 m | des de (0,0,2); B travessa 3.0 m de cortina, A 0.7 m |
| A* fora de línia: temps | — | 35.7 ms | 31–49 ms | 33.3 ms | mode 60 ms |
| `/plan` del node a t*: dist. mín. real | — | 0.97 m | — | 0.25 m | llargada 12.44 / 11.35 m |

> **No coincideix amb el teaser, i no ho amago.** (1) La fusió sí que redueix els fantasmes de la cortina (866 → 242), però menys que al teaser (509 → 32). Hipòtesi NO comprovada: el LiDAR de Gazebo és més dens que el sintètic i el dron es mou. (2) El sentit de la distància del camí s'inverteix: a t*, amb A el mur fantasma fa rodejar la cortina (camí a ~0,6–1,0 m d'hesco_w); amb B la cortina queda "transparent" però hesco_w encara no s'ha confirmat darrere el fum (96 vòxels), i el pla d'aquell instant passa a 0.25 m d'hesco_w. Al vol real `d1m` el planificador replanifica quan hesco_w apareix (al vol en directe, el /plan passa de 0,25 m a t = 64 s a 0,93 m a t = 72 s) i el jutge mesura un mínim real de **1.08 m** a hesco_w (marge +0,70 m). Comprovació de reproduïbilitat: la passada B fora de línia dona 242 fantasmes; el mapa del vol en directe en donava 234–243 en t = 60–64 s.

Vol `d1m` (font del bag): vigilant RMS 0.139 m, màx 0.266 m; mínim a superfície 1.08 m (hesco_w); objectiu a 0.39 m; z màx 1.83 m; EV rebutjades 0/1080, interval màx 206 ms.

### G3, segon instant: t* = 72 s (`G3_fum_A_lidar_sol_t72.*`, `G3_fum_B_fusio_t72.*`)

> t* = 72,0 s des del primer /ground_truth/pose del bag d1_g3; mateixa càmera i mateix mètode que a 62 s; graelles analitzades a ~74 s del bag de sortida (g3_A_t72_out, g3_B_t72_out). Serveix per ensenyar el moment en què B es recupera: el LiDAR ja ha confirmat hesco_w darrere el fum i el pla s'allunya del mur.

| Mètrica | A t*=62 | A t*=72 | B t*=62 | B t*=72 |
|---|---|---|---|---|
| Fantasmes dins la cortina | 866 | 1050 | 242 | 243 |
| Reducció B vs A | — | — | 72 % | 77 % |
| Vòxels `hesco_w` ocupats (≤ 0,20 m) | 134 | 160 | 96 | 153 |
| A* fora de línia tipus 38a: dist. mín. real | 0.64 m | 1.12 m | 0.25 m | 0.99 m |
| `/plan` del node: dist. mín. real | 0.97 m | 1.14 m | 0.25 m | 1.05 m |

> A t* = 72 s el pla de B passa a 1.05 m d'hesco_w (passada fora de línia, graella a ~74 s). Al vol en directe el /plan era 0,93 m a t = 72 s i 1,12 m a t = 76 s: la xifra fora de línia hi cau al mig. Els fantasmes de B es mantenen (242 → 243) i els d'A creixen (866 → 1050); la causa no s'ha comprovat. Anàlisi del comportament: [`docs/DIARI_ERRORS.md`](../../docs/ca/DIARI_ERRORS.md) §62.
