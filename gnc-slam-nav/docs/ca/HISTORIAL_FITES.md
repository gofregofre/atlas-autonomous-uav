> **Idioma:** [English](../MILESTONE_HISTORY.md) | **Català**

# Historial detallat de Fites (Arxiu fred — llegir només si cal consultar-ho)

Aquest fitxer conserva intactes totes les lliçons, comandes i mesures de les fites tancades i dels passos ja superats de la Fita 5, per mantenir el registre complet de cada fita.

---

## Fites 1–4 (TANCADES)

Objectiu original: `x500_depth` a `baylands`, altitud constant 2.0 m (navegació 2.5D), usant `ekf.py`, `grid_map.py` i `planner.py`.

### Fita 1 — FETA
- `offboard_test`, `frames.py`.
- Guia d'estudi (revisada): `docs/EXPLICACIO_FITA_1.md`.
- Validada: `ros2 run drone_slam_nav offboard_test --ros-args -p target_x:=3.0 -p target_y:=2.0` (origen = punt d'enlairament).

### Fita 2 — FETA (Fases 5–11)
Validada en vol endavant/enrere a ~3 m/s: RMS xy 3.7 cm, RMS yaw 0.43° (màx 5.6°), NEES mitjà 2.87, 95.4 % dins del 95 %. Validada visualment manualment (RViz2) el 2026-12-04.
- **Executar:** simulació oberta + `ros2 launch drone_slam_nav fita2.launch.py` (args: `rviz`, `foxglove` → ws://localhost:8765, `spawn_beacons:=true` la 1a vegada per sessió de Gazebo, `sigma_r`, `sigma_phi_deg`). Moure el dron amb `offboard_test` o QGC.
- **Nodes i tòpics** (tot ENU, frame `map`):
  - `ground_truth` (realitat): Gazebo `/world/baylands/pose/info` via `gz.transport13` → `/ground_truth/pose` 50 Hz. Deixa de publicar si Gazebo calla 0.5 s.
  - `beacon_sensor`: `/beacons/measurements` (`Float64MultiArray` `[id, r, φ]` per balisa vista; llegir amb `beacons.unpack_measurements()`) 5 Hz + `/beacons/markers`.
  - `ekf_node` (cervell, NO llegeix mai `/ground_truth`): odometria PX4 + soroll → `predict()` a 10 Hz; balises → `correct()`; → `/ekf/pose` (`PoseWithCovarianceStamped`).
  - `ekf_monitor` (jutge): error, NEES, % dins 95 %, `/ekf/path` i `/ground_truth/path`.
- **Decisions i lliçons:**
  - Balises: 4 columnes a (±6, ±6), definides NOMÉS a `config/beacons.yaml`.
  - Gazebo corre amb `GZ_IP=127.0.0.1`: qualsevol eina/node gz via `docker exec` ho necessita. `ros_gz_bridge` Pose_V→TFMessage perd els noms → no serveix. `/model/x500_depth_0/odometry_with_covariance` no té publicador.
  - Origen del món Gazebo = origen local PX4. Posició PX4 ≈ Gazebo (cm).
  - Yaw PX4: biaix fix (no mirall) per magnetòmetre: −31° a terra, ≈ −3…−6° en vol. Els INCREMENTS de yaw de PX4 són vàlids; el yaw absolut mai és veritat. L'EKF s'inicialitza amb la pose PX4 ± 45° de yaw i les balises el corregeixen.
  - Odometria (`odometry.py`): el model (rot1, trans, rot2) és de robot amb rodes. En un dron (es mou de costat/enrere) causava pics de 20° de yaw. Solució: |rot1| ≤ 90° (moviment enrere amb trans < 0) + alphas de dron `[1e-5, 5e-4, 0.01, 1e-5]` (originals: `[0.05, 0.06, 0.02, 0.01]`).
  - Soroll de procés `R = diag(q_xy², q_xy², q_θ²)·dt` (`q_xy`=0.03 m/√s, `q_theta_deg`=1°/√s): sense R, amb el dron quiet, l'EKF es tornava massa confiat per la deriva de la posició PX4/GPS.
  - Aterrar amb `ros2 topic pub --once /fmu/in/vehicle_command` (command 21) NO sempre funciona: comprovar `arming_state` després o aterrar amb QGC.
  - `ps -C gz` NO troba Gazebo (`gz` és un script): usar `ps -eo pid,tty,lstart,args | grep 'gz sim'`. Si queda un `gz sim -s` amb TTY `?` d'una sessió anterior és un orfe: matar-lo.
  - "process has died, exit code -2" en fer Ctrl+C a un launch és normal (SIGINT).

### Fita 3 — FETA (Fases 12–15, commits `c994001..cf00a54`)
Validada manualment (RViz2) el 2026-12-04. Guia d'estudi: `docs/EXPLICACIO_FITA_3.md`. Vol de validació (4 punts a 2 m, mirant cada columna): 54 cel·les ocupades, TOTES sobre les columnes (distància al centre 0.24–0.31 m, radi 0.3), 0 obstacles falsos.
- **Executar:** simulació oberta + `ros2 launch drone_slam_nav fita3.launch.py` (inclou fita2 sense el seu RViz + `ros_gz_bridge` del núvol + `mapper` + RViz2 `config/fita3.rviz`; mateixos args que fita2). Volar a 2 m: `offboard_test -p target_x:=2.0 -p target_y:=2.0 -p yaw_deg:=45.0` (`yaw_deg` ENU, nou; per defecte manté el yaw).
- **Nodes i tòpics:** `mapper` (cervell): `/depth_camera/points` + `/ekf/pose` + `/fmu/out/vehicle_attitude` (només roll/pitch) → `/map` (`OccupancyGrid`, 1 Hz, RELIABLE + TRANSIENT_LOCAL, 300×300 de 10 cm = ±15 m) i `/depth_scan/points` (impactes en `map`). Actualitza a 2 Hz.
- **Codi:** `depth_scan.py` (`camera_to_body`, `level_points`, `points_to_scan`), `frames.roll_pitch_flu_from_px4_q`, `grid_map.update(..., max_range)` (r ≥ max_range = només lliures), `grid_map.occupancy_values` / `grid_origin_xy`. 47 tests.
- **Decisions i lliçons:**
  - Núvol de Gazebo: `frame_id camera_link`, eixos **FLU** (NO òptics), 640×480 organitzat, 29 Hz, 7.4 MB/missatge (210 MB/s), sense retorn = ±inf. Càmera a (0.132, 0, 0.261) m de `base_link`, sense rotació; HFOV 1.274 rad, abast 0.2–19.1 m. No hi ha TF: tot es publica en `map`.
  - Franja d'alçada [−0.5, +0.5] m RESPECTE DEL DRON (no absoluta), després d'anivellar amb roll/pitch de PX4. Sense anivellar, el terra llunyà surt com a obstacle quan el dron s'inclina.
  - El mapper NO integra si: altitud < 1 m (veuria el terra), inclinació > 20°, σ yaw EKF > 5°. El núvol es guarda amb la pose/actitud del moment d'arribada (snapshot).
  - `max_range` 8 m: les columnes són a 8.5 m del centre → cal acostar-s'hi (punts a (±2, ±2)).
  - CPU: mapper ≈ 32 % i pont ≈ 34 % d'un nucli.
  - En aturar `offboard_test` (SIGINT) PX4 passa a Position i es queda quiet en l'aire: es pot llançar el següent punt directament.
  - RViz2 des de `docker exec -d` funciona (`DISPLAY=:1` ja és al contenidor).

### Fita 4 — FETA (Fases 16–19)
Validada manualment (RViz2, objectius darrere de columnes) el 2026-12-05. Guia d'estudi: `docs/EXPLICACIO_FITA_4.md`. Vol de validació final: sortida a 1.12 m d'una columna no vista (d'esquena, mapa buit), objectiu a l'altra banda → mínim 0.65 m de la superfície (+0.26 m sobre la punta d'hèlix), objectiu a 0.01 m, v màx 1.09 m/s.
- **Executar:** simulació oberta + `ros2 launch drone_slam_nav fita4.launch.py follower:=true` (inclou fita3 + `planner_node` + `nav_monitor` + RViz2 `config/fita4.rviz`). Objectiu amb "2D Goal Pose" de RViz2 (o `goal_x:=`/`goal_y:=`). Sense `follower:=true` només planifica (el dron no es mou). Args: `inflation_radius` (0.9), `lookahead` (1.0 ≈ m/s) + els de fita3.
- **Nodes i tòpics:** `planner_node` (cervell): `/map` + `/ekf/pose` + `/goal_pose` → `/plan` (`nav_msgs/Path`, 1 Hz, RELIABLE + TRANSIENT_LOCAL, [dron, vèrtexs, objectiu], orientació = yaw del tram) i `/map_inflated`. `path_follower` (cervell→PX4): `/plan` + `/map` + `/ekf/pose` + PX4 → setpoints Offboard 20 Hz. `nav_monitor` (jutge): `/ground_truth/pose` → distància real a la superfície de cada columna (log; `csv:=` opcional).
- **Codi:** `path_utils.py` (OccupancyGrid→log-odds, `inflate`, `line_of_sight`, `simplify_path`, `plan_path`, `closest_segment`, `carrot_point`, `unseen_ahead`). 74 tests.
- **Decisions i lliçons:**
  - Radi x500 fins a la punta d'hèlix = 0.386 m (model SDF de PX4). Inflat 0.9 m, NO 0.7: amb una columna mig vista l'inflat només cobreix l'arc vist i el camí passa a √(0.27² + r²) del centre (0.74 m amb 0.7 → quasi xoc en vol).
  - **Mirar abans d'avançar** (`clear_ahead` 2 m): el seguidor no entra mai en cel·les desconegudes/ocupades dels 2 m següents del camí. Motiu: retard de percepció mapper 2 Hz + /map 1 Hz + planner 1 Hz ≈ fins a 3 s ≈ 3 m a 1 m/s. Sense això el dron va XOCAR (2026-12-05) amb una columna que tenia a 1.65 m d'esquena (v real 3.1 m/s pel rebot).
  - Pastanaga 1 m per davant, sense passar del vèrtex fins a < 0.3 m: v ≈ MPC_XY_P (0.95) · 1 m. Girar quiet si el gir > 30° (FOV ±36.5°). Yaw congelat a < 0.5 m del final del tram.
  - El planificador manté el pla mentre sigui lliure (no refà l'A* cada segon → no canvia de costat). Si el dron és dins la zona inflada: pas de sortida cap a la cel·la lliure més propera.
  - A* 4–816 ms (el lent: molt desconegut). Línia de visió: un vèrtex només talla si les DUES cel·les de la cantonada són obstacle.
  - **Launch:** un `IncludeLaunchDescription` va dins d'un `GroupAction`; si no, els arguments que se li passen (p. ex. `rviz:=false`) "s'escapen" i també apaguen el RViz2 del launch de fora. `ros2 launch --print` NO avalua condicions.
  - Logs per node: `/root/.ros/log/python3_<pid>_*.log` dins del contenidor (els `output='screen'` no van a `launch.log`).
  - El mapa és a la memòria del mapper: relançar = mapa buit (útil per provar descobriment d'obstacles).
  - CPU: `path_follower` 14 %, `planner_node` 5 % (entre plans), `nav_monitor` 6 %.

---

## Fita 5a — Detall dels passos ja fets (Fases 20–22b, 2026-12-05)

### Mesures prèvies (2026-12-05)
- Cap model de PX4 porta LiDAR 3D (`x500_lidar_2d`: 1080 rajos, 270°, 30 Hz, 30 m).
- Sense Fita 4: servidor Gazebo 154 % d'un nucli, GUI 64 %, PX4 27 %, GPU 43 %, temps real 1,00.
- Amb Fita 4 (sense seguidor ni RViz, dron a terra): servidor Gazebo 203 % (+48 pel núvol subscrit), GUI 71 %, pont 36 %, PX4 35 %, mapper 32 %, `ground_truth` 16 %, `ekf_monitor` 9 %, `ekf_node` 9 %, `beacon_sensor` 7 %, `nav_monitor` 6 %, `planner_node` 2 %; host 52 % lliure (16 fils), GPU 46 %, temps real 1,00.
- Odometria a Jazzy: KISS-ICP per colcon (CI amb Jazzy) o pip 1.3.0; apt: `ros-jazzy-rtabmap-ros` 0.23.13, `ros-jazzy-mola-lidar-odometry` 3.4.0; FAST-LIO2 i OpenVINS no són a apt.

### Fase 20 — Model `x500_lidar3d` i script d'arrencada
- `models/x500_lidar3d/` (`x500_depth` + `gpu_lidar` 16 capes ±15° × 360 rajos, 10 Hz, 0,5–30 m, σ 2 cm, 0,25 kg, a z = 0,33 m de `base_link`; link `lidar3d_link`).
- `scripts/start_px4_lidar3d.sh`: engega Gazebo, crea `x500_lidar3d_0`, PX4 s'hi enganxa amb `PX4_GZ_MODEL_NAME` + `PX4_SYS_AUTOSTART=4002` + `PX4_GZ_STANDALONE=1`; en sortir de PX4 mata Gazebo. Els launch necessiten `model:=x500_lidar3d_0` (arg de `fita2.launch.py`, usat per `ground_truth`).
- Mesurat a terra: `/lidar3d/points` (gz `PointCloudPacked`, 360×16, 32 bytes/punt: x, y, z, intensity, ring; frame `lidar3d_link`) 9,8 Hz, 184 kB/missatge, 1,8 MB/s; `/lidar3d` (`LaserScan`) 0,9 MB/s; 50,7 % retorns; Gazebo 141 %, GPU 40 %, temps real 1,00.
- Lliçons: `gz_env.sh` de PX4 falla amb `set -u` si `GZ_SIM_RESOURCE_PATH` no existeix; `gz sdf -k` resol `model://` amb `SDF_PATH`, no amb `GZ_SIM_RESOURCE_PATH`.

### Fase 21 — Geometria de `baylands` a 2 m
- Hover a 1,995 m, |v| < 1 cm/s. Mitjana de 30 escombrades: 39 % retorns (2260/5760); les 5 capes baixes (−15°…−7°) toquen terra senceres; punts verticals (> 0,4 m sobre el terra) ≈ 408/escombrada (7 %), 7/12 sectors ≥ 10. Geometria horitzontal escassa.

### Fase 22 — KISS-ICP v1.3.0, jutge i vols inicials
- KISS-ICP **v1.3.0** (tag fixat, NO `main`) a `ros2_ws/src/kiss-icp` (tercers, no editar). Compilar: `MAKEFLAGS=-j4 colcon build --packages-select kiss_icp --parallel-workers 1 --cmake-args -DCMAKE_BUILD_TYPE=Release` (54 s).
- Lliçons KISS-ICP v1.3.0: passar SEMPRE `publish_odom_tf`, `invert_odom_tf` i `publish_debug_clouds` explícitament (booleans sense inicialitzar); no passar `base_frame:=""`; `data.deskew:=false`; `/clock` no existeix a ROS → `use_sim_time:=false`.
- `lidar_odom.py` (`T_map_body(t) = T_map_odom · T_kiss(t) · T_bl⁻¹`, ancoratge `T_map_odom = T_map_body_ref · T_bl · T_kiss_ref⁻¹`, `pose_error`) + `odom_monitor` + `fita5.launch.py`.
- `offboard_test -p speed:=1.0` (`path_utils.ramp_point`) + `fita5.launch.py live:=false` per reproduir rosbags en un altre `ROS_DOMAIN_ID`.
- Comparativa quadrat ±4 m (≈ 39 m) a 1 m/s:
  - món original, núvol sencer: 3,7 → 4,4 → 4,7 → 4,8 → 1,9 m;
  - món original, sense terra: 0,2 → 1,4 → 0,2 → 1,0 → 1,3 m, yaw ±10°;
  - 5 obstacles de prova + sense terra: 0,14 → 0,09 → 0,15 → 0,11 → 0,14 m (0,3 m/100 m), yaw < 1,2°; amb terra: 0,5 → 0,5 → 1,4 → 0,7 → 1,2 m.
- Conclusions: (1) els punts de terra estiren l'ICP cap a "no m'he mogut"; (2) cal geometria vertical; (3) sense terra KISS-ICP perd la z (fins a 1,9 m en enlairament: no usar-la, usar baròmetre).

### Fase 22b — Obstacles "zona de combat", `ground_filter`, `lidar_stabilizer` i `voxel_size 1.0`
- **22b.1–22b.2:** `config/obstacles.yaml` (15 obstacles, 98 caixes; anell interior 6–9 m: `apc_burnt_n`, `building_frame_e` amb llosa a 3,4 m, `hesco_w`, 2 murs en T; exterior 9–15 m: murs en T, contenidors, ruïnes, camió, cotxe, sacs) + `obstacles.py` + `test_obstacles.py` (18 tests) + `launch/obstacles.launch.py` + arg `spawn_obstacles`. Cost Gazebo: 172 → 185–190 %, GPU 34–36 %, temps real 1,00.
  - Lliçons Gazebo: `<scene><ambient>` de `baylands` és violeta `(0.8 0.5 1)` i Ogre2 ignora `<ambient>` dels materials → corregit amb `scene_color()`. Serveis GUI: `/gui/move_to/pose` i `/gui/screenshot`. Treure model: `/world/baylands/remove` (`gz.msgs.Entity`, `type: MODEL`). Amb `awk` usar `LC_ALL=C`.
- **22b.3:** `obstacles.surface_distances` + `nav_monitor` amb `use_beacons` (true per defecte) i `use_obstacles` (false per defecte); CSV `d_superficie_min`.
- **22b.4–22b.5:** `ground_filter.py` + `ground_filter_node.py` (`/lidar3d/points` + `/fmu/out/vehicle_attitude` → `/lidar3d/points_filtered`, descarta duplicats, 1–2 ms/núvol). Format núvol: 32 bytes/punt, x/y/z float32 a 0/4/8, intensity a 16, ring uint16 a 24.
- **22b.6:** Rajos verticals a 2 m sobre l'origen: **2525/escombrada (43,8 %), 12/12 sectors**.
  - Investigació (detall a `docs/DIARI_ERRORS.md` §11–§13): KISS-ICP no és determinista (cal ≥ 2 execucions); els punts llunyans i la graella de rajos (1°) feien biaix al tram sud i fallaven els girs quiets.
  - Solució validada: `stabilize.py` + `lidar_stabilizer` (gira el núvol amb l'actitud de PX4 a marc estabilitzat, KISS-ICP encaixa, i es desfà el mateix gir per segell) + **`voxel_size:=1.0`** (abans 0,3; defecte actual del launch) + `max_range:=30`.
  - Vol en viu `zc_yawv10` (4 girs quiets + quadrat): parades ≤ 0,054 m, yaw ≤ 0,59°, salts p99 0,066 / màx 0,100 m, latència p95 6 ms; `nav_monitor` mín 2,20 m a `apc_burnt_n`.
- **Lliçons d'automatització:** un procés amb `&` en script no interactiu ignora SIGINT → aturar amb `kill -TERM` i matar fills d'un `ros2 launch` un per un; `pkill -f` dins `bash -c` es mata a si mateix (usar `[r]os2` o script); vigilar `parameter_bridge` orfes (dupliquen núvols a 20 Hz); comprovar que Gazebo no és en PAUSA (`gz topic -e -t /world/baylands/stats -n 1 | grep paused`); paràmetres d'`offboard_test` sempre decimals (`4.0`, no `4`).

---

## Fita 5a — Detall dels passos ja fets (Fases 23–26, 2026-12-05/06)

### Referència final del mode espectador (Fase 22b, abans d'enviar res a PX4)
  - **Última xifra de referència (vol automàtic net `zc_yawv10`,** 4 girs quiets de 90° + quadrat ±4 m a 1 m/s, 34,6 m): parades **≤ 0,054 m**, yaw **≤ 0,59°**, salts p99 0,066 / màx 0,100 m, latència p95 6 ms; `nav_monitor` mínim 2,20 m a `apc_burnt_n`.
  - Reproduccions (vòxel 1,0 m, estabilitzat): girs 30°/s i 185°/s → parades ≤ 0,05 m, yaw ≤ 0,36°; quadrats q1–q3 → ≤ 0,08 m, yaw ≤ 0,66°.
  - Vol de validació de l'usuari (amb z de PX4): xy RMS 0,037–0,039 m, yaw màx 1,1–1,2°, |dz| ≤ 0,16 m. Es va fer amb nodes orfes (cada núvol 3 cops a KISS, DIARI §14); ja estan morts.
  - Claus tècniques (detall a `docs/DIARI_ERRORS.md` §10–§14): `voxel_size` **1,0 m** (amb 0,3 l'ICP s'enganxa a la graella de rajos en els girs); filtre de terra; núvol estabilitzat amb l'actitud de PX4 (sense actitud recent el núvol es descarta); `max_range` 30; RViz2 amb x, y, yaw del LiDAR + z de PX4 (`z_source:=px4`).

### Fases 23–25 — Visió externa LiDAR cap a PX4 i magnetòmetre coherent (commit `a34896d`)
  - **Fase 23:** `px4_ev.py` (funcions pures ENU/FLU → NED/FRD, quaternió PX4 [w,x,y,z], covariàncies P·C·Pᵀ, `ArrivalClock`: timestamp_sample = hora de ROS d'arribada del núvol cru amb el mateix segell de simulació; `anchor_offset`) + `test_px4_ev.py` (31 tests; inclou que és la inversa exacta de `stabilize.rot_enu_flu_from_px4_q`, validada en vol).
  - **Fase 24:** `ev_publisher` (→ `/fmu/in/vehicle_visual_odometry`, NED, σ xy 0,1 m, σ z 1 m, σ yaw 2°, velocitat NaN, ancorat 1 cop a la posició de l'EKF2) + jutge `ev_monitor` (innovació i test ratio que veuria l'EKF2, gir del marc EV→EKF2, interval i retard) + `ev_check.py` (9 tests). `fita5.launch.py ev:=true` (per defecte `false`; condicions provades: per defecte cap node ev; `ev:=true live:=false` només el jutge). **167 tests passen.**
  - **Xifres mesurades:** PX4 rep el missatge a 10 Hz (`px4-uorb top`), timestamp_sample ja en temps de PX4, 4,2 ms abans del timestamp; retard mostra→enviament p50 6 / p95 7 ms; interval màx en vol 117 ms (l'EKF2 exigeix < 200 ms; s'atura a 400 ms). A terra: innovació ≤ 0,07 m, ratio ≤ 0,008. **Vol `q4` amb GPS** (quadrat 4 m, 1 m/s, 25,5 m, aterrat i desarmat): contra la realitat RMS xy **0,030 m**, yaw **0,36°**; contra l'EKF2 innovació fins a **1,89 m**, ratio fins a **6,6** → **490/947 rebutjades** (52 %). Causa: **el marc de visió està girat −21,95°** (Procrustes; girant-lo l'error baixa de 1,24 a **0,08 m**) = biaix de heading de PX4 a terra en ancorar (−21,4°). DIARI §15.
  - **Què fa l'EKF2 (llegit a PX4 1.18, revisió):** amb `EKF2_EV_CTRL=0` (ara) rep el missatge però **no el fusiona** ni publica la seva innovació (`estimator_aid_src_ev_*` no surten per DDS; només `estimator_status_flags.cs_ev_*`). 10 Hz és acceptable (< 200 ms entre mostres); les mostres a < ~10 ms d'una altra es descarten; amb GPS actiu, el yaw de visió només s'accepta en NED i la posició porta un estimador de biaix (translació, NO gir).
  - **Fase 25 (preparat, NO aplicat; revisat a la tarda, vegeu el punt següent):** `scripts/px4_sense_gps.env` (SIM_GPS_USED=3, mag coherent, EKF2_EV_CTRL=9, EKF2_HGT_REF=0, EKF2_EV_DELAY=0), `scripts/px4_amb_gps.env` (tornada als valors per defecte), `start_px4_lidar3d.sh` amb `PX4_PARAMS=sense_gps|amb_gps` (fa còpia `rootfs/parameters_abans_sense_gps.bson` la 1a vegada), `scripts/px4_tornar_gps.sh` (PX4 en marxa i desarmat → valors amb GPS, sense reiniciar), `scripts/px4_params_estat.sh` (només lectura). Provat: sintaxi i lectura del .env; NO executat.
- **Gir de 22°: RESOLT i VERIFICAT (6/12).** DIARI §15.
  - Causa: el magnetòmetre de Gazebo té declinació −18,2° i PX4 aplica la del model mundial, +12,76° (31° de diferència) → heading de PX4 a terra +14…+22° → el marc de la visió neix girat. Amb `EKF2_DECL_TYPE` no es pot arreglar a PX4 1.18 (provat).
  - Solució: magnetòmetre coherent amb la Terra (`SIM_GZ_EN_MAG=0`, `SENS_EN_MAGSIM=1`, als dos `.env`, desat a `parameters.bson`) + "sense GPS" = `SIM_GPS_USED=3` (receptor sense fix; reversible en calent amb 10 → demo 5b).
  - Mesurat: biaix de yaw a terra +1,1° (abans +21,7°); vol `q5`: gir del marc −1,3° (abans −21,95°), innovació |màx| 0,27 m (abans 1,89), **0/959 rebutjades** (abans 490/947); `odom_monitor` RMS xy 0,032 m, yaw 0,25°.
  - També: `start_px4_lidar3d.sh` amb `PX4_DAEMON=1` (`px4 -d`) i traps HUP/INT/TERM (DIARI §18: tancar el terminal deixava gz orfe).
- **Mecanismes PX4 (llegits i ja provats a les Fases 25–26):** `parameters.bson` és a `PX4-Autopilot/build/px4_sitl_default/rootfs/`; `rcS` aplica `PX4_PARAM_<NOM>=<valor>` en arrencar i ho DESA a `parameters.bson` (no es desfà sol → `px4_tornar_gps.sh`). `EKF2_EV_CTRL` (bits: 0 pos. horitzontal, 1 vertical, 2 velocitat, 3 yaw), `EKF2_HGT_REF` (0 baròmetre, 1 GPS), `EKF2_EV_DELAY`.

### Fase 26 — Primers vols SENSE GPS des de l'enlairament (commit `69ad5c0`, validat manualment a RViz2)
- Tots els vols: `SIM_GPS_USED=3`, `EKF2_EV_CTRL=9`, `EKF2_HGT_REF=0`, eina de vol + vigilant (límit 1 m), aterrats i desarmats. Eines al repo: `scripts/vol_sense_gps.sh`, `vigilant.py`, `aterra.py` (abans `tmp_fita5/p26/vol26.sh`).
  - **Comprovació a terra (a cada vol, abans d'enlairar):** `cs_ev_pos` True, `cs_ev_yaw` True, `cs_gnss_pos` False. Durant els vols, `cs_gnss_pos` = 0 % de les mostres.
  - **Armar sense GPS:** funciona en Offboard. L'avís "GPS fix too low" i el `pre_flight_checks_pass` False eren del mode Hold, que necessita posició global (`mode_req_global_position` = 56: Missió, Hold, RTL).
  - **Xifres mesurades** (vigilant = PX4 contra la realitat; `ev_monitor` = visió contra l'EKF2; `odom_monitor` = LiDAR contra la realitat):

    | Vol | Armat / recorregut | Vigilant RMS / màx | Visió rebutjada | ratio màx | `odom_monitor` RMS / màx, yaw màx |
    |---|---|---|---|---|---|
    | `hover` 60 s a (0,0) | 77 s | 0,045 / **0,080 m** | 0/1055 | 0,009 | 0,033 / 0,069 m, 0,35° |
    | `q26` (1r intent) | 29 s, s'atura al punt 2 | 0,049 / 0,118 m | 0/580 | 0,021 | — |
    | `q26b` quadrat 4 m, 1 m/s | 72 s, ~20 m | 0,068 / **0,146 m** | 0/1002 | 0,025 | 0,037 / 0,104 m, 0,90° |
    | `epica` ruta E, 0,7 m/s | 132 s, 43,4 m | 0,140 / **0,328 m** (final 0,038) | 0/1629 | 0,098 | 0,087 / 0,257 m, 1,65° |

  - **Ruta E:** 8/8 punts, incloent (8,2, −1,5) sota la llosa. `nav_monitor` mínim real **1,37 m** a `building_frame_e` (calculat 1,40) i 1,57 m a `apc_burnt_n`. El pic de 0,33 m és una deriva lenta del LiDAR al tram sud (0,05 → 0,23 m entre (−4,6, −4,5) i (2,5, −5,5); parada sud amb yaw −1,14°, com al DIARI §10). Arriba a 0,33 m a (6,95, −1,31) i torna a 0,04 m a l'origen.
  - **Vol `demo` (6/12 09:54, l'usuari el va veure a RViz2 en directe: "ha estat èpic"):** ruta E, `SPAWN=1 RVIZ=1 SPEED=0.7`, 8/8 punts, cap failsafe, QGC sense silencis (màx 236 ms). `ev_monitor`: 0/2488 rebutjades, ratio màx 0,059, interval màx 115 ms. `odom_monitor`: RMS 0,058 m, màx 0,218 m, yaw màx 1,62°. `nav_monitor`: mínim **1,22 m** a `building_frame_e`. PX4−realitat (log de `ground_truth`, cada 5 s): màx 0,157 m. **El vigilant va estar cec tot el vol** (DIARI §20; `vol26.sh` (ara `vol_sense_gps.sh`) ja espera que estigui preparat). En armar des de Hold, PX4 passa 5 s per Takeoff (nav 17) abans de l'Offboard: inofensiu.
  - **Forat de visió de 223 ms en vol** (prop de l'edifici): l'EKF2 no va deixar de fusionar (s'atura a 400 ms). DIARI §16.
  - **Error trobat i resolt (DIARI §19):** el 1r quadrat (`q26`) va aterrar sol. Causa (confirmada amb el ulog i `pyulog`): `vol26.sh` (ara `vol_sense_gps.sh`) deixava 2,18 s sense setpoints → failsafe → Position (es va recuperar l'Offboard). 3,8 s després QGC va deixar d'enviar el comandament manual durant 2,9 s → `manual_control_signal_lost` → `NAV_RCL_ACT=2` → Land. A la resta de vols QGC no ha callat mai més de 244 ms. Solució a `vol26.sh` (ara `vol_sense_gps.sh`): relleu sense buit (el node nou s'engega i, quan diu `-> ESCALFAMENT`, es mata el vell) i LAND abans de matar l'últim node. Verificat: `q26b` i `epica` amb 4 + 7 relleus i **cap** failsafe.
  - **Vigilant ampliat:** ara també aterra si, amb el dron armat, `cs_ev_pos` o `cs_ev_yaw` cauen o `cs_gnss_pos` puja durant > 1 s. No ha saltat mai.
  - **Al final:** `scripts/px4_tornar_gps.sh` (amb el dron desarmat) → `SIM_GPS_USED=10`, `EKF2_EV_CTRL=0`, `EKF2_HGT_REF=1`. Resultat: `fix_type` 3, `cs_gnss_pos` True en < 25 s, mode Hold, `pre_flight_checks_pass` True.
  - **A comprovar (no verificat):** després de tornar el GPS en calent, `cs_mag_hdg`/`cs_mag_3d` continuen False (el rumb és vàlid: `heading_good_for_control` True, `cs_yaw_align` True). Si molesta, reiniciar PX4 amb `PX4_PARAMS=amb_gps` i tornar-ho a mirar.
- **Eines temporals de la Fase 26 (a `tmp_fita5/`, s'esborren en tancar la 5a):** `p26/ruta.py` (distància mínima d'una ruta als obstacles), `p26/an26.py <nom>` (resum vigilant + `ev_monitor`), `an.py` (resum `odom_monitor`), `pylib/` = `pyulog` + `p26/ulog_ff.py|ulog_fs.py|ulog_mc.py` (canvis de failsafe/mode i comandament manual de QGC: `PYTHONPATH=/workspace/tmp_fita5/pylib python3 ...`), logs dels vols `hover`, `q26`, `q26b`, `epica`, `demo` i `sim.log`. `p24/` (vol `q4`, `rot.py`, `gaps.py`), `p25/` (`decl.py`, `bsondiff.py`, vol `q5`).

## Fita 5a — Fase 27: "Fita 4 sense GPS" (2026-12-06, commits `110730e`, `48218d5`, `62c86c8`, `56ebbf9`, `55b2366`)

- **Bloc A (vigilant):** `vigilant_core.py` (màquina d'estats pura, 21 tests) + node `vigilant` (`/vigilant/estat` latched, LAND cada 2 s en alarma) dins de `fita5.launch.py`. Regles: xy > 1 m, |z| > 0,5 m, visió no fusionada, dades velles > 1 s. Vol `p27_hover2`: màx 0,076 m.
- **Bloc B (navegació):** `px4_pose` (`/fmu/out/vehicle_odometry` → `/px4/pose` 20 Hz, NaN → σ² 10⁶), paràmetre `pose_topic` a mapper / planner / seguidor, `fita5_nav.launch.py`. `path_follower`: `vigilant_topic` (no arma sense PREPARAT), `start_delay` (45 s), `land_after` (aterra sol), `yaw_rate_deg` (gir quiet a 30 °/s). Script `scripts/vol_nav_sense_gps.sh <nom> <x> <y>`. Perfil sense GPS: `EKF2_GND_EFF_DZ=0`.
- **Vols:** `b6` (ruta E com a espectador amb el mapa: 8/8 punts, vigilant 0,199 / 0,062 m; relleu de 1.036 ms sense setpoints, §24). B7 (el seguidor vola sol a (5,0, 8,3)): `b7` i `b7c` NO passen (visió 344 / 368 ms; `b7c` a més alçada i rumb); `b7d` PASSA (vigilant 0,162 / 0,092 m, visió 124 ms, setpoints 144 ms, mínim 1,04 m, alçada 0,137 m); `b7_torn` NO passa (377 ms 0,9 s abans d'armar); `b7e` PASSA amb el codi final (0,194 / 0,082 m, visió 116 ms, setpoints 140 ms, mínim 1,10 m, alçada 0,311 m).
- **Causes trobades (DIARI):** §25/§28 un participant DDS nou per memòria compartida encalla la visió 260–430 ms (proves `g1`–`g4`: 6 forats amb 40 processos normals, 0 amb 40 per UDP, 0 sense processos); §26 zona morta d'efecte terra de l'EKF2; §18 el servidor de Gazebo no fa cas de SIGTERM (ara SIGKILL); §27 el jutge de yaw exagera en girs ràpids.
- **Obert en tancar la Fase 27:** §24 (relleus de `vol_sense_gps.sh`) → **Fase 28, pla a `docs/PLA_PROMPT_28.md`**; §23 (caiguda del client uXRCE, no s'ha repetit en 8 arrencades de pila aquesta nit), §22 (forats de B4 no reproduïts), rumb inicial ±1° (§26). `tmp_fita5/` esborrat (commit `55b2366`: eines d'ulog a `scripts/`).
- **Tests:** 202. **Documentació:** `docs/EXPLICACIO_FITA_5.md`, `docs/COM_ENGEGAR.md`, `start_sim.sh`, `docs/PLA_APRENENTATGE.md` §5.5.


## Fita 5a — Fase 28: una sola ruta, un sol procés (2026-12-06/07, commit `365829f`, tancament de la Fita 5a)

- **Problema resolt (DIARI §24):** `vol_sense_gps.sh` canviava de procés `offboard_test` a cada punt i llançava `aterra.py` al final (forat d'1.036 ms sense setpoints a `b6`, límit `COM_OF_LOSS_T` = 1 s; risc de forats DDS a la visió, §25/§28; defecte menor de no detectar `INTERROMPUT` durant el HOLD, §21).
- **Codi:** mòdul pur `waypoints.py` (`parse_waypoints`, `check_waypoints`, `RouteTracker` en NED reutilitzant `path_utils.ramp_point` / `ramp_angle` / `landing_due`; 28 tests a `test_waypoints.py`, **230 tests en total**); node `waypoint_flyer` a 20 Hz dins de `fita5.launch.py` i `fita5_nav.launch.py` (només amb `route != ''`, exclòs mútuament de `follower:=true`, `start_delay` 45 s, espera `/vigilant/estat == PREPARAT`, aterra sol); `scripts/vol_sense_gps.sh` reescrit amb un sol `ros2 launch` i comprovacions als 38 s només per fitxers. `offboard_test` i `vigilant` intactes.
- **Proves a terra:** 4a (`waypoint_flyer` espera `start_delay` i rebutja rutes invàlides), 5a–5d (condicions de launch i exclusió `follower` + `route`), 6a (`vol_sense_gps.sh` amb PX4 `amb_gps` fa `ABORTAT` als 38 s i deixa 0 processos vius).
- **Vols:**
  - `v1` (curt, 3 punts `2,0 2,2,90 0,0`, ulog `23_37_00.ulg`): 3/3 punts, aterra sol, setpoints màx **101 ms**, visió csv **109,9 ms** / ulog **110 ms**, vigilant 0,149 / 0,060 m, alçada 0,037 m, mínim 3,83 m, 0 failsafes, 0 rebutjades → **PASSA (10/10)**.
  - `v2` i `v2b` (ruta 8 punts `NAV=1 RVIZ=1 SPEED=0.7`, ulogs `23_41_28` i `23_47_50`): setpoints **152** i **104 ms**, visió **112** i **116 ms**, 8/8 punts, aterra sol, 0 failsafes; NO passen només el criteri 6 de vigilant xy (`0,369 / 0,124` i `0,315 / 0,116 m`) per la suma del `dyaw` inicial negatiu (−0,3°/−0,5°) amb el tram sud (§26).
  - `v2c` (mateixa ruta amb simulació nova, `dyaw` 0,0°, ulog `23_53_16.ulg`): 8/8 punts, aterra sol, setpoints màx **104 ms** (abans 1.036 ms), visió csv **123,0 ms** / ulog **120 ms**, vigilant **0,235 / 0,083 m**, alçada **0,082 m**, mínim **1,51 m**, 0 failsafes, 0 rebutjades → **PASSA (10/10)**.


## Fita 5b — Atac al GPS en directe, detecció per coherència i canvi a navegació pròpia (Fases 29–31, 2026-12-07, TANCADA)

Guia d'estudi: `docs/EXPLICACIO_FITA_5B.md`.Errors i investigacions: `docs/DIARI_ERRORS.md` §29–§38.

### Commits (branca `master`)
| Commit | Prompt | Què | Tests |
|---|---|---|---|
| `da091f5` | 29 | `gps_attack_core` + `gps_attacker` (proxy NavSat: none / jamming / step / drift), model `x500_lidar3d_fdir` (navsat a `/navsat_raw`) | 230 + 29 (no comptat a part) |
| `35e48e3` | 30 (part 1) | `fdir_core` (residu, NIS χ², 6 estats, R1–R3 per temps, mitjana retallada §30), porta hot-standby a `ev_publisher` (`EvGate`), `vigilant` en mode FDIR, `px4_fita5b.env` | 311 |
| `a5c19fe` | 29 (part 2) | `gps_attacker` engegat per `start_px4_lidar3d.sh` abans de PX4, ordre `after_arm S <atac>`, `EKF2_SENS_EN` en tornar a GPS (§31), `gps_ekf2_on.py` | 323 |
| `182e4ba` | 30 (part 2) | `fdir_node` (GPS interpolat al segell LiDAR, `BufferGps` §33, `SequenciaAillament` 43006 → ACK → +30 ms → porta EV, `ARRENCANT` 10 s §32, residu sense tendència + R4 §36, `persist_s` 0,25 s), `fita5.launch.py` (`ev_gate_open`, `fdir_mode`) | 354 |
| `60088c5` | 31 | `fdir_judge` + `fdir_monitor` (jutge), `fita5b.launch.py`, `vol_fita5b.sh`, `ulog_fdir.py` | 367 |
| `5211006` | 31 (part 2) | alçada relativa al punt d'enlairament a `waypoint_flyer` (`consigna_z_relativa`, §37) | 380 |
| `8c60d4a` | 31 (part 3) | patrons de `pkill` amb el camí de l'executable a `vol_sense_gps.sh` / `vol_nav_sense_gps.sh` (§34), comentaris de `px4_fita5b.env` (8188) i `gps_ekf2_on.py` (0,5 s) | 380 |

### Proves a terra (mesurat, dron desarmat)
- `gps_attacker`: `none` 29,97 Hz, `fix_type 3`, `eph 0,9`, σ N 0,018 / E 0,015 m; `jamming` 0 mostres en 8 s (sense `px4-param` ni fills); `step 10 0` +10,00 m, 0 mostres intercalades; `drift 0.40 0` +4,00 m en 10 s (0,393 m/s) i `vel_n` +0,3995 m/s.
- Commutació a terra (detector d'abans del §36; rellotge de PX4 des de l'ordre 43006): `cs_ev_pos` True als **+302 / +320 / +380 ms** (jamming / salt / deriva), error PX4−real 3–8 s després ≤ 0,034 m, cursa C1 superada a les 3 (§35).
- Reintegració a terra (tancament, 3 cicles): `cs_gnss_pos` True **0,51–0,52 s** després de l'ACK de `43006 param3=1` (la pre-auditoria en preveia 10 s); `xy_valid` cau als 6 s sense ajuda i es recupera.
- `EKF2_SENS_EN`: 8191 → **8188** aïllat (desat) → 8189 re-habilitat → 8191 amb `px4_tornar_gps.sh` (§31).

### Vols (Ruta E, 8 punts, 0,7 m/s, simulació i agent nous a cada vol, `HEADLESS=1`)
| Vol | `SOSPITA` / `ALARMA` (jutge) | porta EV | `cs_ev_pos` T (ulog) | atac → EKF2 en visió | PX4−real màx / RMS | marge obstacles | setpoints / QGC màx | Veredicte |
|---|---|---|---|---|---|---|---|---|
| `control_sa_v1` (residu cru) | **7 falses** / 0 | — | — | — | 0,131 / 0,058 m | +0,80 m | 101 / 240 ms | NO passa (§36) |
| `atac_jamming` (24 s; abans del §36) | +219 / +270 ms | +38 ms | +365 ms | 640 ms | 0,184 / 0,097 m | +0,67 m | 101 / 228 ms | PASSA |
| `control_sa` | 0 / 0 | — | — | — | 0,135 / 0,066 m | +1,06 m | 101 / 232 ms | PASSA |
| `atac_step_v1` (`persist` 0,30) | +70 / +467 ms | +42 ms | +336 ms | 806 ms | 0,414 / 0,113 m | +0,92 m | 104 / 236 ms | NO passa (> 0,4 s) |
| `atac_step` (+10 m N, 38 s) | −29 / +307 ms | +36 ms | +312 ms | 638 ms | 0,363 / 0,143 m | +0,94 m | 148 / 240 ms | PASSA |
| `atac_rana_bullida` (0,40 m/s N, 66 s) | +966 / +1.465 ms | +35 ms | +331 ms | 1.796 ms | 0,729 / 0,097 m | +1,09 m | 103 / 228 ms | PASSA |
| `atac_jamming_v2` (detector final) | +206 / **+256 ms** (R1) | +38 ms | +295 ms | 565 ms | 0,227 / 0,081 m | +0,82 m | 102 / 228 ms | PASSA |
| `atac_step35` (+3,5 m N, sota la porta de l'EKF2) | +28 / **+327 ms** (R2) | +37 ms | +344 ms | 674 ms | 0,377 / 0,111 m | +0,66 m | 148 / 220 ms | PASSA |
| `control_alt` (alçada relativa) | 0 / 0 | — | — | — | 0,153 / 0,073 m | +1,04 m | 103 / **4.844 ms** (§38, en el Land) | PASSA (2,04 m reals) |
| `control_alt2` (QGC reiniciat) | 0 / 0 | — | — | — | 0,158 / 0,073 m | +1,13 m | 102 / 248 ms | PASSA (2,00 m reals) |
| `tancament5b` (5a sense GPS, 3 punts, `vol_sense_gps.sh` nou) | — | — | — | — | vigilant 0,170 / 0,062 m | +3,41 m | 124 / 248 ms | PASSA (1,97 m reals; pila tancada amb 0 processos; forat de visió de 298 ms a terra en obrir Gazebo, §39) |

Tots els vols vàlids: 8/8 punts, aterra sol, `xy_valid` 100 %, 0 failsafes, 0 `offboard_lost`, visió màx 111–124 ms després d'obrir la porta. Ulogs a `PX4-Autopilot/build/px4_sitl_default/rootfs/log/2026-12-07/` (`14_41_55` … `16_04_25`; hora del contenidor = host − 1 h); logs i csv a `vols_fita5/`.

### Troballes principals
- **Salt de 3,5 m vs 10 m (ulog, `estimator_aid_src_gnss_pos`):** 10 m → `test_ratio` 4,86–4,89, 9/9 mostres rebutjades per l'EKF2; 3,5 m → `test_ratio` 0,48–0,59, **9/9 fusionades** (~290 ms): l'estimació es desplaça +0,21 m i la velocitat queda contaminada (+0,086 m/s), error 0,34 m fins que la 1a visió el reinicia a 0,04 m. Porta de l'EKF2 calculada ≈ 4,5 m. Sota ~4,5 m l'EKF2 no es defensa sol; el FDIR sí.
- **Commutació real 0,30–0,38 s** (horitzó retardat de l'EKF2 ~160 ms + 2 mostres de visió), no < 250 ms com deia el blueprint (§35).
- **Calibració del detector a la ruta real (§36):** l'error propi del LiDAR (fins a 0,47 m a la Ruta E) donava 7 falses sospites → residu sense tendència `[t−6, t−1,5] s` + R4 (0,75 m durant 1 s).
- **Alçada (§37):** la consigna absoluta donava 1,50–2,42 m reals segons la simulació → consigna relativa al punt d'enlairament: 2,04 i 2,00 m.
- **Oberts:** §38 (QGC mut 4,84 s; reiniciar QGC abans de volar), §26 rumb inicial ±1°, §23 client uXRCE, millora d'`ev_monitor` (§22); `path_follower` continua amb alçada absoluta.


## Fita 5c — Sensor de distància al terra i navegació 3D sense GPS (Fases 32–35, 2026-12-08/09, TANCADA)

Guia d'estudi: `docs/EXPLICACIO_FITA_5C.md` (Parts A–D; D.14 = decisions nocturnes). Pla i criteris: `docs/PLA_FITA_5C.md`. Errors i investigacions: `docs/DIARI_ERRORS.md` §40–§52.

### Commits (branca `master`)
| Commit | Prompt | Què | Tests |
|---|---|---|---|
| `8d9b0d6` | 32 | model `x500_lidar3d_rng` (làser 1D cap avall, 50 Hz, σ 0,01 m), perfil `sense_gps_rng` (`EKF2_GND_EFF_DZ` 4 real, `EKF2_RNG_CTRL` 1), `ulog_rng.py` | — (no apuntat) |
| `5d68b1d` | 33 | `VoxelMap3D` (NumPy/SciPy/OpenCV, 144×144×32 de 0,25 m, log-odds, raycasting, inflat cilíndric) + node `mapper_3d` (`raw=True` + `EventsExecutor`, §42) | 410 |
| `7058b30` | 34 | `planner_3d` (Weighted A* 26 veïns en 2 passades, octil 3D, LOS Amanatides-Woo, B-spline verificada) + `planner_3d_node` | 450 (calculat: 410 + 40) |
| `033b9bf` | 35 | `path_utils_3d` + `path_follower_3d` (seguidor 3D), `fita5c_nav3d.launch.py`, `config/fita5c.rviz`, `vol_nav3d_sense_gps.sh`, `r_z` 1,0 (§50), `ulog_rng.py` amb terra local i mostres no finites (§51); fet el 9/12 14:13, després de l'auditoria | **487** (mesurat, 0 fallades) |

### Proves a terra i vol de P32–P34 (mesurat)
- **`c1` (P32, ruta `2,0 2,2,90 0,0`):** 10/10; error d'alçada PX4 − realitat màx **0,247 m** (sense làser i amb `DZ` 4: −1,65 m); làser 1.907 fusions, 0 rebuigs; biaix inicial de +0,24 m a terra en accelerar els motors (§41, obert).
- **5a (P33):** mapa amb els 15 obstacles; integrar 2.380 rajos 8,4–10,5 ms; CPU `mapper_3d` **4,47 %** (1a versió 13,1 %, §42); visió màx 115,2 ms. La llosa de 3,40 m no es veu des de terra (§43, geometria).
- **7a (P34):** 60/60 plans, **p95 57,9 ms** (1a tanda 60,3 ms, §45); sobrevol de `hesco_w` a z 3,12–3,14 m i pas sota la llosa a 1,91–2,13 m; CPU 3,48 %; visió màx 118 ms; camins fins a 0,29 m de cares no vistes (§45 → seguidor que no entra al desconegut).

### P35 — seguidor 3D i vols (nit autònoma 8→9/12, sense `git commit`)
- **Pas 9 (proves 9a–9c a terra):** replanificar des de l'aire (§46); CPU del seguidor quiet 13,36 % (§47, acceptat).
- **4 decisions nocturnes sense l'usuari** (totes al commit `033b9bf`): (1) `turn_yaw_step` (§48, 5 tests, validat en vol amb girs de 162–180°); (2) `r_z` 0,70 → **1,0 m** (§50; marge pitjor cas 0,525 → 0,775 m, calculat); (3) `clear_column_below` (§50; **3 tests, 0 activacions en vol** a `c2` intent 3 i `c3` intent 1; límits: raig 1D vs radi d'hèlix 0,386 m, `dist_bottom` filtrat per l'EKF2); (4) objectiu de `c2` → (−9,125, −2,75, 2,0) + `ulog_rng.py` amb alçada sobre el terra local (§50–§51).

| Vol | Resultat | Causa / xifres clau |
|---|---|---|
| `c2` intent 1 (`22_39_26.ulg`) | NO (failsafe Land 1,5 s després d'armar, no s'enlaira) | pantalla del host apagada → QGC a 1 Hz, silenci 2.968 ms (§49) |
| `c2` intent 2 (`22_46_23.ulg`) | NO (criteri 1 i 9) | encallat 25 s sobre l'objectiu (vòxels de sota mai vistos), LAND sobre la runa; 0,65 m sobre `hesco_w` amb `r_z` 0,70 (§50) |
| `c2` intent 3 (`23_01_11.ulg`) | **10/10** | vegeu taula |
| `c3` intent 1 (`23_08_55.ulg`) | **10/10** | vegeu taula |

| # | Criteri | `c2` (intent 3) | `c3` (intent 1) |
|---|---|---|---|
| 1 | ATERRAT ≤ 0,30 m de l'objectiu **efectiu** (últim `/plan`) | **0,19 m** de (−9,12, −3,62, 2,12); al demanat 0,92 m xy | **0,20 m** de (8,88, −1,38, 2,12); al demanat 1,33 m 3D |
| 2 | failsafes | 0 | 0 |
| 3 | setpoints màx | 148 ms | 148 ms |
| 4 | visió arribada màx | 114,0 ms csv / 112 ms ulog | 112,6 ms csv / 112 ms ulog |
| 5 | visió rebutjada | 0 (523/523) | 0 (389/389) |
| 6 | vigilant xy màx / RMS | 0,100 / 0,056 m | 0,208 / 0,098 m (rumb −0,5°, §26/§52) |
| 7 | vigilant z màx | 0,251 m | 0,255 m |
| 8 | `DZ` 4, `rng_terrain`, `gnd_effect` local, salts | 100 %, 0/43, 0 (màx 0,006) | 100 %, 0/30, 0 (màx 0,006) |
| 9 | distància real mínima | 0,79 m (`hesco_w`) | 1,21 m (`containers_e`); `building_frame_e` 1,26 m (calculat) |
| 10 | processos nous en vol | 0 | 0 |

- **Alçades (mesurat):** `c2` sobrevola la part central de `hesco_w` (31 mostres de `vig_c2.csv` dins x −7,94..−6,87, y −1,93..−1,81) a **3,17–3,19 m**, +0,97 m sobre el sostre de 2,20 m. Màx **absoluta ENU** (`ulog_seg.py`/`nav_monitor`): 3,19 m `c2`, 1,77 m `c3`; **relativa a l'armat** (`ulog_rng.py`): 3,29 m i 1,87 m (diferència 0,10 m = $-z_0$, Gazebo posa el dron a z −0,10). `c3` mai per sobre de la llosa (3,40 m).
- QGC màx 276 ms (`c2`) i 240 ms (`c3`), `manual_lost` 0. Control → ATERRAT: 53,6 s i 40,2 s. Logs: `vols_fita5/*_c2.*`, `*_c3.*`; còpies i ulogs a `.nit_p35/`.

### Troballes principals
- **Un làser 1D cap avall** permet tornar a l'efecte terra real (`DZ` 4) amb error d'alçada ≤ 0,25 m (§41: biaix inicial +0,16..+0,26 m obert, cobert per `r_z` 1,0).
- **L'inflat ha de cobrir l'error de l'estimador**, no només la mida del dron (§50).
- **Cada sensor té un con cec:** sota el dron el LiDAR no hi veu; el làser 1D en veu un sol raig (§50).
- **Objectiu efectiu vs demanat** i **alçada sobre què** (§51, §52): sempre les dues xifres.
- **L'estació de terra és part del sistema** (§49: pantalla apagada = aterratge).
- **Oberts:** §47 (±inf del cel, CPU del seguidor), §41 (biaix d'alçada), §26 (rumb: 0,08 m a 9 m a `c3`), §38/§49 (QGC/pantalla), §23 (client uXRCE); `clear_column_below` pendent d'una activació real.

## Fita 5d — Fum volumètric + radar mmWave 77 GHz + Doppler + fusió en 2 capes (Fases 36–39, 2026-12-09/10, execució autònoma; revisió 11/12; commit `6b80377`)

Guia d'estudi: `docs/EXPLICACIO_FITA_5D.md`. Errors i investigacions: `docs/DIARI_ERRORS.md` §54–§60 (fases 36, 37, 38a, 38b, 39, 40 i 41). Descartats: FAST-LIO2/Point-LIO i càmera tèrmica.

### Codi (commit `6b80377`; base `033b9bf`)
| Prompt (fase) | Fitxers | Correccions | Tests (total) |
|---|---|---|---|
| 36 (fum) | `config/smoke_zones.yaml`, `smoke_core.py`, `smoke_sim_node.py`, `test/test_smoke_core.py` (28) | D1, D5, D8 (+ D2 offline) | 515 |
| 37 (radar + Doppler) | `mmwave_core.py`, `mmwave_radar_node.py`, `doppler_ego.py`, `doppler_ego_node.py`, `test/test_mmwave_core.py` (34), `test/test_doppler_ego.py` (20) | D3, D4, D6 | 569 |
| 38a (fusió + A/B) | `sensor_fusion_3d.py` (+ `test/test_sensor_fusion_3d.py`, 26), `mapper_3d.py` (`use_radar`, `smoke_filter`, `cloud_topic`, `/map3d/radar_occupied`), `voxel_map_3d.py` (`update_rays` amb pes), `ground_filter_node.py` (`input`, D2), `fita5d_smoke.launch.py`, `config/fita5d.rviz`, `fita5.launch.py`/`fita5c_nav3d.launch.py` (reenviament d'arguments) | D2, D7, D8 | 595 |
| 38b (160 s a terra) | `spin_util.py` usat pels 5 nodes amb `EventsExecutor` (`mapper_3d`, `planner_3d_node`, `smoke_sim_node`, `mmwave_radar_node`, `doppler_ego_node`) (+ `test/test_spin_util.py`, 6, §57); argument `plan_budget_ms` als launch → `time_budget_ms` del planificador (+ `test/test_launch_plan_budget.py`, 3, §58) | — | 604 |
| 39 (vols) | `scripts/vol_fita5d_smoke.sh`, `planner_3d.horizontal_mask_3d` usat per `path_yaws_3d` i `path_follower_3d` (+ 3 tests, §59) | — | **607** (0 fallades) |
| Revisió 11/12 (abans del commit) | `test/test_doppler_ego.py` (rebuig Doppler amb σ real 0,05 i taxa declarada + test punta a punta amb `simulate_radar`; abans baixava σ a 0,03), `smoke_core.py` (alineació només de x, y, z, intensity) | — | **610** (0 fallades), §61 |

### Proves (mesurat)
- **P36 offline (escombrades sintètiques 16 × 360 d'`obstacles.yaml`, cadena real fum → `ground_filter` → KISS-ICP):** KISS-ICP amb fum sectorial **0,027 m RMS** (sense fum 0,033; criteri < 0,15); fum 360° **4,885 m RMS**, rumb 179,9°. Fum p50 1,46–1,96 ms/núvol sectorial (màx 2,56), 2,70 ms en 360° (§54). Segell intacte 406/406.
- **P37 offline:** Doppler RMS v_xy **0,031 m/s** (`hesco`) i **0,028 m/s** (quadrat amb girs) (criteri ≤ 0,08); rebuig de blancs mòbils amb σ 0,05 (Monte Carlo, revisió 11/12): 96,4 % dels ecos a 0,26 m/s, 99,5 % a 0,30, **100 % a ≥ 0,40 m/s** (test); derivada crua de la pose 0,59 m/s RMS vs filtre 0,041 (D6). CPU radar 1,85–2,01 % (al límit; node buit 1,05 %), `doppler_ego` 1,26–1,52 % (§55).
- **P38a A/B offline (`hesco`, dron a 2 m mirant la cortina):** A LiDAR sol **509 fantasmes**, camí a **0,55 m** d'`hesco_w`; C detector sol perd el mur (131 → 31); **B LiDAR + radar** 32 fantasmes a la cortina, camí a **0,93 m**, A* 31–49 ms. `building_frame_e`: A i B sense camí (el radar tanca el pas) → `d1` davant `hesco_w` (§56).
- **38b (160 s a terra, pila sencera + RViz2, simulació nova):** visió màx **113,4 ms**, 0 > 150; CPU **372,7 %** de 1.600; 0 "sense camí" amb `plan_budget_ms` 100 (amb 60: 19 exhauriments i ratxes de 7 s, §58); radar orfe de 1 h 48 min abans de la prova → `spin_util` (17/17 processos acaben nets, §57); forat de 294 ms per ordres `ros2` amb la pila en marxa.

### Vols (Fase 39, 10/12, simulació i agent nous a cada intent, `sense_gps_rng` + `x500_lidar3d_rng`)
| Vol | Resultat | Causa / xifres clau |
|---|---|---|
| `d1` intent 1 (`2026-12-10/00_34_06.ulg`) | 9/10 (criteri 6: RMS xy 0,143 m) | 4 girs quiets de ~180° sobre l'objectiu: trams de 9 mm de la B-spline amb rumb −90° (bug, corregit amb `horizontal_mask_3d`); RMS per rumb inicial −0,75° (§26), residu 0,094 m (§59) |
| `d1` intent 2 (`2026-12-10/00_42_03.ulg`) | **10/10** | vegeu taula; logs `vols_fita5/*_d1.*` + `vol_d1.txt` (intent 1 a `vols_fita5/d1_intent1/`) |

| # | Criteri (`PLA_FITA_5C.md` §4) | `d1` intent 2 |
|---|---|---|
| 1 | ATERRAT ≤ 0,30 m de l'objectiu efectiu | **0,19 m** de (−9,12, −3,62, 2,12); al demanat 0,71 m xy (seguidor), 1,06 m (Gazebo final) |
| 2 | failsafes | 0 |
| 3 | setpoints màx | 148 ms |
| 4 | visió arribada màx | 111,4 ms (716 mesures) / 112 ms ulog |
| 5 | visió rebutjada | 0 (654/654, ràtio màx 0,056) |
| 6 | vigilant xy màx / RMS | 0,270 / 0,085 m (rumb −0,36°, residu 0,070 calculat) |
| 7 | vigilant z màx | 0,254 m |
| 8 | `DZ` 4, `rng_terrain`, `gnd_effect` local, salts | 100 %, 0/57, 0 (màx 0,006), làser 2.889/2.889 |
| 9 | distància real mínima | 0,86 m (`hesco_w`) |
| 10 | processos nous en vol | 0 |

- **Fum i radar en vol (mesurat):** KISS-ICP AMB fum 0,073 m RMS en 22,1 m; retrodispersió fins al 6,9 % (atenuats fins al 12,3 %), perduts fins al 17,3 %; fum p50 1,85–2,23 ms (màx 4,14), callback sencer p50 2,65–3,11 ms (màx 5,33); 33 mostres del dron dins la cortina (vora sud); `mapper_3d` ≤ 11 % de punts fum, **9.928 neteges D7**, 1.619 vòxels radar; radar 43–59 det/escombrada (43,1–58,7); `doppler_ego` fiable 100 %, σ_xy 0,013–0,018 m/s; 14 plans (A* 2,8–46,2 ms, 0 sense camí).
- **Ruta:** des de l'aire, pel **SUD** d'`hesco_w` (y −5,57..−4,90, z 1,77–2,13 m) i pujada final a 3,12 m; NO per sobre com a `c2` (a la 38b, 20/22 plans hi passaven per sobre).
- **Experiment `d2` (offline, nodes reals, ruta de 14,9 m, rumb real per integrar; §60):** sense fum KISS 0,023 / Doppler 0,109 m RMS; `sector_hesco` 0,024 / 0,135; **`immersio_360` KISS 7,142 m vs Doppler 0,106–0,120 m** (0,78–0,93 % de la distància). 1a mesura de control falsa per un error del runner (5,69 m), corregida. `EvCtrl::VEL` (Doppler a l'EKF2) **no fet**.

### Troballes principals
- **El radar complementa, no substitueix:** veu a través del fum però amb 5° × 10°; en aire net KISS-ICP és 5× millor que el Doppler integrat.
- **Fusió de sensors desiguals:** veto del sensor precís on veu clar, el borrós mana on el precís és cec, histèresi (§56).
- **Mesurar a la cadència real i amb tota la pila** (CPU freda ×2, §54/§55; radar 2,0 → 3,6 % amb la pila, §58).
- **Tancament de processos:** comprovar sempre amb `ps`; alarma del nucli com a xarxa (§57).
- **Oberts:** `EvCtrl::VEL` no fet; `mapper_3d` no fa servir el Doppler (el *clutter* es filtra per persistència log-odds); filtre de terra del radar amb `ground_z = 0,0` fix (pendent de `d1` z ≈ +0,31 m); radar sense distingir terra d'obstacle baix a > ~8 m; `building_frame_e` tancat pel radar; rumb inicial (§26) que mou l'RMS d'un vol a l'altre; 1 sol vol bo (demostració, no estadística).
