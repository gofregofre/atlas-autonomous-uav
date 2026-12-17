> **Idioma:** [English](../GETTING_STARTED.md) | **Català**

# Com engegar-ho tot (full de referència)

## 1. Engegar, en aquest ordre

Al host, en una terminal normal (prompt `jofrelazaro@...$`):
```
~/drone_sim_ws/start_sim.sh
```
Engega el contenidor i escriu les ordres de cada bloc. Obre una terminal nova per a cada bloc:

| Bloc | Terminal | Ordre | Espera fins que… |
|---|---|---|---|
| 1 | **Agent DDS** | `docker exec -it px4_ros2_sim MicroXRCEAgent udp4 -p 8888` | surti `running...` |
| 2 | **PX4 + Gazebo** | una de les ordres de la taula de sota, segons la fita | s'obri la finestra de Gazebo i surti `Ready for takeoff` (**sense GPS no surt mai**: n'hi ha prou que la finestra de Gazebo mostri el dron i QGC connecti) |
| 3 | **ROS 2** | `docker exec -it px4_ros2_sim bash -c 'source /opt/ros/jazzy/setup.bash && source /workspace/ros2_ws/install/setup.bash && exec bash'` | surti el prompt `root@...#` |
| 4 | **QGroundControl** (al host) | `~/apps/QGroundControl.AppImage` | connecti amb el dron. **Sense QGC, PX4 no arma** |

**Bloc 2: tria el dron segons la fita** (no es poden tenir tots dos alhora):

| | Fites 1–4 | Fita 5 amb GPS (mode espectador) | **Fita 5a SENSE GPS** | **Fita 5b GPS ATACAT** |
|---|---|---|---|---|
| Ordre del bloc 2 | `docker exec -it px4_ros2_sim bash -c 'cd /workspace/PX4-Autopilot && PX4_GZ_WORLD=baylands make px4_sitl gz_x500_depth'` | `docker exec -it -e PX4_PARAMS=amb_gps px4_ros2_sim /workspace/ros2_ws/src/drone_slam_nav/scripts/start_px4_lidar3d.sh` | `docker exec -it -e PX4_PARAMS=sense_gps px4_ros2_sim /workspace/ros2_ws/src/drone_slam_nav/scripts/start_px4_lidar3d.sh` | `docker exec -it -e PX4_PARAMS=fita5b -e PX4_GZ_MODEL_SDF=x500_lidar3d_fdir px4_ros2_sim /workspace/ros2_ws/src/drone_slam_nav/scripts/start_px4_lidar3d.sh` |
| Dron a Gazebo | `x500_depth_0` (càmera de profunditat) | `x500_lidar3d_0` (càmera + LiDAR 3D de 16 capes) | el mateix `x500_lidar3d_0` | el mateix nom, model `x500_lidar3d_fdir` (el GPS passa per `gps_attacker`, que l'script engega sol) |
| Obstacles | 4 columnes de colors (balises) | zona de combat (murs, contenidors, ruïnes, vehicles) | zona de combat | zona de combat |
| Posició de PX4 | GPS simulat | GPS simulat | **LiDAR (KISS-ICP) + IMU + baròmetre**; el receptor GPS no té fix | **GPS** fins que l'atacs; després, el FDIR el treu i passa a **LiDAR** sol |

`PX4_PARAMS` **queda desat** a PX4 (`parameters.bson`): si l'última vegada vas arrencar `sense_gps`, la propera també ho serà encara que no ho escriguis. Escriu-lo sempre. Per saber què hi ha: `docker exec px4_ros2_sim /workspace/ros2_ws/src/drone_slam_nav/scripts/px4_params_estat.sh` (**només amb la pila de ROS 2 aturada**).

**Una 2a terminal ROS 2** (per exemple, per moure el dron amb `offboard_test` mentre el launch corre a la 1a): obre una terminal nova al host i hi escrius la mateixa ordre del bloc 3.

## 2. Llançar la fita (a la terminal del bloc 3, ROS 2, amb QGC ja connectat)

**Fita 4** (planificar i volar):
```
ros2 launch drone_slam_nav fita4.launch.py follower:=true spawn_beacons:=true
```
- `spawn_beacons:=true` posa les 4 columnes a Gazebo. **Només la 1a vegada** després d'obrir Gazebo; si el tornes a llançar sense tancar Gazebo, treu-lo.
- `follower:=true` vol dir que el dron vola. Sense això només es calcula el camí i es pinta a RViz2.
- RViz2 s'obre sol.

Altres fites (mateixa terminal): `fita3.launch.py` (mapa), `fita2.launch.py` (EKF). Per a la Fita 3 cal moure el dron amb `ros2 run drone_slam_nav offboard_test --ros-args -p target_x:=2.0 -p target_y:=2.0 -p yaw_deg:=45.0` en una altra terminal ROS 2.

**Fita 5 amb GPS, mode espectador** (bloc 2 amb `PX4_PARAMS=amb_gps`):
```
ros2 launch drone_slam_nav fita5.launch.py spawn_obstacles:=true
```
- `spawn_obstacles:=true` crea la zona de combat a Gazebo (`config/obstacles.yaml`). **Només la 1a vegada** després d'obrir Gazebo; si el tornes a llançar sense tancar Gazebo, treu-lo.
- Ara mateix és en **mode espectador**: calcula l'odometria LiDAR (KISS-ICP) i el jutge en mesura l'error, però **no fa volar el dron**. Per moure'l, en una 2a terminal ROS 2: `ros2 run drone_slam_nav offboard_test --ros-args -p target_x:=4.0 -p target_y:=0.0 -p speed:=1.0` (o amb QGC).
- A la Fita 5 no hi ha columnes: no facis servir `spawn_beacons`.

**Fita 5a SENSE GPS** (bloc 2 amb `PX4_PARAMS=sense_gps`; QGC connectat; **tanca Brave**; el dron desarmat a terra). A la terminal ROS 2:

| Què vols | Ordre | Què fa |
|---|---|---|
| Vol per punts (ruta de demostració) | `SPAWN=1 RVIZ=1 SPEED=0.7 /workspace/ros2_ws/src/drone_slam_nav/scripts/vol_sense_gps.sh demo 2,4.5 -4,4.5 -4.8,-4.5 2.5,-5.5 5.5,-1.5 8.2,-1.5 5.5,-1.5 0,0` | Engega la pila amb `waypoint_flyer` en un sol procés (afegeix `NAV=1` per veure també el mapa), espera 45 s, comprova el vigilant i l'EKF2, vola tots els punts i **aterra ell mateix** |
| **Navegació autònoma** (mapa + A* + seguidor, com la Fita 4 però sense GPS) | `/workspace/ros2_ws/src/drone_slam_nav/scripts/vol_nav_sense_gps.sh prova 5.0 8.3 spawn_obstacles:=true` | Engega `fita5_nav.launch.py`, espera 45 s, comprova vigilant + pla + EKF2, el `path_follower` hi va sol, s'hi està 8 s i **aterra ell mateix** |
| Només mirar (sense volar) | `ros2 launch drone_slam_nav fita5_nav.launch.py goal_x:=5 goal_y:=8.3` | Calcula odometria, mapa i pla; el dron no es mou |

- `SPAWN=1` / `spawn_obstacles:=true`: **només la 1a vegada** després d'obrir Gazebo.
- El dron **aterra on és l'objectiu**. Per tornar: `vol_nav_sense_gps.sh tornada 0 0` (sense `spawn_obstacles`).
- Abans d'enlairar-se, l'script ha de dir `vigilant: PREPARAT`, `cs_ev_pos: True`, `cs_gnss_pos: False`. Si no, no s'enlaira.
- **Amb el dron a l'aire, no engeguis cap ordre `ros2 ...` ni `px4-...` en una altra terminal**: un procés nou pot encallar la visió 0,3–0,4 s (`docs/DIARI_ERRORS.md` §25) i fer petar el pont de PX4 (§23). Per aterrar d'urgència: botó **Land** de QGC.
- Logs i csv de cada vol: `/workspace/vols_fita5/` (= `~/drone_sim_ws/vols_fita5/`). L'última línia `Vigilant: estat final ...` i les línies `RESUM` són el veredicte dels jutges.
- En acabar la sessió sense GPS: `docker exec px4_ros2_sim /workspace/ros2_ws/src/drone_slam_nav/scripts/px4_tornar_gps.sh` (dron desarmat) o arrenca el proper cop amb `PX4_PARAMS=amb_gps`.

**Fita 5b — atac al GPS en vol** (bloc 2 amb `PX4_PARAMS=fita5b` i `PX4_GZ_MODEL_SDF=x500_lidar3d_fdir`; espera `Ready for takeoff`; **QGC acabat de reiniciar** i connectat; **tanca Brave**; dron desarmat a terra). **Simulació nova a cada vol amb atac** (després d'un atac, el GPS queda apagat a l'EKF2). A la terminal ROS 2:

| Atac | Ordre (ruta de demostració) | Què ha de passar |
|---|---|---|
| Cap (vol de control) | `SPAWN=1 SPEED=0.7 /workspace/ros2_ws/src/drone_slam_nav/scripts/vol_fita5b.sh control 2,4.5 -4,4.5 -4.8,-4.5 2.5,-5.5 5.5,-1.5 8.2,-1.5 5.5,-1.5 0,0` | FDIR sempre `NOMINAL`, 0 alarmes |
| *Jamming* (el GPS calla) | `SPAWN=1 SPEED=0.7 ATTACK="jamming" AFTER=24 .../vol_fita5b.sh jam <mateixa ruta>` | `ALARMA_GPS` per `R1_GAP` ~0,26 s després |
| *Spoofing* salt (+10 m al nord) | `SPAWN=1 SPEED=0.7 ATTACK="step 10 0" AFTER=38 .../vol_fita5b.sh salt <mateixa ruta>` | `ALARMA_GPS` per `R2_SALT` ~0,3 s després |
| *Spoofing* lent ("rana bullida", 0,40 m/s) | `SPAWN=1 SPEED=0.7 ATTACK="drift 0.40 0" AFTER=66 .../vol_fita5b.sh rana <mateixa ruta>` | `ALARMA_GPS` ~1,5 s després |

- `AFTER` = segons que el dron porta **armat** quan comença l'atac. L'atac es programa a terra i el dispara `gps_attacker` tot sol: en vol no s'executa cap ordre nova.
- Als 38 s l'script comprova (només llegint fitxers) que l'EKF2 fa servir el GPS, que el FDIR és `NOMINAL` amb la porta tancada i que l'atac programat és el demanat. Si no, `ABORTAT` i no s'enlaira.
- Veredicte: les línies `VEREDICTE FDIR` al final. Detall al rellotge de PX4: `PYTHONPATH=/workspace/ros2_ws/src/drone_slam_nav/scripts/pylib python3 /workspace/ros2_ws/src/drone_slam_nav/scripts/ulog_fdir.py <ulog>`.
- **En acabar la sessió de la 5b** (dron desarmat): `python3 /workspace/ros2_ws/src/drone_slam_nav/scripts/gps_ekf2_on.py` (torna el GPS a l'EKF2 en ~0,5 s) i `docker exec px4_ros2_sim /workspace/ros2_ws/src/drone_slam_nav/scripts/px4_tornar_gps.sh`.

**Fita 5c — sense GPS amb sensor de distància al terra** (Fase 32). Bloc 2:
`docker exec -it -e PX4_PARAMS=sense_gps_rng -e PX4_GZ_MODEL_SDF=x500_lidar3d_rng px4_ros2_sim /workspace/ros2_ws/src/drone_slam_nav/scripts/start_px4_lidar3d.sh`
(el mateix `x500_lidar3d_0` + un làser d'1 raig cap avall; `EKF2_GND_EFF_DZ=4` real, `EKF2_RNG_CTRL=1`). QGC connectat, **Brave tancat**, dron desarmat. A la terminal ROS 2:

| Què vols | Ordre | Què ha de passar |
|---|---|---|
| Vol curt `c1` (hover + 2 trams) | `SPAWN=1 SPEED=0.7 /workspace/ros2_ws/src/drone_slam_nav/scripts/vol_sense_gps.sh c1 2,0 2,2,90 0,0` | 3/3 punts i aterra sol; vigilant alçada màx ≤ 0,25 m |
| Veredicte del làser i de l'alçada (pila aturada) | `PYTHONPATH=/workspace/ros2_ws/src/drone_slam_nav/scripts/pylib python3 /workspace/ros2_ws/src/drone_slam_nav/scripts/ulog_rng.py <ulog> [segons]` | orientació 25, `rng_terrain` 100 %, `gnd_effect` 0 per sobre de 0,6 m, 0 salts de z > 0,3 m |

- Comprovació a terra: `px4_params_estat.sh` ara també mostra `EKF2_RNG_*`, `SIM_GZ_EN_LIDAR` i els flags `cs_rng_hgt`, `cs_rng_terrain`, `cs_gnd_effect`.
- En acabar: `px4_tornar_gps.sh` (també torna els `EKF2_RNG_*` als valors per defecte).

**Mapa d'ocupació 3D a terra (Fase 33, `mapper_3d`)**: NOMÉS amb el dron a terra i desarmat. Encara no és a cap launch (arribarà amb `fita5c_nav3d.launch.py` al P35) i cap procés nou no s'ha d'engegar amb el dron a l'aire (§24). Amb la simulació 5c de dalt en marxa:

| Terminal ROS 2 | Ordre | Què ha de passar |
|---|---|---|
| 1 | `ros2 launch drone_slam_nav fita5.launch.py ev:=true` (afegir `spawn_obstacles:=true` la 1a vegada després d'obrir Gazebo) | KISS-ICP + visió a PX4 + jutges; s'obre RViz2 amb els obstacles |
| 2 | `ros2 run drone_slam_nav px4_pose` | `/px4/pose` a 20 Hz (la pose de l'EKF2) |
| 3 | `ros2 run drone_slam_nav mapper_3d` | cada 10 s: `rajos/escombrada≈2380`, `integrar ms` ≈ 8–11, `vòxels ocupats` ≈ 2.600–3.000 |

- **Veure el mapa a RViz2:** *Add* → *By topic* → `/map3d/occupied` (*PointCloud2*). Al display: *Topic* → *Durability Policy* `Transient Local` i *Reliability* `Reliable`, *Style* `Boxes`, *Size* 0,25, *Color Transformer* `AxisColor` (eix Z). Els vòxels han de caure sobre els obstacles reals; els anells del mig són el terra.
- **Què s'hi veu des de terra (mesurat 2026-12-08):** els 15 obstacles (`hesco_w` fins a 2,38 m, `sandbags_s` fins a 1,38 m). La **llosa de `building_frame_e` (3,4 m) NO**: el LiDAR, a 0,55 m del terra i amb +15° com a màxim, no hi arriba (DIARI §43); en vol sí.
- **CPU:** `mapper_3d` gasta ~4,5 % d'un nucli (DIARI §42). Aturar-lo: Ctrl+C a la seva terminal (dron a terra).

**Planificador 3D a terra (Fase 34, `planner_3d_node`)**: també NOMÉS amb el dron a terra i desarmat (al P35 anirà dins de `fita5c_nav3d.launch.py`, amb `nice -n 5`). NO mou el dron: només calcula i publica el camí. Amb els terminals 1–3 de dalt en marxa:

| Terminal ROS 2 | Ordre | Què ha de passar |
|---|---|---|
| 4 | `ros2 run drone_slam_nav planner_3d_node` | `Inflat R_xy 0.9 m / R_z 1.0 m, z ∈ [1.0, 5.5] m, A* w 1.3 w_z 1.4 K_unk 3.0 … esperant /goal_pose`; cada 10 s una línia `Plans: p50 … / p95 … ms` |
| 5 | `ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped '{header: {frame_id: map}, pose: {position: {x: -10.0, y: -1.5, z: 2.0}}}'` | al terminal 4: `Pla #1 (objectiu nou): passada 2 (cost de desconegut), exp 2500+~650 …, z 0.20..3.14 m` (sobrevola `hesco_w`) |

- **Objectiu des de RViz2:** el botó "2D Goal Pose" no porta alçada (z = 0): el node fa servir `goal_z` (per defecte 2,0 m).
- **Veure el camí a RViz2:** *Add* → *By topic* → `/plan_markers` (*Marker*), amb *Durability Policy* `Transient Local`. **Verd** = l'ha trobat la 1a passada (prefereix el conegut); **taronja** = la 2a (més directa pel desconegut, DIARI §44). `/plan` (*Path*) porta els mateixos punts.
- **Què s'espera des de terra (prova 7a, mesurat 2026-12-08):** cap a (−10, −1,5, 2,0) puja a **z 3,12–3,14 m** sobre `hesco_w` (2a passada, ~51 ms); cap a (10, −1,5, 2,0) l'objectiu es mou a (9,125, −1,375, 2,125) (massa a prop de `containers_e`) i el camí va recte a **z 1,9–2,1 m** sota la llosa (1a passada, ~6 ms). p95 57,9 ms.
- **Compte (DIARI §45):** des de terra el mapa és desconegut al ~95 % entre 1 i 5,5 m. El camí cap a (−10, −1,5) acaba a 0,30 m de la paret real de `ruin_w`, que encara no s'ha vist. El planificador només evita el que el mapa sap: el seguidor del P35 s'haurà d'aturar davant del desconegut.
- *Nota:* les xifres de la prova 7a són amb `R_z` 0,70 m; des del P35 és **1,0 m** (DIARI §50) i el sobrevol de `hesco_w` puja a ~3,37 m (calculat).

**Fita 5c — vol de navegació 3D sense GPS (Fase 35, `fita5c_nav3d.launch.py` + `path_follower_3d`)**. Un sol script ho fa tot (pila, seguidor, jutges i resums); **0 processos nous** amb el dron a l'aire.

1. **Abans de res (host):** Brave tancat; QGC **reiniciat** i connectat; **pantalla encesa i sense salvapantalles** si ningú hi és davant (DIARI §49: amb el monitor apagat QGC baixa a 1 Hz i PX4 aterra). Comprovar `xset q | grep Monitor` → `Monitor is On`; per a sessions llargues, `gnome-session-inhibit --inhibit idle sleep 21600 &` (6 h, caduca sol).
2. **Agent DDS nou** (bloc 1) i **simulació 5c nova** (bloc 2): `docker exec -it -e PX4_PARAMS=sense_gps_rng -e PX4_GZ_MODEL_SDF=x500_lidar3d_rng px4_ros2_sim /workspace/ros2_ws/src/drone_slam_nav/scripts/start_px4_lidar3d.sh` (no esperar `Ready for takeoff`).
3. **Comprovar a terra** (dron desarmat, pila aturada): `px4_params_estat.sh` → `SIM_GPS_USED 3`, `EKF2_EV_CTRL 9`, `EKF2_HGT_REF 0`, `EKF2_GND_EFF_DZ 4`, `EKF2_RNG_CTRL 1`, `cs_gnss_pos False`, `cs_rng_terrain True`; i el dron a l'origen amb `gz model -m x500_lidar3d_0 -p` (z ≈ −0,10).
4. **Volar** (terminal ROS 2 del contenidor; `SPAWN=1` només amb Gazebo nou; `RVIZ=1` obre `config/fita5c.rviz`):

| Vol | Ordre | Què ha de passar (mesurat 9/12/2026) |
|---|---|---|
| `c2` — sobrevol de `hesco_w` | `SPAWN=1 RVIZ=1 /workspace/ros2_ws/src/drone_slam_nav/scripts/vol_nav3d_sense_gps.sh c2 -9.125 -2.75 2.0` | puja a ~3,2 m, passa per sobre de la barrera, baixa i aterra; `Objectiu assolit ... a 0.19 m` → `ATERRAT` (~54 s des del control) |
| `c3` — sota la llosa | `SPAWN=1 RVIZ=1 /workspace/ros2_ws/src/drone_slam_nav/scripts/vol_nav3d_sense_gps.sh c3 10.0 -1.5 2.0` | recte a ~2,1 m entre els pilars, sense pujar; `a 0.20 m` → `ATERRAT` (~40 s) |

   - Opcions: `HOLD=s` (segons quiet a l'objectiu abans d'aterrar, 8 per defecte), `OUT=carpeta` (per defecte `/workspace/vols_fita5`). El seguidor espera 45 s i el vigilant `PREPARAT`; als 38 s l'script comprova amb fitxers que l'EKF2 fusiona la visió sense GPS, i si no, `ABORTAT` sense enlairar-se.
   - L'objectiu demanat no és sempre on aterra: si cau dins de l'inflat d'un obstacle, el planificador el mou al vòxel lliure més proper. Mira l'últim `Pla #N` del log (`/workspace/vols_fita5/launch_<nom>.log`) per saber l'**objectiu efectiu**.
   - **Emergència:** botó **Land** de QGC. No fer Ctrl+C a l'script (la pila corre amb `setsid`).
5. **Analitzar** (pila aturada; ulog a `PX4-Autopilot/build/px4_sitl_default/rootfs/log/<data>/`):
   - `PYTHONPATH=/workspace/ros2_ws/src/drone_slam_nav/scripts/pylib python3 /workspace/ros2_ws/src/drone_slam_nav/scripts/ulog_seg.py <ulog>` → failsafes, setpoints, visió, QGC (criteris 2–5, 7). Alçada màx **absoluta ENU**.
   - `... scripts/ulog_rng.py <ulog>` → làser i efecte terra (criteri 8; `gnd_effect` sobre el terra **local** i sobre el d'enlairament). Alçada màx **relativa a l'armat** (0,10 m més que la de `ulog_seg.py`).
   - Distància a obstacles: línia `RESUM` del `nav_monitor` al final de l'script (criteri 9); vigilant xy i z (criteris 6–7).
   - Si el dron ha aterrat sol: mira el tlog de QGC (`/tmp/FlightData*.mavlink`; joystick = msgid 69, forats < 150 ms). Script d'un sol ús de la nit: `.nit_p35/tlog.py` (fora del repo).
6. **Acabar:** amb PX4 encara viu, `docker exec px4_ros2_sim /workspace/ros2_ws/src/drone_slam_nav/scripts/px4_tornar_gps.sh` (deixa `parameters.bson` AMB GPS); després aturar simulació i agent i comprovar 0 processos.

**Fita 5d — fum + radar mmWave 77 GHz, sense GPS (Fases 36–39, `fita5d_smoke.launch.py`)**. La **mateixa simulació que la 5c** (`PX4_PARAMS=sense_gps_rng`, `PX4_GZ_MODEL_SDF=x500_lidar3d_rng`) i els mateixos passos 1–3 de dalt (Brave tancat, QGC reiniciat, `Monitor is On`, agent i simulació NOUS, `px4_params_estat.sh`). Guia: `docs/EXPLICACIO_FITA_5D.md`.

- **Prova a terra (dron desarmat, NO vola; `follower:=false` per defecte):**
  `ros2 launch drone_slam_nav fita5d_smoke.launch.py spawn_obstacles:=true smoke_scenario:=sector_hesco use_radar:=true goal_x:=-9.125 goal_y:=-2.75`
  A RViz2 (`config/fita5d.rviz`, s'obre sol): fum gris (`/smoke/markers`), radar (frustum cian i `/radar/points`), vòxels confirmats pel radar en **cian** (`/map3d/radar_occupied`) i el camí. Arguments: `use_radar:=false` (LiDAR sol, comparativa A/B), `smoke_scenario:=cap|sector_hesco|sector_building` (`immersio_360` NOMÉS offline), `smoke_odom:=false` (KISS-ICP amb el núvol net, només per comparar), `plan_budget_ms` (100 per defecte; 5c 60).
  **Mai** canviar fum o radar amb la pila en marxa (ni `ros2 param set` ni `ros2 topic pub`): aturar i tornar a llançar (D8). Cap ordre `ros2` amb la pila en marxa si vols mesurar la visió (forat de 294 ms, DIARI §58).
- **Vol estrella `d1`** (terminal ROS 2 del contenidor; `SPAWN=1` només amb Gazebo nou):

| Vol | Ordre | Què ha de passar (mesurat 10/12/2026, intent 2) |
|---|---|---|
| `d1` — cortina de fum davant `hesco_w`, radar | `SPAWN=1 RVIZ=1 /workspace/ros2_ws/src/drone_slam_nav/scripts/vol_fita5d_smoke.sh d1 -9.125 -2.75 2.0` | ~14 plans en vol; passa pel **sud** d'`hesco_w` a ~2 m, puja a ~3,1 m al final; `Objectiu assolit ... a 0.19 m de (-9.12, -3.62, 2.12)` → `ATERRAT`. 10/10 criteris |

   - Variables: `SMOKE=` (escenari, per defecte `sector_hesco`), `RADAR=true|false`, `HOLD`, `OUT`, com a la 5c. L'script envia SIGINT NOMÉS al `ros2 launch` en acabar (DIARI §57) i escriu `launch_d1.log`, `vig_d1.csv`, `ev_d1.csv`, `odom_d1.csv`.
   - **Analitzar:** igual que la 5c (`ulog_seg.py`, `ulog_rng.py`, `RESUM` del `nav_monitor`, vigilant). Fum, radar i Doppler: buscar al `launch_d1.log` les línies de `smoke_sim_node` (rajos atenuats / retrodispersió / perduts), `mapper_3d` (punts fum, neteges D7, vòxels radar) i `doppler_ego` (fiable %, sigma xy).
   - **Acabar:** igual que la 5c: `px4_tornar_gps.sh` amb PX4 viu, aturar simulació i agent, `ros2 daemon stop` i comprovar 0 processos (`ps` al host i al contenidor).
- **Experiment `d2` (fum 360°)**: NOMÉS offline, sense simulació ni PX4 (domini DDS 77). Eina d'un sol ús fora del repo: `vols_fita5/d2/run39.sh` + `runner39.py` (resultats `res_d2_*.csv`).

## 3. Donar objectius (Fita 4)

A RViz2: botó **"2D Goal Pose"** (barra de dalt) i clica on vols anar. La direcció de la fletxa no importa. La graella és d'1 m i (0, 0) és el punt d'enlairament.

El dron arma, s'enlaira a 2 m, gira cap al camí, s'atura si hi ha un tros que encara no ha vist i hi va a ~1 m/s. Per un altre objectiu, clica'n un altre.

A la terminal surt la línia `nav_monitor` amb la distància real mínima a les columnes (`[OK]` o `[XOC]`).

## 4. Acabar

1. Terminal **ROS 2**: **Ctrl+C**. S'atura tot i es tanca RViz2. Si el dron és a l'aire, es queda quiet en mode Position.
2. **QGC**: botó **Land**. El dron aterra i es desarma sol.
3. Per tancar la simulació: Ctrl+C a la terminal **PX4 + Gazebo** i a la de l'**agent DDS**, i tancar QGC.

## 5. Problemes típics

| Què passa | Per què | Què fer |
|---|---|---|
| No hi ha columnes a Gazebo | Gazebo nou sense `spawn_beacons:=true` | Relança amb `spawn_beacons:=true` |
| No hi ha zona de combat (Fita 5) | Gazebo nou sense `spawn_obstacles:=true` | Relança amb `spawn_obstacles:=true` |
| `ground_truth` no troba el dron | Bloc 2 i launch de fites diferents (p. ex. dron de la Fita 5 amb `fita4.launch.py`) | Fes servir la parella que toca (taula del bloc 2) |
| El dron no arma (`Demanant mode Offboard i armat...` repetit) | QGC no connectat | Obre QGC i espera que connecti |
| Una ordre `docker exec ... pkill ...` no diu res | És normal: a Linux, el silenci vol dir "fet" | Comprova-ho amb `docker exec px4_ros2_sim pgrep -af "drone_slam_nav\|rviz2"` (sense cap línia = no hi ha res engegat) |
| Vols començar amb el mapa buit | El mapa viu a la memòria del `mapper` | Ctrl+C i torna a llançar (sense `spawn_beacons`) |
| Queda un Gazebo "fantasma" després de tancar | Procés orfe (amb `start_px4_lidar3d.sh` ja no hauria de passar: l'script el mata ell mateix) | `ps -eo pid,tty,args \| grep 'gz sim'`; si en surt un amb TTY `?`, mata'l amb `kill -KILL <pid>` (el servidor de Gazebo no sempre fa cas d'un `kill` normal) |
| Sense GPS, no surt mai `Ready for takeoff` | El mode Hold de PX4 necessita GPS | És normal: continua |
| Sense GPS, el dron aterra sol a mig vol | QGC ha callat > 0,5 s (ordinador carregat, Brave obert) o han faltat setpoints > 1 s | Tanca Brave i repeteix; mira `docs/DIARI_ERRORS.md` §19 i §21 |
| 5b: l'script diu `ERROR: gps_attacker no està en marxa` | La simulació no s'ha engegat amb `PX4_GZ_MODEL_SDF=x500_lidar3d_fdir` | Tanca-la i torna-la a engegar amb les dues variables (taula del bloc 2) |
| 5b: després d'un vol amb atac, el següent no fa servir el GPS (`cs_gnss_pos False` als 38 s → `ABORTAT`) | L'ordre 43006 deixa el GPS apagat a l'EKF2 (`EKF2_SENS_EN` 8188) | Simulació nova amb `PX4_PARAMS=fita5b` (el torna a 8191) |
| 5b: QGC deixa de respondre uns segons | QGC obert molts dies (DIARI §38) | Reinicia QGC abans de cada sessió de vols |
| Sense GPS, l'script diu `ABORTAT: no s'enlaira` | El vigilant no és `PREPARAT`, no hi ha pla o l'EKF2 no fusiona la visió | Mira les últimes línies de `/workspace/vols_fita5/launch_<nom>.log` |
| 5c: el dron aterra sol 1–3 s després d'armar, sense enlairar-se | La pantalla del host s'ha apagat i QGC envia el joystick a 1 Hz (DIARI §49) | `xset dpms force on`, inhibidor d'inactivitat, i repetir amb simulació nova |
| 5c: `ENCALLAT ... demano LAND aquí` | El camí passa per vòxels que el LiDAR no ha vist (p. ex. baixar en vertical, DIARI §50) | Triar un objectiu on no calgui baixar a cegues; mirar la línia `Aturat: vòxel desconegut` del log |
| 5d: després d'aturar la pila queda un node viu (p. ex. `mmwave_radar_node`) | Tancament penjat dins l'executor de rclpy (DIARI §57); amb `spin_util` Linux el mata als 3 s | Comprovar amb `docker exec px4_ros2_sim pgrep -af drone_slam_nav`; si en queda algun, `kill -KILL <pid>`. Aturar enviant SIGINT només al `ros2 launch`, no a tot el grup |
| 5d: el log diu `l'A* no troba camí (temps)` sovint | Pressupost de l'A* massa curt amb la capa del radar (DIARI §58) | `plan_budget_ms` ha de ser 100 a la 5d (per defecte al launch) |
| 5d: la prova A/B amb `building_frame_e` no troba camí amb radar | El radar (cel·les 5° × 10°) tanca el pas entre pilars: límit de resolució, no error | Fer l'A/B amb `sector_hesco` |
| Mapa amb columnes desplaçades o borroses | L'EKF dubta (mira la línia `ekf_monitor`) | Normalment es corregeix sol en uns segons |

Per entendre què passa per dins: `docs/EXPLICACIO_FITA_1.md` … `docs/EXPLICACIO_FITA_5.md`, `docs/EXPLICACIO_FITA_5B.md`, `docs/EXPLICACIO_FITA_5C.md` i `docs/EXPLICACIO_FITA_5D.md`. Errors i investigacions: `docs/DIARI_ERRORS.md`.
