> **Idioma:** [English](../README.md) | **Català**

# atlas_media_export — preses i dades reals per a la defensa web

Generat el 2026-12-11. Scripts a `~/drone_sim_ws/media_export/` (cap fitxer del repo ni cap paràmetre de vol modificat).
Rosbags i logs dels vols a `~/drone_sim_ws/media_export/bags/` i `.../vols/`. Mètriques: [`METRIQUES.md`](METRIQUES.md). Inventari amb sha256: `manifest.json`.

**Format de vídeo comú:** 1920×1080, 30 fps, H.264 High `-crf 16 -preset slow -pix_fmt yuv420p`, sense àudio (verificat amb ffprobe).
**Captura de pantalla:** no hi ha `sudo` ni `x11grab` al host, i per això `captura.py` (entorn conda `atlas_media`) llegeix la pantalla DP-2 (1920×1080, a +2560+0) amb `mss` cada 1/30 s. Si un fotograma arriba tard, repeteix l'anterior (el log diu quants n'ha repetit). El resultat passa per un intermedi sense pèrdues (`-qp 0`) i d'aquí surt el màster crf 16. La finestra es col·loca amb `_NET_MOVERESIZE_WINDOW` i després `_NET_WM_STATE_FULLSCREEN`.

Notació: `S="source /opt/ros/jazzy/setup.bash && source /workspace/ros2_ws/install/setup.bash"`, `PY=~/miniconda3/envs/atlas_media/bin/python`, `cd ~/drone_sim_ws/media_export`.
Totes les simulacions es van fer amb QGroundControl obert (sense GCS PX4 no arma); abans de cada vol es va comprovar `gcs_connection_lost: false`.

---

## Resum de preses

| Fitxer | Origen | Factor de replay | Avisos |
|---|---|---|---|
| `G1_gazebo_hesco_3a_persona.mp4` (14 s) | Vol NOU `c2g1`, captura EN DIRECTE de Gazebo | ×1 (temps real) | No surt d'un replay de bag (vegeu G1). Retall + escala ×1,05 per amagar la barra de gz-gui |
| `G2_rviz_voxels_construint.mp4` (15 s) | rosbag `c2_g2` (vol NOU `c2m`) | **×3** | El vol `c2m` va acabar en ENCALLAMENT després d'arribar; la repetició `c2n` (sense captura) també, i per això G2 no s'ha regravat (vegeu METRIQUES) |
| `G3_fum_A_lidar_sol.png` / `G3_fum_B_fusio.png` (+ MP4 de 8 s) | rosbag `d1_g3` (vol NOU `d1m`) → nodes reals de la 5d fora de línia | ×1 | Xifres diferents de les del teaser (vegeu METRIQUES §5d) |
| `G3_fum_A_lidar_sol_t72.png` / `G3_fum_B_fusio_t72.png` (+ MP4 de 8 s) | el mateix, segon instant t* = 72 s | ×1 | Moment en què B es recupera: el pla passa a 1,05 m d'`hesco_w` (a 62 s, 0,25 m) |
| `G4_rviz_fita4_zenital.mp4` (15 s) | rosbag `fita4_g4` (vol NOU de la Fita 4) | **×3** | Les cel·les desconegudes del mapa es veuen gris-blavós (estil per defecte de RViz `Map`) |
| `G5_matplotlib_prototip/0000–0449.png` | Simulació del prototip (llavor 7) | — | 3 correccions marcades `CORRECCIÓ` a `g5_prototip.py` |
| `G6_*` | logs i rosbags reals | — | 5a: discrepància del denominador EV; Fita 4: vol nou |

---

## G1 — Gazebo, tercera persona, vol `c2` creuant `hesco_w`

**Per què no surt d'un replay de bag:** Gazebo no reprodueix rosbags (el món el mou PX4 SITL). La «reproduïbilitat» és, per tant, un vol nou amb el mateix codi i el mateix objectiu que el `c2`. Es va gravar en directe, amb un bag de la trajectòria (`bags/c2_g1`) que serveix per trobar l'instant en què creua el mur.

```bash
# 1) Pila 5c nova (HEADLESS, sense GPS, LiDAR 3D + telèmetre)
cd ~/atlas_media_export/logs && nohup docker exec px4_ros2_sim MicroXRCEAgent udp4 -p 8888 > agent_c2b.log 2>&1 &
nohup script -qfec "docker exec -it -e HEADLESS=1 -e PX4_PARAMS=sense_gps_rng -e PX4_GZ_MODEL_SDF=x500_lidar3d_rng px4_ros2_sim /workspace/ros2_ws/src/drone_slam_nav/scripts/start_px4_lidar3d.sh" px4_c2b.log > /dev/null 2>&1 &
# 2) Finestra de Gazebo neta (només l'escena) + càmera que segueix el dron per darrere
docker exec -d -e GZ_IP=127.0.0.1 px4_ros2_sim bash -c "exec gz sim -g --gui-config /workspace/media_export/g1_gui.config > /workspace/media_export/bags/gz_gui_c2b.log 2>&1"
docker exec -e GZ_IP=127.0.0.1 px4_ros2_sim gz topic -t /gui/track -m gz.msgs.CameraTrack -p "track_mode: FOLLOW, follow_target: {name: 'x500_lidar3d_0'}, follow_offset: {x: -8, y: 0, z: 3.5}, follow_pgain: 0.6, track_pgain: 0.6"
#    (follow_offset va en el marc del dron: x negativa = darrere)
# 3) Bag de trajectòria
docker exec -d px4_ros2_sim bash -c "$S && cd /workspace/media_export/bags && exec ros2 bag record -s mcap -o c2_g1 /ground_truth/pose /px4/pose /fmu/out/vehicle_status_v4 /fmu/out/vehicle_local_position_v1"
# 4) Captura de 105 s mentre vola (el script del vol és l'oficial de la 5c)
nice -n 10 $PY captura.py --finestra "Gazebo" --sortida bags/g1b_c2_complet.mp4 --durada 105 --guarda-intermedi \
  --vf "crop=1828:1028:46:52,scale=1920:1080:flags=lanczos" \
  --cmd "docker exec px4_ros2_sim bash -c 'date +%s.%N > /workspace/media_export/vols/c2g1/t_inici_epoch.txt; $S && OUT=/workspace/media_export/vols/c2g1 SPAWN=1 /workspace/ros2_ws/src/drone_slam_nav/scripts/vol_nav3d_sense_gps.sh c2g1 -9.125 -2.75 2.0 > /workspace/media_export/vols/c2g1/script_c2g1.log 2>&1'"
# 5) Instant del creuament: primer x_real < -7,4 m al bag → 78,3 s de captura (z 3,17 m)
docker exec px4_ros2_sim bash -c "$S && python3 /workspace/media_export/bag_a_dades.py /workspace/media_export/bags/c2_g1 /workspace/media_export/bags/c2_g1_dades --est /px4/pose --map /none"
# 6) Tall de 14 s (70,0 → 84,0 s) des de l'intermedi sense pèrdues
ffmpeg -ss 70.0 -i bags/g1b_c2_complet.mp4.inter.mkv -t 14 -vf "crop=1828:1028:46:52,scale=1920:1080:flags=lanczos" \
  -c:v libx264 -crf 16 -preset slow -pix_fmt yuv420p -r 30 -an -frames:v 420 ~/atlas_media_export/G1_gazebo_hesco_3a_persona.mp4
# 7) Restaurar paràmetres de GPS i aturar la pila
docker exec px4_ros2_sim bash -c "$S && /workspace/ros2_ws/src/drone_slam_nav/scripts/px4_tornar_gps.sh"
```

- **Retall:** gz-gui sempre dibuixa una barra d'eines de 48 px, que no es pot amagar per configuració. Per això es retallen 1828×1028 px a (46, 52) i s'escalen a 1920×1080 (×1,05, lanczos).
- **Captura:** 3150 fotogrames, dels quals 6 repetits per retard (0,2 %).
- **Vol:** el dron arriba a l'objectiu, a 0,03 m (no queda encallat). Xifres a METRIQUES.
- **Primer intent descartat:** la càmera quedava al davant, amb `follow_offset` x = +7.

## G2 — RViz, vòxels construint-se (replay del vol `c2m`, ×3)

```bash
# Vol nou c2m amb bag (pila 5c com a G1)
docker exec -d px4_ros2_sim bash -c "$S && cd /workspace/media_export/bags && exec ros2 bag record -s mcap -o c2_g2 /lidar3d/points /obstacles/markers /map3d/occupied /plan_markers /plan /odom_monitor/cloud_map /odom_monitor/path_real /odom_monitor/path_est /odom_monitor/pose_est /ground_truth/pose /px4/pose /tf /tf_static /fmu/out/vehicle_local_position_v1 /fmu/out/vehicle_status_v4 /vigilant/estat"
docker exec px4_ros2_sim bash -c "$S && OUT=/workspace/media_export/vols/c2m SPAWN=1 /workspace/ros2_ws/src/drone_slam_nav/scripts/vol_nav3d_sense_gps.sh c2m -9.125 -2.75 2.0"
# Replay (sense Gazebo ni PX4) i captura
docker exec -d px4_ros2_sim bash -c "source /opt/ros/jazzy/setup.bash && exec rviz2 --fullscreen -d /workspace/media_export/g2_c2_voxels.rviz"
$PY captura.py --finestra RViz --sortida ~/atlas_media_export/G2_rviz_voxels_construint.mp4 --durada 15 --abans 18.8 \
  --cmd "docker exec px4_ros2_sim bash -c 'source /opt/ros/jazzy/setup.bash && ros2 bag play /workspace/media_export/bags/c2_g2 --rate 3 --topics /obstacles/markers /map3d/occupied /plan_markers /plan /odom_monitor/path_real /odom_monitor/path_est /odom_monitor/pose_est /ground_truth/pose /tf /tf_static'"
```

- **Factor de replay: ×3.** Els 15 s de vídeo corresponen a uns 45 s de vol (bag ~55–100 s).
- **Captura:** 450 fotogrames, 0 repetits.
- **`g2_c2_voxels.rviz`:** còpia de `config/fita5c.rviz` amb:
  - fons negre i graella gris fosc 1 m;
  - real en verd, estimada (KISS-ICP) en taronja i pla A* `/plan` en magenta;
  - càmera Orbit 3/4 fixa (Distance 22, Pitch 0,55, Yaw 4,2, focus (−4; −1,5; 1)).

## G3 — Fum: A (LiDAR sol) vs B (fusió LiDAR + radar 77 GHz), mateix instant i mateixa càmera

```bash
# 1) Vol real d1m (pila 5c nova, HEADLESS) amb el bag d'entrada
docker exec -d px4_ros2_sim bash -c "$S && cd /workspace/media_export/bags && exec ros2 bag record -s mcap -o d1_g3 /lidar3d/points /ground_truth/pose /px4/pose /fmu/out/vehicle_attitude /obstacles/markers /odom_monitor/path_real /odom_monitor/path_est /odom_monitor/pose_est /tf /tf_static /fmu/out/vehicle_status_v4 /fmu/out/vehicle_local_position_v1 /map3d/occupied /map3d/grid_bytes /plan /smoke/markers /radar/points_map /map3d/radar_occupied /map3d/smoke_points /radar/fov_map"
docker exec px4_ros2_sim bash -c "$S && OUT=/workspace/media_export/vols/d1m SPAWN=1 /workspace/ros2_ws/src/drone_slam_nav/scripts/vol_fita5d_smoke.sh d1m -9.125 -2.75 2.0"
# 2) Dues passades fora de línia amb els nodes reals, fins a t* = 62,0 s des del primer /ground_truth/pose
UNTIL_NS=1797010707890025365 ./g3_passada.sh A     # use_radar:=false (smoke_filter=false)
UNTIL_NS=1797010707890025365 ./g3_passada.sh B     # use_radar:=true  (smoke_filter=true)
# 3) Fantasmes i distàncies (criteris de .nit_5d/fase38/ab38.py) → bags/g3_resultat.json → metriques_g6.json
docker exec px4_ros2_sim bash -c "$S && python3 /workspace/media_export/g3_analisi.py /workspace/media_export/bags/g3_A_out /workspace/media_export/bags/g3_B_out 64.0 /workspace/media_export/bags/g3_resultat.json"
$PY g3_metriques.py
```

- **`g3_offline.launch.py`:** engega `smoke_sim_node` (`sector_hesco`), `mmwave_radar_node`, `mapper_3d` (`cloud_topic:=/lidar3d/points_degraded`) i `planner_3d_node`, amb els mateixos paràmetres que `fita5d_smoke.launch.py`. Res no vola.
- **`g3_passada.sh`:**
  - Obre RViz amb `g3_fum.rviz` (còpia de `config/fita5d.rviz`, fons negre, vista Orbit fixa des de l'est: focus (−5,7; −1,5; 1,8), Distance 13, Pitch 0,25, Yaw 0).
  - Reprodueix el bag a ×1 fins a t*.
  - Grava els 8 s abans de t* (MP4).
  - Fa el PNG amb l'estat congelat a t*.
- **Segon instant (t* = 72 s, fitxers `_t72`):** `SUFIX=_t72 UNTIL_NS=1797010717890025365 ABANS=64.6 ./g3_passada.sh A` (i `B`); anàlisi `g3_analisi.py …/g3_A_t72_out …/g3_B_t72_out 74.0 …/g3_resultat_t72.json` → `g3_metriques.py` (clau `g3_t72`).
- **Instant:** t* = 62,0 s, és a dir 16,5 s després d'armar. El dron és a (−1,1; −1,2; 1,6), a 4,6 m de la cortina.
- **Graelles analitzades:** les publicades just després de t*. Al bag de sortida apareixen a t ≈ 64 s perquè `mapper_3d` continua publicant l'última graella.
- **Visibilitat del fum:**
  - A: el fum es veu com el «mur fantasma» de vòxels que el LiDAR hi pinta, i aquests vòxels tapen les esferes grises del fum.
  - B: les esferes grises del fum i el con del radar es veuen a través de la cortina.

## G4 — RViz zenital de la Fita 4 fins a (8,5; 8,5) (replay ×3)

```bash
# Vol nou amb GPS (HEADLESS); aterratge amb aterra.py quan nav_monitor dona l'arribada
cd ~/atlas_media_export/logs && nohup docker exec px4_ros2_sim MicroXRCEAgent udp4 -p 8888 > agent_fita4.log 2>&1 &
nohup script -qfec "docker exec -it -e HEADLESS=1 -e PX4_GZ_WORLD=baylands px4_ros2_sim bash -c 'cd /workspace/PX4-Autopilot && make px4_sitl gz_x500_depth'" px4_fita4.log > /dev/null 2>&1 &
docker exec -d px4_ros2_sim bash -c "$S && cd /workspace/media_export/bags && exec ros2 bag record -s mcap -o fita4_g4 /map /map_inflated /depth_scan/points /beacons/markers /plan /ground_truth/path /ekf/path /ground_truth/pose /ekf/pose /goal_pose /tf /tf_static /fmu/out/vehicle_local_position_v1 /fmu/out/vehicle_status_v4 /rosout"
docker exec -d px4_ros2_sim bash -c "$S && exec ros2 launch drone_slam_nav fita4.launch.py follower:=true spawn_beacons:=true goal_x:=8.5 goal_y:=8.5 rviz:=false"
docker exec px4_ros2_sim bash -c "$S && python3 /workspace/ros2_ws/src/drone_slam_nav/scripts/aterra.py"
# Replay i captura
docker exec -d px4_ros2_sim bash -c "source /opt/ros/jazzy/setup.bash && exec rviz2 --fullscreen -d /workspace/media_export/g4_fita4_zenital.rviz"
$PY captura.py --finestra RViz --sortida ~/atlas_media_export/G4_rviz_fita4_zenital.mp4 --durada 15 --abans 3.3 \
  --cmd "docker exec px4_ros2_sim bash -c 'source /opt/ros/jazzy/setup.bash && ros2 bag play /workspace/media_export/bags/fita4_g4 --rate 3'"
```

- **Factor de replay: ×3.** Captura: 450 fotogrames, 0 repetits.
- **`g4_fita4_zenital.rviz`:** còpia de `config/fita4.rviz` amb:
  - fons negre i graella de 1 m;
  - real en verd i EKF en taronja (amb el·lipse de covariància);
  - balises com a punts, sense etiquetes de text.
- **Enquadrament:** TopDownOrtho, Scale 90 px/m, centre (4,25; 4,25). És el mateix que G5 (`enquadrament.py`).

## G5 — Prototip matplotlib corregit (450 PNG, 30 fps, 15 s)

```bash
$PY g5_prototip.py          # → ~/atlas_media_export/G5_matplotlib_prototip/0000..0449.png + g5_info.json
ffmpeg -framerate 30 -i G5_matplotlib_prototip/%04d.png -c:v libx264 -crf 16 -preset slow -pix_fmt yuv420p G5.mp4   # (si cal vídeo)
```

**Correccions** (marcades `CORRECCIÓ` al codi):
1. θ estimat a G/V.
2. Llindar d'obstacle `p >= 0.65`.
3. L'A* retorna `[]` quan no hi ha camí.

**Altres canvis respecte del prototip:**
- A* amb `heapq`.
- Graella de 240×240 (−8..16 m).
- Balises de `config/beacons.yaml`.
- Llavor 7.
- `eigh` per a l'el·lipse.
- Fons fosc.
- Mateix enquadrament que G4.

**Resultat** (`g5_info.json`): 255 iteracions, arriba a l'objectiu; EKF RMS 0,046 m.

## G6 — Dades

```bash
$PY -I g6_dades.py                                                     # 5a (v2c), 5c (c2), 5b (4 atacs)
docker exec px4_ros2_sim bash -c "$S && python3 /workspace/media_export/bag_a_dades.py /workspace/media_export/bags/fita4_g4 /workspace/media_export/bags/fita4_g4_dades"
$PY g6_fita4.py bags/fita4_g4_dades                                    # Fita 4: traj, mapa, balises
docker exec px4_ros2_sim bash -c "$S && python3 /workspace/media_export/bag_a_dades.py /workspace/media_export/bags/c2_g2 /workspace/media_export/bags/c2_g2_dades --est /px4/pose --map /none"
$PY g6_c2nou.py                                                        # G6_5c_c2m_nou_traj.csv (vol de G2)
$PY fer_metriques.py                                                   # METRIQUES.md
$PY fer_manifest.py                                                    # manifest.json (SEMPRE l'últim: sha256 de tot)
```

**Fonts:**
- 5a: `vols_fita5/vig_v2c.csv` i `ev_v2c.csv`.
- 5c: `teaser_atlas/logs_5c/vig_c2.csv` i `ev_c2.csv`.
- 5b: logs dels jutges `fdir_monitor` (línies VEREDICTE) i els seus CSV, per a `jamming_v2`, `step`, `step35` i `rana_bullida`.

**Columnes:**
- Trajectòries: `t_s,x_gt_m,y_gt_m,z_gt_m,x_est_m,y_est_m,z_est_m,armat`. ENU del mapa, 20 Hz; `t_s` comença a 0 dues segones abans d'armar.
- `fdir`: `t_s,estat_fdir,nis,err_m`, a 20 Hz.
- `G6_fita4_mapa.png` / `.yaml`: convenció de `map_saver`.
- `G6_fita4_balises.csv`: `beacon_0..3` + `objectiu`.

**Verificació** (pandas): cap NaN, `t_s` estrictament creixent i 20 Hz a tots els CSV.
