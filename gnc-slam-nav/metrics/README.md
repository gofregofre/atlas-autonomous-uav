> **Language:** **English** | [Català](ca/README.md)

# `atlas_media_export` — Real Captures and Flight Datasets for the Web Defense

Generated on 2026-12-11. Scripts in `~/drone_sim_ws/media_export/` (no repo file or flight parameter was modified).
Flight rosbags and logs in `~/drone_sim_ws/media_export/bags/` and `.../vols/`. Metrics: [`METRICS.md`](METRICS.md). SHA-256 inventory: `manifest.json`.

**Common video format:** 1920×1080, 30 fps, H.264 High `-crf 16 -preset slow -pix_fmt yuv420p`, no audio (verified with `ffprobe`).
**Screen capture:** there is no `sudo` or `x11grab` on the host, so `captura.py` (conda environment `atlas_media`) grabs display DP-2 (1920×1080 at `+2560+0`) with `mss` every 1/30 s. If a frame arrives late, it repeats the previous one (the log records how many frames were repeated). Output passes through a lossless intermediate (`-qp 0`) from which the CRF 16 master is encoded. The window is positioned with `_NET_MOVERESIZE_WINDOW` and then `_NET_WM_STATE_FULLSCREEN`.

Notation: `S="source /opt/ros/jazzy/setup.bash && source /workspace/ros2_ws/install/setup.bash"`, `PY=~/miniconda3/envs/atlas_media/bin/python`, `cd ~/drone_sim_ws/media_export`.
All simulations were run with QGroundControl open (without a GCS, PX4 will not arm); before every flight `gcs_connection_lost: false` was verified.

---

## Summary of Captures

| File | Source | Replay Factor | Notes |
|---|---|---|---|
| `G1_gazebo_hesco_3a_persona.mp4` (14 s) | NEW flight `c2g1`, LIVE Gazebo capture | ×1 (real time) | Not from a bag replay (see G1). Cropped + scaled ×1.05 to hide the `gz-gui` toolbar |
| `G2_rviz_voxels_construint.mp4` (15 s) | rosbag `c2_g2` (NEW flight `c2m`) | **×3** | Flight `c2m` ended in STALL (`ENCALLAT`) after reaching the goal; repeat `c2n` (no capture) did too, so G2 was not re-recorded (see [`METRICS.md`](METRICS.md)) |
| `G3_fum_A_lidar_sol.png` / `G3_fum_B_fusio.png` (+ 8 s MP4) | rosbag `d1_g3` (NEW flight `d1m`) → real Milestone 5d nodes offline | ×1 | Figures differ from the teaser (see [`METRICS.md`](METRICS.md) §5d) |
| `G3_fum_A_lidar_sol_t72.png` / `G3_fum_B_fusio_t72.png` (+ 8 s MP4) | same, second instant `t* = 72 s` | ×1 | Moment B recovers: `/plan` clears `hesco_w` by 1.05 m (at 62 s, 0.25 m) |
| `G4_rviz_fita4_zenital.mp4` (15 s) | rosbag `fita4_g4` (NEW Milestone 4 flight) | **×3** | Unknown map cells appear blue-gray (default RViz `Map` color scheme) |
| `G5_matplotlib_prototip/0000–0449.png` | Prototype simulation (seed 7) | — | 3 fixes marked `CORRECCIÓ` in `g5_prototip.py` |
| `G6_*` | real logs and rosbags | — | 5a: EV denominator discrepancy; Milestone 4: new flight |

---

## G1 — Gazebo, Third-Person View, Flight `c2` Crossing `hesco_w`

**Why it does not come from a bag replay:** Gazebo does not replay rosbags (the world is driven by PX4 SITL). "Reproducibility" is therefore a fresh flight running the exact same code and goal as `c2`. It was recorded live alongside a trajectory bag (`bags/c2_g1`) used to locate the exact wall-crossing timestamp.

```bash
# 1) Fresh Milestone 5c stack (HEADLESS, GPS-denied, 3D LiDAR + rangefinder)
cd ~/atlas_media_export/logs && nohup docker exec px4_ros2_sim MicroXRCEAgent udp4 -p 8888 > agent_c2b.log 2>&1 &
nohup script -qfec "docker exec -it -e HEADLESS=1 -e PX4_PARAMS=sense_gps_rng -e PX4_GZ_MODEL_SDF=x500_lidar3d_rng px4_ros2_sim /workspace/ros2_ws/src/drone_slam_nav/scripts/start_px4_lidar3d.sh" px4_c2b.log > /dev/null 2>&1 &
# 2) Clean Gazebo window (scene only) + chase camera behind the UAV
docker exec -d -e GZ_IP=127.0.0.1 px4_ros2_sim bash -c "exec gz sim -g --gui-config /workspace/media_export/g1_gui.config > /workspace/media_export/bags/gz_gui_c2b.log 2>&1"
docker exec -e GZ_IP=127.0.0.1 px4_ros2_sim gz topic -t /gui/track -m gz.msgs.CameraTrack -p "track_mode: FOLLOW, follow_target: {name: 'x500_lidar3d_0'}, follow_offset: {x: -8, y: 0, z: 3.5}, follow_pgain: 0.6, track_pgain: 0.6"
#    (follow_offset is in the UAV body frame: negative x = behind)
# 3) Trajectory bag
docker exec -d px4_ros2_sim bash -c "$S && cd /workspace/media_export/bags && exec ros2 bag record -s mcap -o c2_g1 /ground_truth/pose /px4/pose /fmu/out/vehicle_status_v4 /fmu/out/vehicle_local_position_v1"
# 4) 105 s live capture during flight (using the official Milestone 5c flight script)
nice -n 10 $PY captura.py --finestra "Gazebo" --sortida bags/g1b_c2_complet.mp4 --durada 105 --guarda-intermedi \
  --vf "crop=1828:1028:46:52,scale=1920:1080:flags=lanczos" \
  --cmd "docker exec px4_ros2_sim bash -c 'date +%s.%N > /workspace/media_export/vols/c2g1/t_inici_epoch.txt; $S && OUT=/workspace/media_export/vols/c2g1 SPAWN=1 /workspace/ros2_ws/src/drone_slam_nav/scripts/vol_nav3d_sense_gps.sh c2g1 -9.125 -2.75 2.0 > /workspace/media_export/vols/c2g1/script_c2g1.log 2>&1'"
# 5) Crossing timestamp: first x_real < -7.4 m in the bag → 78.3 s into capture (z 3.17 m)
docker exec px4_ros2_sim bash -c "$S && python3 /workspace/media_export/bag_a_dades.py /workspace/media_export/bags/c2_g1 /workspace/media_export/bags/c2_g1_dades --est /px4/pose --map /none"
# 6) 14 s clip (70.0 → 84.0 s) cut from the lossless intermediate
ffmpeg -ss 70.0 -i bags/g1b_c2_complet.mp4.inter.mkv -t 14 -vf "crop=1828:1028:46:52,scale=1920:1080:flags=lanczos" \
  -c:v libx264 -crf 16 -preset slow -pix_fmt yuv420p -r 30 -an -frames:v 420 ~/atlas_media_export/G1_gazebo_hesco_3a_persona.mp4
# 7) Restore GPS parameters and stop the stack
docker exec px4_ros2_sim bash -c "$S && /workspace/ros2_ws/src/drone_slam_nav/scripts/px4_tornar_gps.sh"
```

- **Crop:** `gz-gui` always draws a 48 px toolbar that cannot be hidden via config. Hence 1828×1028 px is cropped at `(46, 52)` and scaled to 1920×1080 (×1.05, Lanczos).
- **Capture:** 3,150 frames, of which 6 were repeated due to lag (0.2 %).
- **Flight:** the UAV arrives within 0.03 m of the goal (no stall). Figures in [`METRICS.md`](METRICS.md).
- **Discarded first attempt:** the camera ended up in front, with `follow_offset` `x = +7`.

## G2 — RViz, Live 3D Voxel Mapping (Replay of Flight `c2m`, ×3)

```bash
# New flight c2m with bag (Milestone 5c stack as in G1)
docker exec -d px4_ros2_sim bash -c "$S && cd /workspace/media_export/bags && exec ros2 bag record -s mcap -o c2_g2 /lidar3d/points /obstacles/markers /map3d/occupied /plan_markers /plan /odom_monitor/cloud_map /odom_monitor/path_real /odom_monitor/path_est /odom_monitor/pose_est /ground_truth/pose /px4/pose /tf /tf_static /fmu/out/vehicle_local_position_v1 /fmu/out/vehicle_status_v4 /vigilant/estat"
docker exec px4_ros2_sim bash -c "$S && OUT=/workspace/media_export/vols/c2m SPAWN=1 /workspace/ros2_ws/src/drone_slam_nav/scripts/vol_nav3d_sense_gps.sh c2m -9.125 -2.75 2.0"
# Replay (without Gazebo or PX4) and capture
docker exec -d px4_ros2_sim bash -c "source /opt/ros/jazzy/setup.bash && exec rviz2 --fullscreen -d /workspace/media_export/g2_c2_voxels.rviz"
$PY captura.py --finestra RViz --sortida ~/atlas_media_export/G2_rviz_voxels_construint.mp4 --durada 15 --abans 18.8 \
  --cmd "docker exec px4_ros2_sim bash -c 'source /opt/ros/jazzy/setup.bash && ros2 bag play /workspace/media_export/bags/c2_g2 --rate 3 --topics /obstacles/markers /map3d/occupied /plan_markers /plan /odom_monitor/path_real /odom_monitor/path_est /odom_monitor/pose_est /ground_truth/pose /tf /tf_static'"
```

- **Replay factor: ×3.** The 15 s video corresponds to ~45 s of flight (bag ~55–100 s).
- **Capture:** 450 frames, 0 repeated.
- **`g2_c2_voxels.rviz`:** copy of `config/fita5c.rviz` with:
  - black background and 1 m dark-gray grid;
  - ground truth in green, estimated pose (KISS-ICP) in orange, and A\* `/plan` in magenta;
  - fixed 3/4 Orbit camera (Distance 22, Pitch 0.55, Yaw 4.2, focal point `(-4, -1.5, 1)`).

## G3 — Smoke: A (LiDAR Only) vs. B (LiDAR + 77 GHz Radar Fusion), Same Instant and Camera

```bash
# 1) Live flight d1m (fresh Milestone 5c stack, HEADLESS) recording the input bag
docker exec -d px4_ros2_sim bash -c "$S && cd /workspace/media_export/bags && exec ros2 bag record -s mcap -o d1_g3 /lidar3d/points /ground_truth/pose /px4/pose /fmu/out/vehicle_attitude /obstacles/markers /odom_monitor/path_real /odom_monitor/path_est /odom_monitor/pose_est /tf /tf_static /fmu/out/vehicle_status_v4 /fmu/out/vehicle_local_position_v1 /map3d/occupied /map3d/grid_bytes /plan /smoke/markers /radar/points_map /map3d/radar_occupied /map3d/smoke_points /radar/fov_map"
docker exec px4_ros2_sim bash -c "$S && OUT=/workspace/media_export/vols/d1m SPAWN=1 /workspace/ros2_ws/src/drone_slam_nav/scripts/vol_fita5d_smoke.sh d1m -9.125 -2.75 2.0"
# 2) Two offline passes with the real nodes up to t* = 62.0 s from the first /ground_truth/pose
UNTIL_NS=1797010707890025365 ./g3_passada.sh A     # use_radar:=false (smoke_filter=false)
UNTIL_NS=1797010707890025365 ./g3_passada.sh B     # use_radar:=true  (smoke_filter=true)
# 3) Phantoms and clearances (.nit_5d/fase38/ab38.py criteria) → bags/g3_resultat.json → metriques_g6.json
docker exec px4_ros2_sim bash -c "$S && python3 /workspace/media_export/g3_analisi.py /workspace/media_export/bags/g3_A_out /workspace/media_export/bags/g3_B_out 64.0 /workspace/media_export/bags/g3_resultat.json"
$PY g3_metriques.py
```

- **`g3_offline.launch.py`:** launches `smoke_sim_node` (`sector_hesco`), `mmwave_radar_node`, `mapper_3d` (`cloud_topic:=/lidar3d/points_degraded`), and `planner_3d_node` with the exact same parameters as `fita5d_smoke.launch.py`. Nothing flies.
- **`g3_passada.sh`:**
  - Opens RViz with `g3_fum.rviz` (copy of `config/fita5d.rviz`, black background, fixed Orbit view from the east: focal point `(-5.7, -1.5, 1.8)`, Distance 13, Pitch 0.25, Yaw 0).
  - Plays back the bag at ×1 up to `t*`.
  - Records the 8 s preceding `t*` (MP4).
  - Captures the PNG with the frozen state at `t*`.
- **Second instant (`t* = 72 s`, `_t72` files):** `SUFIX=_t72 UNTIL_NS=1797010717890025365 ABANS=64.6 ./g3_passada.sh A` (and `B`); analysis `g3_analisi.py …/g3_A_t72_out …/g3_B_t72_out 74.0 …/g3_resultat_t72.json` → `g3_metriques.py` (key `g3_t72`).
- **Instant:** `t* = 62.0 s`, i.e. 16.5 s after arming. The UAV is at `(-1.1, -1.2, 1.6)`, 4.6 m from the smoke curtain.
- **Analyzed grids:** those published right after `t*`. In the output bag they appear at `t ≈ 64 s` because `mapper_3d` keeps republishing the last grid.
- **Smoke visibility:**
  - A: smoke shows up as the "phantom wall" of voxels painted by the LiDAR, which occludes the gray smoke spheres.
  - B: the gray smoke spheres and radar frustum are visible right through the curtain.

## G4 — Top-Down RViz of Milestone 4 to `(8.5, 8.5)` (Replay ×3)

```bash
# New flight with GPS (HEADLESS); landing via aterra.py once nav_monitor reports arrival
cd ~/atlas_media_export/logs && nohup docker exec px4_ros2_sim MicroXRCEAgent udp4 -p 8888 > agent_fita4.log 2>&1 &
nohup script -qfec "docker exec -it -e HEADLESS=1 -e PX4_GZ_WORLD=baylands px4_ros2_sim bash -c 'cd /workspace/PX4-Autopilot && make px4_sitl gz_x500_depth'" px4_fita4.log > /dev/null 2>&1 &
docker exec -d px4_ros2_sim bash -c "$S && cd /workspace/media_export/bags && exec ros2 bag record -s mcap -o fita4_g4 /map /map_inflated /depth_scan/points /beacons/markers /plan /ground_truth/path /ekf/path /ground_truth/pose /ekf/pose /goal_pose /tf /tf_static /fmu/out/vehicle_local_position_v1 /fmu/out/vehicle_status_v4 /rosout"
docker exec -d px4_ros2_sim bash -c "$S && exec ros2 launch drone_slam_nav fita4.launch.py follower:=true spawn_beacons:=true goal_x:=8.5 goal_y:=8.5 rviz:=false"
docker exec px4_ros2_sim bash -c "$S && python3 /workspace/ros2_ws/src/drone_slam_nav/scripts/aterra.py"
# Replay and capture
docker exec -d px4_ros2_sim bash -c "source /opt/ros/jazzy/setup.bash && exec rviz2 --fullscreen -d /workspace/media_export/g4_fita4_zenital.rviz"
$PY captura.py --finestra RViz --sortida ~/atlas_media_export/G4_rviz_fita4_zenital.mp4 --durada 15 --abans 3.3 \
  --cmd "docker exec px4_ros2_sim bash -c 'source /opt/ros/jazzy/setup.bash && ros2 bag play /workspace/media_export/bags/fita4_g4 --rate 3'"
```

- **Replay factor: ×3.** Capture: 450 frames, 0 repeated.
- **`g4_fita4_zenital.rviz`:** copy of `config/fita4.rviz` with:
  - black background and 1 m grid;
  - ground truth in green and EKF in orange (with covariance ellipse);
  - beacons as points, without text labels.
- **Framing:** TopDownOrtho, Scale 90 px/m, center `(4.25, 4.25)`. Identical to G5 (`enquadrament.py`).

## G5 — Corrected Matplotlib Prototype (450 PNGs, 30 fps, 15 s)

```bash
$PY g5_prototip.py          # → ~/atlas_media_export/G5_matplotlib_prototip/0000..0449.png + g5_info.json
ffmpeg -framerate 30 -i G5_matplotlib_prototip/%04d.png -c:v libx264 -crf 16 -preset slow -pix_fmt yuv420p G5.mp4   # (if video is needed)
```

**Fixes** (marked `CORRECCIÓ` in the code):
1. Estimated $\theta$ in Jacobians $G$/$V$.
2. Obstacle threshold `p >= 0.65`.
3. A\* returns `[]` when no path exists.

**Other changes relative to the prototype:**
- A\* using `heapq`.
- 240×240 grid (−8..16 m).
- Beacons from `config/beacons.yaml`.
- Seed 7.
- `eigh` for the covariance ellipse.
- Dark background.
- Same framing as G4.

**Result** (`g5_info.json`): 255 iterations, reaches goal; EKF RMS 0.046 m.

## G6 — Datasets

```bash
$PY -I g6_dades.py                                                     # 5a (v2c), 5c (c2), 5b (4 attacks)
docker exec px4_ros2_sim bash -c "$S && python3 /workspace/media_export/bag_a_dades.py /workspace/media_export/bags/fita4_g4 /workspace/media_export/bags/fita4_g4_dades"
$PY g6_fita4.py bags/fita4_g4_dades                                    # Milestone 4: traj, map, beacons
docker exec px4_ros2_sim bash -c "$S && python3 /workspace/media_export/bag_a_dades.py /workspace/media_export/bags/c2_g2 /workspace/media_export/bags/c2_g2_dades --est /px4/pose --map /none"
$PY g6_c2nou.py                                                        # G6_5c_c2m_nou_traj.csv (G2 flight)
$PY fer_metriques.py                                                   # METRIQUES.md
$PY fer_manifest.py                                                    # manifest.json (ALWAYS last: SHA-256 of everything)
```

**Sources:**
- 5a: `vols_fita5/vig_v2c.csv` and `ev_v2c.csv`.
- 5c: `teaser_atlas/logs_5c/vig_c2.csv` and `ev_c2.csv`.
- 5b: `fdir_monitor` judge logs (`VEREDICTE` lines) and their CSVs for `jamming_v2`, `step`, `step35`, and `rana_bullida`.

**Columns:**
- Trajectories: `t_s,x_gt_m,y_gt_m,z_gt_m,x_est_m,y_est_m,z_est_m,armat`. Map ENU, 20 Hz; `t_s` starts at 0 two seconds before arming.
- `fdir`: `t_s,estat_fdir,nis,err_m`, at 20 Hz.
- `G6_fita4_mapa.png` / `.yaml`: `map_saver` convention.
- `G6_fita4_balises.csv`: `beacon_0..3` + `objectiu`.

**Verification** (pandas): zero NaNs, strictly increasing `t_s`, and 20 Hz across all CSVs.
