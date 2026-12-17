> **Language:** **English** | [Català](ca/HISTORIAL_FITES.md)

# Detailed Milestone History (Cold Archive — Reference Only)

This file preserves intact all lessons learned, commands, and measurements from closed milestones and completed Milestone 5 phases, maintaining a full engineering record of every milestone.

---

## Milestones 1–4 (CLOSED)

Original target: `x500_depth` in `baylands`, constant 2.0 m altitude (2.5D navigation), using `ekf.py`, `grid_map.py`, and `planner.py`.

### Milestone 1 — DONE
- `offboard_test`, `frames.py`.
- Study guide (reviewed): [`MILESTONE_1.md`](MILESTONE_1.md).
- Validated: `ros2 run drone_slam_nav offboard_test --ros-args -p target_x:=3.0 -p target_y:=2.0` (origin = takeoff point).

### Milestone 2 — DONE (Phases 5–11)
Validated in forward/backward flight at ~3 m/s: xy RMS 3.7 cm, yaw RMS 0.43° (max 5.6°), mean NEES 2.87, 95.4 % inside the 95 % bound. Manually visually validated in RViz2 on 2026-12-04.
- **Run:** simulation open + `ros2 launch drone_slam_nav fita2.launch.py` (args: `rviz`, `foxglove` → `ws://localhost:8765`, `spawn_beacons:=true` 1st time per Gazebo session, `sigma_r`, `sigma_phi_deg`). Fly with `offboard_test` or QGC.
- **Nodes and topics** (all ENU, `map` frame):
  - `ground_truth` (reality): Gazebo `/world/baylands/pose/info` via `gz.transport13` → `/ground_truth/pose` 50 Hz. Stops publishing if Gazebo goes silent for 0.5 s.
  - `beacon_sensor`: `/beacons/measurements` (`Float64MultiArray` `[id, r, φ]` per visible beacon; decode with `beacons.unpack_measurements()`) 5 Hz + `/beacons/markers`.
  - `ekf_node` (brain, NEVER reads `/ground_truth`): PX4 odometry + noise → `predict()` at 10 Hz; beacons → `correct()`; → `/ekf/pose` (`PoseWithCovarianceStamped`).
  - `ekf_monitor` (judge): error, NEES, % inside 95 %, `/ekf/path`, and `/ground_truth/path`.
- **Decisions and lessons:**
  - Beacons: 4 columns at `(±6, ±6)`, defined ONLY in `config/beacons.yaml`.
  - Gazebo runs with `GZ_IP=127.0.0.1`: any `gz` tool/node via `docker exec` requires it. `ros_gz_bridge` `Pose_V→TFMessage` drops entity names → unusable. `/model/x500_depth_0/odometry_with_covariance` has no publisher.
  - Gazebo world origin = PX4 local origin. PX4 position ≈ Gazebo (cm-level).
  - PX4 yaw: fixed magnetometer bias (not mirrored): −31° on the ground, ≈ −3…−6° in flight. PX4 yaw INCREMENTS are valid; absolute yaw is never ground truth. EKF initializes with PX4 pose ± 45° yaw uncertainty and beacons correct it.
  - Odometry (`odometry.py`): the `(rot1, trans, rot2)` model assumes a wheeled robot. On a UAV (strafing/reversing) it caused 20° yaw spikes. Fix: `|rot1| ≤ 90°` (reverse motion with `trans < 0`) + UAV alphas `[1e-5, 5e-4, 0.01, 1e-5]` (originals: `[0.05, 0.06, 0.02, 0.01]`).
  - Process noise `R = diag(q_xy², q_xy², q_θ²)·dt` (`q_xy` = 0.03 m/√s, `q_theta_deg` = 1°/√s): without `R`, while hovering stationary, the EKF became overconfident due to PX4/GPS position drift.
  - Landing via `ros2 topic pub --once /fmu/in/vehicle_command` (command 21) does NOT always take effect: check `arming_state` afterward or land via QGC.
  - `ps -C gz` does NOT find Gazebo (`gz` is a wrapper script): use `ps -eo pid,tty,lstart,args | grep 'gz sim'`. Any leftover `gz sim -s` with TTY `?` from a prior session is an orphan: kill it.
  - `"process has died, exit code -2"` on Ctrl+C of a launch is normal (SIGINT).

### Milestone 3 — DONE (Phases 12–15, commits `c994001..cf00a54`)
Manually validated in RViz2 on 2026-12-04. Study guide: [`MILESTONE_3.md`](MILESTONE_3.md). Validation flight (4 waypoints at 2 m facing each column): 54 occupied cells, ALL on the columns (distance to center 0.24–0.31 m, true radius 0.3 m), 0 false obstacles.
- **Run:** simulation open + `ros2 launch drone_slam_nav fita3.launch.py` (includes `fita2` without its RViz + `ros_gz_bridge` for point cloud + `mapper` + RViz2 `config/fita3.rviz`; same args as `fita2`). Fly at 2 m: `offboard_test -p target_x:=2.0 -p target_y:=2.0 -p yaw_deg:=45.0` (`yaw_deg` ENU, new; holds current yaw by default).
- **Nodes and topics:** `mapper` (brain): `/depth_camera/points` + `/ekf/pose` + `/fmu/out/vehicle_attitude` (roll/pitch only) → `/map` (`OccupancyGrid`, 1 Hz, RELIABLE + TRANSIENT_LOCAL, 300×300 at 10 cm = ±15 m) and `/depth_scan/points` (hits in `map`). Updates at 2 Hz.
- **Code:** `depth_scan.py` (`camera_to_body`, `level_points`, `points_to_scan`), `frames.roll_pitch_flu_from_px4_q`, `grid_map.update(..., max_range)` (`r ≥ max_range` = free rays only), `grid_map.occupancy_values` / `grid_origin_xy`. 47 tests.
- **Decisions and lessons:**
  - Gazebo point cloud: `frame_id camera_link`, **FLU** axes (NOT optical), 640×480 organized, 29 Hz, 7.4 MB/msg (210 MB/s), no return = ±inf. Camera at `(0.132, 0, 0.261)` m from `base_link`, zero rotation; HFOV 1.274 rad, range 0.2–19.1 m. No TF tree: everything published in `map`.
  - Height slice `[−0.5, +0.5]` m RELATIVE TO THE UAV (not absolute), after leveling with PX4 roll/pitch. Without leveling, distant ground appears as an obstacle when the UAV pitches.
  - `mapper` does NOT integrate when: altitude < 1 m (would see ground), tilt > 20°, EKF yaw σ > 5°. Cloud is snapshotted with pose/attitude upon arrival.
  - `max_range` 8 m: columns are 8.5 m from the center → must fly closer (points at `(±2, ±2)`).
  - CPU: `mapper` ≈ 32 % and bridge ≈ 34 % of one core.
  - Stopping `offboard_test` (SIGINT) transitions PX4 to Position mode and holds stationary mid-air: the next waypoint can be launched directly.
  - RViz2 from `docker exec -d` works (`DISPLAY=:1` is already set in the container).

### Milestone 4 — DONE (Phases 16–19)
Manually validated (RViz2, goals behind columns) on 2026-12-05. Study guide: [`MILESTONE_4.md`](MILESTONE_4.md). Final validation flight: start 1.12 m from an unseen column (behind the UAV, empty map), goal on the opposite side → minimum 0.65 m to surface (+0.26 m above prop tip), goal arrival 0.01 m, max speed 1.09 m/s.
- **Run:** simulation open + `ros2 launch drone_slam_nav fita4.launch.py follower:=true` (includes `fita3` + `planner_node` + `nav_monitor` + RViz2 `config/fita4.rviz`). Goal via RViz2 "2D Goal Pose" (or `goal_x:=`/`goal_y:=`). Without `follower:=true` it only plans (UAV stays stationary). Args: `inflation_radius` (0.9), `lookahead` (1.0 ≈ m/s) + `fita3` args.
- **Nodes and topics:** `planner_node` (brain): `/map` + `/ekf/pose` + `/goal_pose` → `/plan` (`nav_msgs/Path`, 1 Hz, RELIABLE + TRANSIENT_LOCAL, `[uav, vertices, goal]`, orientation = segment yaw) and `/map_inflated`. `path_follower` (brain→PX4): `/plan` + `/map` + `/ekf/pose` + PX4 → 20 Hz Offboard setpoints. `nav_monitor` (judge): `/ground_truth/pose` → true distance to each column surface (log; optional `csv:=`).
- **Code:** `path_utils.py` (OccupancyGrid→log-odds, `inflate`, `line_of_sight`, `simplify_path`, `plan_path`, `closest_segment`, `carrot_point`, `unseen_ahead`). 74 tests.
- **Decisions and lessons:**
  - `x500` radius to prop tip = 0.386 m (PX4 SDF model). Inflation 0.9 m, NOT 0.7 m: for a half-seen column, inflation only covers the seen arc and the path passes $\sqrt{0.27^2 + r^2}$ from the center (0.74 m with 0.7 → near-collision in flight).
  - **Look before moving** (`clear_ahead` 2 m): the follower never enters unknown/occupied cells within the next 2 m of the path. Reason: perception latency `mapper` 2 Hz + `/map` 1 Hz + `planner` 1 Hz ≈ up to 3 s ≈ 3 m at 1 m/s. Without this, the UAV COLLIDED (2026-12-05) with a column 1.65 m behind it (true speed 3.1 m/s on rebound).
  - 1 m carrot lookahead, never advancing past a vertex until `< 0.3 m`: `v ≈ MPC_XY_P (0.95) · 1 m`. Rotate in place if turn > 30° (FOV ±36.5°). Yaw frozen at `< 0.5 m` from segment end.
  - Planner keeps the existing plan as long as it remains collision-free (does not rerun A\* every second → avoids switching sides). If UAV is inside an inflated zone: escape step toward nearest free cell.
  - A\* 4–816 ms (slowest when map is mostly unknown). Line of sight: a vertex only clips a corner if BOTH corner-adjacent cells are obstacles.
  - **Launch:** wrap `IncludeLaunchDescription` inside a `GroupAction`; otherwise passed arguments (e.g., `rviz:=false`) leak out and disable the outer launch's RViz2 as well. `ros2 launch --print` does NOT evaluate conditions.
  - Per-node logs: `/root/.ros/log/python3_<pid>_*.log` inside the container (`output='screen'` does not go into `launch.log`).
  - Map lives in `mapper` memory: relaunch = empty map (useful for testing obstacle discovery).
  - CPU: `path_follower` 14 %, `planner_node` 5 % (between plans), `nav_monitor` 6 %.

---

## Milestone 5a — Completed Phase Details (Phases 20–22b, 2026-12-05)

### Baseline Measurements (2026-12-05)
- No stock PX4 model carries a 3D LiDAR (`x500_lidar_2d`: 1,080 rays, 270°, 30 Hz, 30 m).
- Without Milestone 4: Gazebo server 154 % of one core, GUI 64 %, PX4 27 %, GPU 43 %, RTF 1.00.
- With Milestone 4 (without follower or RViz, UAV on ground): Gazebo server 203 % (+48 % from subscribed cloud), GUI 71 %, bridge 36 %, PX4 35 %, `mapper` 32 %, `ground_truth` 16 %, `ekf_monitor` 9 %, `ekf_node` 9 %, `beacon_sensor` 7 %, `nav_monitor` 6 %, `planner_node` 2 %; host 52 % idle (16 threads), GPU 46 %, RTF 1.00.
- Odometry on Jazzy: KISS-ICP via colcon (CI on Jazzy) or pip 1.3.0; apt: `ros-jazzy-rtabmap-ros` 0.23.13, `ros-jazzy-mola-lidar-odometry` 3.4.0; FAST-LIO2 and OpenVINS are not in apt.

### Phase 20 — `x500_lidar3d` Model and Launch Script
- `models/x500_lidar3d/` (`x500_depth` + `gpu_lidar` 16 layers ±15° × 360 rays, 10 Hz, 0.5–30 m, σ 2 cm, 0.25 kg, at `z = 0.33 m` from `base_link`; link `lidar3d_link`).
- `scripts/start_px4_lidar3d.sh`: launches Gazebo, spawns `x500_lidar3d_0`, PX4 attaches via `PX4_GZ_MODEL_NAME` + `PX4_SYS_AUTOSTART=4002` + `PX4_GZ_STANDALONE=1`; kills Gazebo when PX4 exits. Launch files require `model:=x500_lidar3d_0` (arg of `fita2.launch.py`, used by `ground_truth`).
- Measured on ground: `/lidar3d/points` (gz `PointCloudPacked`, 360×16, 32 bytes/point: x, y, z, intensity, ring; frame `lidar3d_link`) 9.8 Hz, 184 kB/msg, 1.8 MB/s; `/lidar3d` (`LaserScan`) 0.9 MB/s; 50.7 % returns; Gazebo 141 %, GPU 40 %, RTF 1.00.
- Lessons: PX4's `gz_env.sh` fails under `set -u` if `GZ_SIM_RESOURCE_PATH` is unset; `gz sdf -k` resolves `model://` via `SDF_PATH`, not `GZ_SIM_RESOURCE_PATH`.

### Phase 21 — `baylands` Geometry at 2 m
- Hover at 1.995 m, `|v| < 1 cm/s`. Mean over 30 scans: 39 % returns (2,260/5,760); bottom 5 rings (−15°…−7°) hit ground completely; vertical points (> 0.4 m above ground) ≈ 408/scan (7 %), 7/12 sectors ≥ 10. Scarce horizontal geometry.

### Phase 22 — KISS-ICP v1.3.0, Judge, and Initial Flights
- KISS-ICP **v1.3.0** (pinned tag, NOT `main`) in `ros2_ws/src/kiss-icp` (third-party, do not edit). Build: `MAKEFLAGS=-j4 colcon build --packages-select kiss_icp --parallel-workers 1 --cmake-args -DCMAKE_BUILD_TYPE=Release` (54 s).
- KISS-ICP v1.3.0 lessons: ALWAYS pass `publish_odom_tf`, `invert_odom_tf`, and `publish_debug_clouds` explicitly (uninitialized booleans); never pass `base_frame:=""`; `data.deskew:=false`; `/clock` does not exist in ROS → `use_sim_time:=false`.
- `lidar_odom.py` (`T_map_body(t) = T_map_odom · T_kiss(t) · T_bl⁻¹`, anchor `T_map_odom = T_map_body_ref · T_bl · T_kiss_ref⁻¹`, `pose_error`) + `odom_monitor` + `fita5.launch.py`.
- `offboard_test -p speed:=1.0` (`path_utils.ramp_point`) + `fita5.launch.py live:=false` to replay rosbags on a separate `ROS_DOMAIN_ID`.
- ±4 m square comparison (≈ 39 m) at 1 m/s:
  - original world, full cloud: 3.7 → 4.4 → 4.7 → 4.8 → 1.9 m;
  - original world, ground removed: 0.2 → 1.4 → 0.2 → 1.0 → 1.3 m, yaw ±10°;
  - 5 test obstacles + ground removed: 0.14 → 0.09 → 0.15 → 0.11 → 0.14 m (0.3 m/100 m), yaw < 1.2°; with ground: 0.5 → 0.5 → 1.4 → 0.7 → 1.2 m.
- Conclusions: (1) ground points pull ICP toward "I haven't moved"; (2) vertical geometry is required; (3) without ground points KISS-ICP loses z (up to 1.9 m on takeoff: do not use it, use barometer).

### Phase 22b — "Combat Zone" Obstacles, `ground_filter`, `lidar_stabilizer`, and `voxel_size 1.0`
- **22b.1–22b.2:** `config/obstacles.yaml` (15 obstacles, 98 boxes; inner ring 6–9 m: `apc_burnt_n`, `building_frame_e` with slab at 3.4 m, `hesco_w`, 2 T-walls; outer ring 9–15 m: T-walls, containers, ruins, truck, car, sandbags) + `obstacles.py` + `test_obstacles.py` (18 tests) + `launch/obstacles.launch.py` + `spawn_obstacles` arg. Gazebo cost: 172 → 185–190 %, GPU 34–36 %, RTF 1.00.
  - Gazebo lessons: `baylands` `<scene><ambient>` is violet `(0.8 0.5 1)` and Ogre2 ignores material `<ambient>` → fixed via `scene_color()`. GUI services: `/gui/move_to/pose` and `/gui/screenshot`. Remove model: `/world/baylands/remove` (`gz.msgs.Entity`, `type: MODEL`). With `awk`, set `LC_ALL=C`.
- **22b.3:** `obstacles.surface_distances` + `nav_monitor` with `use_beacons` (true by default) and `use_obstacles` (false by default); CSV `d_superficie_min`.
- **22b.4–22b.5:** `ground_filter.py` + `ground_filter_node.py` (`/lidar3d/points` + `/fmu/out/vehicle_attitude` → `/lidar3d/points_filtered`, drops duplicates, 1–2 ms/cloud). Cloud layout: 32 bytes/point, x/y/z float32 at 0/4/8, intensity at 16, ring uint16 at 24.
- **22b.6:** Vertical rays at 2 m over origin: **2,525/scan (43.8 %), 12/12 sectors**.
  - Investigation (details in [`ERROR_LOG.md`](ERROR_LOG.md) §11–§13): KISS-ICP is non-deterministic (need ≥ 2 runs); distant points and the 1° angular beam grid caused south-leg bias and broke stationary yaw turns.
  - Validated fix: `stabilize.py` + `lidar_stabilizer` (rotates cloud using PX4 attitude into stabilized frame, KISS-ICP aligns, and the same rotation is undone per timestamp) + **`voxel_size:=1.0`** (was 0.3; now launch default) + `max_range:=30`.
  - Live flight `zc_yawv10` (4 stationary turns + square): hover stops ≤ 0.054 m, yaw ≤ 0.59°, step jumps p99 0.066 / max 0.100 m, latency p95 6 ms; `nav_monitor` min 2.20 m to `apc_burnt_n`.
- **Automation lessons:** a backgrounded `&` process in a non-interactive script ignores SIGINT → stop with `kill -TERM` and kill `ros2 launch` children individually; `pkill -f` inside `bash -c` kills itself (use `[r]os2` or a script); watch for orphan `parameter_bridge` processes (double cloud rate to 20 Hz); verify Gazebo is not PAUSED (`gz topic -e -t /world/baylands/stats -n 1 | grep paused`); pass float literals to `offboard_test` (`4.0`, not `4`).

---

## Milestone 5a — Completed Phase Details (Phases 23–26, 2026-12-05/06)

### Final Spectator-Mode Reference (Phase 22b, Before Feeding PX4)
  - **Latest reference figure (clean autonomous flight `zc_yawv10`,** 4 stationary 90° turns + ±4 m square at 1 m/s, 34.6 m): stops **≤ 0.054 m**, yaw **≤ 0.59°**, jumps p99 0.066 / max 0.100 m, latency p95 6 ms; `nav_monitor` min 2.20 m to `apc_burnt_n`.
  - Replays (1.0 m voxel, stabilized): 30°/s and 185°/s turns → stops ≤ 0.05 m, yaw ≤ 0.36°; squares q1–q3 → ≤ 0.08 m, yaw ≤ 0.66°.
  - User validation flight (with PX4 z): xy RMS 0.037–0.039 m, max yaw 1.1–1.2°, `|dz| ≤ 0.16 m`. Ran with orphan nodes (each cloud fed 3× to KISS, [`ERROR_LOG.md`](ERROR_LOG.md) §14); since cleaned up.
  - Key technical points (details in [`ERROR_LOG.md`](ERROR_LOG.md) §10–§14): `voxel_size` **1.0 m** (at 0.3, ICP locks onto the beam grid during turns); ground filter; cloud stabilized with PX4 attitude (dropped if no fresh attitude); `max_range` 30; RViz2 displaying LiDAR x, y, yaw + PX4 z (`z_source:=px4`).

### Phases 23–25 — LiDAR External Vision into PX4 and Coherent Magnetometer (commit `a34896d`)
  - **Phase 23:** `px4_ev.py` (pure ENU/FLU → NED/FRD functions, PX4 quaternion `[w,x,y,z]`, covariances $P C P^\top$, `ArrivalClock`: `timestamp_sample` = ROS arrival time of raw cloud matching sim stamp; `anchor_offset`) + `test_px4_ev.py` (31 tests; verifies exact inverse of `stabilize.rot_enu_flu_from_px4_q`, flight-validated).
  - **Phase 24:** `ev_publisher` (→ `/fmu/in/vehicle_visual_odometry`, NED, σ xy 0.1 m, σ z 1 m, σ yaw 2°, velocity NaN, anchored once to EKF2 position) + `ev_monitor` judge (innovation and test ratio EKF2 would see, EV→EKF2 frame rotation, interval and latency) + `ev_check.py` (9 tests). `fita5.launch.py ev:=true` (default `false`; tested conditions: default spawns no ev nodes; `ev:=true live:=false` spawns judge only). **167 tests passing.**
  - **Measured figures:** PX4 receives messages at 10 Hz (`px4-uorb top`), `timestamp_sample` already in PX4 time, 4.2 ms before `timestamp`; sample→send latency p50 6 / p95 7 ms; max interval in flight 117 ms (EKF2 requires < 200 ms; times out at 400 ms). On ground: innovation ≤ 0.07 m, ratio ≤ 0.008. **Flight `q4` with GPS** (4 m square, 1 m/s, 25.5 m, landed and disarmed): vs. ground truth xy RMS **0.030 m**, yaw **0.36°**; vs. EKF2 innovation up to **1.89 m**, ratio up to **6.6** → **490/947 rejected** (52 %). Cause: **the vision frame is rotated −21.95°** (Procrustes; rotating it drops error from 1.24 to **0.08 m**) = PX4 ground heading bias at anchoring (−21.4°). [`ERROR_LOG.md`](ERROR_LOG.md) §15.
  - **What EKF2 does (read in PX4 1.18 source, audit):** with `EKF2_EV_CTRL=0` (currently) it receives the message but **does not fuse it** or publish its innovation (`estimator_aid_src_ev_*` are not bridged over DDS; only `estimator_status_flags.cs_ev_*`). 10 Hz is acceptable (< 200 ms between samples); samples < ~10 ms apart are dropped; with active GPS, vision yaw is only accepted in NED and position has a bias estimator (translation only, NOT rotation).
  - **Phase 25 (prepared, NOT applied; revised in the afternoon, see next bullet):** `scripts/px4_sense_gps.env` (`SIM_GPS_USED=3`, coherent mag, `EKF2_EV_CTRL=9`, `EKF2_HGT_REF=0`, `EKF2_EV_DELAY=0`), `scripts/px4_amb_gps.env` (restore defaults), `start_px4_lidar3d.sh` with `PX4_PARAMS=sense_gps|amb_gps` (backs up `rootfs/parameters_abans_sense_gps.bson` on first use), `scripts/px4_tornar_gps.sh` (PX4 running and disarmed → GPS values without restart), `scripts/px4_params_estat.sh` (read-only). Tested: syntax and `.env` parsing; NOT executed yet.
- **22° Rotation: RESOLVED and VERIFIED (2026-12-06).** [`ERROR_LOG.md`](ERROR_LOG.md) §15.
  - Cause: Gazebo magnetometer uses −18.2° declination while PX4 applies WMM declination +12.76° (31° mismatch) → PX4 ground heading +14…+22° → vision frame born rotated. `EKF2_DECL_TYPE` cannot fix this in PX4 1.18 (tested).
  - Fix: Earth-coherent magnetometer (`SIM_GZ_EN_MAG=0`, `SENS_EN_MAGSIM=1` in both `.env` files, saved to `parameters.bson`) + "GPS-denied" = `SIM_GPS_USED=3` (receiver has no fix; hot-reversible to 10 → 5b demo).
  - Measured: ground yaw bias +1.1° (was +21.7°); flight `q5`: frame rotation −1.3° (was −21.95°), max `|innovation|` 0.27 m (was 1.89 m), **0/959 rejected** (was 490/947); `odom_monitor` xy RMS 0.032 m, yaw 0.25°.
  - Also: `start_px4_lidar3d.sh` with `PX4_DAEMON=1` (`px4 -d`) and HUP/INT/TERM traps ([`ERROR_LOG.md`](ERROR_LOG.md) §18: closing terminal left orphan `gz`).
- **PX4 mechanisms (read and tested in Phases 25–26):** `parameters.bson` lives in `PX4-Autopilot/build/px4_sitl_default/rootfs/`; `rcS` applies `PX4_PARAM_<NAME>=<val>` on boot and SAVES it to `parameters.bson` (does not revert automatically → `px4_tornar_gps.sh`). `EKF2_EV_CTRL` (bits: 0 horizontal pos, 1 vertical, 2 velocity, 3 yaw), `EKF2_HGT_REF` (0 barometer, 1 GPS), `EKF2_EV_DELAY`.

### Phase 26 — First GPS-Denied Flights from Takeoff (commit `69ad5c0`, manually validated in RViz2)
- All flights: `SIM_GPS_USED=3`, `EKF2_EV_CTRL=9`, `EKF2_HGT_REF=0`, flight tool + `vigilant` (1 m limit), landed and disarmed. Repo tools: `scripts/vol_sense_gps.sh`, `vigilant.py`, `aterra.py` (formerly `tmp_fita5/p26/vol26.sh`).
  - **Ground check (every flight before takeoff):** `cs_ev_pos` True, `cs_ev_yaw` True, `cs_gnss_pos` False. Throughout flights, `cs_gnss_pos` = 0 % of samples.
  - **Arming without GPS:** works in Offboard. The "GPS fix too low" warning and `pre_flight_checks_pass` False came from Hold mode, which requires global position (`mode_req_global_position` = 56: Mission, Hold, RTL).
  - **Measured figures** (`vigilant` = PX4 vs. truth; `ev_monitor` = vision vs. EKF2; `odom_monitor` = LiDAR vs. truth):

    | Flight | Armed / Distance | `vigilant` RMS / max | Vision rejected | Max ratio | `odom_monitor` RMS / max, max yaw |
    |---|---|---|---|---|---|
    | `hover` 60 s at `(0,0)` | 77 s | 0.045 / **0.080 m** | 0/1,055 | 0.009 | 0.033 / 0.069 m, 0.35° |
    | `q26` (1st attempt) | 29 s, stopped at wp 2 | 0.049 / 0.118 m | 0/580 | 0.021 | — |
    | `q26b` 4 m square, 1 m/s | 72 s, ~20 m | 0.068 / **0.146 m** | 0/1,002 | 0.025 | 0.037 / 0.104 m, 0.90° |
    | `epica` Route E, 0.7 m/s | 132 s, 43.4 m | 0.140 / **0.328 m** (final 0.038) | 0/1,629 | 0.098 | 0.087 / 0.257 m, 1.65° |

  - **Route E:** 8/8 waypoints, including `(8.2, -1.5)` under the slab. `nav_monitor` true min **1.37 m** to `building_frame_e` (calculated 1.40) and 1.57 m to `apc_burnt_n`. The 0.33 m peak is slow LiDAR drift along the south leg (0.05 → 0.23 m between `(-4.6, -4.5)` and `(2.5, -5.5)`; south stop yaw −1.14°, matching [`ERROR_LOG.md`](ERROR_LOG.md) §10). Reaches 0.33 m at `(6.95, -1.31)` and returns to 0.04 m at origin.
  - **Flight `demo` (2026-12-06 09:54, watched live in RViz2 by user: "ha estat èpic"):** Route E, `SPAWN=1 RVIZ=1 SPEED=0.7`, 8/8 waypoints, 0 failsafes, QGC zero dropouts (max 236 ms). `ev_monitor`: 0/2,488 rejected, max ratio 0.059, max interval 115 ms. `odom_monitor`: RMS 0.058 m, max 0.218 m, max yaw 1.62°. `nav_monitor`: min **1.22 m** to `building_frame_e`. PX4−truth (`ground_truth` log, every 5 s): max 0.157 m. **`vigilant` was blind throughout the flight** ([`ERROR_LOG.md`](ERROR_LOG.md) §20; `vol26.sh` (now `vol_sense_gps.sh`) now waits until it is `PREPARAT`). Arming from Hold transitions PX4 through Takeoff (nav 17) for 5 s before Offboard: harmless.
  - **223 ms vision gap in flight** (near building): EKF2 did not drop fusion (times out at 400 ms). [`ERROR_LOG.md`](ERROR_LOG.md) §16.
  - **Bug found and fixed ([`ERROR_LOG.md`](ERROR_LOG.md) §19):** 1st square (`q26`) auto-landed. Cause (confirmed via ulog and `pyulog`): `vol26.sh` (now `vol_sense_gps.sh`) left a 2.18 s setpoint gap → failsafe → Position (recovered Offboard). 3.8 s later QGC stopped sending manual control for 2.9 s → `manual_control_signal_lost` → `NAV_RCL_ACT=2` → Land. In all other flights QGC never went silent > 244 ms. Fix in `vol26.sh` (now `vol_sense_gps.sh`): gapless handoff (new node starts and only when it prints `-> ESCALFAMENT` is the old one killed) and LAND before killing the last node. Verified: `q26b` and `epica` with 4 + 7 handoffs and **zero** failsafes.
  - **Expanded `vigilant`:** now also commands landing if, while armed, `cs_ev_pos` or `cs_ev_yaw` drops or `cs_gnss_pos` rises for > 1 s. Has never triggered falsely.
  - **Wrap-up:** `scripts/px4_tornar_gps.sh` (disarmed) → `SIM_GPS_USED=10`, `EKF2_EV_CTRL=0`, `EKF2_HGT_REF=1`. Result: `fix_type` 3, `cs_gnss_pos` True in < 25 s, Hold mode, `pre_flight_checks_pass` True.
  - **To verify (unverified):** after hot-restoring GPS, `cs_mag_hdg`/`cs_mag_3d` remain False (heading is still valid: `heading_good_for_control` True, `cs_yaw_align` True). If bothersome, restart PX4 with `PX4_PARAMS=amb_gps` and recheck.
- **Temporary Phase 26 tools (in `tmp_fita5/`, removed when closing 5a):** `p26/ruta.py` (min obstacle distance along a route), `p26/an26.py <name>` (`vigilant` + `ev_monitor` summary), `an.py` (`odom_monitor` summary), `pylib/` = `pyulog` + `p26/ulog_ff.py|ulog_fs.py|ulog_mc.py` (failsafe/mode transitions and QGC manual control: `PYTHONPATH=/workspace/tmp_fita5/pylib python3 ...`), logs of `hover`, `q26`, `q26b`, `epica`, `demo`, and `sim.log`. `p24/` (flight `q4`, `rot.py`, `gaps.py`), `p25/` (`decl.py`, `bsondiff.py`, flight `q5`).

## Milestone 5a — Phase 27: "Milestone 4 GPS-Denied" (2026-12-06, commits `110730e`, `48218d5`, `62c86c8`, `56ebbf9`, `55b2366`)

- **Block A (`vigilant`):** `vigilant_core.py` (pure state machine, 21 tests) + `vigilant` node (`/vigilant/estat` latched, LAND every 2 s in alarm) inside `fita5.launch.py`. Rules: xy > 1 m, `|z| > 0.5 m`, vision not fused, stale data > 1 s. Flight `p27_hover2`: max 0.076 m.
- **Block B (navigation):** `px4_pose` (`/fmu/out/vehicle_odometry` → `/px4/pose` 20 Hz, NaN → σ² 10⁶), `pose_topic` parameter on mapper / planner / follower, `fita5_nav.launch.py`. `path_follower`: `vigilant_topic` (will not arm without `PREPARAT`), `start_delay` (45 s), `land_after` (auto-lands), `yaw_rate_deg` (in-place turn at 30 °/s). Script `scripts/vol_nav_sense_gps.sh <name> <x> <y>`. GPS-denied profile: `EKF2_GND_EFF_DZ=0`.
- **Flights:** `b6` (Route E spectator with map: 8/8 waypoints, `vigilant` 0.199 / 0.062 m; 1,036 ms handoff without setpoints, §24). B7 (follower flies autonomously to `(5.0, 8.3)`): `b7` and `b7c` FAIL (vision 344 / 368 ms; `b7c` also altitude and heading); `b7d` PASSES (`vigilant` 0.162 / 0.092 m, vision 124 ms, setpoints 144 ms, min 1.04 m, altitude 0.137 m); `b7_torn` FAILS (377 ms 0.9 s before arming); `b7e` PASSES with final code (0.194 / 0.082 m, vision 116 ms, setpoints 140 ms, min 1.10 m, altitude 0.311 m).
- **Root causes found ([`ERROR_LOG.md`](ERROR_LOG.md)):** §25/§28 a new Fast DDS SHM participant stalls vision 260–430 ms (tests `g1`–`g4`: 6 stalls across 40 normal processes, 0 across 40 UDP-only processes, 0 with no new processes); §26 EKF2 ground-effect deadzone; §18 Gazebo server ignores SIGTERM (now SIGKILL); §27 yaw judge exaggerates during fast turns.
- **Open on closing Phase 27:** §24 (`vol_sense_gps.sh` handoffs) → **Phase 28, plan in `docs/PLA_PROMPT_28.md`**; §23 (uXRCE client drop, did not recur across 8 stack startups that night), §22 (B4 gaps unreproduced), ±1° initial heading (§26). `tmp_fita5/` deleted (commit `55b2366`: ulog tools moved to `scripts/`).
- **Tests:** 202. **Documentation:** [`MILESTONE_5A.md`](MILESTONE_5A.md), [`GETTING_STARTED.md`](GETTING_STARTED.md), `start_sim.sh`, `docs/PLA_APRENENTATGE.md` §5.5.


## Milestone 5a — Phase 28: Single Route, Single Process (2026-12-06/07, commit `365829f`, Milestone 5a Closure)

- **Resolved issue ([`ERROR_LOG.md`](ERROR_LOG.md) §24):** `vol_sense_gps.sh` swapped `offboard_test` processes at every waypoint and spawned `aterra.py` at the end (1,036 ms setpoint gap in `b6`, limit `COM_OF_LOSS_T` = 1 s; risk of DDS vision stalls, §25/§28; minor defect of not detecting `INTERROMPUT` during HOLD, §21).
- **Code:** pure module `waypoints.py` (`parse_waypoints`, `check_waypoints`, `RouteTracker` in NED reusing `path_utils.ramp_point` / `ramp_angle` / `landing_due`; 28 tests in `test_waypoints.py`, **230 tests total**); 20 Hz `waypoint_flyer` node inside `fita5.launch.py` and `fita5_nav.launch.py` (only when `route != ''`, mutually exclusive with `follower:=true`, `start_delay` 45 s, waits for `/vigilant/estat == PREPARAT`, auto-lands); `scripts/vol_sense_gps.sh` rewritten with a single `ros2 launch` and file-only checks at 38 s. `offboard_test` and `vigilant` untouched.
- **Ground tests:** 4a (`waypoint_flyer` respects `start_delay` and rejects invalid routes), 5a–5d (launch conditions and `follower` + `route` mutual exclusion), 6a (`vol_sense_gps.sh` with PX4 `amb_gps` prints `ABORTAT` at 38 s and leaves 0 processes alive).
- **Flights:**
  - `v1` (short, 3 waypoints `2,0 2,2,90 0,0`, ulog `23_37_00.ulg`): 3/3 waypoints, auto-lands, max setpoints **101 ms**, vision CSV **109.9 ms** / ulog **110 ms**, `vigilant` 0.149 / 0.060 m, altitude 0.037 m, min clearance 3.83 m, 0 failsafes, 0 rejections → **PASS (10/10)**.
  - `v2` and `v2b` (8-waypoint route `NAV=1 RVIZ=1 SPEED=0.7`, ulogs `23_41_28` and `23_47_50`): setpoints **152** and **104 ms**, vision **112** and **116 ms**, 8/8 waypoints, auto-lands, 0 failsafes; FAIL only criterion 6 (`vigilant` xy: `0.369 / 0.124` and `0.315 / 0.116 m`) due to negative initial `dyaw` (−0.3°/−0.5°) adding onto the south leg (§26).
  - `v2c` (same route on fresh simulation, `dyaw` 0.0°, ulog `23_53_16.ulg`): 8/8 waypoints, auto-lands, max setpoints **104 ms** (was 1,036 ms), vision CSV **123.0 ms** / ulog **120 ms**, `vigilant` **0.235 / 0.083 m**, altitude **0.082 m**, min clearance **1.51 m**, 0 failsafes, 0 rejections → **PASS (10/10)**.


## Milestone 5b — Live GPS Attack, Consistency-Based Detection, and Switch to Onboard Navigation (Phases 29–31, 2026-12-07, CLOSED)

Study guide: [`MILESTONE_5B.md`](MILESTONE_5B.md). Errors and investigations: [`ERROR_LOG.md`](ERROR_LOG.md) §29–§38.

### Commits (`master` branch)
| Commit | Prompt | Summary | Tests |
|---|---|---|---|
| `da091f5` | 29 | `gps_attack_core` + `gps_attacker` (NavSat proxy: none / jamming / step / drift), `x500_lidar3d_fdir` model (navsat on `/navsat_raw`) | 230 + 29 (not tallied separately) |
| `35e48e3` | 30 (part 1) | `fdir_core` (residual, χ² NIS, 6 states, time-based R1–R3, trimmed mean §30), hot-standby gate in `ev_publisher` (`EvGate`), FDIR mode in `vigilant`, `px4_fita5b.env` | 311 |
| `a5c19fe` | 29 (part 2) | `gps_attacker` launched by `start_px4_lidar3d.sh` before PX4, `after_arm S <attack>` command, `EKF2_SENS_EN` restored on GPS return (§31), `gps_ekf2_on.py` | 323 |
| `182e4ba` | 30 (part 2) | `fdir_node` (GPS interpolated to LiDAR stamp, `BufferGps` §33, `SequenciaAillament` 43006 → ACK → +30 ms → EV gate, 10 s `ARRENCANT` §32, detrended residual + R4 §36, `persist_s` 0.25 s), `fita5.launch.py` (`ev_gate_open`, `fdir_mode`) | 354 |
| `60088c5` | 31 | `fdir_judge` + `fdir_monitor` (judge), `fita5b.launch.py`, `vol_fita5b.sh`, `ulog_fdir.py` | 367 |
| `5211006` | 31 (part 2) | altitude relative to takeoff point in `waypoint_flyer` (`consigna_z_relativa`, §37) | 380 |
| `8c60d4a` | 31 (part 3) | full executable-path `pkill` patterns in `vol_sense_gps.sh` / `vol_nav_sense_gps.sh` (§34), comments in `px4_fita5b.env` (8188) and `gps_ekf2_on.py` (0.5 s) | 380 |

### Ground Tests (Measured, UAV Disarmed)
- `gps_attacker`: `none` 29.97 Hz, `fix_type 3`, `eph 0.9`, σ N 0.018 / E 0.015 m; `jamming` 0 samples in 8 s (no `px4-param` or child processes); `step 10 0` +10.00 m, 0 interleaved samples; `drift 0.40 0` +4.00 m in 10 s (0.393 m/s) and `vel_n` +0.3995 m/s.
- Ground switchover (pre-§36 detector; PX4 clock from command 43006): `cs_ev_pos` True at **+302 / +320 / +380 ms** (jamming / step / drift), PX4−truth error 3–8 s later ≤ 0.034 m, race C1 passed in all 3 (§35).
- Ground reintegration (closure, 3 cycles): `cs_gnss_pos` True **0.51–0.52 s** after `43006 param3=1` ACK (pre-audit predicted 10 s); `xy_valid` drops after 6 s unaided and recovers.
- `EKF2_SENS_EN`: 8191 → **8188** isolated (persisted) → 8189 re-enabled → 8191 via `px4_tornar_gps.sh` (§31).

### Flights (Route E, 8 Waypoints, 0.7 m/s, Fresh Simulation & Agent per Flight, `HEADLESS=1`)
| Flight | `SOSPITA` / `ALARMA` (judge) | EV gate | `cs_ev_pos` T (ulog) | Attack → EKF2 on vision | PX4−truth max / RMS | Obstacle margin | Setpoints / QGC max | Verdict |
|---|---|---|---|---|---|---|---|---|
| `control_sa_v1` (raw residual) | **7 false** / 0 | — | — | — | 0.131 / 0.058 m | +0.80 m | 101 / 240 ms | FAIL (§36) |
| `atac_jamming` (24 s; pre-§36) | +219 / +270 ms | +38 ms | +365 ms | 640 ms | 0.184 / 0.097 m | +0.67 m | 101 / 228 ms | PASS |
| `control_sa` | 0 / 0 | — | — | — | 0.135 / 0.066 m | +1.06 m | 101 / 232 ms | PASS |
| `atac_step_v1` (`persist` 0.30) | +70 / +467 ms | +42 ms | +336 ms | 806 ms | 0.414 / 0.113 m | +0.92 m | 104 / 236 ms | FAIL (> 0.4 s) |
| `atac_step` (+10 m N, 38 s) | −29 / +307 ms | +36 ms | +312 ms | 638 ms | 0.363 / 0.143 m | +0.94 m | 148 / 240 ms | PASS |
| `atac_rana_bullida` (0.40 m/s N, 66 s) | +966 / +1,465 ms | +35 ms | +331 ms | 1,796 ms | 0.729 / 0.097 m | +1.09 m | 103 / 228 ms | PASS |
| `atac_jamming_v2` (final detector) | +206 / **+256 ms** (R1) | +38 ms | +295 ms | 565 ms | 0.227 / 0.081 m | +0.82 m | 102 / 228 ms | PASS |
| `atac_step35` (+3.5 m N, sub-EKF2 gate) | +28 / **+327 ms** (R2) | +37 ms | +344 ms | 674 ms | 0.377 / 0.111 m | +0.66 m | 148 / 220 ms | PASS |
| `control_alt` (relative altitude) | 0 / 0 | — | — | — | 0.153 / 0.073 m | +1.04 m | 103 / **4,844 ms** (§38, during Land) | PASS (2.04 m true) |
| `control_alt2` (restarted QGC) | 0 / 0 | — | — | — | 0.158 / 0.073 m | +1.13 m | 102 / 248 ms | PASS (2.00 m true) |
| `tancament5b` (5a GPS-denied, 3 wps, new `vol_sense_gps.sh`) | — | — | — | — | `vigilant` 0.170 / 0.062 m | +3.41 m | 124 / 248 ms | PASS (1.97 m true; clean shutdown 0 procs; 298 ms ground vision gap on Gazebo startup, §39) |

All valid flights: 8/8 waypoints, auto-land, `xy_valid` 100 %, 0 failsafes, 0 `offboard_lost`, max vision interval 111–124 ms after gate opening. Ulogs at `PX4-Autopilot/build/px4_sitl_default/rootfs/log/2026-12-07/` (`14_41_55` … `16_04_25`; container time = host − 1 h); logs and CSVs in `vols_fita5/`.

### Key Findings
- **3.5 m vs. 10 m step (ulog, `estimator_aid_src_gnss_pos`):** 10 m → `test_ratio` 4.86–4.89, 9/9 samples rejected by EKF2; 3.5 m → `test_ratio` 0.48–0.59, **9/9 fused** (~290 ms): estimate shifts +0.21 m and velocity is contaminated (+0.086 m/s), 0.34 m error until the 1st vision sample resets it to 0.04 m. Calculated EKF2 gate ≈ 4.5 m. Below ~4.5 m, EKF2 cannot defend itself; FDIR does.
- **Actual switchover 0.30–0.38 s** (EKF2 delayed horizon ~160 ms + 2 vision samples), not < 250 ms as drafted in the blueprint (§35).
- **Detector calibration on the real route (§36):** LiDAR's own error (up to 0.47 m on Route E) caused 7 false suspects → detrended residual `[t−6, t−1.5] s` + R4 (0.75 m for 1 s).
- **Altitude (§37):** absolute setpoint produced 1.50–2.42 m true altitude depending on simulation → relative-to-takeoff setpoint: 2.04 and 2.00 m.
- **Open items:** §38 (QGC silent 4.84 s; restart QGC before flying), §26 ±1° initial heading, §23 uXRCE client, `ev_monitor` upgrade (§22); `path_follower` still uses absolute altitude.


## Milestone 5c — Downward Rangefinder and GPS-Denied 3D Navigation (Phases 32–35, 2026-12-08/09, CLOSED)

Study guide: [`MILESTONE_5C.md`](MILESTONE_5C.md) (Parts A–D; D.14 = overnight decisions). Plan and criteria: `docs/PLA_FITA_5C.md`. Errors and investigations: [`ERROR_LOG.md`](ERROR_LOG.md) §40–§52.

### Commits (`master` branch)
| Commit | Prompt | Summary | Tests |
|---|---|---|---|
| `8d9b0d6` | 32 | `x500_lidar3d_rng` model (downward 1D laser, 50 Hz, σ 0.01 m), `sense_gps_rng` profile (realistic `EKF2_GND_EFF_DZ` 4, `EKF2_RNG_CTRL` 1), `ulog_rng.py` | — (not recorded) |
| `5d68b1d` | 33 | `VoxelMap3D` (NumPy/SciPy/OpenCV, 144×144×32 at 0.25 m, log-odds, raycasting, cylindrical inflation) + `mapper_3d` node (`raw=True` + `EventsExecutor`, §42) | 410 |
| `7058b30` | 34 | `planner_3d` (2-pass 26-neighbor Weighted A\*, 3D octile, Amanatides-Woo LOS, verified B-spline) + `planner_3d_node` | 450 (calculated: 410 + 40) |
| `033b9bf` | 35 | `path_utils_3d` + `path_follower_3d` (3D follower), `fita5c_nav3d.launch.py`, `config/fita5c.rviz`, `vol_nav3d_sense_gps.sh`, `r_z` 1.0 (§50), `ulog_rng.py` with local terrain & non-finite samples (§51); committed 2026-12-09 14:13, post-audit | **487** (measured, 0 failures) |

### Ground Tests and Flights of P32–P34 (Measured)
- **`c1` (P32, route `2,0 2,2,90 0,0`):** 10/10; max PX4 − truth altitude error **0.247 m** (without laser and with `DZ` 4: −1.65 m); laser 1,907 fusions, 0 rejections; +0.24 m initial ground bias during motor spin-up (§41, open).
- **5a (P33):** map captures all 15 obstacles; integrating 2,380 rays takes 8.4–10.5 ms; `mapper_3d` CPU **4.47 %** (1st version 13.1 %, §42); max vision interval 115.2 ms. The 3.40 m slab is not visible from the ground (§43, geometry).
- **7a (P34):** 60/60 plans, **p95 57.9 ms** (1st batch 60.3 ms, §45); `hesco_w` overflight at z 3.12–3.14 m and slab underflight at 1.91–2.13 m; CPU 3.48 %; max vision 118 ms; paths pass within 0.29 m of unseen faces (§45 → follower must not enter unknown space).

### P35 — 3D Follower and Flights (Autonomous Overnight Run 2026-12-08→09, Without `git commit`)
- **Step 9 (ground tests 9a–9c):** airborne replanning (§46); stationary follower CPU 13.36 % (§47, accepted).
- **4 autonomous overnight decisions without user** (all in commit `033b9bf`): (1) `turn_yaw_step` (§48, 5 tests, flight-validated on 162–180° turns); (2) `r_z` 0.70 → **1.0 m** (§50; worst-case margin 0.525 → 0.775 m, calculated); (3) `clear_column_below` (§50; **3 tests, 0 in-flight activations** in `c2` attempt 3 and `c3` attempt 1; limits: 1D ray vs. 0.386 m prop radius, EKF2-filtered `dist_bottom`); (4) `c2` goal → `(-9.125, -2.75, 2.0)` + `ulog_rng.py` height above local terrain (§50–§51).

| Flight | Outcome | Cause / Key Figures |
|---|---|---|
| `c2` attempt 1 (`22_39_26.ulg`) | FAIL (failsafe Land 1.5 s after arming, no takeoff) | host monitor turned off → QGC at 1 Hz, 2,968 ms silence (§49) |
| `c2` attempt 2 (`22_46_23.ulg`) | FAIL (criteria 1 and 9) | stalled 25 s above goal (voxels below never seen), LAND on rubble; 0.65 m over `hesco_w` with `r_z` 0.70 (§50) |
| `c2` attempt 3 (`23_01_11.ulg`) | **10/10** | see table |
| `c3` attempt 1 (`23_08_55.ulg`) | **10/10** | see table |

| # | Criterion | `c2` (attempt 3) | `c3` (attempt 1) |
|---|---|---|---|
| 1 | `ATERRAT` ≤ 0.30 m from **effective** goal (last `/plan`) | **0.19 m** from `(-9.12, -3.62, 2.12)`; 0.92 m xy from requested | **0.20 m** from `(8.88, -1.38, 2.12)`; 1.33 m 3D from requested |
| 2 | failsafes | 0 | 0 |
| 3 | max setpoints | 148 ms | 148 ms |
| 4 | max vision arrival | 114.0 ms CSV / 112 ms ulog | 112.6 ms CSV / 112 ms ulog |
| 5 | rejected vision | 0 (523/523) | 0 (389/389) |
| 6 | `vigilant` xy max / RMS | 0.100 / 0.056 m | 0.208 / 0.098 m (heading −0.5°, §26/§52) |
| 7 | `vigilant` z max | 0.251 m | 0.255 m |
| 8 | `DZ` 4, `rng_terrain`, local `gnd_effect`, jumps | 100 %, 0/43, 0 (max 0.006) | 100 %, 0/30, 0 (max 0.006) |
| 9 | true minimum clearance | 0.79 m (`hesco_w`) | 1.21 m (`containers_e`); `building_frame_e` 1.26 m (calculated) |
| 10 | new processes in flight | 0 | 0 |

- **Altitudes (measured):** `c2` flies over the central section of `hesco_w` (31 samples of `vig_c2.csv` within `x -7.94..-6.87`, `y -1.93..-1.81`) at **3.17–3.19 m**, +0.97 m above the 2.20 m top. Max **absolute ENU** (`ulog_seg.py`/`nav_monitor`): 3.19 m `c2`, 1.77 m `c3`; **relative to arming** (`ulog_rng.py`): 3.29 m and 1.87 m (0.10 m difference = $-z_0$, Gazebo places UAV at `z -0.10`). `c3` never rises above the slab (3.40 m).
- Max QGC 276 ms (`c2`) and 240 ms (`c3`), `manual_lost` 0. Control → `ATERRAT`: 53.6 s and 40.2 s. Logs: `vols_fita5/*_c2.*`, `*_c3.*`; copies and ulogs in `.nit_p35/`.

### Key Findings
- **A downward 1D laser** restores realistic ground-effect handling (`DZ` 4) with altitude error ≤ 0.25 m (§41: +0.16..+0.26 m initial bias open, covered by `r_z` 1.0).
- **Inflation must cover estimator error**, not just UAV dimensions (§50).
- **Every sensor has a blind cone:** beneath the UAV the LiDAR is blind; the 1D laser sees a single ray (§50).
- **Effective vs. requested goal** and **altitude reference frame** (§51, §52): always report both numbers.
- **The ground station is part of the system** (§49: display off = forced landing).
- **Open items:** §47 (sky ±inf, follower CPU), §41 (altitude bias), §26 (heading: 0.08 m over 9 m in `c3`), §38/§49 (QGC/display), §23 (uXRCE client); `clear_column_below` pending a live-flight trigger.

## Milestone 5d — Volumetric Smoke + 77 GHz mmWave Radar + Doppler + 2-Layer Fusion (Phases 36–39, 2026-12-09/10, Autonomous Execution; 2026-12-11 Audit; commit `6b80377`)

Study guide: [`MILESTONE_5D.md`](MILESTONE_5D.md). Errors and investigations: [`ERROR_LOG.md`](ERROR_LOG.md) §54–§60 (Phases 36, 37, 38a, 38b, 39, 40, and 41). Ruled out: FAST-LIO2/Point-LIO and thermal camera.

### Code (commit `6b80377`; base `033b9bf`)
| Prompt (phase) | Files | Fixes | Tests (total) |
|---|---|---|---|
| 36 (smoke) | `config/smoke_zones.yaml`, `smoke_core.py`, `smoke_sim_node.py`, `test/test_smoke_core.py` (28) | D1, D5, D8 (+ D2 offline) | 515 |
| 37 (radar + Doppler) | `mmwave_core.py`, `mmwave_radar_node.py`, `doppler_ego.py`, `doppler_ego_node.py`, `test/test_mmwave_core.py` (34), `test/test_doppler_ego.py` (20) | D3, D4, D6 | 569 |
| 38a (fusion + A/B) | `sensor_fusion_3d.py` (+ `test/test_sensor_fusion_3d.py`, 26), `mapper_3d.py` (`use_radar`, `smoke_filter`, `cloud_topic`, `/map3d/radar_occupied`), `voxel_map_3d.py` (weighted `update_rays`), `ground_filter_node.py` (`input`, D2), `fita5d_smoke.launch.py`, `config/fita5d.rviz`, `fita5.launch.py`/`fita5c_nav3d.launch.py` (arg forwarding) | D2, D7, D8 | 595 |
| 38b (160 s on ground) | `spin_util.py` used by all 5 `EventsExecutor` nodes (`mapper_3d`, `planner_3d_node`, `smoke_sim_node`, `mmwave_radar_node`, `doppler_ego_node`) (+ `test/test_spin_util.py`, 6, §57); `plan_budget_ms` launch arg → planner `time_budget_ms` (+ `test/test_launch_plan_budget.py`, 3, §58) | — | 604 |
| 39 (flights) | `scripts/vol_fita5d_smoke.sh`, `planner_3d.horizontal_mask_3d` used by `path_yaws_3d` and `path_follower_3d` (+ 3 tests, §59) | — | **607** (0 failures) |
| 2026-12-11 audit (pre-commit) | `test/test_doppler_ego.py` (Doppler rejection at true σ 0.05 with stated rate + end-to-end test with `simulate_radar`; previously lowered σ to 0.03), `smoke_core.py` (alignment check only on x, y, z, intensity) | — | **610** (0 failures), §61 |

### Tests (Measured)
- **P36 offline (synthetic 16 × 360 scans of `obstacles.yaml`, real chain smoke → `ground_filter` → KISS-ICP):** KISS-ICP with sector smoke **0.027 m RMS** (no smoke 0.033; criterion < 0.15); 360° smoke **4.885 m RMS**, heading 179.9°. Smoke p50 1.46–1.96 ms/cloud sector (max 2.56), 2.70 ms in 360° (§54). Timestamps intact 406/406.
- **P37 offline:** Doppler `v_xy` RMS **0.031 m/s** (`hesco`) and **0.028 m/s** (square with turns) (criterion ≤ 0.08); moving-target rejection at σ 0.05 (Monte Carlo, 2026-12-11 audit): 96.4 % of echoes at 0.26 m/s, 99.5 % at 0.30, **100 % at ≥ 0.40 m/s** (test); raw pose derivative 0.59 m/s RMS vs. filter 0.041 (D6). Radar CPU 1.85–2.01 % (at limit; empty node 1.05 %), `doppler_ego` 1.26–1.52 % (§55).
- **P38a offline A/B (`hesco`, UAV at 2 m facing curtain):** A LiDAR only **509 phantoms**, path **0.55 m** from `hesco_w`; C detector alone loses the wall (131 → 31); **B LiDAR + radar** 32 phantoms in curtain, path **0.93 m**, A\* 31–49 ms. `building_frame_e`: both A and B find no path (radar seals the passage) → `d1` placed in front of `hesco_w` (§56).
- **38b (160 s on ground, full stack + RViz2, fresh sim):** max vision **113.4 ms**, 0 > 150; CPU **372.7 %** of 1,600; 0 "no path" with `plan_budget_ms` 100 (at 60: 19 timeouts and 7 s streaks, §58); orphan radar running 1 h 48 min before test → `spin_util` (17/17 processes exit cleanly, §57); 294 ms vision gap from running `ros2` CLI commands while stack was live.

### Flights (Phase 39, 2026-12-10, Fresh Simulation & Agent per Attempt, `sense_gps_rng` + `x500_lidar3d_rng`)
| Flight | Outcome | Cause / Key Figures |
|---|---|---|
| `d1` attempt 1 (`2026-12-10/00_34_06.ulg`) | 9/10 (criterion 6: xy RMS 0.143 m) | 4 stationary ~180° spins over goal: 9 mm B-spline segments with −90° heading (bug, fixed with `horizontal_mask_3d`); RMS driven by −0.75° initial heading (§26), residual 0.094 m (§59) |
| `d1` attempt 2 (`2026-12-10/00_42_03.ulg`) | **10/10** | see table; logs `vols_fita5/*_d1.*` + `vol_d1.txt` (attempt 1 in `vols_fita5/d1_intent1/`) |

| # | Criterion (`PLA_FITA_5C.md` §4) | `d1` attempt 2 |
|---|---|---|
| 1 | `ATERRAT` ≤ 0.30 m from effective goal | **0.19 m** from `(-9.12, -3.62, 2.12)`; 0.71 m xy from requested (follower), 1.06 m (final Gazebo) |
| 2 | failsafes | 0 |
| 3 | max setpoints | 148 ms |
| 4 | max vision arrival | 111.4 ms (716 samples) / 112 ms ulog |
| 5 | rejected vision | 0 (654/654, max ratio 0.056) |
| 6 | `vigilant` xy max / RMS | 0.270 / 0.085 m (heading −0.36°, calculated residual 0.070) |
| 7 | `vigilant` z max | 0.254 m |
| 8 | `DZ` 4, `rng_terrain`, local `gnd_effect`, jumps | 100 %, 0/57, 0 (max 0.006), laser 2,889/2,889 |
| 9 | true minimum clearance | 0.86 m (`hesco_w`) |
| 10 | new processes in flight | 0 |

- **Smoke and radar in flight (measured):** KISS-ICP WITH smoke 0.073 m RMS over 22.1 m; backscatter up to 6.9 % (attenuated up to 12.3 %), dropped up to 17.3 %; smoke p50 1.85–2.23 ms (max 4.14), full callback p50 2.65–3.11 ms (max 5.33); 33 samples with UAV inside the curtain (south edge); `mapper_3d` ≤ 11 % smoke points, **9,928 D7 clearings**, 1,619 radar voxels; radar 43–59 det/scan (43.1–58.7); `doppler_ego` 100 % reliable, `σ_xy` 0.013–0.018 m/s; 14 plans (A\* 2.8–46.2 ms, 0 no-path).
- **Route:** from airborne, routed **SOUTH** of `hesco_w` (`y -5.57..-4.90`, `z 1.77–2.13 m`) with a final climb to 3.12 m; NOT over the top like `c2` (in 38b, 20/22 plans went over the top).
- **Experiment `d2` (offline, real nodes, 14.9 m route, true heading for integration; §60):** no smoke KISS 0.023 / Doppler 0.109 m RMS; `sector_hesco` 0.024 / 0.135; **`immersio_360` KISS 7.142 m vs. Doppler 0.106–0.120 m** (0.78–0.93 % of distance). First control measurement was invalid due to a runner bug (5.69 m), corrected. `EvCtrl::VEL` (Doppler into EKF2) **not implemented**.

### Key Findings
- **Radar complements, does not replace:** sees through smoke but at 5° × 10°; in clear air KISS-ICP is 5× more accurate than integrated Doppler.
- **Fusing unequal sensors:** precise-sensor veto where it sees cleanly, coarse sensor takes over where the precise sensor is blind, hysteresis (§56).
- **Benchmark at real cadence with the full stack** (cold CPU ×2, §54/§55; radar 2.0 → 3.6 % under full stack, §58).
- **Process shutdown:** always verify with `ps`; kernel alarm as a safety net (§57).
- **Open items:** `EvCtrl::VEL` not wired; `mapper_3d` does not use Doppler (clutter filtered by log-odds persistence); radar ground filter uses fixed `ground_z = 0.0` (slope in `d1` `z ≈ +0.31 m`); radar cannot separate ground from low obstacles at > ~8 m; `building_frame_e` sealed by radar; initial heading (§26) shifts RMS flight-to-flight; 1 good flight only (demonstration, not statistics).
