> **Language:** **English** | [Català](ca/COM_ENGEGAR.md)

# Getting Started (Reference Sheet)

## 1. Launch Sequence (in This Exact Order)

On the host, in a regular terminal (`jofrelazaro@...$` prompt):
```
~/drone_sim_ws/start_sim.sh
```
This starts the container and prints the commands for each block. Open a new terminal for each block:

| Block | Terminal | Command | Wait until… |
|---|---|---|---|
| 1 | **DDS Agent** | `docker exec -it px4_ros2_sim MicroXRCEAgent udp4 -p 8888` | `running...` appears |
| 2 | **PX4 + Gazebo** | one of the commands from the table below, depending on the milestone | the Gazebo window opens and `Ready for takeoff` appears (**without GPS this never appears**: it is enough that Gazebo shows the UAV and QGC connects) |
| 3 | **ROS 2** | `docker exec -it px4_ros2_sim bash -c 'source /opt/ros/jazzy/setup.bash && source /workspace/ros2_ws/install/setup.bash && exec bash'` | the `root@...#` prompt appears |
| 4 | **QGroundControl** (on host) | `~/apps/QGroundControl.AppImage` | it connects to the UAV. **Without QGC, PX4 will not arm** |

**Block 2: choose the UAV model according to the milestone** (you cannot run both at once):

| | Milestones 1–4 | Milestone 5 with GPS (spectator mode) | **Milestone 5a GPS-DENIED** | **Milestone 5b GPS UNDER ATTACK** |
|---|---|---|---|---|
| Block 2 command | `docker exec -it px4_ros2_sim bash -c 'cd /workspace/PX4-Autopilot && PX4_GZ_WORLD=baylands make px4_sitl gz_x500_depth'` | `docker exec -it -e PX4_PARAMS=amb_gps px4_ros2_sim /workspace/ros2_ws/src/drone_slam_nav/scripts/start_px4_lidar3d.sh` | `docker exec -it -e PX4_PARAMS=sense_gps px4_ros2_sim /workspace/ros2_ws/src/drone_slam_nav/scripts/start_px4_lidar3d.sh` | `docker exec -it -e PX4_PARAMS=fita5b -e PX4_GZ_MODEL_SDF=x500_lidar3d_fdir px4_ros2_sim /workspace/ros2_ws/src/drone_slam_nav/scripts/start_px4_lidar3d.sh` |
| UAV in Gazebo | `x500_depth_0` (depth camera) | `x500_lidar3d_0` (camera + 16-layer 3D LiDAR) | same `x500_lidar3d_0` | same name, `x500_lidar3d_fdir` model (GPS passes through `gps_attacker`, started automatically by the script) |
| Obstacles | 4 colored columns (beacons) | combat zone (walls, containers, ruins, vehicles) | combat zone | combat zone |
| PX4 position source | Simulated GPS | Simulated GPS | **LiDAR (KISS-ICP) + IMU + barometer**; GPS receiver has no fix | **GPS** until attacked; then FDIR isolates it and switches to **LiDAR** alone |

`PX4_PARAMS` **persists** in PX4 (`parameters.bson`): if you launched `sense_gps` last time, the next launch will still be GPS-denied even if you omit it. Always set it explicitly. To inspect the active state: `docker exec px4_ros2_sim /workspace/ros2_ws/src/drone_slam_nav/scripts/px4_params_estat.sh` (**only while the ROS 2 stack is stopped**).

**A 2nd ROS 2 terminal** (for example, to move the UAV with `offboard_test` while a launch runs in the 1st): open a new terminal on the host and run the same Block 3 command.

## 2. Launching Each Milestone (in Block 3 ROS 2 Terminal, with QGC Already Connected)

**Milestone 4** (plan and fly):
```
ros2 launch drone_slam_nav fita4.launch.py follower:=true spawn_beacons:=true
```
- `spawn_beacons:=true` spawns the 4 columns in Gazebo. **Only the 1st time** after opening Gazebo; if you relaunch without closing Gazebo, omit it.
- `follower:=true` makes the UAV fly. Without it, the stack only computes and displays the path in RViz2.
- RViz2 opens automatically.

Other milestones (same terminal): `fita3.launch.py` (mapping), `fita2.launch.py` (EKF). For Milestone 3, move the UAV with `ros2 run drone_slam_nav offboard_test --ros-args -p target_x:=2.0 -p target_y:=2.0 -p yaw_deg:=45.0` in another ROS 2 terminal.

**Milestone 5 with GPS, spectator mode** (Block 2 with `PX4_PARAMS=amb_gps`):
```
ros2 launch drone_slam_nav fita5.launch.py spawn_obstacles:=true
```
- `spawn_obstacles:=true` spawns the combat zone in Gazebo (`config/obstacles.yaml`). **Only the 1st time** after opening Gazebo; if you relaunch without closing Gazebo, omit it.
- Right now this runs in **spectator mode**: it computes LiDAR odometry (KISS-ICP) and the judge measures its error, but it **does not fly the UAV**. To move it, run in a 2nd ROS 2 terminal: `ros2 run drone_slam_nav offboard_test --ros-args -p target_x:=4.0 -p target_y:=0.0 -p speed:=1.0` (or fly with QGC).
- Milestone 5 has no beacon columns: do not use `spawn_beacons`.

**Milestone 5a GPS-DENIED** (Block 2 with `PX4_PARAMS=sense_gps`; QGC connected; **close Brave**; UAV disarmed on the ground). In the ROS 2 terminal:

| Goal | Command | What it does |
|---|---|---|
| Waypoint flight (demo route) | `SPAWN=1 RVIZ=1 SPEED=0.7 /workspace/ros2_ws/src/drone_slam_nav/scripts/vol_sense_gps.sh demo 2,4.5 -4,4.5 -4.8,-4.5 2.5,-5.5 5.5,-1.5 8.2,-1.5 5.5,-1.5 0,0` | Starts the stack with `waypoint_flyer` in a single process (add `NAV=1` to also display the map), waits 45 s, checks `vigilant` and EKF2, flies all waypoints, and **lands automatically** |
| **Autonomous navigation** (map + A\* + follower, like Milestone 4 but GPS-denied) | `/workspace/ros2_ws/src/drone_slam_nav/scripts/vol_nav_sense_gps.sh prova 5.0 8.3 spawn_obstacles:=true` | Launches `fita5_nav.launch.py`, waits 45 s, checks `vigilant` + plan + EKF2, `path_follower` flies there autonomously, holds 8 s, and **lands automatically** |
| Observe only (no flight) | `ros2 launch drone_slam_nav fita5_nav.launch.py goal_x:=5 goal_y:=8.3` | Computes odometry, map, and plan; the UAV does not move |

- `SPAWN=1` / `spawn_obstacles:=true`: **only the 1st time** after opening Gazebo.
- The UAV **lands at the goal**. To return: `vol_nav_sense_gps.sh tornada 0 0` (without `spawn_obstacles`).
- Before takeoff, the script must print `vigilant: PREPARAT`, `cs_ev_pos: True`, `cs_gnss_pos: False`. Otherwise it aborts without taking off.
- **While the UAV is airborne, do not run any `ros2 ...` or `px4-...` command in another terminal:** a new process can stall vision for 0.3–0.4 s ([`ERROR_LOG.md`](ERROR_LOG.md) §25) and crash the PX4 bridge (§23). For emergency landing: click **Land** in QGC.
- Logs and CSVs for each flight: `/workspace/vols_fita5/` (= `~/drone_sim_ws/vols_fita5/`). The final line `Vigilant: estat final ...` and the `RESUM` lines are the judges' verdict.
- At the end of a GPS-denied session: `docker exec px4_ros2_sim /workspace/ros2_ws/src/drone_slam_nav/scripts/px4_tornar_gps.sh` (UAV disarmed), or start next time with `PX4_PARAMS=amb_gps`.

**Milestone 5b — Live GPS Attack in Flight** (Block 2 with `PX4_PARAMS=fita5b` and `PX4_GZ_MODEL_SDF=x500_lidar3d_fdir`; wait for `Ready for takeoff`; **freshly restarted QGC** connected; **close Brave**; UAV disarmed on the ground). **Use a fresh simulation for every attack flight** (after an attack, GPS remains disabled in EKF2). In the ROS 2 terminal:

| Attack | Command (demo route) | Expected outcome |
|---|---|---|
| None (control flight) | `SPAWN=1 SPEED=0.7 /workspace/ros2_ws/src/drone_slam_nav/scripts/vol_fita5b.sh control 2,4.5 -4,4.5 -4.8,-4.5 2.5,-5.5 5.5,-1.5 8.2,-1.5 5.5,-1.5 0,0` | FDIR stays `NOMINAL`, 0 alarms |
| Jamming (GPS drops out) | `SPAWN=1 SPEED=0.7 ATTACK="jamming" AFTER=24 .../vol_fita5b.sh jam <same route>` | `ALARMA_GPS` via `R1_GAP` ~0.26 s later |
| Step spoofing (+10 m north) | `SPAWN=1 SPEED=0.7 ATTACK="step 10 0" AFTER=38 .../vol_fita5b.sh salt <same route>` | `ALARMA_GPS` via `R2_SALT` ~0.3 s later |
| Slow spoofing ("boiling frog", 0.40 m/s) | `SPAWN=1 SPEED=0.7 ATTACK="drift 0.40 0" AFTER=66 .../vol_fita5b.sh rana <same route>` | `ALARMA_GPS` ~1.5 s later |

- `AFTER` = seconds the UAV has been **armed** before the attack starts. The attack is scheduled on the ground and triggered automatically by `gps_attacker`: no new commands are executed in flight.
- At 38 s the script verifies (reading files only) that EKF2 is using GPS, that FDIR is `NOMINAL` with the gate closed, and that the scheduled attack matches the request. Otherwise it prints `ABORTAT` and does not take off.
- Verdict: the `VEREDICTE FDIR` lines at the end. Detailed PX4-clock analysis: `PYTHONPATH=/workspace/ros2_ws/src/drone_slam_nav/scripts/pylib python3 /workspace/ros2_ws/src/drone_slam_nav/scripts/ulog_fdir.py <ulog>`.
- **At the end of a 5b session** (UAV disarmed): `python3 /workspace/ros2_ws/src/drone_slam_nav/scripts/gps_ekf2_on.py` (restores GPS in EKF2 in ~0.5 s) and `docker exec px4_ros2_sim /workspace/ros2_ws/src/drone_slam_nav/scripts/px4_tornar_gps.sh`.

**Milestone 5c — GPS-Denied with Downward Rangefinder** (Phase 32). Block 2:
`docker exec -it -e PX4_PARAMS=sense_gps_rng -e PX4_GZ_MODEL_SDF=x500_lidar3d_rng px4_ros2_sim /workspace/ros2_ws/src/drone_slam_nav/scripts/start_px4_lidar3d.sh`
(the same `x500_lidar3d_0` + a downward 1-ray laser; realistic `EKF2_GND_EFF_DZ=4`, `EKF2_RNG_CTRL=1`). QGC connected, **Brave closed**, UAV disarmed. In the ROS 2 terminal:

| Goal | Command | Expected outcome |
|---|---|---|
| Short flight `c1` (hover + 2 legs) | `SPAWN=1 SPEED=0.7 /workspace/ros2_ws/src/drone_slam_nav/scripts/vol_sense_gps.sh c1 2,0 2,2,90 0,0` | 3/3 waypoints and auto-lands; `vigilant` max altitude error ≤ 0.25 m |
| Laser & altitude verdict (stack stopped) | `PYTHONPATH=/workspace/ros2_ws/src/drone_slam_nav/scripts/pylib python3 /workspace/ros2_ws/src/drone_slam_nav/scripts/ulog_rng.py <ulog> [seconds]` | orientation 25, `rng_terrain` 100 %, `gnd_effect` 0 above 0.6 m, 0 z-jumps > 0.3 m |

- Ground check: `px4_params_estat.sh` now also prints `EKF2_RNG_*`, `SIM_GZ_EN_LIDAR`, and flags `cs_rng_hgt`, `cs_rng_terrain`, `cs_gnd_effect`.
- When done: `px4_tornar_gps.sh` (also restores `EKF2_RNG_*` to defaults).

**3D Occupancy Map on the Ground (Phase 33, `mapper_3d`)**: ONLY with the UAV disarmed on the ground. Not yet inside a launch file during Phase 33 (added in `fita5c_nav3d.launch.py` in P35), and no new process may be started while airborne (§24). With the 5c simulation above running:

| ROS 2 Terminal | Command | Expected outcome |
|---|---|---|
| 1 | `ros2 launch drone_slam_nav fita5.launch.py ev:=true` (add `spawn_obstacles:=true` the 1st time after opening Gazebo) | KISS-ICP + vision to PX4 + judges; RViz2 opens with obstacles |
| 2 | `ros2 run drone_slam_nav px4_pose` | `/px4/pose` at 20 Hz (EKF2 pose) |
| 3 | `ros2 run drone_slam_nav mapper_3d` | every 10 s: `rajos/escombrada≈2380`, `integrar ms` ≈ 8–11, `vòxels ocupats` ≈ 2,600–3,000 |

- **View the map in RViz2:** *Add* → *By topic* → `/map3d/occupied` (*PointCloud2*). In the display: *Topic* → *Durability Policy* `Transient Local` and *Reliability* `Reliable`, *Style* `Boxes`, *Size* `0.25`, *Color Transformer* `AxisColor` (Z axis). Voxels must align with real obstacles; the central rings are the ground.
- **What is visible from the ground (measured 2026-12-08):** all 15 obstacles (`hesco_w` up to 2.38 m, `sandbags_s` up to 1.38 m). The **slab of `building_frame_e` (3.4 m) is NOT visible**: the LiDAR, at 0.55 m above ground with a +15° max elevation, cannot reach it ([`ERROR_LOG.md`](ERROR_LOG.md) §43); in flight it is visible.
- **CPU:** `mapper_3d` uses ~4.5 % of one core ([`ERROR_LOG.md`](ERROR_LOG.md) §42). Stop it with Ctrl+C in its terminal (UAV on the ground).

**3D Planner on the Ground (Phase 34, `planner_3d_node`)**: also ONLY with the UAV disarmed on the ground (in P35 it moves into `fita5c_nav3d.launch.py`, with `nice -n 5`). Does NOT move the UAV: it only computes and publishes the path. With terminals 1–3 above running:

| ROS 2 Terminal | Command | Expected outcome |
|---|---|---|
| 4 | `ros2 run drone_slam_nav planner_3d_node` | `Inflat R_xy 0.9 m / R_z 1.0 m, z ∈ [1.0, 5.5] m, A* w 1.3 w_z 1.4 K_unk 3.0 … esperant /goal_pose`; every 10 s a line `Plans: p50 … / p95 … ms` |
| 5 | `ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped '{header: {frame_id: map}, pose: {position: {x: -10.0, y: -1.5, z: 2.0}}}'` | in terminal 4: `Pla #1 (objectiu nou): passada 2 (cost de desconegut), exp 2500+~650 …, z 0.20..3.14 m` (flies over `hesco_w`) |

- **Goal from RViz2:** the "2D Goal Pose" button carries no altitude (z = 0): the node uses `goal_z` (default 2.0 m).
- **View the path in RViz2:** *Add* → *By topic* → `/plan_markers` (*Marker*), with *Durability Policy* `Transient Local`. **Green** = found on pass 1 (prefers known space); **orange** = pass 2 (more direct through unknown space, [`ERROR_LOG.md`](ERROR_LOG.md) §44). `/plan` (*Path*) carries the same points.
- **Expected behavior from the ground (test 7a, measured 2026-12-08):** toward `(-10, -1.5, 2.0)` climbs to **z 3.12–3.14 m** over `hesco_w` (pass 2, ~51 ms); toward `(10, -1.5, 2.0)` the goal shifts to `(9.125, -1.375, 2.125)` (too close to `containers_e`) and the path goes straight at **z 1.9–2.1 m** under the slab (pass 1, ~6 ms). p95 57.9 ms.
- **Caution ([`ERROR_LOG.md`](ERROR_LOG.md) §45):** from the ground, the map is ~95 % unknown between 1 and 5.5 m. The path toward `(-10, -1.5)` ends 0.30 m from the real wall of `ruin_w`, which has not been seen yet. The planner only avoids what the map knows: the P35 follower must stop in front of unknown space.
- *Note:* test 7a figures used `R_z` 0.70 m; since P35 it is **1.0 m** ([`ERROR_LOG.md`](ERROR_LOG.md) §50) and the `hesco_w` overflight climbs to ~3.37 m (calculated).

**Milestone 5c — GPS-Denied 3D Navigation Flight (Phase 35, `fita5c_nav3d.launch.py` + `path_follower_3d`)**. A single script runs everything (stack, follower, judges, and summaries); **0 new processes** while airborne.

1. **Before anything else (host):** Brave closed; QGC **restarted** and connected; **display powered on with screensaver disabled** if unattended ([`ERROR_LOG.md`](ERROR_LOG.md) §49: when the monitor turns off, QGC drops to 1 Hz and PX4 lands). Verify `xset q | grep Monitor` → `Monitor is On`; for long sessions, `gnome-session-inhibit --inhibit idle sleep 21600 &` (6 h, expires automatically).
2. **Fresh DDS Agent** (Block 1) and **fresh 5c simulation** (Block 2): `docker exec -it -e PX4_PARAMS=sense_gps_rng -e PX4_GZ_MODEL_SDF=x500_lidar3d_rng px4_ros2_sim /workspace/ros2_ws/src/drone_slam_nav/scripts/start_px4_lidar3d.sh` (do not wait for `Ready for takeoff`).
3. **Ground check** (UAV disarmed, stack stopped): `px4_params_estat.sh` → `SIM_GPS_USED 3`, `EKF2_EV_CTRL 9`, `EKF2_HGT_REF 0`, `EKF2_GND_EFF_DZ 4`, `EKF2_RNG_CTRL 1`, `cs_gnss_pos False`, `cs_rng_terrain True`; and UAV at origin via `gz model -m x500_lidar3d_0 -p` (z ≈ −0.10).
4. **Fly** (container ROS 2 terminal; `SPAWN=1` only on a fresh Gazebo; `RVIZ=1` opens `config/fita5c.rviz`):

| Flight | Command | Expected outcome (measured 2026-12-09) |
|---|---|---|
| `c2` — `hesco_w` overflight | `SPAWN=1 RVIZ=1 /workspace/ros2_ws/src/drone_slam_nav/scripts/vol_nav3d_sense_gps.sh c2 -9.125 -2.75 2.0` | climbs to ~3.2 m, clears the barrier, descends, and lands; `Objectiu assolit ... a 0.19 m` → `ATERRAT` (~54 s from control handoff) |
| `c3` — under the slab | `SPAWN=1 RVIZ=1 /workspace/ros2_ws/src/drone_slam_nav/scripts/vol_nav3d_sense_gps.sh c3 10.0 -1.5 2.0` | flies straight at ~2.1 m between pillars without climbing; `a 0.20 m` → `ATERRAT` (~40 s) |

   - Options: `HOLD=s` (seconds hovering at the goal before landing, default 8), `OUT=folder` (default `/workspace/vols_fita5`). The follower waits 45 s and for `vigilant` `PREPARAT`; at 38 s the script checks via files that EKF2 is fusing vision without GPS, otherwise `ABORTAT` without taking off.
   - The requested goal is not always the landing spot: if it falls inside an obstacle's inflation zone, the planner shifts it to the nearest free voxel. Check the last `Pla #N` in the log (`/workspace/vols_fita5/launch_<name>.log`) for the **effective goal**.
   - **Emergency:** click **Land** in QGC. Do not press Ctrl+C on the script (the stack runs with `setsid`).
5. **Analyze** (stack stopped; ulog at `PX4-Autopilot/build/px4_sitl_default/rootfs/log/<date>/`):
   - `PYTHONPATH=/workspace/ros2_ws/src/drone_slam_nav/scripts/pylib python3 /workspace/ros2_ws/src/drone_slam_nav/scripts/ulog_seg.py <ulog>` → failsafes, setpoints, vision, QGC (criteria 2–5, 7). Max altitude is **absolute ENU**.
   - `... scripts/ulog_rng.py <ulog>` → laser and ground effect (criterion 8; `gnd_effect` above **local** terrain and above takeoff elevation). Max altitude is **relative to arming** (0.10 m higher than `ulog_seg.py`).
   - Obstacle clearance: `RESUM` line from `nav_monitor` at the end of the script (criterion 9); `vigilant` xy and z (criteria 6–7).
   - If the UAV landed by itself: inspect the QGC tlog (`/tmp/FlightData*.mavlink`; joystick = msgid 69, gaps < 150 ms). One-off overnight script: `.nit_p35/tlog.py` (outside repo).
6. **Shut down:** while PX4 is still alive, run `docker exec px4_ros2_sim /workspace/ros2_ws/src/drone_slam_nav/scripts/px4_tornar_gps.sh` (restores `parameters.bson` WITH GPS); then stop simulation and agent and verify 0 leftover processes.

**Milestone 5d — Smoke + 77 GHz mmWave Radar, GPS-Denied (Phases 36–39, `fita5d_smoke.launch.py`)**. Uses the **exact same simulation as 5c** (`PX4_PARAMS=sense_gps_rng`, `PX4_GZ_MODEL_SDF=x500_lidar3d_rng`) and the same steps 1–3 above (Brave closed, QGC restarted, `Monitor is On`, FRESH agent and simulation, `px4_params_estat.sh`). Guide: [`MILESTONE_5D.md`](MILESTONE_5D.md).

- **Ground test (UAV disarmed, does NOT fly; `follower:=false` by default):**
  `ros2 launch drone_slam_nav fita5d_smoke.launch.py spawn_obstacles:=true smoke_scenario:=sector_hesco use_radar:=true goal_x:=-9.125 goal_y:=-2.75`
  In RViz2 (`config/fita5d.rviz`, opens automatically): gray smoke (`/smoke/markers`), radar (cyan frustum and `/radar/points`), radar-confirmed voxels in **cyan** (`/map3d/radar_occupied`), and the planned path. Arguments: `use_radar:=false` (LiDAR only, A/B comparison), `smoke_scenario:=cap|sector_hesco|sector_building` (`immersio_360` offline ONLY), `smoke_odom:=false` (KISS-ICP fed clean cloud, for comparison only), `plan_budget_ms` (default 100; 5c was 60).
  **Never** toggle smoke or radar while the stack is running (neither `ros2 param set` nor `ros2 topic pub`): stop and relaunch (D8). Run zero `ros2` CLI commands while the stack is running if measuring vision latency (294 ms gap, [`ERROR_LOG.md`](ERROR_LOG.md) §58).
- **Flagship flight `d1`** (container ROS 2 terminal; `SPAWN=1` only on a fresh Gazebo):

| Flight | Command | Expected outcome (measured 2026-12-10, attempt 2) |
|---|---|---|
| `d1` — smoke curtain in front of `hesco_w`, radar on | `SPAWN=1 RVIZ=1 /workspace/ros2_ws/src/drone_slam_nav/scripts/vol_fita5d_smoke.sh d1 -9.125 -2.75 2.0` | ~14 in-flight plans; routes **south** of `hesco_w` at ~2 m, climbs to ~3.1 m at the end; `Objectiu assolit ... a 0.19 m de (-9.12, -3.62, 2.12)` → `ATERRAT`. 10/10 criteria |

   - Variables: `SMOKE=` (scenario, default `sector_hesco`), `RADAR=true|false`, `HOLD`, `OUT`, same as 5c. The script sends SIGINT ONLY to `ros2 launch` on exit ([`ERROR_LOG.md`](ERROR_LOG.md) §57) and writes `launch_d1.log`, `vig_d1.csv`, `ev_d1.csv`, `odom_d1.csv`.
   - **Analyze:** same as 5c (`ulog_seg.py`, `ulog_rng.py`, `nav_monitor` `RESUM`, `vigilant`). For smoke, radar, and Doppler: inspect `launch_d1.log` for `smoke_sim_node` lines (attenuated rays / backscatter / dropped), `mapper_3d` (smoke points, D7 clearings, radar voxels), and `doppler_ego` (reliable %, sigma xy).
   - **Shut down:** same as 5c: `px4_tornar_gps.sh` while PX4 is alive, stop simulation and agent, `ros2 daemon stop`, and verify 0 leftover processes (`ps` on both host and container).
- **Experiment `d2` (360° smoke):** offline ONLY, without simulation or PX4 (DDS domain 77). One-off tool outside repo: `vols_fita5/d2/run39.sh` + `runner39.py` (outputs `res_d2_*.csv`).

## 3. Sending Goals (Milestone 4)

In RViz2: click the **"2D Goal Pose"** button (top toolbar) and click your destination. Arrow orientation does not matter. Grid spacing is 1 m, and `(0, 0)` is the takeoff point.

The UAV arms, takes off to 2 m, rotates toward the path, stops if an unseen segment lies ahead, and flies at ~1 m/s. For another goal, simply click another point.

The terminal prints the `nav_monitor` line with the true minimum clearance to the columns (`[OK]` or `[XOC]`).

## 4. Shutting Down

1. **ROS 2** terminal: **Ctrl+C**. Stops everything and closes RViz2. If the UAV is airborne, it holds stationary in Position mode.
2. **QGC**: click **Land**. The UAV lands and disarms automatically.
3. To close the simulation: Ctrl+C in the **PX4 + Gazebo** terminal and the **DDS Agent** terminal, and close QGC.

## 5. Troubleshooting

| Symptom | Cause | Fix |
|---|---|---|
| No columns in Gazebo | Fresh Gazebo without `spawn_beacons:=true` | Relaunch with `spawn_beacons:=true` |
| No combat zone (Milestone 5) | Fresh Gazebo without `spawn_obstacles:=true` | Relaunch with `spawn_obstacles:=true` |
| `ground_truth` cannot find the UAV | Mismatched Block 2 model and launch file (e.g., Milestone 5 UAV with `fita4.launch.py`) | Use the matching pair (see Block 2 table) |
| UAV does not arm (`Demanant mode Offboard i armat...` repeating) | QGC not connected | Open QGC and wait for it to connect |
| A `docker exec ... pkill ...` command prints nothing | Normal: on Linux, silence means success | Verify with `docker exec px4_ros2_sim pgrep -af "drone_slam_nav\|rviz2"` (empty output = nothing running) |
| Want to start with an empty map | The map lives in `mapper`'s memory | Ctrl+C and relaunch (without `spawn_beacons`) |
| Orphan "ghost" Gazebo left after closing | Orphaned process (with `start_px4_lidar3d.sh` this should no longer happen: the script kills it automatically) | `ps -eo pid,tty,args \| grep 'gz sim'`; if one shows TTY `?`, kill it with `kill -KILL <pid>` (Gazebo server does not always obey regular `kill`) |
| Without GPS, `Ready for takeoff` never appears | PX4 Hold mode requires GPS | Normal: proceed anyway |
| Without GPS, UAV lands itself mid-flight | QGC went silent > 0.5 s (heavy host load, Brave open) or setpoints dropped > 1 s | Close Brave and retry; see [`ERROR_LOG.md`](ERROR_LOG.md) §19 and §21 |
| 5b: script says `ERROR: gps_attacker no està en marxa` | Simulation was not launched with `PX4_GZ_MODEL_SDF=x500_lidar3d_fdir` | Shut it down and restart with both env vars (Block 2 table) |
| 5b: after an attack flight, next flight has no GPS (`cs_gnss_pos False` at 38 s → `ABORTAT`) | Command `43006` leaves GPS disabled in EKF2 (`EKF2_SENS_EN` 8188) | Start a fresh simulation with `PX4_PARAMS=fita5b` (resets it to 8191) |
| 5b: QGC freezes for several seconds | QGC left open for many days ([`ERROR_LOG.md`](ERROR_LOG.md) §38) | Restart QGC before every flight session |
| Without GPS, script says `ABORTAT: no s'enlaira` | `vigilant` is not `PREPARAT`, no valid plan, or EKF2 is not fusing vision | Check the last lines of `/workspace/vols_fita5/launch_<name>.log` |
| 5c: UAV lands itself 1–3 s after arming without taking off | Host monitor turned off and QGC throttled joystick to 1 Hz ([`ERROR_LOG.md`](ERROR_LOG.md) §49) | `xset dpms force on`, run idle inhibitor, and retry with a fresh simulation |
| 5c: `ENCALLAT ... demano LAND aquí` | Path passes through voxels unseen by the LiDAR (e.g., vertical descent, [`ERROR_LOG.md`](ERROR_LOG.md) §50) | Pick a goal that does not require blind vertical descent; check the `Aturat: vòxel desconegut` line in the log |
| 5d: a node stays alive after stopping the stack (e.g., `mmwave_radar_node`) | Shutdown hung inside `rclpy` executor ([`ERROR_LOG.md`](ERROR_LOG.md) §57); with `spin_util` Linux kills it after 3 s | Check with `docker exec px4_ros2_sim pgrep -af drone_slam_nav`; if any remains, `kill -KILL <pid>`. Stop by sending SIGINT only to `ros2 launch`, not the whole process group |
| 5d: log frequently prints `l'A* no troba camí (temps)` | A\* time budget too tight with the radar layer ([`ERROR_LOG.md`](ERROR_LOG.md) §58) | `plan_budget_ms` must be 100 in 5d (default in the launch file) |
| 5d: A/B test with `building_frame_e` finds no path with radar | Radar (5° × 10° cells) closes the gap between pillars: resolution limit, not a bug | Run the A/B test on `sector_hesco` |
| Map shows shifted or blurred columns | EKF is uncertain (check `ekf_monitor` line) | Usually self-corrects within a few seconds |

To understand the internals: [`MILESTONE_1.md`](MILESTONE_1.md) … [`MILESTONE_5A.md`](MILESTONE_5A.md), [`MILESTONE_5B.md`](MILESTONE_5B.md), [`MILESTONE_5C.md`](MILESTONE_5C.md), and [`MILESTONE_5D.md`](MILESTONE_5D.md). Errors and investigations: [`ERROR_LOG.md`](ERROR_LOG.md).
