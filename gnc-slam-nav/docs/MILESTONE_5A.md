> **Language:** **English** | [Català](ca/EXPLICACIO_FITA_5.md)

# Engineering Guide to Milestone 5 (Part 5a): GPS-Denied Navigation with a 3D LiDAR and PX4 EKF2

This guide does not walk through Python line by line. It explains **which programs are running, how data move between them (over which transport, at what rate, how many bytes, with which QoS and clock)**, and **the mathematical transformations and design decisions** that enable the UAV to fly without GPS. Every figure is either **measured** in simulation on December 5–7, 2026 or **calculated** right here (calculated or unmeasured figures are explicitly labeled). Full investigations and discarded hypotheses live in [`ERROR_LOG.md`](ERROR_LOG.md) (§1–§28) and [`FLIGHT_ANALYSIS_5A.md`](FLIGHT_ANALYSIS_5A.md).

> **Flight-validated GPS-denied results (`SIM_GPS_USED=3`, `EKF2_EV_CTRL=9`, `EKF2_HGT_REF=0`):**
> - **Autonomous 2.5D navigation (Phase 27, `fita5_nav.launch.py`, flights `b7d`, `b7e`, and `epica`):** the UAV takes off without GPS, builds `/map` with the depth camera, plans with A*, flies autonomously to the goal avoiding obstacles, and lands by itself. On `b7d` and `b7e` (`(5.0, 8.3)` m, 8 s hold): `vigilant` max xy error **0.162 / 0.194 m** (RMS **0.092 / 0.082 m**), CSV vision arrival gap max **125.2 / 133.5 ms** (ulog **124.0 / 116.0 ms**), min obstacle clearance **1.04 / 1.10 m**, **0 rejected measurements, 0 failsafes**, passing **8/8 criteria + altitude**. On `epica` (Route E, 8 waypoints, 43.43 m planned / 48.70 m armed 2D / 52.00 m 3D): **8/8 waypoints**, `vigilant` **0.140 m RMS** (max **0.328 m**, return to **0.038 m**), `odom_monitor` **0.087 m RMS** (max **0.257 m**), `ev_monitor` **0/1,629 rejected** (max *test ratio* **0.098**), `nav_monitor` min surface distance **1.37 m** (net margin over prop tip `+0.98 m`).
> - **Milestone 5a closure (Phase 28, commit `365829f`, 230 tests, §24 RESOLVED):** single-process waypoint flight (`waypoint_flyer` at 20 Hz, autonomous landing). Across all 4 flights (`v1`, `v2`, `v2b`, `v2c`), max setpoint gap **101–152 ms** (vs. **1,036 ms** during inter-process handoffs in `b6`), armed vision arrival gap **109.9–123.8 ms** (CSV) / **110.2–120.0 ms** (ulog), **0 failsafes, 0 rejections**. `v1` and `v2c` pass **10/10 criteria**; `v2` and `v2b` pass **9/10** solely due to slow initial heading drift (§26, forensically characterized).

---

## 0. Quick Answers to Questions That Came Up

- **"Why a 3D LiDAR instead of sticking with beacons?"** The beacons of Milestones 2–4 only exist on a testbed with a priori known coordinates. In an unstructured GPS-denied environment, the UAV measures motion directly against the world: the `x500_lidar3d` LiDAR fires **16 × 360 = 5,760 rays** per sweep at **10 Hz** (184,320 B per cloud).
- **"What is KISS-ICP?"** *Keep It Small and Simple — Iterative Closest Point* (v1.3.0, third-party C++/TBB package). It aligns each incoming 3D scan against a local voxel map of **1.0 m** voxels and recovers the 6-DoF pose $(x, y, z, \text{roll}, \text{pitch}, \text{yaw})$ with no prior map.
- **"What does loosely coupled mean?"** KISS-ICP computes a finished pose purely from LiDAR at **10 Hz** and feeds it to PX4's EKF2 as an external vision measurement (`VehicleVisualOdometry`), so EKF2 fuses it with the IMU (hundreds of Hz) and barometer. In a *tightly coupled* architecture (like FAST-LIO2), raw LiDAR points and IMU samples are jointly optimized inside a single filter.
- **"Does stabilizing the cloud with PX4's attitude pollute the loop?"** No. Before KISS-ICP, we rotate each cloud with PX4's attitude into a leveled frame; once KISS-ICP outputs a pose, we apply the exact inverse rotation at the exact same timestamp (`unstabilize`). If PX4 is off by 2°, that rotation enters and cancels via its inverse, so error does not accumulate.
- **"How is GPS actually disabled?"** By setting `SIM_GPS_USED=3` (receiver jammed with no *fix*: `fix_type=0`, `eph=100 m`), **not** by disabling `SIM_GZ_EN_GPS`. That keeps PX4's simulated magnetometer (`SENS_EN_MAGSIM=1`) aware of true position to compute Earth's magnetic field, and lets Milestone 5b restore GPS hot via `SIM_GPS_USED=10` (or `CMD 43006`).
- **"If vision arrives at 10 Hz and PX4 recommends 30–50 Hz, won't it drop out?"** No: EKF2 starts fusing when samples arrive < 200 ms apart and times out at **400 ms**. Measured across all 6 clean flights (`v1`–`b7e`): **109.9–133.5 ms** max while armed.
- **"Who ensures none of this is lying?"** Three passive judges (`odom_monitor`, `ev_monitor`, `nav_monitor`) plus an active 20 Hz safety supervisor (`vigilant`), none of which belong to the brain. Additionally, flights `q26` and `p27_hover` revealed that without GPS, a > 0.5 s silence from QGroundControl triggers `manual_control_signal_lost` and forces automatic *Land* (`NAV_RCL_ACT=2`).

---

## 1. Running Processes and How They Communicate

### 1.1 Processes and Terminals

Every ROS 2 node, simulator, and autopilot runs as an independent OS process with its own PID. The entire ROS 2 stack and Gazebo run inside the `px4_ros2_sim` container (`network_mode: host`, `ipc: host`, GPU pass-through), so QGroundControl (on the host) shares local UDP networking directly with PX4.

| Where | Process | Started By | Role |
|---|---|---|---|
| Host | `QGroundControl` | user (T1) | MAVLink ground station: map, telemetry, manual control, and *Land* |
| Container | `MicroXRCEAgent udp4 -p 8888` | user (T1) | Bidirectional bridge uXRCE-DDS (PX4) ↔ DDS (ROS 2) |
| Container | `gz sim -s` (+ `-g`) | `start_px4_lidar3d.sh` (T2) | Physics engine + `gpu_lidar` + depth camera (+ optional GUI window) |
| Container | `px4` (airframe `4002`) | `start_px4_lidar3d.sh` (T2) | Official PX4 `release/1.18` firmware (C++ EKF2, controllers, *failsafes*) |
| Container | `ground_truth` | `fita5.launch.py` | `gz-transport` → `/ground_truth/pose` bridge (judges only) |
| Container | `lidar3d_bridge` (`parameter_bridge`) | `fita5.launch.py` | Converts `/lidar3d/points` from `gz.msgs.PointCloudPacked` to ROS 2 `PointCloud2` |
| Container | `ground_filter` | `fita5.launch.py` | Levels with `vehicle_attitude` and strips ground points ($z \le -1.0\text{ m}$) |
| Container | `lidar_stabilizer` | `fita5.launch.py` | Pre-rotates cloud using PX4 attitude and undoes rotation on KISS-ICP output |
| Container | `kiss_icp_node` | `fita5.launch.py` | 3D LiDAR odometry (`voxel_size=1.0`, `max_range=30.0`, C++/TBB) |
| Container | `ev_publisher` | `fita5.launch.py ev:=true` | LiDAR→body offset, single anchor, ENU→NED, `ArrivalClock` stamp → PX4 |
| Container | `odom_monitor`, `ev_monitor`, `nav_monitor` | `fita5.launch.py` | Three passive judges (LiDAR vs. truth, EV vs. EKF2, truth vs. obstacles) |
| Container | `vigilant` | `fita5.launch.py ev:=true` | 20 Hz safety supervisor (`/vigilant/estat`, sends `LAND` if error > 1 m) |
| Container | `px4_pose`, `mapper`, `planner_node`, `path_follower` | `fita5_nav.launch.py` | Milestone 4 2.5D navigation stack wired to `/px4/pose` (Phase 27) |
| Container | `waypoint_flyer` | `fita5.launch.py` / `fita5_nav.launch.py` | Single-process 20 Hz waypoint flight if `route` is given (mutually exclusive with `follower:=true`; Phase 28) |

### 1.2 Four Communication "Languages"

| System | Speakers | Transport | Critical Particularity |
|---|---|---|---|
| **gz-transport** | Gazebo, PX4's `gz_bridge`, `ros_gz_bridge`, `ground_truth` | Local TCP/UDP | Requires `GZ_IP=127.0.0.1` on both ends; silently drops all traffic if missing |
| **uXRCE-DDS** | PX4 ↔ `MicroXRCEAgent` | UDP port `8888` | Lightweight microcontroller protocol; carries `px4_msgs` and clock sync (`timesync`) |
| **DDS (ROS 2)** | All ROS 2 nodes, bridges, KISS-ICP, `MicroXRCEAgent` | Shared Memory (SHM) / local UDP | A new SHM participant can stall active publishers for 260–430 ms (§4.1); QoS must match |
| **MAVLink** | PX4 ↔ QGroundControl | UDP port `14550` | Ground link; without QGC PX4 refuses to arm (`NAV_DLL_ACT=2`), and > 0.5 s RC silence forces `Land` |

### 1.3 Full Milestone 5a Diagram

```text
  REALITY / SIMULATOR                            ESTIMATION PIPELINE (BRAIN)                               AUTOPILOT & JUDGES
  ===================                            ===========================                               ==================
  Gazebo (x500_lidar3d_0)
   ├── gz-transport ──► ground_truth ──/ground_truth/pose (50 Hz)──────────────────────────┬──────────────► odom_monitor (Judge 1)
   │                                                                                       ├──────────────► nav_monitor  (Judge 3)
   │                                                                                       └──────────────► vigilant (20 Hz Safety)
   │                                                                                                            ▲
   └── /lidar3d/points (10 Hz, 184 KB)                                                                          │ /fmu/out/vehicle_local_position_v1
        │                                                                                                       │ /fmu/out/estimator_status_flags
        ├──► ground_filter (levels with PX4 roll/pitch, cuts z ≤ -1.0 m)                                       │ /fmu/out/vehicle_status_v4
        │       └── /lidar3d/points_filtered (10 Hz)                                                            │
        │             └──► lidar_stabilizer (pre-rotates with PX4 R_SL)                                         │
        │                     └── /lidar3d/points_stabilized (10 Hz)                                            │
        │                           └──► kiss_icp_node (voxel 1.0 m)                                            │
        │                                  └── /kiss/odometry (10 Hz)                                           │
        │                                        └──► lidar_stabilizer (undoes R_SL)                            │
        │                                               └── /lidar_odom/odometry (10 Hz)                        │
        │                                                     └──► ev_publisher (ENU→NED, ArrivalClock)         │
        │                                                            └── /fmu/in/vehicle_visual_odometry ───────┴──► PX4 EKF2 (C++)
        │                                                                        │                                       ▲
        └────────────────────────────────────────────────────────────────────────┼──► ev_monitor (Judge 2: ν, ratio)    │ uXRCE-DDS
                                                                                 │                                       ▼
  Navigation (P27 / P28):                                                        └── /fmu/out/vehicle_odometry (~100 Hz)─► px4_pose (20 Hz)
    - P27: /px4/pose + /depth_camera/points (22.1 Hz) ─► mapper ─► /map ─► planner_node ─► /plan ─► path_follower (20 Hz) ─► /fmu/in/trajectory_setpoint
    - P28: /px4/pose + /vigilant/estat + fixed route  ─► waypoint_flyer (20 Hz, single process, auto-lands) ────────────────► /fmu/in/trajectory_setpoint
```

### 1.4 Data and CPU Budget (Measured)

| Topic | Measured Rate | Size per Message | Bandwidth | Observation / Measured Latency |
|---|---|---|---|---|
| `/lidar3d/points` | 9.8–10.0 Hz | **184.3 KB** (5,760 × 32 B) | **1.80 MB/s** | 50.7% ground returns; 43.8% vertical hits at 2 m with obstacles |
| `/lidar3d/points_filtered` | 10.0 Hz | ~80–100 KB (no ground) | ~0.9 MB/s | Filter runtime: 1–2 ms/cloud (`p50`) |
| `/lidar3d/points_stabilized` | 10.0 Hz | ~80–100 KB | ~0.9 MB/s | Stabilization cost: ~0.6 ms/cloud |
| `/kiss/odometry` and `/lidar_odom/odometry` | 10.0 Hz | ~720 B | 7.2 KB/s | KISS-ICP latency (`epica`): **p50 5.3 ms**, **p95 6.8 ms** (mean 5.4 ms) |
| `/fmu/in/vehicle_visual_odometry` | 10.0 Hz | ~160 B | 1.6 KB/s | Sample→send latency (`ev_publisher`): **p50 6.7–7.2 ms**, **p95 8.4–9.6 ms** |
| `/fmu/out/vehicle_odometry` | ~100 Hz | ~160 B | ~16 KB/s | Interpolation source for `ev_monitor` and `/px4/pose` (20 Hz) |
| `/depth_camera/points` (`fita5_nav` / `NAV=1` only) | 22.1 Hz (P27 B4) | 7.37 MB | **~163 MB/s** | ~100× more data than the entire LiDAR pipeline |

**Measured ground CPU budget (Phase 27 `b4`, 16-thread Ryzen 7 2700X, load ~4):** Gazebo server (`ruby`) **169%**, `mapper` **46%**, `px4` **38%**, camera bridge **31%**, `odom_monitor` **23%**, QGC **23%**. Contrast LiDAR bandwidth (**1.80 MB/s**) against the depth camera (**163–210 MB/s**).

### 1.5 QoS: Reliability and Durability per Link

| Topic | Reliability | Durability | Technical Rationale |
|---|---|---|---|
| `/fmu/out/*` and `/fmu/in/*` | `BEST_EFFORT` | `TRANSIENT_LOCAL` | Required by `MicroXRCEAgent` / PX4 1.18 to avoid blocking the FMU |
| `/lidar3d/points*` and `/depth_camera/points` | `BEST_EFFORT` | `VOLATILE` | `SensorDataQoS` profile compatible with KISS-ICP; dropped clouds are never resent |
| `/vigilant/estat`, `/map`, `/plan` | `RELIABLE` | `TRANSIENT_LOCAL` | *Latched* state: late subscribers immediately receive the latest value |
| `/px4/pose`, `/kiss/odometry`, `/lidar_odom/odometry` | `RELIABLE` | `VOLATILE` | Continuous 10–20 Hz local ROS 2 streams |

### 1.6 Three Clocks, `ArrivalClock`, and PX4's `timesync` Clamping

1. **Gazebo simulation clock:** `header.stamp` on `/lidar3d/points` counts seconds since the world opened (e.g., `13754 s`). If the real-time factor dips to `0.99`, this clock drifts **10 ms/s** relative to wall time.
2. **ROS 2 wall clock:** host Unix microseconds (`system_clock`).
3. **PX4 internal clock:** the XRCE agent tracks the offset against ROS via `timesync_status`.

Passing Gazebo's stamp directly to PX4 would cause EKF2 to reject every sample as outside `EKF2_DELAY_MAX` (~200 ms). **Solution (`px4_ev.ArrivalClock`):** `ev_publisher` records ROS wall time (`now_us`) when each raw `/lidar3d/points` arrives, keyed by Gazebo's `(stamp.sec, stamp.nanosec)` tuple. When odometry emerges from `lidar_stabilizer` (~7 ms later) carrying that same Gazebo stamp, it retrieves the recorded arrival time and writes it to `timestamp_sample` (on flight `demo`: **3,088/3,088 exact hits**, 0 fallbacks).

**Forensic mechanism measured across 10 ulogs ([`FLIGHT_ANALYSIS_5A.md`](FLIGHT_ANALYSIS_5A.md) §2.3):** PX4's uXRCE client (`ucdr/msg.h.em:167-169`) converts incoming timestamps via `t_px4 = min(t_ros − estimated_offset, now_px4)`. Under Gazebo *lockstep*, PX4's clock lags the host and `timesync` carries a positive offset error `estimated_offset − observed_offset` between flights in the same session. Whenever that error exceeds pipeline latency (**~7 ms**; measured `p50 = 6.7–7.2 ms`), PX4 **clamps** `timestamp_sample` to arrival time `now_px4`:
- `v1` (`est−obs p50 = −0.43 ms`) → **0.0% clamped** (delay p50 `5.5 ms`).
- `b7` (`+3.16 ms`) → **0.3% clamped** (which is why EKF2 saw 200 ms even when arrival jumped to 344 ms).
- `v2c` (`+9.81 ms`), `v2` (`+25.96 ms`), `v2b` (`+31.82 ms`), `b7e` (`+74.88 ms`) → **93.1% to 100.0% clamped** (`delay p50 = 0.0 ms`), so EKF2 sees the **arrival interval (`dt_arr`) directly**.

---

## 2. Milestone 5a in One Line

$$
\underbrace{5\,760 \text{ 3D points (10 Hz)}}_{\text{LiDAR } \texttt{lidar3d\_link}}
\xrightarrow{\text{level + cut } z>-1\text{ m}}
\underbrace{\sim 3\,000 \text{ points}}_{\text{ground removed}}
\xrightarrow{\text{PX4 pre-rot } R_{SL}}
\underbrace{\text{KISS-ICP (1 m voxel)}}_{\text{latency } 5.3\text{ ms}}
\xrightarrow{\text{undo } R_{SL} \text{ + anchor}}
\underbrace{\text{ENU}\to\text{NED}}_{\text{ArrivalClock}}
\xrightarrow{\text{EV } (0.1\text{ m},\ 2^\circ)}
\underbrace{\text{PX4 EKF2 C++}}_{\text{IMU + baro + EV}}
$$

---

## 3. Mathematics of Each Stage

### 3.1 The 3D LiDAR Sensor (`models/x500_lidar3d/model.sdf`) and World

| Quantity | Verified Value |
|---|---|
| Type / geometry | `gpu_lidar`, **16 vertical rings** ($\pm 15^\circ$, $2^\circ$ step) × **360 horizontal rays** ($1^\circ$) = **5,760 points/sweep** |
| Range & noise | **0.5 – 30.0 m**, 0.01 m resolution, Gaussian noise $\sigma = 0.02\text{ m}$ |
| Nominal / measured rate | **10 Hz** / **9.8–10.0 Hz** |
| Message format | `PointCloud2`, **32 bytes/point** (`x, y, z` float32 at offsets `0, 4, 8`; `intensity` at `16`; `ring` uint16 at `24`) → **184,320 B/cloud** |
| Extrinsic mounting (`T_bl`) | $(0.00,\ 0.00,\ +0.33)\text{ m}$ above `base_link`, **zero rotation**, mass $0.25\text{ kg}$ |

Physical detail of the vertical lever arm: mounted $0.33\text{ m}$ above the center of mass, a $20^\circ$ pitch shifts the LiDAR horizontally by $0.33 \cdot \sin 20^\circ \approx 11.3\text{ cm}$ (calculated) relative to `base_link`; without removing $T_{\text{bl}}$, KISS-ICP would attribute that lever-arm shift to UAV translation.

The world is `baylands` + **15 asymmetric obstacles** (98 boxes: T-walls, shipping containers, ruins, vehicles, a building frame with a 3.4 m overhead slab between pillars spaced 4.0 m apart). With these obstacles, **43.8%** of rays hit walls across all 12 sectors of $30^\circ$; in open field, only **7%** across 7 sectors.

### 3.2 Coordinate Frames and Permutation Matrices

- **World:** ROS 2 / Gazebo use **ENU** ($x=\text{East}, y=\text{North}, z=\text{Up}$); PX4 uses **NED** ($x=\text{North}, y=\text{East}, z=\text{Down}$).
- **Body:** ROS 2 / LiDAR use **FLU** ($x=\text{Forward}, y=\text{Left}, z=\text{Up}$); PX4 expresses attitude in **FRD** ($x=\text{Forward}, y=\text{Right}, z=\text{Down}$).

Both change-of-basis matrices are involutions ($P^2 = I$):

$$
P_{\text{NED}\leftarrow\text{ENU}} = \begin{pmatrix}0&1&0\\1&0&0\\0&0&-1\end{pmatrix},
\qquad
P_{\text{FLU}\leftarrow\text{FRD}} = \operatorname{diag}(1,-1,-1)
$$

For any position, rotation, and 3×3 covariance:

$$
p_{\text{NED}} = P_{\text{NED}\leftarrow\text{ENU}}\, p_{\text{ENU}}, \qquad
R_{\text{NED}\leftarrow\text{FRD}} = P_{\text{NED}\leftarrow\text{ENU}}\, R_{\text{ENU}\leftarrow\text{FLU}}\, P_{\text{FLU}\leftarrow\text{FRD}}, \qquad
C_{\text{NED}} = P_{\text{NED}\leftarrow\text{ENU}}\, C_{\text{ENU}}\, P_{\text{NED}\leftarrow\text{ENU}}^\top
$$

### 3.3 Ground Filter and Leveling (`ground_filter`)

Flat ground always matches itself and "pins" ICP: measured at the stops of the test square, **with ground 0.5–1.4 m error** over 39 m; **without ground 0.09–0.15 m**. Yet simply cutting $z$ in body coordinates fails: if the UAV at $h = 2.3\text{ m}$ pitches down $\theta = 10^\circ$, a ground point $d = 20\text{ m}$ ahead appears at height (calculated):

$$
z_{\text{body}} = d\sin\theta - h\cos\theta = 20\sin 10^\circ - 2.3\cos 10^\circ \approx +1.21\text{ m}
$$

It would look like a wall! Hence `ground_filter` first rotates finite points by PX4's roll and pitch ($\phi_{\text{FLU}} = \phi_{\text{FRD}}$, $\theta_{\text{FLU}} = -\theta_{\text{FRD}}$), filters $z_{\text{leveled}} > -1.0\text{ m}$, and republishes the original unrotated points intact (preserving `lidar3d_link` and the `ring` field).

### 3.4 Attitude Stabilization and Voxel Size (`lidar_stabilizer` + `voxel_size=1.0`)

During in-place turns, point-to-point ICP suffers two combined pathologies ([`ERROR_LOG.md`](ERROR_LOG.md) §11):
1. KISS-ICP's constant-velocity prediction fails when the UAV accelerates/decelerates an angular turn (up to 185°/s without ramp, 30°/s with ramp).
2. A 16×360 LiDAR has $1^\circ$ horizontal ray spacing. With fine voxels, new rays during a turn land between old map points and ICP "locks" rotation onto the ray grid (measured on turns, ≥ 3 runs): **+76°** error at `0.15 m` voxel, **−6.4°** at `0.3 m`, **−4.9°** at `0.5 m`, and **≤ 0.34° / 0.05 m** at **`1.0 m`**. (KISS-ICP is non-deterministic under TBB multithreading: the same rosbag can yield 0.15 or 0.39 m, so tests are always repeated.)

Two-layer fix:
- **Pre-stabilization:** $p_S = R_{SL}\, p_L$ using PX4's attitude at scan time, and after KISS-ICP $T_{\text{odom}\leftarrow L} = T_{\text{kiss}} \cdot [R_{SL} \mid 0]$. If no fresh attitude exists ($> 0.5\text{ s}$), the cloud **is dropped** (even one unstabilized scan enters the map rotated by 44° and stays there forever, [`ERROR_LOG.md`](ERROR_LOG.md) §12).
- **1.0 m voxel size:** keeping ≈ 1 point every 0.5 m in the map (3–6° angular spacing at 5–10 m), ICP stops seeing the $1^\circ$ ray pattern and registers true obstacle geometry.

### 3.5 Anchoring and LiDAR Lever Arm (`ev_publisher` / `px4_ev.py`)

KISS-ICP initializes at $(0, 0, 0)$ in its own local frame. The rigid chain mapping to the UAV body (`base_link`) in `map` is:

$$
T_{\text{map}\leftarrow\text{odom}} = T_{\text{map}\leftarrow\text{body,ref}} \cdot T_{\text{bl}} \cdot T_{\text{kiss,ref}}^{-1}, \qquad
T_{\text{map}\leftarrow\text{body}}(t) = T_{\text{map}\leftarrow\text{odom}} \cdot T_{\text{kiss}}(t) \cdot T_{\text{bl}}^{-1}
$$

`ev_publisher` first removes $T_{\text{bl}}$, performs **one translation anchor** at EKF2's first valid position (no yaw anchoring: see §4.3), converts to NED, and publishes fixed uncertainties: $\sigma_{xy} = 0.1\text{ m}$, $\sigma_z = 1.0\text{ m}$, and $\sigma_\psi = 2.0^\circ$ (KISS-ICP always emits a dummy 0.1 that does not reflect true noise).

### 3.6 EKF2 Fusion, Innovation Gates, and the 22° Magnetometer Bug

We set `EKF2_EV_CTRL=9` (bit 0 = horizontal position, bit 3 = yaw; we do not fuse vision $z$ because stripping the ground makes KISS-ICP lose vertical constraint, so altitude comes from the barometer `EKF2_HGT_REF=0`). Both EKF2 and `ev_monitor` evaluate each sample via innovation $\nu = \text{measurement} - \text{prediction}$, effective variance $S = \max(\sigma_{\text{msg}}^2, \sigma_{\text{param}}^2, 0.01^2) + \sigma_{\text{EKF2}}^2$, and the **test ratio**:

$$
\text{test\_ratio} = \frac{\nu^2}{g^2 \cdot S}, \qquad g_{\text{pos}} = 5.0\ (\texttt{EKF2\_EVP\_GATE}), \quad g_{\text{yaw}} = 2.6\ (\texttt{EKF2\_HDG\_GATE})
$$

If $\text{test\_ratio} > 1.0$, PX4 rejects the sample. On flight `q4` (with GPS on for auditing), `odom_monitor` showed 0.030 m RMS, yet `ev_monitor` saw **490/947 rejected (51.7%)** and innovations up to **1.891 m**. A **2D Procrustes** fit exposed a pure **−21.95°** rotation: Gazebo's magnetometer had **−18.2°** declination while PX4 applied **+12.76°** from the World Magnetic Model (**31° mismatch**, [`ERROR_LOG.md`](ERROR_LOG.md) §15). Switching to `SIM_GZ_EN_MAG=0` + `SENS_EN_MAGSIM=1`:

| Metric (`ev_monitor`) | Flight `q4` (before, w/ GPS) | Flight `q5` (after, w/ GPS) | Flight `epica` (after, **GPS-denied**) |
|---|---|---|---|
| EV→EKF2 frame rotation (2D Procrustes) | **−21.95°** (RMS 1.238 → 0.082 m) | **−1.3°** centered (−1.02° $t=0$) | **−0.1°** |
| Axial \|max\| innovation (2D norm max) | 1.891 m (2.279 m) | 0.271 m (0.284 m) | **0.171 m** (0.195 m) |
| Yaw RMS / max (`ev_monitor`) | 7.36° / 10.84° | 0.82° / 1.57° | **0.30° / 1.25°** |
| Position *test ratio* p95 / max (limit 1.0) | **5.863 / 6.622** | **0.068 / 0.138** | **0.016 / 0.098** |
| Rejected samples (> 1.0) | **490 / 947 (51.7%)** | **0 / 959 (0.0%)** | **0 / 1,629 (0.0%)** |

*(Caveat measured in §27: during rapid turns `ev_monitor` overstates the yaw test ratio because it grabs the nearest EKF2 sample instead of interpolating angle—real `0.066` when it reported `0.86`.)*

### 3.7 `vigilant` and `px4_pose` (Phase 27)

- **`vigilant` (20 Hz, `vigilant_core.py`):** state machine `ESPERANT → PREPARAT → VIGILANT → ALARMA`. Latches the truth−PX4 offset **only while disarmed**; triggers `ALARMA` (`LAND` every 2 s) after 1.0 s persistence if: (1) xy error $> 1.0\text{ m}$ or `xy_valid=False`, (2) `|z error| > 0.5 m`, (3) `cs_ev_pos`/`cs_ev_yaw` drop or `cs_gnss_pos` rises, or (4) truth/PX4 data stale $> 1.0\text{ s}$ ("blind vigilant", [`ERROR_LOG.md`](ERROR_LOG.md) §20). Both `path_follower` and `waypoint_flyer` refuse to arm unless `/vigilant/estat` is `PREPARAT`.
- **`px4_pose` (20 Hz):** converts `/fmu/out/vehicle_odometry` (~100 Hz, NED) to `/px4/pose` (`PoseWithCovarianceStamped`, ENU). Critical rule: PX4 marks unknown variances with `NaN`, yet `NaN > threshold` evaluates `False`! Therefore `px4_pose` replaces `NaN` with **`1e6 m²`** ($\sigma = 1\text{ km}$). Measured on the ground without GPS: $\sigma_{xy} = 0.040\text{ m}$, $\sigma_{\text{yaw}} = 0.53^\circ$.

### 3.8 `waypoints.py` and `waypoint_flyer` (Phase 28): One Process for the Entire Route

- **Problem (§24, measured):** on `b6`, every route waypoint spawned a new `offboard_test` process; each handoff left up to **1,036 ms** without setpoints in the ulog (exceeding `COM_OF_LOSS_T` = 1,000 ms), and new DDS participants stalled vision (§25).
- **Solution:** pure module `waypoints.py` (`parse_waypoints`, `check_waypoints`, `RouteTracker`; 28 new tests, **230 tests total**) + `waypoint_flyer` node (20 Hz, `start_delay` 45 s, waits for `/vigilant/estat == PREPARAT`, auto-lands) inside the same `ros2 launch`.
- **Measured result:** max setpoint gap **101–152 ms** (limit 300 ms), armed vision arrival max **109.9–123.8 ms**, 0 failsafes, 0 rejections.

---

## 4. Four Findings Only Visible Through Measurement (5a Forensic Analysis)

### 4.1 A New Process Stalls Vision: Forensic Resolution of `b4` (§22) and the `+5.6 s` Artifact

Two flights (`b7`, `b7c`) and ground run `b4` suffered 197–396 ms vision gaps. First, **80 controlled ground trials** were run mimicking a flight process:

| Ground Test | New Processes | Measured Gaps > 150 ms |
|---|---|---|
| No new process, 299 s | 0 | **0** |
| 40 normal ROS 2 processes | 40 | **6** (260–430 ms), in 4 launches (**10%**) |
| 40 processes without shared memory (UDP only) | 40 | **0** |

A new DDS participant joining over **shared memory** (Fast DDS SHM, default local transport) blocks active publishers for 0.3–0.4 s.

**Forensic resolution of `b4` ([`FLIGHT_ANALYSIS_5A.md`](FLIGHT_ANALYSIS_5A.md) §2.2):** `/root/.ros/log/` logs from `b4` (with `depth_points_bridge` + `mapper` + `planner_node` active) proved that between `t = +30.2 s .. +59.3 s`, **5 new ROS 2 CLI processes** were launched every 7.3 s (`python3_69935..70010`):
- **Gap #1 (`197 ms`):** 2.4–4.4 s after `python3_69935` spawned, KISS-ICP jumped from `7.0 → 308.9 ms` and `ev_publisher` dropped 1 stale sample (`> 300 ms`).
- **Gap #2 (`396 ms`):** 2.6–4.6 s after `python3_69992` spawned, `lidar3d_bridge` (SHM) buffered 3 clouds for ~300 ms and released them in a burst; `ev_publisher` internal latency stayed ≤ 16 ms, yet `ev_monitor` measured a **396 ms** inter-sample gap.
- **Steady state (`t = 60..180 s`, 120 s with no new processes and `mapper` running):** **0 gaps > 116 ms** (`103–116 ms`). Thus the cause was not `mapper` load, but the exact same SHM stall from newly spawned processes.

**Systematic post-landing artifact (`+5.6 s`, 6/6 flights):** on all 6 clean flights (`v1`, `v2`, `v2b`, `v2c`, `b7d`, `b7e`), `ev_monitor` printed `RESUM TOTAL: interval màx 192.8–205.6 ms`. Exact timestamp analysis proves that throughout the entire armed segment (`[ESCALFAMENT − 5 s .. ATERRAT]`), the true max was **109.9–133.5 ms** (CSV) and **110.2–124.0 ms** (ulog). The **~200 ms** jump occurs systematically **`+5.61` to `+6.02 s` after `ATERRAT`** (UAV disarmed on the ground), precisely when `vol_sense_gps.sh` / `vol_nav_sense_gps.sh` invoke `gz model -m x500_lidar3d_0 -p`!

### 4.2 Barometric Ground Effect (`EKF2_GND_EFF_DZ=0` in Simulation vs. 1D Rangefinder in 5c)

On flight `b7c`, PX4 believed it was flying at **1.98 m** while actually **0.47 m** above ground ([`ERROR_LOG.md`](ERROR_LOG.md) §26). The cause was EKF2's ground-effect deadzone (`EKF2_GND_EFF_DZ = 4.0 m` default): for 10 s after takeoff, PX4 ignores barometric readings that would pull estimated altitude downward. On a real UAV, this deadzone compensates for prop-wash overpressure bouncing off the ground; **Gazebo does not simulate that aerodynamic effect**, so the deadzone merely hid real pressure/accelerometer drift.

Setting `EKF2_GND_EFF_DZ = 0` in simulation (and adding `< 0.5 m` altitude monitoring to `vigilant`) reduced max altitude error to **0.037–0.166 m** on `v1`–`v2c` (and **0.28 m** on `odom_epica`). On a real UAV—and as designed for **Milestone 5c** in `PLA_FITA_5C.md`—setting `EKF2_GND_EFF_DZ = 0` would sacrifice real ground-effect protection: the proper solution is a **downward 1D laser altimeter** (*rangefinder*, `EKF2_RNG_CTRL=1`) while restoring `EKF2_GND_EFF_DZ = 4.0`.

### 4.3 Statistical Characterization of GPS-Denied Initial Heading (§26)

Because the vision frame initializes with PX4's initial magnetic heading and is not yaw-anchored, any initial heading error $\delta\psi_0$ rotates the entire trajectory by a constant angle: $\text{error}_{xy} \approx d\sin(\delta\psi_0)$ (calculated: at `9.7 m`, `0.07 m` for `0.4°` and `0.25 m` for `1.5°`).

After fixing the 22° bias with `SENS_EN_MAGSIM=1`, **9 pre-EV ground sessions (magnetometer only, discarding the first 15 s)** totaling **10,547 s (2.93 h)** were analyzed, including two consecutive continuous stationary series (`18_39_18.ulg` + `20_04_19.ulg` = **9,295 s ≈ 155 continuous min**):

- **Global distribution (10,547 s, measured):** mean **`+0.29°`**, **$\sigma = 0.44^\circ$**, **RMS = `0.52°`**, range **`[−1.99°, +1.69°]`**.
- **Autocorrelation over 154.9 continuous min (measured):** $r(10\text{ s}) = +0.915$, $r(60\text{ s}) = +0.700$, $r(300\text{ s}) = +0.542$, $r(600\text{ s}) = +0.314$, $r(900\text{ s}) = +0.088$ → **autocorrelation time $\tau \approx 5\text{–}6\text{ min}$**. This is not fast white noise, but the slow random walk of EKF2's magnetic bias states while stationary.
- **Refutation of short ground averaging (calculated on the 155 min series):** applying a moving average $W$ before anchoring only reduces RMS from **`0.504°`** (instantaneous) to **`0.484°` (`−4.0%`)** at `W = 60 s` and **`0.474°` (`−6.0%`)** at `W = 120 s` (requiring 600 s to reach `0.440°`, `−12.7%`).

**2D Procrustes decomposition of the 6 flights ([`FLIGHT_ANALYSIS_5A.md`](FLIGHT_ANALYSIS_5A.md) §4.3):**

| Flight | Armed `dyaw_NED` start / mean | `odom_monitor` (KISS) xy max / RMS | True `vigilant` xy max / RMS | Procrustes PX4→GT rot (NED) | `vigilant` **without fixed rot** xy max / RMS | % attributable to rotation (max / RMS) |
|---|---|---|---|---|---|---|
| `v1` | `+0.49°` / `+0.56°` | 0.107 / 0.045 m | **0.149 / 0.060 m** | `+1.02°` | 0.135 / 0.055 m | 10% / 9% |
| `v2` | **`+0.30°`** / `+0.72°` | 0.284 / 0.092 m | **0.369 / 0.124 m** ❌ | **`+1.04°`** | **0.268 / 0.088 m** ✅ | **27% / 30%** |
| `v2b` | **`+0.56°`** / `+0.75°` | 0.240 / 0.074 m | **0.315 / 0.116 m** ❌ | **`+1.04°`** | **0.213 / 0.076 m** ✅ | **32% / 35%** |
| `v2c` | **`−0.06°`** / `+0.14°` | 0.248 / 0.081 m | **0.235 / 0.083 m** ✅ | **`+0.32°`** | 0.203 / 0.078 m | 13% / 5% |
| `b7d` | `+0.43°` / `+0.43°` | 0.099 / 0.049 m | **0.162 / 0.092 m** ✅ | `+0.66°` | **0.083 / 0.044 m** | **49% / 52%** |
| `b7e` | `+0.04°` / `−0.07°` | 0.171 / 0.074 m | **0.194 / 0.082 m** ✅ | **`−0.01°`** | 0.195 / 0.082 m | 0% / 0% |

*(Sign note: in ENU $\psi_{\text{ENU}} = 90^\circ - \psi_{\text{NED}}$, so the ENU `dyaw` printed in the summaries of `v2`, `v2b`, and `v2c` was `−0.3°`, `−0.5°`, and `0.0°`—opposite sign to `dyaw_NED`.)*

Across `v2`, `v2b`, and `v2c`, KISS-ICP performed nearly identically (`0.074–0.092 m` RMS). The difference between failing Criterion 6 (`v2`/`v2b`) and passing (`v2c`) is strictly how the sign of initial compass heading adds to KISS-ICP's slight south-leg bias (`+1.04°` net vs. `+0.32°`). In **Milestone 5b**, the UAV takes off with healthy GPS (initial motion aligns heading prior to attack); in **Milestone 5c**, this is accepted as a real physical compass limitation (±1°) covered by inflation margin.

### 4.4 Proposed `ev_monitor` Upgrade (Pending Implementation)

Based on §4.1 and §1.6, [`FLIGHT_ANALYSIS_5A.md`](FLIGHT_ANALYSIS_5A.md) §3 specifies a 4-point upgrade to `ev_monitor` (not applied in 5a): (1) track and warn on **arrival** gap `gap_arr_max`, (2) separate `RESUM ARMAT` from `RESUM TOTAL` by subscribing to `vehicle_status_v4` to exclude post-landing `gz model -p`, (3) add `t_env_us` and `armat` to the CSV while preserving the 3 flags as the final columns, and (4) angularly interpolate EKF2 yaw in `ev_check` to eliminate fast-turn overstatement (§27).

---

## 5. All Milestone 5a Flights (Complete Judge Table)

| Flight | Description | Wpts · land | Vigilant xy max / RMS | Alt max | Setpoints max † | Vision arrival CSV / ulog | Min surface | Failsafes / rej. † | Verdict |
|---|---|---|---|---|---|---|---|---|---|
| `p27_hover2` | 60 s hover | — | 0.076 / 0.036 m | — | — | 110 ms (CSV) | — | 0 / 0 | good |
| `demo` (P26) | Route E (43 m, 8 wpts) | 8/8 | 0.157 m max | — | — | 115 ms (CSV) | 1.22 m | 0 / 0 | good |
| `epica` | Route E (`fita5_nav`, 8 wpts) | 8/8 | 0.328 / 0.140 m | — | — | 223.1 ms (p99 107.6) | 1.37 m | 0 / 0 | good (pre-P27/28) |
| `b6` | Route E with map & A* on | 8/8 | 0.199 / 0.062 m | — | **1,036 ms** (handoff) | 124 ms (CSV) | — | — | §24 (fixed in P28) |
| `b7` | `path_follower` autonomous to `(5.0, 8.3)` | 1/1 · auto | 0.191 / 0.072 m | — | — | **344.0** / 199.4 ms | 1.05 m | — | fail (§25) |
| `b7c` | repeat | 1/1 · auto | **0.334 / 0.206 m** | Δ **1.51 m** *(calc: 1.98 vs 0.47 m)* | — | **368.0 / 368.0 ms** | 1.07 m | — | fail (§25, §26) |
| `b7d` | with `EKF2_GND_EFF_DZ=0` & fixes | 1/1 · auto | 0.162 / 0.092 m | < 0.5 m | — | **125.2 / 124.0 ms** | 1.04 m | 0 / 0 | **pass (8/8 + alt)** |
| `b7_torn` | return to origin | 1/1 · auto | 0.139 / 0.075 m | < 0.5 m | — | 112 ms armed (**377 ms** 0.9 s pre-arm) | 1.07 m | — | fail (§28) |
| `b7e` | `path_follower` inside launch | 1/1 · auto | 0.194 / 0.082 m | < 0.5 m | — | **133.5 / 116.0 ms** | 1.10 m | 0 / 0 | **pass (8/8 + alt)** |
| **`v1`** (P28) | `waypoint_flyer`, 3 wpts (`SPEED=1.0`) | 3/3 · auto | **0.149 / 0.060 m** | **0.037 m** | **101 ms** | **109.9 / 110.2 ms** | 3.83 m | 0 / 0 | **PASS (10/10)** |
| **`v2`** (P28) | `waypoint_flyer`, Route E (`NAV=1 RVIZ=1`) | 8/8 · auto | **0.369 / 0.124 m** | 0.166 m | 152 ms | **123.8 / 112.0 ms** | 1.35 m | 0 / 0 | 9/10 (Crit. 6: §26) |
| **`v2b`** (P28) | repeat Route E (`dyaw` −0.5° ENU) | 8/8 · auto | **0.315 / 0.116 m** | 0.130 m | 104 ms | **121.7 / 116.0 ms** | 1.43 m | 0 / 0 | 9/10 (Crit. 6: §26) |
| **`v2c`** (P28) | fresh sim Route E (`dyaw` 0.0° ENU) | 8/8 · auto | **0.235 / 0.083 m** | 0.082 m | **104 ms** | **123.0 / 120.0 ms** | 1.51 m | 0 / 0 | **PASS (10/10)** |

*(† Verified sources: waypoints, landing, vigilant, altitude, min surface clearance, and armed CSV vision arrival come from flight CSVs/logs; setpoints until `LAND`, failsafes, rejected samples, and ulog vision come from PX4 `.ulg` files.)*

**The 10 Milestone 5a closure criteria (`PLA_PROMPT_28.md` §4):**
1. Does not arm unless `/vigilant/estat == PREPARAT`.
2. All waypoints reached (`≤ 0.2 m` in PX4 and `≤ 0.30 m` in ground truth).
3. Autonomous landing and disarm (`ATERRAT`).
4. True surface clearance to obstacles `≥ 0.60 m`.
5. `0` failsafes and `0` rejected EV samples; armed vision max gap `< 300 ms`.
6. Global `vigilant` xy error max `≤ 0.30 m` and RMS `≤ 0.10 m`.
7. Altitude error `< 0.50 m`.
8. Max setpoint interval until `LAND` `< 300 ms` in ulog.
9. Ground speed `≤ 1.3 m/s`.
10. Zero new ROS 2 / CLI processes spawned between 5 s before arming and after disarming.

---

## 6. What Is Realistic and What Is Not

- **Realistic:** the architecture (loosely coupled LiDAR odometry + autopilot EKF2), PX4 1.18's real EKF2 gates and rules, real GPS-denied failsafes (`NAV_RCL_ACT=2`, absence of Hold/RTL), the physical limit of LiDAR over flat open ground (**3.7–4.8 m error** over 39 m with only 7% vertical hits, measured), and ground compass dispersion (±0.5° RMS, $\tau \approx 5\text{–}6\text{ min}$).
- **Not realistic:** GPS denial is logical (`SIM_GPS_USED=3`, no RF jamming or *multipath*); `gpu_lidar` has no intra-sweep *motion skew* (`data.deskew:=False`), dust, or rain; Gazebo does not simulate aerodynamic barometric ground effect (so `EKF2_GND_EFF_DZ=0` is simulation-only, whereas a real UAV needs a 1D rangefinder); everything shares one PC with the simulator; and judges read `/ground_truth/pose`, unavailable on a real aircraft.
- **Honest summary:** *"implements the same estimation, supervision, and safety principles used in modern GPS-denied navigation systems, in simulation."*

---

## 7. Key Milestone 5a Parameters (`scripts/px4_sense_gps.env` and Nodes)

| Parameter | Value | Component | Rationale (Measured / Verified) |
|---|---|---|---|
| `z_min` | `-1.0 m` | `ground_filter` | Strips ground after leveling; avoids 0.5–1.4 m ground-pinning ICP error |
| `voxel_size` | `1.0 m` | `kiss_icp_node` | Eliminates locking onto the $1^\circ$ ray grid during turns (−6.4° → ≤ 0.34°) |
| `max_range` / `min_range` | `30.0 / 0.5 m` | `kiss_icp_node` | Useful sensor range; at `voxel_size=1.0`, distant-tree bias disappears |
| `data.deskew` | `False` | `kiss_icp_node` | `gpu_lidar` snapshots instantaneously; enabling *deskew* without per-point timestamps degrades accuracy |
| `pos_std` / `yaw_std_deg` / `z_std` | `0.1 m / 2.0° / 1.0 m` | `ev_publisher` | Reflects true noise and prevents PX4 from over-trusting LiDAR $z$ |
| `EKF2_EV_CTRL` | `9` (bits 0 + 3) | PX4 EKF2 | Fuses EV horizontal position + yaw; leaves $z$ to barometer and velocity to IMU |
| `EKF2_HGT_REF` | `0` | PX4 EKF2 | Barometer height reference |
| `EKF2_GND_EFF_DZ` | `0` | PX4 EKF2 | Disables ground-effect deadzone in sim (§4.2; restored to `4.0` with rangefinder in 5c) |
| `SIM_GPS_USED` / `SENS_EN_MAGSIM` | `3` / `1` | PX4 SITL | Unfixed GPS receiver without cutting ground truth for a coherent magnetometer |
| `limit_m` / `max_edat_s` | `1.0 m` / `1.0 s` | `vigilant` | Triggers landing before collision with margin and blocks flying blind |

---

## 8. Real Traps in This Milestone

1. **Incompatible clocks:** never pass Gazebo's `stamp` as `timestamp_sample` to PX4 (`ArrivalClock` solves it; §1.6).
2. **Bad data in a SLAM map:** two unstabilized clouds enter KISS-ICP's map rotated by 44° and stay forever ([`ERROR_LOG.md`](ERROR_LOG.md) §12); better to drop than contaminate.
3. **`offboard_test` handoffs (RESOLVED in Phase 28):** even "gapless" handoffs produced 1,036 ms without setpoints (§24). Fix: one `waypoint_flyer` process for the entire route (101–152 ms measured).
4. **Spawning processes while airborne (RESOLVED):** zero `ros2 ...`, `px4-*`, or scripts between 5 s pre-arm and post-disarm (§22, §25, §28).
5. **Orphan nodes and bridges:** a second `parameter_bridge` doubles scan rate to 20 Hz; `trap EXIT` without `HUP INT TERM` leaves `gz sim -s` alive ([`ERROR_LOG.md`](ERROR_LOG.md) §4, §14, §18).
6. **PX4 uXRCE client (§23, open):** crashed twice at 11 s with a > 30 h-old DDS agent; always start a fresh agent and simulation before flying.
7. **QGC as single point of failure (§19, §21):** close Brave during flights; if QGC stalls > 0.5 s, PX4 lands wherever it is.

---

## 9. Recommended Experiments

1. **Disable the ground filter:** `ros2 launch drone_slam_nav fita5.launch.py ground_filter:=false` and measure stop errors with `odom_monitor` (prediction: jumps from ~0.1 m to 0.5–1.4 m).
2. **Lower voxel size during turns:** replay a rosbag with `live:=false voxel_size:=0.3` and observe the yaw jump from ray-grid locking.
3. **Inspect arrival intervals of a flight:** open `vols_fita5/ev_v2c.csv` in NumPy and compute `np.diff(arribada_us)/1000.0` during the armed segment vs. the post-landing spike at `+5.6 s` (`~202 ms`).
4. **Evaluate initial heading error impact:** compute $d\cdot\sin(\theta)$ for $\theta = 0.5^\circ,\ 1.0^\circ,\ 1.5^\circ$ at $d = 8.55\text{ m}$ (`v2`) and compare with the Procrustes decomposition in §4.3.
