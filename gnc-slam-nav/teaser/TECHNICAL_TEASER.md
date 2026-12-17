> **Language:** **English** | [Català](ca/TEASER_ATLAS_DRON_SLAM_NAV.md)

# Technical Teaser for Atlas — Autonomous UAV in Degraded Environments (SLAM, 3D Navigation, and GPS-Denied Resilience)

> **Author:** Jofre Lázaro · **Stack:** Ubuntu 24.04 · ROS 2 Jazzy · Gazebo Harmonic 8.15 · PX4 Autopilot `release/1.18` (C++) · Micro-XRCE-DDS v2.4.3 · KISS-ICP v1.3.0
> **Verification:** 610 unit tests (0 failures), 63 entries in [`ERROR_LOG.md`](../docs/ERROR_LOG.md), strict *Reality / Brain / Judge* separation, and validated flights with metrics measured against ground truth.

---

## 0. Starting Point: From the `codi_a_transformar.txt` Prototype to a Real Flight Stack

The project began as a single monolithic 516-line Python/NumPy/Matplotlib script written for Jupyter (`codi_a_transformar.txt`):
- It simulated a 2D wheeled mobile robot inside a $10 \times 10\text{ m}$ grid ($0.1\text{ m/cell}$).
- It combined a **2D EKF** ($\mu = [x, y, \theta]^\top$) against point beacons, a **2D log-odds occupancy grid**, and an 8-connected **A\* planner**, all executed synchronously in a single loop.
- Auditing the script uncovered and fixed 3 structural bugs: an infinite loop in A\* when no path existed, treating unknown space ($p = 0.5$) as a wall, and data leakage in the EKF Jacobians (evaluated using the true heading instead of the estimated $\mu_2$).

**What changes when moving to a real-time 6-DoF UAV?**
1. Real 3D dynamics with gravity, inertia, roll/pitch, and motor control inside the **PX4 SITL** autopilot on an `x500` (~2 kg) quadrotor.
2. Distributed execution across **20–21 processes** (asynchronous ROS 2 nodes, multiple clocks, `BEST_EFFORT`/`TRANSIENT_LOCAL` QoS, real latencies).
3. **Strict 3-layer isolated architecture:** *Reality* (Gazebo/sensors) $\rightarrow$ *Brain* (never reads `/ground_truth`) $\rightarrow$ *Judge* (measures true error, obstacle clearance, and statistical consistency).

---

## 1. Milestone 1 — Offboard Control, ENU/NED Frames, and Algorithmic Core

- **Capture:** [`01_fita1_gazebo_baylands_x500.png`](01_fita1_gazebo_baylands_x500.png) — `x500_depth_0` quadrotor in the `baylands` world inside Gazebo Harmonic connected to PX4 and QGroundControl.
- **Mathematics:** Explicit, isolated conversion between the **ENU** frame (ROS 2/Gazebo: X=East, Y=North, Z=Up) and **NED** frame (PX4: X=North, Y=East, Z=Down):
  $$(x, y, z)_{\text{NED}} = (y, x, -z)_{\text{ENU}}, \qquad \psi_{\text{NED}} = \operatorname{wrap}\!\left(\frac{\pi}{2} - \psi_{\text{ENU}}\right)$$
- **How the programs work:** `Gazebo` $\leftrightarrow$ `PX4 SITL` $\leftrightarrow$ `MicroXRCEAgent` (UDP 8888) $\leftrightarrow$ ROS 2 Offboard node publishing `OffboardControlMode` and `TrajectorySetpoint` at 10–20 Hz in NED.
- **Relation to `codi_a_transformar.txt`:** The monolith is decomposed into tested pure modules (`frames.py`, `ekf.py`, `grid_map.py`, `planner.py` using `heapq` $O(N\log N)$), and real UAV control is validated.
- **Measured figures:** Flight validated to $(3.0,\ 2.0,\ 2.0)\text{ m}$ ENU; Jacobians numerically verified to $< 10^{-5}$; EKF convergence $< 0.10\text{ m}$ from $\Sigma_0 = 500 I$.
- **Transfer to real hardware:** The uXRCE-DDS bridge, ENU$\leftrightarrow$NED conversions, and Offboard state machine are **100 % identical** on a real Pixhawk (only UDP localhost changes to UART/Ethernet).

---

## 2. Milestone 2 — 2D EKF Localization, Reality/Brain Separation, and NEES Consistency

- **Captures:**
  - [`02_fita2_gazebo_balises.png`](02_fita2_gazebo_balises.png) — `x500_depth_0` UAV surrounded by 4 cylindrical beacons at $(\pm 6, \pm 6)\text{ m}$.
  - [`02_fita2_rviz_ekf.png`](02_fita2_rviz_ekf.png) — RViz2 showing the 4 beacons, the true pose (green), and the EKF-estimated pose (blue) overlaid.
- **Mathematics:**
  - EKF prediction at 10 Hz with random-walk process noise $R_t = \operatorname{diag}(q_{xy}^2, q_{xy}^2, q_\theta^2)\Delta t$:
    $$\bar{\Sigma}_t = G_t \Sigma_{t-1} G_t^\top + V_t M_t V_t^\top + R_t$$
  - Range-bearing $(r, \varphi)$ update at 5 Hz ($\sigma_r = 0.05\text{ m}$, $\sigma_\varphi = 1^\circ$). Adapted to UAV dynamics (odometry reversal when $|\delta_{\text{rot1}}| > 90^\circ$, and using yaw increments to avoid initial magnetometer bias).
  - **Statistical consistency (judge):** $\text{NEES}_t = e_t^\top \Sigma_t^{-1} e_t \sim \chi^2_3$ (expected value $3.0$; 95 % below $7.815$).
- **How the programs work:** `ground_truth` (50 Hz) $\rightarrow$ `beacon_sensor` (5 Hz, adds noise) $\rightarrow$ `ekf_node` (reads PX4 + beacons, never ground truth, publishes `/ekf/pose` at 15 Hz) $\rightarrow$ `ekf_monitor` (judge).
- **Relation to `codi_a_transformar.txt`:** Runs the original `ekf.py` (fixed and adapted for a quadrotor) in real time on a physically flying UAV with zero data leakage.
- **Measured figures:** **3.7 cm xy RMS** error, **0.43° yaw RMS**, **mean NEES 2.87** (**95.4 %** within the 95 % confidence interval).

---

## 3. Milestones 3 and 4 — 2D Occupancy Grid Mapping with Depth Camera and Autonomous A\* Navigation

- **Capture:** [`04_fita4_rviz_astar_2d.png`](04_fita4_rviz_astar_2d.png) — Real autonomous flight (goal `(8.5, 8.5)` behind column `[0] beacon_0` starting from an empty map): shows the white (free) 2D map, the black arc of the column detected by the depth camera, and both the true (green) and EKF (blue) trajectories skirting the obstacle with safety margin.
- **Mathematics:**
  - **Roll/pitch-leveled 2.5D projection (`depth_scan.py`):** applies camera$\rightarrow$body extrinsics and compensates PX4 roll/pitch ($p_{\text{level}} = R_y(\theta) R_x(\phi) p_{\text{body}}$) so the ground does not appear as a wall when tilting. Projects the slice $z \in [-0.5, +0.5]\text{ m}$ into **140 rays** spaced by $0.5^\circ$ (range 0.3–8.0 m).
  - **Log-odds map (`grid_map.py`):** $l = \ln\frac{p}{1-p} \in [-10, +10]$ ($+1.73$ hit, $-1.73$ free).
  - **Inflation + A\* + pure pursuit:** morphological dilation of radius **$r = 0.90\text{ m}$** (UAV radius to prop tip = $0.386\text{ m}$ + margin for partially seen obstacles), 8-neighbor A\* with cost $c = d(1 + 5p)$, string-pulling simplification (Amanatides-Woo), and safety rule **`clear_ahead = 2.0 m`** (never enters unknown space, compensating up to ~3 s of perception$\rightarrow$planner latency).
- **How the programs work:** `/depth_camera/points` (640×480 at 29 Hz $\approx$ 210 MB/s) $\rightarrow$ `mapper` (2 Hz, publishes 300×300 `/map` at 1 Hz) $\rightarrow$ `planner_node` (1 Hz, `/map_inflated` + `/plan`) $\rightarrow$ `path_follower` (20 Hz Offboard) + `nav_monitor` (judge).
- **Relation to `codi_a_transformar.txt`:** Directly reuses `GridMap2D` and `A_star` from the original code, now fed by a real 3D depth camera and protected with inflation, string-pulling, and `clear_ahead`.
- **Measured figures:**
  - Milestone 3 mapping: **54 occupied cells**, all on the 4 columns (measured radius 0.24–0.31 m vs. 0.30 m true), **0 false positives**.
  - Milestone 4 navigation (flight shown in capture): minimum distance to obstacle surface **0.95 m** (prop-tip clearance **+0.57 m**), arrival within **0.03 m** of goal, EKF **2.7 cm RMS**, **NEES 2.08**.
- **Transfer to real hardware:** Geometry equivalent to a Luxonis OAK-D Lite (`depthimage_to_laserscan`). **Key difference:** Gazebo's depth camera is noiseless; on real stereo cameras $\sigma_z = \frac{z^2}{fb}\sigma_d$ grows quadratically (20–50 cm at 8 m) and suffers from textureless walls or backlighting, making log-odds accumulation and temporal filtering essential.

---

## 4. Milestone 5a — 100 % GPS-Denied Navigation (3D LiDAR + KISS-ICP + PX4 EKF2 C++)

- **Captures:**
  - [`05_fita5a_gazebo_zona_combat.png`](05_fita5a_gazebo_zona_combat.png) — Custom `x500_lidar3d_0` model (16×360 3D LiDAR at 10 Hz) inside a "combat zone" of 15 asymmetric obstacles (98 boxes, including the `hesco_w` barrier and `building_frame_e` with a concrete slab at 3.4 m).
  - [`05_fita5a_rviz_lidar_sense_gps.png`](05_fita5a_rviz_lidar_sense_gps.png) — RViz2 showing the live 3D map built while the UAV operates 100 % GPS-denied (`cs_gnss_pos = False`, `cs_ev_pos = True`).
- **Mathematics:**
  - **Leveled ground filter (`ground_filter`):** rotates the point cloud by PX4 roll/pitch and cuts $z_{\text{level}} > -1.0\text{ m}$ (without this, pitching tilts the ground upward and ICP anchors to it: 0.5–1.4 m error).
  - **Pre-stabilization + KISS-ICP v1.3.0 (`voxel_size = 1.0 m`):** $p_S = R_{SL} p_L$; the 1.0 m voxel eliminates snapping to the $1^\circ$ angular beam grid during yaw turns (from $+76^\circ$ at 0.15 m and $-6.4^\circ$ at 0.3 m down to $\le 0.34^\circ$).
  - **Loose coupling into PX4 EKF2 (`EKF2_EV_CTRL=9`):** the LiDAR pose is transformed ENU$\rightarrow$NED, anchored to `map` ($T_{\text{map}\leftarrow\text{body}} = T_{\text{map}\leftarrow\text{odom}} T_{\text{kiss}} T_{\text{bl}}^{-1}$; before fixing the $22^\circ$ magnetic declination mismatch, 52 % of EV measurements were rejected—reduced to 0 %), and injected as External Vision at 10 Hz into PX4's industrial EKF2 (maximum gap $< 400\text{ ms}$; a new DDS SHM process can stall vision for 260–430 ms, and a QGC silence $> 0.5\text{ s}$ forces `Land`). Initial anchoring relies on the ground magnetometer ($0.52^\circ$ RMS, ~9 cm per 10 m).
- **How the programs work:** `/lidar3d/points` (10 Hz, 1.8 MB/s) $\rightarrow$ `ground_filter` (1–2 ms) $\rightarrow$ `lidar_stabilizer` $\rightarrow$ `kiss_icp_node` (p50 5.3 ms / p95 6.8 ms) $\rightarrow$ `ev_publisher` $\rightarrow$ `/fmu/in/vehicle_visual_odometry` $\rightarrow$ **PX4 EKF2 C++** $\rightarrow$ `/px4/pose`. Independent judges: `odom_monitor`, `ev_monitor`, `nav_monitor`, and `vigilant` (commands automatic landing if error $> 1.0\text{ m}$).
- **Relation to `codi_a_transformar.txt`:** Permanently retires the simulated beacons and toy 2D EKF: state estimation moves into PX4's C++ EKF2 fed by a 3D LiDAR.
- **Measured figures:**
  - Full Route E flight (`v2c`, 8/8 waypoints, 48.7 m actual over 43.4 m planned, 0 % GPS): `vigilant` **0.083 m RMS** (max **0.235 m**), altitude error **0.082 m**, max vision interval **120–123 ms**, **0/1,556 EV measurements rejected** (`v2c`; earlier flight `epica` was 0/1,629), 0 failsafes.
  - *Verified honest physical limit:* in flat open terrain without obstacles, KISS-ICP drifts **3.7–4.8 m over 39 m** (only 7 % vertical rays); with the 15 obstacles, vertical rays rise to 43.8 % and error drops to centimeters.
- **Transfer to real hardware:** The architecture (Ouster/Livox + Jetson Orin + KISS-ICP + uXRCE-DDS + Pixhawk EKF2) is directly industrial-grade. On a real UAV, hardware clock synchronization (**PTP/PPS**), extrinsic calibration $T_{\text{bl}}$, intra-scan motion deskewing (Gazebo captures instantaneously), and IMU vibration damping must be added.

---

## 5. Milestone 5b — Live GPS Attacks, Statistical FDIR, and Failsafe-Free Switchover

- **Capture:** [`06_fita5b_grafica_fdir_atacs_gps.png`](06_fita5b_grafica_fdir_atacs_gps.png) — Real data from 4 complete flights (Route E, 8/8 waypoints) subjected to live GPS attacks (jamming, $+10\text{ m}$ step spoofing, $+3.5\text{ m}$ sub-gate step spoofing, and $0.40\text{ m/s}$ "boiling frog" slow drift).
- **Mathematics (`fdir_core.py`):**
  - Time-synchronized GPS$-$LiDAR residual with slow-trend removal (detrending over $[t-6,\ t-1.5]\text{ s}$): $\tilde{\mathbf{r}}(t) = \mathbf{r}(t) - \overline{\mathbf{r}}$.
  - **NIS** statistic ($\chi^2_2$, $\sigma_r = 0.15\text{ m}$): $\text{NIS} = \frac{\tilde{r}_N^2 + \tilde{r}_E^2}{\sigma_r^2}$ (thresholds: $5.99$ suspect, $8.0$ drift, $18.42$ step).
  - **4 time-based rules:** `R1_GAP` (dropout $\ge 0.30\text{ s}$), `R2_SALT` ($\text{NIS}>18.42$ for $0.25\text{ s}$), `R3_DERIVA` (trimmed mean over $1.0\text{ s} > 8.0$), and `R4_ABSOLUT` ($\|\mathbf{r}_{\text{raw}}\| > 0.75\text{ m}$ for $1.0\text{ s}$).
  - **Bias-free isolation:** native PX4 command `43006` (disables GPS in EKF2) $\rightarrow$ ACK (4–5 ms) $\rightarrow$ +30 ms $\rightarrow$ opens `/fdir/ev_gate` (prevents EKF2 from absorbing spoofer bias before GPS is cut off).
- **How the programs work:** The UAV flies on healthy GPS while LiDAR runs in hot standby (`/ev/shadow_odometry`). `gps_attacker` injects the attack on `/navsat_raw`; `fdir_node` (10 Hz) runs the state machine (`NOMINAL` $\rightarrow$ `SOSPITA` $\rightarrow$ `ALARMA_GPS` $\rightarrow$ `ISOLAT` $\rightarrow$ `RECUPERAT_SENSE_GPS`).
- **Relation to `codi_a_transformar.txt`:** Aerospace-grade integrity and resilience layer (FDIR) absent from the original code: manages redundancy between global (GNSS) and local autonomous (LiDAR) navigation.
- **Measured figures (all 4 attacks complete 8/8 waypoints with 0 failsafes and 100 % `xy_valid`):**
  - **Healthy control:** **0 false alarms / 0 false suspects**; max error 0.135–0.158 m.
  - **Jamming:** alarm **+256 ms**, EKF2 on LiDAR **+565 ms**, max error **0.227 m**.
  - **+10 m step:** alarm **+307 ms**, EKF2 on LiDAR **+638 ms**, max error **0.363 m**.
  - **+3.5 m sub-gate step:** EKF2 alone **swallows 9/9 samples** (gate $\approx 4.5\text{ m}$), but FDIR isolates it in **+327 ms** (vision **+674 ms**), max error **0.377 m**.
  - **Boiling frog (0.40 m/s):** alarm **+1,465 ms**, vision **+1,796 ms**, max error **0.729 m** (drops to 0.104 m within 2 s).
- **Transfer to real hardware:** The $\chi^2$ tests, isolate-before-open sequence, and PX4 command `43006` are directly applicable. **Honest limitation:** Gazebo simulates PVT solutions rather than RF signals (multipath, C/N0, correlators); on a real receiver `gps_delay_s` rises from 0 to ~0.11 s, and hours of flight testing would be needed to certify the false-positive rate.

---

## 6. Milestone 5c — True 3D GPS-Denied Navigation and 1D Laser Altimeter

- **Capture:** [`07_fita5c_rviz_vol3d_hesco.png`](07_fita5c_rviz_vol3d_hesco.png) — Live 3D GPS-denied flight (`c2`): the UAV takes off, builds the 3D voxel map, **flies over the `hesco_w` wall (2.20 m tall) up to 3.24 m**, descends on the far side, and lands autonomously (true green and estimated orange trajectories nearly overlapping).
- **Mathematics:**
  - **Downward 1D laser altimeter (50 Hz, `EKF2_RNG_CTRL=1`):** restores PX4's realistic barometric ground-effect deadzone (`EKF2_GND_EFF_DZ=4`) without losing low-altitude height accuracy.
  - **3D map (`VoxelMap3D`):** dense NumPy grid $144 \times 144 \times 32$ at **$0.25\text{ m}$** ($36 \times 36 \times 8\text{ m}$, 663,552 voxels = 2.65 MB in `float32`, fits inside L3 cache). OctoMap log-odds ($+1.7$ / $-0.4$, clamped to $[-2.0, +3.5]$).
  - **Separable cylindrical inflation:** $R_{xy} = 0.90\text{ m}$ (4 voxels) $\times$ $R_z = 1.0\text{ m}$ (`maximum_filter1d` in Z + `cv2.dilate` in XY in **3.8 ms** vs. 80.5 ms for a 3D Euclidean distance transform).
  - **3D planner (`planner_3d.py`):** 2-pass 26-neighbor Weighted A\* (60 ms budget), cost $c = \sqrt{\Delta x^2 + \Delta y^2 + (w_z\Delta z)^2}(1 + 3p)$ ($w_z = 1.4$), **exact 3D octile heuristic**, 3D Amanatides-Woo string-pulling + **verified cubic B-spline** sampled every 6.25 cm (0.66 ms).
- **How the programs work:** Milestone 5a estimator (+ 50 Hz 1D laser) $\rightarrow$ `mapper_3d` (2 Hz, optimized with `raw=True` + `EventsExecutor` dropping CPU from 13.1 % to **4.47 %**) $\rightarrow$ `planner_3d_node` (`nice -n 5`, p95 57.9 ms) $\rightarrow$ `path_follower_3d` (20 Hz, includes 2 m 3D `clear_ahead` and `clear_column_below` using the 1D laser: 0 triggers in `c2`/`c3`, 7 triggers in flight during incomplete `c4`).
- **Relation to `codi_a_transformar.txt`:** Full 3D evolution of `GridMap2D` and `A_star`, replacing the 2D grid and planar A\* with a 3D voxel volume, 3D octile heuristic, cylindrical inflation, and smooth B-spline curves.
- **Measured figures:**
  - **Flight `c2` (`hesco_w` overflight, executed for this capture):** PX4 vs. truth **0.072 m RMS** (max **0.176 m**), KISS-ICP **0.038 m RMS / 0.20° yaw**, max altitude **3.24 m** z ENU over the 2.20 m wall, true minimum surface clearance **0.89 m** (prop-tip margin **+0.51 m**), landed within **0.19 m** of the effective goal (**0.92 m** xy from requested), **0/1,026 EV measurements rejected**, 0 failsafes. *Open limit (§63):* in 2/3 repeats (`c2m` and `c2n`), despite reaching 0.19–0.20 m of the effective goal, the effective goal jumps across 8 cells in 85 s and the follower checks for an empty `/plan` before `land_after`, landing via stall (`ENCALLAT`).
  - **Official flight `c3` (underflight beneath the 3.40 m `building_frame_e` slab with the exact same code):** max altitude **1.77 m**, `vigilant` **0.098 m RMS** (max 0.208 m), true min clearance **1.21 m**, landed within **0.20 m** of the effective goal.
- **Transfer to real hardware:** 1D laser rangefinder (Garmin LIDAR-Lite / Benewake TFmini), clamped log-odds voxel map, and 3D Weighted A\* are standard in aerial robotics. **Honest limitations:** fixed 36×36×8 m grid (long missions need a rolling grid), $\pm 15^\circ$ LiDAR vertical blind cone (real indoor missions use $\ge 90^\circ$ vertical FoV LiDARs or wide-angle depth cameras), and on an onboard computer the 50–200 Hz nodes should be migrated to C++.

---

## 7. Milestone 5d (Closed, commit `6b80377`) — Volumetric Smoke + 77 GHz mmWave Radar + Doppler + 2-Layer Fusion

- **Capture:** [`08_fita5d_rviz_fum_radar_fusio.png`](08_fita5d_rviz_fum_radar_fusio.png) — `sector_hesco` scenario in RViz2: shows the **translucent volumetric smoke cloud**, the **77 GHz mmWave radar FoV frustum** in cyan, radar-confirmed voxels, and the fused 3D map with the active 3D plan.
- **Mathematics:**
  - **Volumetric smoke (`smoke_core.py`):** double-path Beer-Lambert extinction $T = e^{-2\int \beta\,\mathrm{d}t}$ (Koschmieder visibility $V \approx 3.912/\beta_0$), generating low-intensity phantom backscatter ($I \in [8, 28]$ vs. solid returns $I_0 \in [180, 220]$) on the 905 nm LiDAR.
  - **77 GHz mmWave radar ($\lambda = 3.9\text{ mm}$, $5^\circ\times 10^\circ$ cells) + Doppler ego-velocity (`mmwave_core.py`, `doppler_ego.py`):** penetrates smoke ($\lambda \gg 1\,\mu\text{m}$); estimates UAV velocity from a single scan by solving $-D\mathbf{v} = \mathbf{v}_r$ via **RANSAC (40 triplets) + least squares** (Kellner 2013 / Doer & Trommer 2020).
  - **2-layer Bayesian fusion (`sensor_fusion_3d.py`):** physical dilemma—filtering smoke without radar erases the real wall (`131 → 31` voxels of `hesco_w`), whereas raw radar produces **385 voxels** of false ground echoes ($> 8\text{ m}$) and seals the narrow **2.6 m** passage through `building_frame_e`. Fusion keeps $L_{\text{lidar}}$ and $L_{\text{radar}}$ separate, applies radar **ray-clearing** on suspect voxels, and enforces a **clean-LiDAR veto**.
- **How the programs work:** `/lidar3d/points` $\rightarrow$ `smoke_sim_node` (degrades point cloud) $\rightarrow$ KISS-ICP and `mapper_3d`; in parallel `/lidar3d/points` (raw) $\rightarrow$ `mmwave_radar_node` $\rightarrow$ `doppler_ego_node` and `mapper_3d` $\rightarrow$ the exact same Milestone 5c `planner_3d_node` and `path_follower_3d` untouched.
- **Relation to `codi_a_transformar.txt`:** Culmination of the original occupancy grid: evolves from a 2D map with an ideal sensor to 3D multi-sensor fusion in optically degraded environments.
- **Measured figures (Phases 36–41 closed, 610 tests, audit §61):**
  - **Official flight `d1` (10/10 criteria, routing around the south of `hesco_w`):** `vigilant` **8.5 cm RMS** (`0.085 m`), true min clearance **0.86 m**, backscatter up to **6.9 %**, dropped returns **17.3 %**, radar **43–59** detections, Doppler $\sigma_{xy}$ = **0.013–0.018 m/s** (offline **0.03 m/s**), smoke p50 **1.85–2.23 ms** (callback **2.65–3.11 ms**), radar CPU **1.85–2.01 %**.
  - **Offline experiment `d2` (360° smoke over 14.9 m):** KISS-ICP drifts **7.14 m** RMS; integrated Doppler with true heading maintains **0.106–0.120 m** RMS (`EvCtrl::VEL` not yet wired into EKF2).
  - **Offline A/B comparison (`sector_hesco`, Phase 38a stationary UAV):**
    - **A (LiDAR only):** **509 phantom-wall voxels**, compromised path at **0.55 m** from `hesco_w` ($< 0.90\text{ m}$).
    - **B (LiDAR + 77 GHz radar fusion):** **32 phantoms** ($-94\,\%$), `hesco_w` **123/131 voxels**, safe path at **0.93 m**, A\* **31–49 ms**, `mapper_3d` CPU **5.74 %**. *Live-flight transient (§62):* `/plan` evolves from **0.25 m** (`t* = 62 s`) → **0.33 m** → **0.93 m** → **1.05 m** (`t* = 72 s`) → **1.12 m**, with true UAV minimum clearance **1.08 m**.
- **Transfer to real hardware:** The algorithms (Beer-Lambert, RANSAC+LSQ Doppler, 2-layer fusion with precise-sensor veto) are directly applicable to an onboard radar such as the **TI IWR6843AOP** (~30 g, $< 2\text{ W}$). **Technical honesty:** smoke is programmatic and static (no CFD or rotor downwash), radar is a geometric $5^\circ\times 10^\circ$ emulation (no EM wave propagation or multipath), `d1` routes south of `hesco_w`, and `d2` is offline.

---

## 8. Executive Summary of Measured Metrics

| Milestone | Demonstrated Capability | Measured Error / Accuracy | Safety / Real-Time Performance | Status |
| :--- | :--- | :--- | :--- | :--- |
| **1** | PX4 Offboard + ENU/NED + pure core | Convergence $< 0.10\text{ m}$ | 10–20 Hz Offboard | Closed |
| **2** | Reality/Brain 2D EKF + NEES | **3.7 cm RMS**, yaw **0.43°**, NEES **2.87** | 95.4 % inside 95 % CI | Closed |
| **3–4** | 2D depth map + autonomous A\* | **0 false positives**, EKF **2.7 cm RMS** | Min **0.95 m** to obstacle (+0.57 m) | Closed |
| **5a** | 100 % GPS-denied flight (LiDAR + EKF2) | **8.3 cm RMS** (max 23.5 cm) over 48.7 m actual (43.4 m planned) | 0/1,556 EV (`v2c`; 0/1,629 `epica`), 0 failsafes | Closed |
| **5b** | FDIR vs. 4 live GPS attacks in flight | Max **0.23–0.73 m**; **0 false alarms** | Switchover **0.57–1.80 s**, 0 failsafes | Closed |
| **5c** | GPS-denied 3D navigation + 1D laser | **7.2 cm RMS** (`c2`), **9.8 cm RMS** (`c3`) | Clears 2.2 m wall / passes under 3.4 m slab | Closed |
| **5d** | Smoke + 77 GHz radar + Doppler + fusion | `d1` **8.5 cm RMS**; phantoms **509 $\rightarrow$ 32** (38a) / **1,050 $\rightarrow$ 243** (G3); `d2` offline **7.14 $\rightarrow$ 0.11 m** | A\* **31–49 ms**, CPU **5.74 %**, Doppler **0.03 m/s** | Closed (`6b80377`) |
