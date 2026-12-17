> **Language:** **English** | [Català](ca/EXPLICACIO_FITA_5C.md)

# Milestone 5 Engineering Guide (Part 5c): Downward Rangefinder and GPS-Denied 3D Navigation

This guide does not walk through the Python code line by line. It explains **which processes are running, how data flows between them (over which transport, at what rate, with what QoS, and on which clock)** and **what equations and design decisions** sit behind every component. Every number is tagged with its provenance: **measured** (in a bench test or flight on December 8, 2026), **calculated** (here or by unit tests), or **not measured**. Full investigations, including rejected hypotheses, live in [ERROR_LOG.md](ERROR_LOG.md) §40–§45; the plan lives in `PLA_FITA_5C.md`.

**Guide status:** Part A = Phase 32 (downward rangefinder, flight `c1`), Part B = Phase 33 (3D occupancy map), Part C = Phase 34 (3D planner), and Part D = Phase 35 (3D path follower, flights `c2` and `c3`), all complete. Milestone 5c complete (P35 code at commit `033b9bf`). P35 investigations: [ERROR_LOG.md](ERROR_LOG.md) §46–§52.

> **Phase 32 results (flight `c1`, GPS-denied, Dec 8, 2026 16:27):**
> - A 1-beam downward-pointing laser rangefinder restores the **real** ground-effect deadzone (`EKF2_GND_EFF_DZ = 4`), eliminating the simulation workaround (`= 0`) from 5a.
> - Flight `c1`: **10/10 criteria**. Max PX4 − ground-truth altitude error **0.247 m** (limit 0.25 m; previously, with `DZ = 4` and no rangefinder, **−1.65 m**), max horizontal error 0.117 m, 0 failsafes.
> - Ground effect turns off during takeoff (between 0.31 and 0.84 m), and the rangefinder fuses into EKF2 with 1,907 fused samples and 0 rejections.

> **Phase 33 results (ground test 5a, drone disarmed, GPS-denied, Dec 8, 2026):**
> - Map of **144 × 144 × 32 voxels at 0.25 m resolution** (36 × 36 × 8 m) built from 3D LiDAR and EKF2 pose, **twice per second**.
> - One sweep (2,380 rays) integrates in **8.4–10.5 ms** on average (measured in the node). In unit tests, 2,500 rays take **5.7 ms** and safety inflation takes **3.8 ms** (measured).
> - The node uses **4.47% of one CPU core** (measured over 160 s; criterion < 5%). The 1st version used 13.1% due to ROS 2 overhead, not the map itself (§3).
> - Vision keeps reaching PX4 with no dropouts: max interval **115.2 ms** over 180 s (criterion < 150 ms).
> - **All 15 real obstacles appear.** The `building_frame_e` roof slab (3.4 m) does not, purely due to sensor geometry (§5).

> **Phase 34 results (unit tests + ground test 7a, drone disarmed, GPS-denied, Dec 8, 2026):**
> - 3D path on the voxel map: 26-connected Weighted A* in **2 passes** + 3D line-of-sight pruning + collision-verified B-spline, sampled every ~0.4 m.
> - Flies over `hesco_w` at **z 3.12–3.14 m** (true top 2.20 m) and passes under the `building_frame_e` slab at **z 1.9–2.1 m**, between the pillars (measured in 7a; the slab itself only on the synthetic test map).
> - Planning time with the full stack running: **p95 57.9 ms** (criterion < 60 ms; median 20.2 ms, though the distribution is bimodal: ~6 ms in known space and ~51 ms in unknown space).
> - Node CPU **3.48%** replanning every 2 s; vision to PX4 remains dropout-free (max interval **118 ms**).
> - **Key lesson:** the planner only avoids what the map knows. From the ground the map is **~95% unknown**, and a path can end up **0.30 m** from an unseen wall (§C.6).

> **Phase 35 results (flights `c2` and `c3`, GPS-denied, night of Dec 8–9, 2026):**
> - 3D path follower (`path_follower_3d`) + `fita5c_nav3d` launch: the full 5c stack flies autonomously from start to goal, GPS-denied.
> - `c2` (3rd attempt) **10/10**: flies over `hesco_w` (2.20 m) at **3.17–3.19 m** true altitude; `c3` (1st attempt) **10/10**: flies **under** the 3.40 m slab at **1.77 m** maximum. Gazebo absolute ENU altitudes; relative to arming height they are 0.10 m higher (D.8).
> - Criterion 1 measured against the **effective goal** (last `/plan` point): **0.19 m** (`c2`) and **0.20 m** (`c3`). Against the **requested** goal: 0.92 m xy (`c2`) and 1.33 m 3D (`c3`) (D.7).
> - 4 decisions taken overnight without the user (D.14). One of them, the rangefinder free column (`clear_column_below`), never triggered in these flights; **it did trigger in an extra flight (`c4`, Dec 9 afternoon: 7 times)**, though that flight did not reach the goal (D.6, D.15).

---

# Part A — Phase 32: Downward Rangefinder and Real Ground Effect

## A.0 Quick Answers

- **"What problem does it solve?"** In 5a, without GPS, altitude depended on the barometer. When propeller downwash hits the ground, local static pressure changes and the barometer "lies" (**ground effect**). PX4 knows this and, near the ground, ignores the barometer inside a **4 m** deadzone (`EKF2_GND_EFF_DZ`). Without another sensor, in flight `b7c` EKF2 believed it was at **1.98 m** while the drone was at **0.47 m**: a **−1.65 m** error for 10 s (measured, [ERROR_LOG.md](ERROR_LOG.md) §26). Milestone 5a masked this by setting the deadzone to 0, which cannot be done on a real aircraft.
- **"What was added?"** A **1-beam downward-pointing laser rangefinder**, like those carried by real UAVs for landing. It measures distance to the ground 50 times per second with noise σ = 0.01 m (configured in the model).
- **"And what does that change?"** With a valid distance-to-bottom estimate, PX4 knows when it is genuinely close to the ground: ground effect only activates below **0.5 m** (`EKF2_GND_MAX_HGT`), instead of blindly holding for 10 s.
- **"Does the laser control altitude directly?"** No. The primary altitude reference remains the barometer (`EKF2_HGT_REF = 0`). The laser anchors altitude only near the ground and at low speed, while in cruise it only updates the **terrain height state** (§A.3). That way, flying over a 2.2 m wall does not make the drone "jump" up by 2.2 m.

## A.1 Processes and Data Path

No new ROS 2 node is introduced: everything happens inside Gazebo and PX4. What changes is the **airframe model** (`x500_lidar3d_rng`, which is 5a's `x500_lidar3d` plus the rangefinder) and the **parameter profile** (`PX4_PARAMS=sense_gps_rng`).

```
Gazebo: sensor "lidar" (gpu_lidar 1×1, 50 Hz) on link "lidar_sensor_link"
   │  gz.msgs.LaserScan on /world/baylands/model/x500_lidar3d_0/link/lidar_sensor_link/sensor/lidar/scan
   ▼
PX4 GZBridge (SIM_GZ_EN_LIDAR = 1) ── reads ranges[0] and orientation ──► uORB distance_sensor
   ▼
EKF2 (only if orientation = 25 = "downward") ──► altitude, terrain state, ground effect
   ▼
ROS 2: /fmu/out/vehicle_local_position_v1 (dist_bottom, dist_bottom_valid)
       /fmu/out/estimator_status_flags     (cs_rng_hgt, cs_rng_terrain, cs_gnd_effect, cs_rng_fault)
```

- **`/fmu/out/distance_sensor` does not exist** on the PX4 1.18 DDS bridge (only the input `/fmu/in/distance_sensor` exists). From ROS 2, the rangefinder is observed indirectly via `dist_bottom` (EKF2's estimated height above terrain) and the `cs_rng_*` flags.
- **Rates:** rangefinder 50 Hz (configured; **not measured** in ROS 2 because it is not bridged out); `vehicle_local_position` ~50 Hz and `estimator_status_flags` ~5 Hz (per plan, **not measured** in this phase).
- **Mandatory names:** `GZBridge` specifically looks for a link named `lidar_sensor_link` containing a sensor named `lidar`. This does not collide with the 3D LiDAR, which is named `lidar3d_link` / `lidar3d`.

## A.2 The Orientation Pitfall ([ERROR_LOG.md](ERROR_LOG.md) §40)

EKF2 **only** uses the sensor if `distance_sensor.orientation == 25` (*downward*). Any other value is silently ignored. `GZBridge` assigns 25 only if the orientation received from Gazebo matches $q_{down} = (w\,0;\ x\,1;\ y\,0;\ z\,0)$ within tolerance **0.03**.

- **How it is set in the model:** the link is pitched **+90°** (`0 0 -0.05 0 1.570796 0`: the sensor X axis, which is the beam direction, points straight down) and the sensor has **roll 3.14**. It must be 3.14 and **not 3.141593**: the latter exceeds π, so Gazebo wraps it to −π and outputs $q_x = -1$ (verified with `gz sdf -p`, plan §1.1).
- **The false alarm:** composing the two rotations yields (0; 0.707; 0; −0.707) (calculated), which does **not** match `q_down`. Before changing anything, we **measured** the actual message: Gazebo sends the sensor orientation **relative to its parent link**, i.e., only the roll 3.14 → **(w 0.0008; x 1.0)** (measured). PX4 set `orientation 25`. Lesson: inspect the live message before "fixing" a hand calculation.
- **On a real drone**, sensor orientation is configured via a parameter (`SENS_*_ROT`), not inferred from a message.

## A.3 How EKF2 Uses the Rangefinder (Plan §1.2, Read from PX4 Source)

Three candidate configurations of `EKF2_RNG_CTRL` and height reference:

| Configuration | Behavior when flying over `hesco_w` (2.2 m) | Verdict |
|---|---|---|
| 100% rangefinder altitude (`EKF2_HGT_REF = 2`) | ground "rises" 2.2 m abruptly → drone thinks it dropped and **climbs 2.2 m** | rejected |
| Barometer + always-on rangefinder (`RNG_CTRL = 2`) | transient *z* kicks whenever the step passes EKF2's gate | suboptimal |
| **Barometer + conditional rangefinder (`RNG_CTRL = 1`)** | in cruise the laser only moves the **terrain state**; drone *z* is untouched | **selected** |

With `RNG_CTRL = 1`, the rangefinder fuses in two ways:
- **`rng_hgt` (anchoring altitude to the rangefinder):** only when height < **`A_HMAX` = 1.8 m** and speed < **`A_VMAX` = 0.5 m/s** — i.e., takeoff and landing. Also calibrates barometer bias.
- **`rng_terrain` (estimating terrain height):** whenever a valid reading exists. EKF2 maintains a terrain elevation state and computes $\text{dist\_bottom} = z_{drone} - z_{terrain}$. A wall underneath raises $z_{terrain}$ rather than pulling $z_{drone}$ down.

**Ground effect with and without rangefinder:**

$$\text{without laser: } gnd\_effect \text{ active up to } 10\text{ s after takeoff (masks errors up to 4 m)}$$
$$\text{with valid laser: } gnd\_effect = (\text{dist\_bottom} < 0.5\text{ m})$$

**Other source-code details:** kinematic consistency checking (`EKF2_RNG_K_GATE`) disables above 0.32 m/s horizontal speed, and `EKF2_RNG_FOG` (3 m) only rejects jumps larger than 6 m. Thus a 2.2 m step is absorbed as terrain rather than flagged as a fault.

**Parameters of the `sense_gps_rng` profile** (`scripts/px4_sense_gps_rng.env` = `px4_sense_gps.env` plus these overrides):

| Parameter | Value | Rationale |
|---|---|---|
| `EKF2_GND_EFF_DZ` | **4** | PX4 real-world default (5a set it to 0) |
| `EKF2_HGT_REF` | 0 | barometer is the primary height reference |
| `EKF2_RNG_CTRL` | 1 | conditional rangefinder aiding |
| `EKF2_RNG_A_HMAX` | 1.8 m | `rng_hgt` active only below this height |
| `EKF2_RNG_A_VMAX` | 0.5 m/s | `rng_hgt` active only at low speed |
| `EKF2_RNG_POS_Z` | 0.05 m | laser mounted 5 cm below `base_link` |

As in 5a, PX4's `rcS` applies `PX4_PARAM_NAME=value` on startup and **persists** it to `parameters.bson`. Reverted via `px4_tornar_gps.sh`, which also resets `EKF2_RNG_*` to defaults (`A_HMAX` 5, `A_VMAX` 1, `POS_Z` 0).

## A.4 Ground Test 2a (Drone Disarmed, Measured)

| Check | Measured | Meaning |
|---|---|---|
| `gz sdf -p` on model | valid | SDF is well-formed |
| `LaserScan` orientation | (w 0.0008; x 1.0) = `q_down` | PX4 will classify as downward |
| `distance_sensor` in PX4 | orientation **25**, 0.1865 m | EKF2 will accept it |
| `dist_bottom_valid` / `dist_bottom` | True / **0.228 m** | EKF2 knows height above ground |
| `dist_bottom_sensor_bitfield` | 1 | source is the rangefinder |
| `cs_rng_terrain` / `cs_rng_hgt` / `cs_rng_fault` | True / True / False | fusing, anchoring altitude on ground, no fault |

## A.5 Flight `c1` (Route `2,0 2,2,90 0,0`, 0.7 m/s, ulog `2026-12-08/16_25_42.ulg`)

| # | Criterion | Limit | Measured | |
|---|---|---|---|---|
| 1 | Waypoints and autonomous landing | `ATERRAT` | 3/3 waypoints, autonomous landing (final waypoint at 0.20 m) | pass |
| 2 | Failsafes | 0 | **0** | pass |
| 3 | Setpoints to PX4 | max < 300 ms | **148 ms** | pass |
| 4 | Vision arrival interval | max < 200 ms | **112 ms** (armed) | pass |
| 5 | Vision rejections | 0 | **0** (max pos test ratio 0.009; yaw 434/434) | pass |
| 6 | Horizontal error (vigilant) | ≤ 0.35 / RMS ≤ 0.12 m | **0.117 / 0.050 m** | pass |
| 7 | **Altitude error (vigilant)** | ≤ 0.25 m | **0.247 m**, RMS 0.149 m | pass by **3 mm** |
| 8 | Rangefinder & ground effect (ulog) | `rng_terrain`; `gnd_effect` False above 0.6 m; 0 *z* jumps > 0.3 m | `rng_terrain` **100%**; `gnd_effect` **0/34** samples above 0.6 m; max jump **0.006 m**; **1,907** fused, **0** rejected | pass |
| 9 | Min true distance to any surface | ≥ 0.70 m | **3.85 m** | pass |
| 10 | New processes spawned in flight | 0 | 0 (by construction) | pass |

**GPS-denied altitude error comparison (measured):**

| Flight | Configuration | Altitude error |
|---|---|---|
| `b7c` (5a) | `DZ = 4`, no rangefinder | **−1.65 m** for 10 s |
| `b7d`, `b7e` (5a) | `DZ = 0` (simulation workaround) | 0.14–0.31 m |
| **`c1` (5c)** | **`DZ = 4` + rangefinder (real configuration)** | **0.247 m** |

## A.6 The +0.24 m Bias Born on the Ground ([ERROR_LOG.md](ERROR_LOG.md) §41, Open)

- **Observation (measured):** altitude error jumps from **+0.01 to +0.24 m between 2 and 3 s after arming while the drone is still on the ground**, right when `gnd_effect` activates (motors spooling up). It then decays slowly: +0.20 m (9 s), +0.10 m (22 s), +0.12–0.15 m until landing.
- **Why the rangefinder does not fix it despite fusing:** `dist_bottom` tracks the laser to the centimeter (1.38 vs. 1.39 m at t+6 s), but the correction is absorbed by the **terrain state**: inside EKF2, the ground "rises" by 0.24 m while drone *z* is left uncorrected. With `EKF2_HGT_REF = 0`, the rangefinder is an auxiliary measurement, not the primary reference.
- **Hypothesis (unverified):** the spool-up transient (rising thrust while still resting on the ground) drives up integrated IMU vertical velocity, and with the deadzone active the barometer cannot pull it back down.
- **Lesson:** zero rejections on a sensor does not mean it is correcting the state you expect; always inspect **which state** absorbs the innovation (the difference between measured and predicted values).

## A.7 P32 Tools and Pitfalls

- `scripts/ulog_rng.py <ulog> [seconds]` (stack stopped): orientation, `rng_terrain` %, `gnd_effect` by altitude, *z* jumps, fused and rejected sample counts.
- `scripts/px4_params_estat.sh`: now also prints `EKF2_RNG_*`, `SIM_GZ_EN_LIDAR`, and the `cs_rng_*` / `cs_gnd_effect` flags.
- **Pitfalls:** `3.14` and not `3.141593` in the sensor pose; exact names `lidar_sensor_link` / `lidar`; `PX4_PARAMS` persists in `parameters.bson` (run `px4_tornar_gps.sh` when done).

---

# Part B — Phase 33: 3D Occupancy Map

## 0. Quick Answers

- **"Why a 3D map when we already had a 2D one?"** Milestone 4's 2D map was a single horizontal slice at the drone's altitude: it cannot tell whether a wall is 1 m or 5 m tall. Deciding "fly over vs. go around" or "pass beneath the roof slab" requires knowing occupancy at every height.
- **"What is a voxel?"** A 3D pixel: a 0.25 × 0.25 × 0.25 m cube. The map is a grid of 663,552 cubes, each storing how much evidence exists that it is occupied.
- **"Why not OctoMap, the standard tool?"** It is not installed in the container, requires TF2 (which our stack does not run), and a Python planner would have to convert it back to NumPy anyway. Our combat arena is compact: a dense grid fits completely in 2.65 MB (calculated) and operates directly in NumPy.
- **"Does the map cheat?"** No. It is built exclusively from EKF2's **estimated** pose (`/px4/pose`) and PX4's attitude, never `/ground_truth`. If EKF2 drifts, the map shifts with it, just like on a real UAV.
- **"Why the FULL point cloud instead of KISS-ICP's filtered one?"** `ground_filter` strips points more than 1 m below the LiDAR. Flying at 2 m would cut at 1.33 m above ground, erasing the sandbags (1.2 m) and low rubble. The map needs to see all the way down to the ground.
- **"How often does it update?"** LiDAR publishes 10 clouds per second. The map integrates 2 per second and publishes once per second. That is plenty: at 0.7 m/s the drone moves 0.35 m between updates, barely more than one voxel (calculated).

---

## 1. Running Processes and Communication Architecture

### 1.1 Processes (P33 Ground Test)

Only one new process relative to 5a: `mapper_3d`. During testing it ran from a temporary launch file. In P35 it moves into `fita5c_nav3d.launch.py`; meanwhile it can be started manually ([GETTING_STARTED.md](GETTING_STARTED.md), section 5c).

| Where | Process | Role |
|---|---|---|
| Container | `gz sim -s` + `px4` | Simulator and autopilot (`x500_lidar3d_rng` model, `sense_gps_rng` profile) |
| Container | 5a LiDAR chain (`fita5.launch.py ev:=true`) | KISS-ICP → `ev_publisher` → EKF2; evaluators `odom_monitor`, `ev_monitor`, `nav_monitor`, `vigilant` |
| Container | `px4_pose` | `/fmu/out/vehicle_odometry` (NED) → `/px4/pose` (ENU, 20 Hz) |
| Container | **`mapper_3d`** | LiDAR + pose + attitude → 3D occupancy map |
| Container | `rviz2` | Displays `/map3d/occupied` overlaid on ground-truth obstacles (`/obstacles/markers`) |

### 1.2 `mapper_3d` Topics

| Topic | Direction | Type | Rate | QoS | Message size |
|---|---|---|---|---|---|
| `/lidar3d/points` | in | `PointCloud2`, frame `lidar3d_link` | **10 Hz** (measured 9.99) | `sensor_data` (BEST_EFFORT) | 16 × 360 = 5,760 points; ~184 KB if 32 B/point (**not measured**) |
| `/px4/pose` | in | `PoseWithCovarianceStamped`, ENU | **20 Hz** (measured 19.9) | RELIABLE, depth 10 | ~0.4 KB |
| `/fmu/out/vehicle_attitude` | in | PX4 quaternion (FRD→NED) | **~50 Hz** (measured 49.3–49.8) | BEST_EFFORT + TRANSIENT_LOCAL (PX4 rule) | < 0.1 KB |
| `/map3d/grid_bytes` | out | `UInt8MultiArray` | **1 Hz** | RELIABLE + TRANSIENT_LOCAL, depth 1 | **663,552 B** (1 byte/voxel) → 0.66 MB/s (calculated) |
| `/map3d/occupied` | out | `PointCloud2` xyz, frame `map` | **1 Hz** | RELIABLE + TRANSIENT_LOCAL, depth 1 | 12 B per occupied voxel: 2,650 × 12 = 31.8 KB (calculated from measured count) |

**Why TRANSIENT_LOCAL on outputs:** late-joining subscribers (RViz, or P34's planner) receive the latest map immediately without waiting for the next 1 Hz tick.

**Why `UInt8MultiArray` instead of a custom message:** our package is 100% Python, and a custom message type would require a C++ package. Grid shape, origin, and resolution are encoded in `layout.dim` labels, e.g. `x|origin=-18.0|res=0.25`. This is necessary because `size` and `stride` only accept positive integers, while the origin is −18 m.

**Byte encoding:** 0 = unknown (no ray has ever traversed it), 1 = free, 2 = occupied.

### 1.3 Clocks

- Each arriving point cloud is paired with **the pose and attitude at arrival time**, not those at integration time (up to 0.5 s later). Otherwise, during a 30°/s yaw turn the map would integrate with up to 15° of heading error (calculated).
- Freshness is checked against the **process monotonic clock** (`time.monotonic`): if pose or attitude is older than **0.5 s** when the cloud arrives, the cloud is dropped. Same limit as `ground_filter`.
- Clouds are also skipped if `|roll|` or `|pitch|` > **25°**. Integration *is* enabled on the ground so the map perceives nearby obstacles prior to takeoff.

---

## 2. The Mathematics of Each Step

### 2.1 From Meters to Voxel Indices

$$i_x = \left\lfloor \frac{x - x_0}{0.25} \right\rfloor,\quad i_y = \left\lfloor \frac{y - y_0}{0.25} \right\rfloor,\quad i_z = \left\lfloor \frac{z - z_0}{0.25} \right\rfloor,\qquad (x_0, y_0, z_0) = (-18,\ -18,\ -0.5)\ \text{m}$$

- X, Y ∈ [−18, 18) m → 144 voxels; Z ∈ [−0.5, 7.5) m → 32 voxels. The 0.5 m below zero accommodates `baylands`' non-flat terrain.
- Example (unit test): point (0.3, −0.1, 2.0) m maps to voxel (73, 71, 10).
- Memory: 663,552 voxels × 4 B (`float32`) = **2.65 MB** (calculated and verified in unit test), plus an "observed yes/no" boolean grid (0.66 MB). The entire map fits inside the Ryzen L3 cache (16 MB).

### 2.2 Log-Odds: Adding Evidence Instead of Multiplying Probabilities

Each voxel stores $L = \ln\frac{p}{1-p}$, where *p* is occupancy probability. Initialized at 0 ($p = 0.5$: unknown). Updates are **additive**:

| Event | Delta | Equivalent | Source |
|---|---|---|---|
| ray endpoint (hit) | **+1.7** | p = 0.85 | 5c blueprint |
| ray traversal (miss) | **−0.4** | p = 0.40 | 5c blueprint |
| upper clamp | **+3.5** | p = 0.97 | OctoMap default |
| lower clamp | **−2.0** | p = 0.12 | OctoMap default |
| occupancy threshold (`occ_th` 0.65) | **0.62** | p = 0.65 | plan |

Consequences (calculated and verified in unit tests):
- **A single hit marks a voxel occupied** (1.7 > 0.62). Obstacles appear on the very first sweep.
- A saturated occupied voxel (3.5) clears after $\lceil (3.5-0.62)/0.4 \rceil = $ **8 clearing rays**: **4 s** at 2 Hz. Clamping is essential: without an upper bound, an obstacle observed for 1 minute would take minutes to clear.
- A voxel hit only once (1.7) clears after 3 traversing rays.

### 2.3 Raycasting: Free vs. Occupied

For every LiDAR return, a ray is cast from the sensor origin to the hit point:
- **Endpoint voxel:** +1.7 (if range ≤ 20 m).
- **Traversed voxels:** −0.4. Sampled every **0.125 m** (half a voxel) along the ray: a 20 m ray takes 160 samples.
- **If range > 20 m:** ray is truncated to 20 m and only marks free space (beyond 20 m, angular error makes hit position too uncertain; see §2.4).
- **Once-per-sweep rule:** even if 10 rays traverse the same voxel, it receives −0.4 only once. If one ray hits and another traverses the same voxel, **the hit wins**. Otherwise, grazing ground returns would erase themselves.
- **No-return rays** (upper rings pointing at open sky): reported as infinity and ignored. Hence out of 2,880 rays (16 rings × 180 azimuths, `azimuth_stride=2`), **2,380 valid rays** arrive (measured).

**Cost:** 2,500 rays of length 2–20 m produce ~223,000 samples (measured in profiler). The 1st implementation took **29.6 ms**; working in voxel units and `float32`, one axis at a time, brought it down to **5.7 ms** (measured; identical output verified by the same unit tests). Worst case (all rays at 20 m): **8.6 ms**.

**Honest limitation:** stepping every 0.125 m means a ray that clips only a corner of a voxel over less than 0.125 m may skip it. Harmless: that voxel simply retains its prior state.

### 2.4 From LiDAR Frame to Map Frame

$$\mathbf{p}_{map} = R\,(\mathbf{p}_{LiDAR} + [0,\ 0,\ 0.33]) + \mathbf{p}_{drone},\qquad \text{ray origin} = R\,[0,\ 0,\ 0.33] + \mathbf{p}_{drone}$$

- 0.33 m: the LiDAR is mounted 0.33 m above `base_link`, with zero rotation.
- $R$ = body (FLU) to world (ENU) rotation from PX4's quaternion: $R = R_{ENU\leftarrow NED}\cdot R(q)\cdot R_{FRD\leftarrow FLU}$ (same helper used by `lidar_stabilizer`). Sanity test: with the identity quaternion (nose North), a point 5 m forward maps to (0, 5, 2.33) m in ENU.
- **Why attitude matters:** a **1°** yaw error shifts a point at 20 m by **0.35 m** ($20 \cdot \sin 1°$, calculated) — more than one voxel. This is 5a's heading accuracy limit (±1°, [ERROR_LOG.md](ERROR_LOG.md) §26), and one of the reasons for safety inflation.

### 2.5 Cylindrical Inflation: The Drone Is Not a Point

P34's planner treats the drone as a point and compensates by "inflating" obstacles. Because the x500 is wider than it is tall, the structuring element is a **cylinder**:

- **Horizontal radius** 0.90 m → $\lceil 0.90/0.25 \rceil$ = **4 voxels = 1.00 m** effective. Propeller tip radius 0.386 m + margin for EKF2 and heading error.
- **Half-height** 0.70 m → **3 voxels = 0.75 m** effective.
- Always rounded **up**: the actual safety margin is never smaller than requested.
- **Separable computation trick:** cylinder = Z line segment × XY disk. Each column is first dilated ±3 voxels vertically (`maximum_filter1d`), then each horizontal slice is dilated by a disk ($d_x^2 + d_y^2 \le 4^2$ → **49** voxels, `cv2.dilate`). One occupied voxel expands to **49 × 7 = 343** (verified by unit test). Cost: **3.8 ms** (measured), versus 80.5 ms for a full 3D Euclidean distance transform (blueprint benchmark).
- **Clearance check on `building_frame_e`** (calculated in blueprint): between pillars, 3.4 − 2 × 0.90 = **1.60 m** free; beneath the slab, 3.4 − 0.75 − 0.75 = **1.90 m**. It fits.

---

## 3. Why the First `mapper_3d` Used 13.1% CPU ([ERROR_LOG.md](ERROR_LOG.md) §42)

| Component | CPU (40 s profile) | Provenance |
|---|---|---|
| Cloud integration (2 Hz × ~9 ms) | 1.9% | measured |
| Map publishing (1 Hz × ~5 ms) | 0.8% | measured |
| Attitude callback (50 Hz) | 0.6% | measured |
| Message take & deserialization | 1.9% | measured |
| **`rclpy` executor machinery** | **~8%** | remainder to 13.1% measured |

- **Key experiment (measured):** an **empty** callback subscribed to PX4 attitude (49.3 Hz) consumes **5.3% of a CPU core = 1.08 ms per message**. On every message, the default `rclpy` executor rebuilds its entire wait-set. `mapper_3d` received ~80 messages/s while only using 2 of each type per second.
- **Solution**, with zero architectural changes:
  1. **`raw=True` subscriptions:** callbacks store only raw bytes and arrival timestamp. Deserialization happens at 2 Hz, only for the messages actually integrated.
  2. **`EventsExecutor`** (`rclpy.experimental`, included in Jazzy): **0.40 ms per message** (measured, 2.7× lower).
  - Result: **4.47%** of a core (measured over 160 s, with RViz subscribed).
- **Why this matters for the rest of the milestone:** any Python node subscribing to 50–200 Hz PX4 topics pays 5–20% of a core before doing any useful work. `px4_pose`, which receives `vehicle_odometry` at ~190 Hz, burns **11%** (measured). On a real UAV with a smaller companion computer, this overhead hurts even more.

---

## 4. Ground Test 5a (Dec 8, 2026, Drone Disarmed)

Setup: `x500_lidar3d_rng` + `sense_gps_rng`, `HEADLESS=1`, single `ros2 launch` running `fita5.launch.py ev:=true` + `px4_pose` + `mapper_3d` + RViz2. Launched together so no new ROS 2 process stalls vision ([ERROR_LOG.md](ERROR_LOG.md) §25).

| Plan criterion | Limit | Measured | |
|---|---|---|---|
| `mapper_3d` CPU | < 5% | **4.47%** (1st version 13.1%) | pass |
| Vision to PX4, max arrival interval | < 150 ms | **115.2 ms** over 180 s (p99 111.9 ms, 0 > 150 ms) | pass |
| 3D obstacles visible in RViz2 | `building_frame_e`, `hesco_w`, `sandbags_s` | all 15 obstacles; roof slab missing (§5) | pass, with §5 caveat |

**Map vs. ground truth comparison** (occupied voxels within ≤ 0.25 m of `config/obstacles.yaml` bounding boxes, measured):

| Obstacle | Voxels | Observed height (voxel centers) | True top |
|---|---|---|---|
| `hesco_w` (gabions) | 157 | 0.38–2.38 m | 2.20 m |
| `sandbags_s` (sandbags) | 127 | up to 1.38 m | 1.20 m |
| `building_frame_e` (pillars + slab) | 107 | up to 2.62 m | 4.60 m (slab at 3.4) |
| `apc_burnt_n` (armored vehicle) | 314 | up to 2.62 m | 2.55 m |
| `containers_e` | 278 | 0.38–3.38 m | 5.18 m |

- Totals: **2,650 occupied voxels**, ~31,100 free. Unknown: 663,552 − 2,650 − 31,100 ≈ **629,800 (95%)** (calculated). Sitting on the ground, the drone has only "seen" 5% of the 36 × 36 × 8 m volume.
- Outside obstacle boxes there are 941 ground voxels (z < 0.5 m) and 88 between 0.5 and 0.75 m at long range (up to 19.9 m). Consistent with `baylands`' uneven terrain (not checked individually).
- **Why observed height exceeds the true top by ~0.1–0.2 m:** a voxel center can sit up to 0.125 m above the actual hit (quantization), and PX4's ground *z* carries its own bias ([ERROR_LOG.md](ERROR_LOG.md) §41). Relative to the 0.75 m inflation margin, this is small.

---

## 5. The Roof Slab Invisible from the Ground ([ERROR_LOG.md](ERROR_LOG.md) §43)

The LiDAR has **16 rings spanning −15° to +15°**. On the ground the sensor sits ~0.55 m high. To hit a surface at 3.4 m height, the highest beam (+15°) needs a horizontal distance of:

$$d \ge \frac{3.4 - 0.55}{\tan 15°} = \frac{2.85}{0.268} \approx \mathbf{10.6\ m}\quad\text{(calculated)}$$

The slab is 6.4–10 m from the takeoff spot: **no beam reaches it**. Flying at 2.0 m (LiDAR at 2.33 m), $d \ge (3.4-2.33)/0.268 \approx$ **4.0 m** suffices.

- **Consequence for P34:** on a ground-built map, the space under the slab is **unknown**, not occupied. Flying beneath the slab must be verified on a synthetic map (unit test) or on a map built mid-flight.
- **On a real UAV** the exact same geometry applies — which is why UAV LiDARs for cluttered 3D environments use vertical FOVs of 90° or wider.

---

## 6. What Is Realistic and What Is Not

| Component | Realistic | Simplification |
|---|---|---|
| Map built from estimated pose (EKF2), not ground truth | Yes | — |
| Clamped log-odds (as in OctoMap) | Yes, standard algorithm | — |
| Dense 36 × 36 × 8 m grid | For a bounded arena, yes | Over kilometers a drone-centered *rolling grid* is needed |
| Gazebo LiDAR | Geometry and 0.02 m Gaussian noise | No specular reflections, dust, or rain; smoke added in 5d |
| Static world | — | No moving obstacles; the map would clear them in ~4 s (§2.2), untested |

---

## 7. Key P33 Parameters

| Parameter | Value | Where | Rationale |
|---|---|---|---|
| resolution | 0.25 m | `VoxelMap3D` | accuracy / memory / planner-speed trade-off (plan [DECISIÓ] 3) |
| bounds | X, Y ±18 m; Z −0.5..7.5 m | `VoxelMap3D` | entire combat arena |
| `l_hit` / `l_miss` | +1.7 / −0.4 | `VoxelMap3D` | 1 hit = occupied; clearing takes 8 passes |
| `l_min` / `l_max` | −2.0 / +3.5 | `VoxelMap3D` | OctoMap defaults (not fixed in plan) |
| `occ_th` | 0.65 | `mapper_3d` | occupancy threshold from plan |
| `rate` / `publish_rate` | 2 Hz / 1 Hz | `mapper_3d` | sufficient for 0.7 m/s; low CPU |
| `azimuth_stride` | 2 | `mapper_3d` | 16 × 180 rays per sweep |
| `max_range` | 20 m | `mapper_3d` | beyond 20 m, 1° heading error is > 0.35 m |
| `max_tilt_deg` / `max_age` | 25° / 0.5 s | `mapper_3d` | avoid integrating with large tilt or stale pose |
| inflation R_xy / R_z | 0.90 / 0.70 m → 4 / 3 voxels (R_z **1.0 m → 4 voxels** since P35, D.6) | `inflate_cylinder` | airframe + estimator margin |

---

## 8. Real Pitfalls from This Part ([ERROR_LOG.md](ERROR_LOG.md))

- **§42 — Hidden cost of ROS 2 in Python:** 1.08 ms per received message. Always measure true process CPU (`/proc/<pid>/stat`), not just algorithm runtime.
- **§43 — The map only knows what the sensor can see:** from the ground, everything above ~3 m within 10 m horizontally is unknown.
- **Plan vs. reality on `/lidar3d/points_filtered`:** the 3D map must subscribe to the **unfiltered** cloud (`PLA_FITA_5C` §5.4).

---

## 9. Recommended Experiments (On the Ground, Disarmed)

1. **`azimuth_stride:=1`** (`ros2 run drone_slam_nav mapper_3d --ros-args -p azimuth_stride:=1`): twice as many rays. Watch `integrar ms` in the log compared to the current ~9 ms.
2. **`occ_th:=0.9`**: a single hit no longer marks occupied (1.7 < 2.2). Count how many occupied voxels remain and see how the ground thins out in RViz.
3. **Move an obstacle in Gazebo** with the stack running (on the ground): time with a stopwatch how long the stale voxels take to clear. Should be ~4 s when observed at 2 Hz (calculated in §2.2).

---

# Part C — Phase 34: 3D Planner

## C.0 Quick Answers

- **"What does the planner do?"** It receives the 3D map (1 Hz) and estimated drone pose, and computes a 3D path to the goal avoiding all inflated voxels (Part B §2.5). It does not fly the drone — that is P35's follower.
- **"Why A* and not RRT*?"** A* is deterministic: same map, same path. RRT* is stochastic, so replanning at 1 Hz would make the drone flip routes every second. In the blueprint benchmark, RRT* paths were **33% longer** (blueprint measurement).
- **"What does *Weighted* mean?"** Standard A* guarantees the shortest path but expands too many nodes. Multiplying the heuristic by **w = 1.3** pulls the search toward the goal much faster while guaranteeing path cost ≤ **1.3×** optimal (on pass 1).
- **"Why 2 passes?"** Because an unknown voxel costs almost twice as much as a free one, causing pass 1 to bog down in unknown space ([ERROR_LOG.md](ERROR_LOG.md) §44). If pass 1 runs out of expansions, a greedier pass 2 finds a path within the same 60 ms budget. This was the user-chosen design.
- **"Can the path collide?"** Not with anything the map has seen: checked every 6.25 cm. With things the map has **not** seen (the back face of a wall), it can pass close (§C.6). That is why P35 must stop the drone before entering unknown space.

---

## C.1 Processes and Topics

In test 7a the new node launched inside the same `ros2 launch` as the rest (temporary launch), at `nice -n 5`: under CPU contention, the vision chain gets priority.

| Topic | Direction | Type | Rate | QoS | Size |
|---|---|---|---|---|---|
| `/map3d/grid_bytes` | in | `UInt8MultiArray` | **1 Hz** | RELIABLE + TRANSIENT_LOCAL, depth 1 | 663,552 B |
| `/px4/pose` | in | `PoseWithCovarianceStamped`, ENU | **20 Hz** | RELIABLE, depth 10 | ~0.4 KB |
| `/goal_pose` | in | `PoseStamped` | on demand | default | — |
| `/plan` | out | `nav_msgs/Path`, `map` | 1 Hz + once per new goal | RELIABLE + TRANSIENT_LOCAL | ~25–35 points × ~0.1 KB |
| `/plan_markers` | out | `Marker` LINE_STRIP | same | same | green = pass 1, orange = pass 2 |

**[ERROR_LOG.md](ERROR_LOG.md) §42 lesson applied:** both heavy subscriptions use `raw=True` with `EventsExecutor`. Callbacks only stash raw bytes; map and pose are deserialized at most once per second.

**What runs every second:**
1. If the map bytes changed → re-inflate. Happened every second (the map always changes slightly): **9.5–15 ms** (measured) → ~1% of a core.
2. If the goal is new, or the remaining path intersects the newly forbidden region → replan. Otherwise keep the current path (hysteresis/stability, like the 2D `planner_node`). The remaining path runs **from the drone** (in case it drifted off-track) **all the way to and including the goal**, even if only 1 point remains (`pending_path_clear_3d`, audit fix). If the drone is currently inside a forbidden voxel (e.g., on the ground), its exit segment is excluded; otherwise it would replan every second while parked.

---

## C.2 Path Cost Function

Each step moves to one of **26 neighbors** (6 face, 12 edge, 8 corner):

$$c = \sqrt{\Delta x^2 + \Delta y^2 + (w_z\,\Delta z)^2}\cdot\bigl(1 + K_{unk}\,p\bigr),\qquad w_z = 1.4,\ K_{unk} = 3$$

| Target voxel | $p$ | Multiplier | Provenance |
|---|---|---|---|
| free | 0.119 | **1.36** | $L = -2.0$ (set by `from_grid_bytes`) → $p = 1/(1+e^{2})$ |
| unknown | 0.5 | **2.5** | never traversed by a ray |
| occupied or inflated | — | forbidden | — |
| layers outside z ∈ [1.0, 5.5] m | — | forbidden | layers 6..23 (centers 1.125..5.375 m) |

- **Effect of $w_z$:** climbing 1 voxel diagonally costs $\sqrt{1+1.96} = 1.72$ instead of 1. Climbing 1 m (4 voxels) carries a penalty of +2.9 voxels = **+0.72 m** equivalent horizontal detour (calculated). Unit test: 3.0 m tall × 4 m wide wall → with $w_z = 1.0$ it flies over (z 4.14 m), with 1.4 it goes around (|y| 3.11 m).
- **Effect of $K_{unk}$:** favors already-explored space. Unit test: 16 m known corridor (cost 21.7) vs. 10 m straight through unknown space (cost 25.0) → picks the known corridor.
- **Corner cutting:** a diagonal step is allowed only if the edge- or corner-adjacent voxels (2 or 6) are also traversable. Line-of-sight pruning uses the same rule so the simplified path is never less safe than raw A*.

---

## C.3 Heuristic: 3D Octile Distance

A* orders nodes by $f = g + w \cdot m \cdot h$: $g$ = cost so far; $h$ = remaining distance estimate; $m$ = pass multiplier (1.36 or 2.5).

Rather than Euclidean distance, $h$ is the **exact obstacle-free distance on a 26-connected grid**. Letting $a \ge b$ be the horizontal deltas and $c$ the vertical delta (in voxels), steps advancing the most axes simultaneously are taken first:

$$h = \begin{cases} c\sqrt{2+w_z^2} + (b-c)\sqrt{2} + (a-b) & c \le b\\ b\sqrt{2+w_z^2} + (c-b)\sqrt{1+w_z^2} + (a-c) & b < c \le a\\ b\sqrt{2+w_z^2} + (a-b)\sqrt{1+w_z^2} + (c-a)\,w_z & c > a\end{cases}$$

- Checked against Dijkstra on an empty 13³ grid: max error **1.8·10⁻¹⁵** (calculated in unit test).
- Being exact in free space and never overestimating, it is **tighter** than Euclidean distance: over `hesco_w`, **1,879 → 704 expansions** (measured); from the ground, **2,817 → 834**.

---

## C.4 The 2-Pass Strategy ([ERROR_LOG.md](ERROR_LOG.md) §44)

| | Pass 1 | Pass 2 (only if Pass 1 exhausts) |
|---|---|---|
| Heuristic | $1.3 \times 1.36 \times h$ | $1.3 \times 2.5 \times h$ |
| Suboptimality bound | cost ≤ 1.3 × optimal | ≤ 1.3 × (2.5 / 1.36) ≈ **2.39 ×** optimal (≤ 1.30 × in all-unknown space); in practice, same paths ±0.7% |
| Prefers known space | yes | weakly |
| Expansion limit | 2,500 expansions | 2,500 more expansions |
| Time budget | **shared: 60 ms total** | |

**Why Pass 1 stalls in unknown space:** each unknown voxel costs 2.5, yet the heuristic prices it at 1.3 × 1.36 = **1.77**. The effective weight is 1.77 / 2.5 = **0.71 < 1**, so A* degenerates into Dijkstra, expanding a 3D bubble around the drone. Uncapped, it needed **7,029–17,585 expansions (67–169 ms)** (measured).

**Derivation of Pass 2's bound (calculated):** the cheapest possible step costs 1.36 per unit length (free voxel), so $1.36 \cdot h$ is admissible and consistent. Pass 2 uses $1.3 \cdot 2.5 \cdot h = 1.3 \cdot (2.5/1.36) \cdot (1.36\,h)$, i.e., Weighted A* with weight **2.39**. Without re-opening closed nodes, path cost is at most weight × optimal. If the entire space is unknown, the cheapest step already costs 2.5 and the effective weight drops back to **1.3**.

**Benchmarks (unit tests, unloaded host, synthetic map with all obstacles):**

| Case | Pass | Expansions | Runtime |
|---|---|---|---|
| Fly over `hesco_w`, known map | 1 | 704 | **9.4 ms** |
| From ground, all unknown (synthetic 7a) | 2 | 2,500 + 834 | **24.4 ms** |
| Closed maze (unreachable goal) | — | 2,500 + 2,500 | **38.6 ms**, returns `[]` (criterion < 70 ms) |

**Speed:** in Python, one expansion takes ~6.6 µs unloaded and **~15 µs under full-stack load** (2.3× slower, measured in 7a). Two exact optimizations without changing any path: (1) nodes whose 26 neighbors are all free skip corner-cutting checks; (2) a single lookup tests "forbidden or already closed". Result: −35% runtime in unknown space (measured).

---

## C.5 From Voxel List to Flyable Path

1. **3D Line of Sight (integer Amanatides-Woo):** the center-to-center segment crosses axis $a$ for the $k$-th time at $t = (2k+1)/(2\,n_a)$. Fractions are compared via integer cross-products with zero floating-point rounding: simultaneous axis crossings (edges or corners) are detected exactly. Grazing any forbidden voxel breaks line of sight.
2. **String pulling:** from each vertex, jump to the farthest path node with direct line of sight. Over `hesco_w`: **42 voxels → 4 vertices** (measured).
3. **Collision-verified cubic B-spline:** the polyline is densified every 0.4 m and fitted with a smooth spline, then checked every **6.25 cm** (res/4) against the forbidden mask. Fallback chain: smoothed $s = n \cdot (0.125\ \text{m})^2$ → interpolating ($s = 0$) → raw polyline (collision-free by construction).
   - **In practice (measured):** near obstacles, $s = 0$ always wins. Vertices hug the inflation boundary tightly, so any corner-cutting curve intrudes into it.
   - Cost: **0.66 ms**. The 1st version took 5.1 ms because densification ran in a Python loop ([ERROR_LOG.md](ERROR_LOG.md) §45).
4. **Exact endpoints:** the path starts at the actual drone position and ends at the requested goal. When the drone sits on the ground (z 0.2 m, below allowed layers), the first segment is a vertical **exit step** up to 1.125 m. If the goal falls inside an inflated voxel, it is snapped to the nearest free voxel (within 2.0 m).

---

## C.6 Ground Test 7a (Dec 8, 2026, Drone Disarmed)

**Setup:**
- `x500_lidar3d_rng` + `sense_gps_rng`, Gazebo **with GUI** + RViz2.
- Single `ros2 launch` (temporary) running `fita5.launch.py ev:=true` + `px4_pose` + `mapper_3d` + `planner_3d_node` (`nice -n 5`).
- A temporary evaluator sends **60 alternating goals** every 2 s: A = (−10, −1.5, 2.0) and B = (10, −1.5, 2.0), measuring every `/plan` against the **true** bounding boxes in `obstacles.yaml`.

| Plan criterion | Limit | Run 1 | Run 2 (with fast smoothing) | |
|---|---|---|---|---|
| Over `hesco_w` | z ≈ 3.2–3.5 m | 3.125–3.14 (plus 1 detour plan) | **3.120–3.140 m** (30/30 over top) | pass (true clearance above top: **0.92 m**) |
| Under roof slab | z ≈ 1.8–2.1 m | 1.908–2.125 | **1.908–2.125 m**, y −1.27..−1.18 at x 8.2 | pass, though slab is absent from map (Part B §5); verified via synthetic test |
| Planning time p95 | < 60 ms | 60.3 ms (median 25.1) | **57.9 ms** (median 20.2; max 59.4) | pass, tight margin |
| Plans found | — | 60/60 | **60/60** | |
| Node CPU | — | 3.61% | **3.48%** (replanning every 2 s) | |
| Vision to PX4 | < 150 ms | 116 ms | **118 ms** | pass |

- **Why 3.12 m rather than 3.2–3.5 m:** on the map, the top of `hesco_w` falls in the 2.0–2.25 m layer across most columns. Inflated by 3 layers, the first free layer is 3.0–3.25 m (center 3.125). The plan estimate assumed the top landed in the 2.25–2.5 m layer.
- **Bimodal timing:** B ~6 ms (Pass 1, ~103 expansions); A ~51 ms (Pass 2, 2,500 + ~650 expansions). The ground-built map is **94.9% unknown** between 1 and 5.5 m (measured on the saved map).
- **Evaluator ([ERROR_LOG.md](ERROR_LOG.md) §45):** minimum true 3D clearance **0.300 m** toward A, and **1.155 m** toward B.
  - Goal A lies 0.30 m from the wall of `ruin_w`, which at that height is **occluded behind `hesco_w`**. On the map that column is unknown except for 2 voxels at 3.4–3.6 m.
  - In Run 1, one plan skirted around `hesco_w` and passed **0.293 m** from its back face: of the 1.07 m-thick gabion, only the front face had been observed.
  - Against its own map, both paths are completely clear: **this is not a planner bug, it is simply what the map does not know yet**.

---

## C.7 Key P34 Parameters

| Parameter | Value | Rationale |
|---|---|---|
| `weight` | 1.3 | plan: 8.4× fewer expansions than exact A* in blueprint |
| `w_z` | 1.4 | plan: prefer maintaining altitude |
| `k_unknown` | 3.0 | plan: prefer explored space (×2.5 vs. ×1.36) |
| `max_expansions` | 2,500 per pass | plan |
| `time_budget_ms` | 60 (total) | plan: worst case never stalls the node |
| `r_xy` / `r_z` | 0.90 / 0.70 m (**R_z 1.0 m** since P35, D.6 / [ERROR_LOG.md](ERROR_LOG.md) §50) | plan (same inflation as P33) |
| `z_min` / `z_max` | 1.0 / 5.5 m | plan |
| `ds` | 0.4 m | plan: one point every 0.4 m |
| smoothing tolerance | 0.125 m (half voxel) | **not fixed in plan**: proposed in this session |
| nearest-free snap radius | 8 voxels = 2.0 m | **not fixed in plan**: ~2 × R_xy |
| `goal_z` | 2.0 m | default altitude for RViz2 "2D Goal Pose" |

---

## C.8 Real Pitfalls from This Part ([ERROR_LOG.md](ERROR_LOG.md))

- **§44 — Time budget vs. unknown-space cost:** the more unknown space, the harder it is to prove optimality. Solution: 2 passes + 3D octile heuristic.
- **§45 — Under load, Python runs 2.3× slower:** what took 24 ms in a unit test takes ~51 ms in the live node under full-stack load. Always benchmark inside the real node.
- **§45 — The map has no back faces:** inflation protects observed faces. For the unseen back of a thick wall, only the follower helps (P35: stop before unknown space) and replan.
- **Exact endpoints:** replacing a voxel center with the exact drone position (up to 0.18 m shift) can graze the boundary on the first segment. Checked explicitly; if needed, the voxel center is kept as an extra vertex.

---

## C.9 Recommended Experiments (On the Ground, Disarmed)

1. **`w_z:=1.0`** (`ros2 run drone_slam_nav planner_3d_node --ros-args -p w_z:=1.0`): send goal A and see whether the path climbs earlier or higher.
2. **`k_unknown:=0.0`**: unknown costs the same as free. Only one pass runs; compare runtime (~6–10 ms?) against the ~51 ms of Pass 2.
3. **RViz2 "2D Goal Pose"** behind `containers_e` (x ≈ 14, y ≈ 0): at 5.18 m + inflation > 5.5 m it cannot fly over. See which end it routes around.

---

# Part D — Phase 35: 3D Path Follower and Flights `c2` / `c3` (Dec 8–9, 2026, Autonomous Night Run)

## D.0 Quick Answers

- **"What does the 3D follower do?"** It is the final link: it reads P34's 3D `/plan` and streams a target point (the **carrot**) and yaw heading to PX4 at 20 Hz. PX4 handles everything downstream (motors, attitude stability). It does not compute paths: if the path becomes invalid, `planner_3d_node` replans.
- **"What changed compared to the 2D follower?"** (1) altitude comes from the 3D path (climbs and descends); (2) before advancing, it inspects the next 2.0 m of path **in the 3D map**, at the path's actual z; (3) after takeoff it requests a fresh airborne plan (§46); (4) turn-in-place advances step by step (§48); (5) it uses the 1D laser to "see" directly underneath itself (§50).
- **"Did it fly?"** Yes, 2 GPS-denied validation flights, both **10/10**: `c2` vaults over `hesco_w` (2.2 m) climbing to **3.19 m** true altitude; `c3` passes **beneath** the `building_frame_e` roof slab (3.40 m) at **1.77 m** true max. Identical code and identical parameters: the planner chooses over vs. under purely from what it observes in the map. *(Gazebo absolute ENU heights, as reported by `ulog_seg.py` and `nav_monitor`; above the arming point they are **3.29** and **1.87 m**, D.8.)*
- **"Where did it land?"** Within **0.19 m** (`c2`) and **0.20 m** (`c3`) of the **effective goal** (last point of `/plan`), which the planner had snapped clear of obstacle inflation. Relative to the **requested** goal, it landed **0.92 m** away in xy (`c2`) and **1.33 m** in 3D (`c3`). Criterion 1 is scored against the effective goal (design decision), and both figures are always reported (D.7).
- **"Did anything fail?"** Yes, `c2` failed twice before passing (§49: host monitor blanking throttled QGC and PX4 triggered failsafe land; §50: stalled above the goal and landed on rubble). Both root causes were identified numerically and fixed before attempt 3. `c3` passed on attempt 1.
- **"What is NOT demonstrated?"** Flights in wind, with moving obstacles, or in another world. There is only 1 passing flight per route: a demonstration, not a statistical study. And the laser free column (`clear_column_below`, D.6): never triggered in the passing flights; in extra flight `c4` **it did trigger (7 activations)**, though `c4` did not reach the goal (D.15). It works in flight; a clean end-to-end flight proof remains open.

---

## D.1 Processes and Topics (Full 5c Stack, `fita5c_nav3d.launch.py follower:=true`)

A single `ros2 launch` brings up all nodes together (rule §24/§28: **no new processes** from 5 s before arming until disarm). The follower starts with the stack, waits 45 s (`start_delay`), and holds until `vigilant` reports `PREPARAT`.

| Topic | Direction (follower) | Rate | QoS | Purpose |
|---|---|---|---|---|
| `/plan` | in | ~1 Hz + 1 per new goal | RELIABLE + TRANSIENT_LOCAL | 3D path (ENU, ~0.4 m spacing) |
| `/map3d/grid_bytes` | in | 1 Hz, 663,552 B | RELIABLE + TRANSIENT_LOCAL, `raw=True` | inspect lookahead corridor before moving |
| `/px4/pose` | in | 20 Hz | RELIABLE | PX4's estimated pose (ENU) |
| `/fmu/out/vehicle_local_position_v1` | in | **49.3 Hz** (measured) | BEST_EFFORT + TRANSIENT_LOCAL | z, laser `dist_bottom`, validity flags |
| `/fmu/out/vehicle_status_v4` | in | **1.96 Hz** (measured) | same | armed?, nav state?, failsafe? |
| `/vigilant/estat` | in | ~1 Hz | — | `PREPARAT` gate before arming |
| `/fmu/in/offboard_control_mode` + `trajectory_setpoint` | out | **20 Hz** in all active states | BEST_EFFORT | position and yaw setpoints (NED) |
| `/fmu/in/vehicle_command` | out | on state transitions only | — | Offboard, arm, LAND |
| `/goal_pose` | out | **once** upon finishing takeoff | — | trigger airborne replan (§46) |

- **CPU (measured in test 9c, 160 s idle in `ESPERA`):** follower **13.36%** of a core; `mapper_3d` 4.63%; `planner_3d_node` 1.79%. The entire "3D brain" uses **19.8%**. The follower wakes ~92 times/s (49.3 + 20 + 20 + ~3) and `rclpy` charges ~1.08 ms per wake (§42) → ~10% just to "listen" (calculated). Did not affect vision in any flight (§47, decision: leave as-is).
- **Frames:** `/plan`, map, and `/px4/pose` are ENU in EKF2's local frame; right before publishing to PX4 they convert to NED using the tested helpers in `frames.py` (x↔y, z → −z, yaw $\psi_{NED} = \pi/2 - \psi_{ENU}$).

---

## D.2 State Machine and Timeline of Real Flights

`ESPERA → ESCALFAMENT → ACTIVAR → ENLAIRAR → REPLANIFICAR → SEGUIR → ATERRAR → ATERRANT → ATERRAT` (or `INTERROMPUT` if someone switches flight mode or a failsafe triggers).

| State | Action | `c2` (s since control, measured from log) | `c3` |
|---|---|---|---|
| `ESPERA` | 45 s uptime + `vigilant` `PREPARAT` | — | — |
| `ESCALFAMENT` | 20 cycles (1 s) of setpoints before requesting Offboard (PX4 requirement, rule 5) | 0.0 → 1.0 | 0.0 → 1.0 |
| `ACTIVAR` | Offboard + arm commands, retried every 1 s | 1.0 → 1.1 | 1.0 → 1.1 |
| `ENLAIRAR` | vertical climb **2.0 m above takeoff ground** (relative setpoint, §37) within ±0.15 m | 1.1 → **10.0** (8.9 s) | 1.1 → **10.0** (8.9 s) |
| `REPLANIFICAR` | publishes `/goal_pose` once and waits for the 2nd `/plan` (the 1st could be stale) | 10.0 → 10.1 (**97 ms**) | 10.0 → 10.9 (**947 ms**) |
| `SEGUIR` | 3D carrot + turn-in-place + "look before moving" | 10.1 → 38.1 (goal) → 46.1 | 10.9 → 24.1 (goal) → 32.1 |
| `ATERRAR` / `ATERRANT` | 8 s hover at goal (`land_after`) → LAND command → wait for disarm | 46.1 → **53.6** | 32.1 → **40.2** |

- **Why `REPLANIFICAR` takes 97 ms or 947 ms:** the planner responds immediately to a new goal, but the follower waits for the **2nd** `/plan` after the request (`PLANS_NOUS = 2`). In `c2` both arrived almost back-to-back; in `c3` the 2nd was the 1 Hz periodic tick. Meanwhile the drone hovers safely at 2 m.
- **"Ground Z":** on taking control, the log prints what PX4 thinks ground z is: **0.22 m** (`c2`) and **0.21 m** (`c3`) while resting on the ground (initial bias from §41). Because the climb setpoint is relative (2.22 and 2.21 m NED), the drone climbs a true 2.0 m.

---

## D.3 The 3D Carrot (`carrot_point_3d`)

Every 50 ms:
1. Project the drone onto the closest 3D path segment.
2. Advance the carrot **0.75 m along the path** (`lookahead`), stepping vertex by vertex. PX4 tracks it at speed ≈ $K_p \cdot d$; with $K_p \approx 0.95$ → **v ≈ 0.71 m/s** (calculated). Measured (`nav_monitor`): max speed **0.84 m/s** (`c2`) and **0.88 m/s** (`c3`).
3. Stop early if a constraint is violated (sampled every 6.25 cm = res/4):
   - **Climb/descent step:** $|z_{carrot} - z_{drone}| \le 0.6$ m (`max_dz_step`). PX4 commands $v_z \approx$ `MPC_Z_P` $\cdot\, \Delta z$ = 1.0 · 0.6 = **0.6 m/s** max (calculated). Clamping only z would let the drone advance horizontally *underneath* the path — straight into the obstacle it is supposed to climb over; therefore the carrot **waits behind** along the path, not just in z.
   - **Corners:** the path chord between drone and carrot must be nearly straight (no point deviating more than **0.125 m** = half a voxel from the straight line). Otherwise the carrot waits at the corner.
4. Clamp z to P34's planning layers: **[1.0, 5.5] m**.
5. **Goal reached:** within ≤ **0.20 m** (3D) of the last `/plan` point (`tol_goal`), in PX4's frame. Plan criterion 1 requires ≤ 0.30 m.

**Heading:** aligned with the path segment containing the carrot (looking where it is going). If the heading change exceeds **30°** (`turn_in_place_deg`), the drone turns in place first.

---

## D.4 Step-by-Step Turn-in-Place ([ERROR_LOG.md](ERROR_LOG.md) §48)

- **Rate:** **30 °/s** (`yaw_rate_deg`). At 95 °/s KISS-ICP struggled (§27: vision test ratio reached 0.86 of rejection). At 20 Hz, each cycle advances **1.5°** (calculated).
- **New rule:** the yaw setpoint steps **from the previous setpoint** (not from the turn's starting angle) by at most $30°/\text{s} \cdot \min(dt, 0.1\,\text{s})$.
- **Why:** previously it was a ramp from a fixed $(\psi_0, t_0)$ along the shortest arc **from $\psi_0$**. If a new plan shifted target yaw from +170° to −170° (only 20°), the shortest path from 0° flipped sign and the setpoint jumped from **+90° to −91.5°** in 50 ms (calculated in unit test). With incremental stepping, the worst single-cycle change is 1.5°.
- **Direction memory:** if the remaining error is within **20°** of ±180°, the chosen rotation direction is locked (max long-way turn **200°**). Without this, a target jittering ±2° across the antipode would oscillate back and forth forever (unit test: stayed within < 3° of start; with direction memory, completes 180°).
- **In flight (measured):** `c2` (attempt 2) executed two 179–180° turns with zero jumps; `c2` (attempt 3) executed two turns of **162°** (5.4 s calculated at 30 °/s) and **78°**; `c3` needed none (path already faces East).

---

## D.5 Never Fly Blind: Inspecting 2 m Ahead on the 3D Map

Every cycle, `unseen_ahead_3d` walks **2.0 m** along the path (`clear_ahead`) ahead of the drone, every 6.25 cm, **at each path point's actual z** (on a climb it checks where it *will* be, not its current altitude), returning the first non-FREE voxel:

| Encountered | Follower action | Rationale |
|---|---|---|
| nothing (all observed free) | `lookahead` 0.75 m | corridor is verified safe |
| **occupied** at any distance | **stop** (carrot = current pose) | updated map intersects path: planner is already replanning |
| **unknown** at distance $d$ | lookahead $= \min(0.75,\ \max(0,\ d - 1.0))$ | smooth braking down to **1.0 m** from the frontier (`STOP_UNSEEN` ≥ R_xy 0.90 m) |

- **Stuck timer:** any stop in `SEGUIR` starts a timer. At **8 s**, log warning; at **25 s**, clean LAND in place (`stuck_land`), rather than hovering until battery exhaustion. Between 1.00 and 1.25 m from the frontier (1-voxel hysteresis), the drone creeps at ≤ 0.24 m/s (calculated) and still counts as stuck so noise cannot reset the timer.
- **Measured in passing flights:** 0 stops and 0 stalls in `c2` (attempt 3) and `c3`. In `c2` attempt 2: **7 stops** and stuck-LAND at 25 s (§50, see D.6).

---

## D.6 The Blind Column Beneath the Drone and the Rangefinder ([ERROR_LOG.md](ERROR_LOG.md) §50)

**The problem (`c2` attempt 2, measured):** the drone reached within **0.04 m** horizontally of the goal, but at z ~2.7–3.0 m (having just flown over `hesco_w`). Descending to 2.12 m required entering voxels **the LiDAR had never seen**: its rings span −15° to +15°, so observing a point 0.6 m below requires standing **≥ 0.6 / tan 15° = 2.2 m** away horizontally (calculated). Result: 7 stops, 25 s timeout, LAND without reaching goal → Criterion 1 **FAIL**.

**The solution:** the drone already carries a sensor looking straight down: P32's **1D laser rangefinder** (`dist_bottom`, 49 Hz, σ 0.01 m). When the path encounters an unknown voxel, `clear_column_below` treats the drone's vertical voxel column from its current z down to **`dist_bottom` − 0.30 m** above the ground as **observed free**:
- only when both `dist_bottom_valid` and PX4's "distance sensor" bit are True;
- only flips **unknown → free** (occupied map voxels are never touched);
- only the single column directly beneath the drone (a laser beam is a line, not a cone);
- operates on a **private copy** of the follower's grid: the shared map (`mapper_3d`) is untouched.

**Example (calculated):** drone at 3.0 m, laser reads 3.0 m → column cleared from 0.30 to 3.0 m → descending to 2.12 m is no longer "flying blind".

**What is demonstrated and what is not (honesty, morning audit):**
- **Verified only in 3 unit tests** (`test_path_utils_3d.py`: clears down to 0.30 m above ground; ignores occupied and invalid cases; unblocks attempt 2's vertical descent). Calculated, not flown.
- **Never triggered in the passing flights:** **0 activations** in `c2` attempt 3 and `c3` attempt 1 (0 `Làser cap avall` lines in the follower log; the message prints the first time the cleared column lets the drone advance). Neither flight hit an unknown voxel along the path (0 stops): `c2`'s updated goal no longer required a pure vertical drop. **The 10/10 flights do not prove this feature.**
- **Extra flight `c4` (Dec 9 afternoon, D.15):** **7 measured activations** (`dist_bottom` 2.83 → 1.99 m, 3 voxels each time), each followed by an actual step-down directly above the goal (z 3.1 → 1.87 m in `vig_c4.csv`). Now confirmed: **it works in flight**. However, `c4` ended in `ENCALLAT` → LAND for a different reason (the planner lost the path in the narrow corridor), so it is not a 10/10 flight.
- **Physical limit 1:** the laser is a **1D beam** at the drone's center, clearing **1 voxel column** (0.25 × 0.25 m). The drone has a **0.386 m propeller-tip radius** (SDF): a thin obstacle beneath a rotor, outside the beam, would not be seen. That is why it only converts unknown → free and never overrides known occupied voxels.
- **Physical limit 2:** `dist_bottom` is not the raw rangefinder reading; it is **EKF2's estimate** (filtered terrain state). Passing over a cliff edge (roof to ground) introduces lag relative to the true step. The 0.30 m margin (`RNG_MARGIN`) absorbs this lag (not measured during a real edge-crossing activation).

**Altitude error vs. vertical inflation (2nd problem in the same flight):** over `hesco_w`, the drone cleared the wall by **0.65 m** (measured, Criterion 9 ≥ 0.70 → FAIL). With `r_z` = 0.70 m, inflation is $\lceil 0.70 / 0.25 \rceil$ = 3 voxels; in the worst case (surface at a voxel boundary plus the 0.35 m altitude error allowed by Criterion 7):

$$\text{margin} = (n_{voxels} + 0.5)\cdot 0.25 - 0.35 \quad\Rightarrow\quad (3+0.5)\cdot 0.25 - 0.35 = 0.525\ \text{m} < 0.70$$

With **`r_z` = 1.0 m** (4 voxels): $(4+0.5)\cdot 0.25 - 0.35 =$ **0.775 m ≥ 0.70** (calculated). On a perfect map (ground-truth boxes), fly-over height rises from 3.12 to **3.37 m** (calculated). Inflation must cover the **acceptable estimator error**, not just physical airframe dimensions.

**3rd problem (same flight):** the requested goal (−10, −1.5, 2.0) sits 0.30 m from the `ruin_w` rubble pile: landing dropped **onto the rubble** (0.45 m top), making minimum descent clearance **0.55 m** by pure geometry (calculated), regardless of software. Overnight decision: move `c2` goal to **(−9.125, −2.75, 2.0)** — same fly-over, but landing ≥ 0.94 m clear of all surfaces (calculated).

---

## D.7 Effective Goal: Where It Actually Lands

If the requested goal falls inside an inflated (forbidden) voxel, the planner snaps it to **the nearest free voxel** (within 2.0 m, P34). Because the map grows in flight, the snapped goal can shift more than once. The follower always tracks the **last point of `/plan`**.

| Flight | Requested | Final effective (last `/plan`) | To effective (Criterion 1) | To requested |
|---|---|---|---|---|
| `c2` | (−9.125, −2.75, 2.0) | (−8.88, −2.62, 2.12) → **(−9.12, −3.62, 2.12)** | **0.19 m** (follower log) | **0.92 m** xy (calculated) |
| `c3` | (10.0, −1.5, 2.0) | (9.12, −1.62, 2.12) → **(8.88, −1.38, 2.12)** | **0.20 m** (follower log) | **1.33 m** (calculated; mean true xy 1.12 m) |

- **User decision:** Criterion 1 is scored **against the effective goal**, and both numbers are always disclosed.
- **Why `c3` finishes one voxel closer than predicted (§52, calculated hypothesis, unverified):** the west face of `containers_e` lies at x = **10.28 m**, just **3 cm** past voxel boundary 10.25 m (origin −18, step 0.25). A single noisy LiDAR hit at x < 10.25 marks voxel [10.00, 10.25), advancing inflation by one full voxel (0.25 m). This errs on the safe side (1.21 m measured clearance to the wall).
- **Why z = 2.12 rather than 2.0:** voxel layer centers sit at ..., 1.875, **2.125**, ... m — the goal snaps to a voxel center.

---

## D.8 The 10 Criteria: Final Scorecard (GPS-Denied, `x500_lidar3d_rng` + `sense_gps_rng`)

Flights: `c2` attempt 3 (Dec 9, 2026 00:01–00:03, ulog `2026-12-08/23_01_11.ulg`) and `c3` attempt 1 (00:09–00:11, ulog `23_08_55.ulg`). Logs in `vols_fita5/*_c2.*`, `*_c3.*` and backups in `.nit_p35/`. All **measured** unless marked calculated.

| # | Criterion (limit) | `c2` — fly over `hesco_w` | `c3` — under roof slab |
|---|---|---|---|
| 1 | `ATERRAT` ≤ 0.30 m from effective goal, without `aterra.py` | **0.19 m** ✓ | **0.20 m** ✓ |
| 2 | failsafes = 0 | **0** ✓ | **0** ✓ |
| 3 | setpoints until LAND < 300 ms | **148 ms** ✓ | **148 ms** ✓ |
| 4 | vision arrival < 200 ms (ideal < 150) | **114.0 ms** csv (584 samples) / 112 ms ulog ✓ | **112.6 ms** csv (451) / 112 ms ulog ✓ |
| 5 | vision rejections = 0 | **0** (523/523 fused) ✓ | **0** (389/389) ✓ |
| 6 | vigilant xy max ≤ 0.35, RMS ≤ 0.12 m | **0.100 / 0.056 m** ✓ | **0.208 / 0.098 m** ✓ |
| 7 | vigilant z max ≤ 0.35 m | **0.251 m** ✓ | **0.255 m** ✓ |
| 8 | `DZ` 4; `rng_terrain`; `gnd_effect` off > 0.6 m; 0 jumps > 0.3 m | DZ 4, `rng_terrain` 100%, `gnd_effect` 0/43, jumps 0 (max 0.006), laser 2,311/2,311 ✓ | DZ 4, 100%, 0/30, jumps 0 (max 0.006), laser 1,731/1,731 ✓ |
| 9 | min true clearance ≥ 0.70 m | **0.79 m** (`hesco_w`) ✓ | **1.21 m** (`containers_e`); `building_frame_e` 1.26 m (calculated) ✓ |
| 10 | 0 new processes in flight | **0** (by construction + `ps`) ✓ | **0** ✓ |

**Additional metrics (measured):**

| | `c2` | `c3` |
|---|---|---|
| Plans during flight | 9 (A* 17.6–45.5 ms, total max 47.9) | 4 (A* 4.5–7.7 ms, total max 8.4) |
| Airborne plan | 29 points, z 2.00–3.63 m (Pass 1, 1,802 expansions) | 25 points, straight, z 2.06–2.12 m (36 expansions) |
| Max true altitude, **absolute ENU** (`ulog_seg.py`, `nav_monitor`, `vig_*.csv`) | **3.19 m** (`hesco_w` top 2.20 m) | **1.77 m** (slab at 3.40 m: 1.63 m clearance) |
| Max true altitude, **relative to arming** (`ulog_rng.py`) | **3.29 m** | **1.87 m** |
| LiDAR odometry vs. truth (`odom_monitor`) | RMS xy 0.047 m, yaw 0.33° | RMS xy 0.049 m, yaw 0.13° |
| QGC (manual control) | max gap 276 ms, `manual_lost` 0 | 240 ms, 0 |
| Control → `ATERRAT` | 53.6 s | 40.2 s |

- **Two different "max altitudes", both correct:** Gazebo spawns the drone on the ground at z = **−0.10 m** (−0.099, measured via `gz model -p` and row 1 of `vig_*.csv`). `ulog_seg.py` and `nav_monitor` report **absolute** world ENU z: 3.19 / 1.77 m. `ulog_rng.py` subtracts arming height ($z_0 = -0.10$ m) to report height **above takeoff ground**: 3.19 + 0.10 = **3.29 m** and 1.77 + 0.10 = **1.87 m** (measured: 3.286 and 1.871). Difference **0.10 m** = $-z_0$. Obstacle clearances (`nav_monitor`, Criterion 9) use absolute ENU, matching the obstacle bounding-box frame.
- **Where `c2` crosses `hesco_w` (measured, `vig_c2.csv`):** **31 samples** within the barrier footprint (x −7.94..−6.87), with y −1.93..−1.81 (the barrier spans y −3.64 to +0.64, centered at −1.5): **it flies right over the middle**, not the edge. True altitude on those samples is **3.17–3.19 m** → **+0.97 m** above the 2.20 m top (calculated). The 0.79 m Criterion 9 minimum is not here: it occurs in 3D at (−8.58, −2.02, 2.66), descending past the west face.
- **Why `c3` has double `c2`'s vigilant xy error (§52, calculated):** the error is almost purely **tangential** (−0.06 to −0.10 m), which at 8–10 m from the origin corresponds to a **−0.5°** heading error — the initial heading accuracy limit from §26 (RMS 0.52°). Because `c3` flies 9 m in a straight line, $9 \cdot \tan 0.5° \approx 0.08$ m. Rule of thumb: **0.5° ≈ 9 cm per 10 m**.
- **Why the 199–206 ms in `ev_monitor`'s `RESUM TOTAL` does not count:** it happens +5.6 s *after* landing, when the script runs `gz model -p` (a new process, §22). Criterion 4 is scored from `control − 5 s` to `ATERRAT`.

---

## D.9 The Criterion 8 Evaluator Was Wrong Too ([ERROR_LOG.md](ERROR_LOG.md) §51)

`ulog_rng.py` initially reported `gnd_effect True amb z > 0.6 m: 1/45` on `c2`. Inspecting the sample: true z was **0.64 m** above the **takeoff** ground, yet the rangefinder read **0.40 m** (ground baseline 0.16–0.18) → **0.22–0.24 m above local ground**: the terrain where `c2` lands in `baylands` is ~0.4 m higher than the origin. Ground effect was genuinely active. The evaluator now computes local AGL from the rangefinder (reading − median over the 2 s before arming) and prints both metrics: `c2` **0/43**, `c3` **0/30**. Lesson: **"altitude" is always altitude above *something***.

---

## D.10 The Ground Control Station Is Part of the Aircraft ([ERROR_LOG.md](ERROR_LOG.md) §49)

`c2` attempt 1 (overnight, unattended monitor): failsafe Land **1.5 s** after arming. The drone never lifted off.
- **Numbers (measured):** QGC went silent for **2,968 ms** (PX4 `COM_RC_LOSS_T` limit 0.5 s). In QGC's log (`/tmp/FlightData*.mavlink`), it dropped to **1 message per second** (previously p50 40 ms).
- **Cause:** GNOME screen blanking turned off the display after **300 s** of inactivity; with the monitor off, QGC's vsync-locked render loop throttles to ~1 Hz, taking the virtual joystick down with it. Turning the monitor back on restored **≈ 24 Hz**, max gap 98 ms.
- **Rule:** before any unattended flight, verify `xset q` → `Monitor is On` + idle inhibitor active, and check QGC's tlog for virtual joystick (msgid 69) gaps < 150 ms.

---

## D.11 Key P35 Parameters

| Parameter | Value | Rationale |
|---|---|---|
| `altitude` | 2.0 m (relative to takeoff ground) | §37 / §41 |
| `lookahead` | 0.75 m | v ≈ 0.71 m/s (calculated) |
| `max_dz_step` | 0.6 m | v_z ≤ ~0.6 m/s with `MPC_Z_P` 1.0 |
| `z_min` / `z_max` | 1.0 / 5.5 m | P34's planning layers |
| `tol_goal` | 0.20 m (3D) | tighter than Criterion 1's 0.30 m |
| `turn_in_place_deg` / `yaw_rate_deg` | 30° / 30 °/s | §27 |
| `TURN_KEEP_DIR` / `TURN_DT_MAX` | 20° / 0.1 s | §48 |
| `clear_ahead` / `STOP_UNSEEN` | 2.0 m / 1.0 m | look before moving; ≥ R_xy 0.90 |
| `unseen_timeout` / `stuck_land` | 8 s / 25 s | warning / LAND on stall |
| `RNG_MARGIN` | 0.30 m | free column down to 0.30 m above laser-sensed ground (§50) |
| `start_delay` / `land_after` | 45 s / 8 s | stack startup margin and goal hover |
| planner `r_z` | **1.0 m** (was 0.70) | 0.775 m worst-case margin under Criterion 7's altitude error (§50) |

---

## D.12 Real Pitfalls from This Part ([ERROR_LOG.md](ERROR_LOG.md))

- **§46 — A plan is only valid from where it was computed:** computed on the ground, it starts at z = 1.12 m; after takeoff the drone would have plunged 0.6 m. Solution: `REPLANIFICAR` airborne.
- **§47 — Even an "idle" node uses 13.4% CPU:** subscribing to 49 Hz PX4 topics in Python is expensive. Also, open sky returns ±inf and is never marked free in the map (did not stall any flight).
- **§48 — Fixed-origin ramps:** a tiny target change can cause a huge setpoint jump.
- **§49 — Host display blanking can force the drone to land.**
- **§50 — Every sensor has a blind cone;** inflation must cover estimator error; and goals must be chosen with landing clearance in mind.
- **§51 — Evaluator using the wrong altitude reference.**
- **§52 — Quantized map:** obstacle boundaries shift by up to 1 voxel; heading error grows linearly with distance.

---

## D.13 Recommended Experiments

1. **On the ground, `yaw_rate_deg:=60`** with `follower:=true` and a goal behind the drone: watch `ev_monitor` to see if vision innovation ratio approaches the rejection gate (at 30 °/s, `c2` rotated 162° cleanly).
2. **Offline:** in `test_path_utils_3d.py`, set `TURN_KEEP_DIR` to 0 and see which unit test fails and why.
3. **Back-of-the-envelope calculation:** with `r_z` = 1.25 m, what is the worst-case clearance? $(5 + 0.5) \cdot 0.25 - 0.35 = ?$ And at what height would it clear `hesco_w`? (Hint: the 2.20 m top falls in voxel [2.00, 2.25).)
4. **Flight (with permission):** `c3` with `HOLD=20`: observe whether vigilant's xy error grows while hovering 9 m from the origin (§26 heading hypothesis).

---

## D.14 The 4 Overnight Decisions (Without User) and How They Were Validated

On the night of Dec 8–9, P35 ran autonomously (no `git commit`; commit `033b9bf` was created on Dec 9 at 14:13, after audit). Four design decisions were made **without consulting the user**. All are documented in [ERROR_LOG.md](ERROR_LOG.md) and none relaxes any plan §4 criterion:

| # | Decision | Rationale (numbers) | Validation | What it does NOT prove |
|---|---|---|---|---|
| 1 | **`turn_yaw_step`**: turn-in-place steps from last setpoint, ≤ 30 °/s · min(dt, 0.1 s), direction memory within ±20° of 180° (§48) | old ramp jumped from +90° to −91.5° in 50 ms when a new plan crossed 180° (calculated in unit test) | 5 unit tests; in flight: two 179–180° turns (`c2` attempt 2), 162° and 78° (`c2` attempt 3), zero jumps | no mid-turn replan actually crossed 180° in flight (the jump trigger never occurred live) |
| 2 | **`r_z` 0.70 → 1.0 m** (`planner_3d_node` and `plan_path_3d` default) (§50) | attempt 2: 0.65 m true clearance over `hesco_w` (< 0.70); worst-case margin 0.525 → **0.775 m** (calculated) | 2 new tests (fly-over and slab with `r_z` 1.0) and both flights: 0.79 m (`c2`), 1.21 m (`c3`) | 0.775 m is a calculated worst case; live flights saw typical bias (+0.25 m), not the 0.35 m limit |
| 3 | **`clear_column_below`**: column below drone down to `dist_bottom` − 0.30 m counts as observed free (§50) | attempt 2: 7 stops and stuck-LAND above the goal (voxels below never seen) | 3 unit tests; **flight `c4` (Dec 9 afternoon): 7 activations** (D.15) | 0 activations in the 10/10 flights; `c4` did not reach the goal; 1D beam vs. 0.386 m rotor radius; EKF2-filtered `dist_bottom` (D.6) |
| 4 | **`c2` goal → (−9.125, −2.75, 2.0)** and **`ulog_rng.py` using LOCAL AGL** (§50, §51) | (−10, −1.5) landed on rubble: 0.55 m descent clearance by geometry (calculated); evaluator counted 1/45 `gnd_effect` at 0.24 m true local AGL | `c2` attempt 3 10/10; evaluator: 0/43 (`c2`), 0/30 (`c3`), with legacy count still printed alongside | `c2`'s route differs from the original plan; Criterion 8 "z > 0.6 m" is interpreted as height above local ground (explained in §51) |

**Takeaway rule:** any decision taken without the user must record the motivating measurement, the test verifying it, and what remains **unproven**. The auditor specifically flagged #3: being in the code and passing unit tests is not the same as having flown.

## D.15 Extra Flight `c4`: Downward Laser in Action (Dec 9 Afternoon, [ERROR_LOG.md](ERROR_LOG.md) §53)

**Why:** the audit noted `clear_column_below` had never triggered in flight. The user requested a flight forcing it: goal **(−9.125, −2.75, 1.5)**, low and behind `hesco_w`, inside the corridor toward `ruin_w`. Criteria locked **before** flying (plan §4.4): the 10 standard ones + **Criterion 11** (≥ 1 `Làser cap avall`, ≥ 1 `Aproximació final`, 0 `ENCALLAT ... LAND`).

**2 new pieces for this flight (tested and later MANUALLY DISCARDED, not in repo):**
- **Final approach** (`final_approach_3d`): an emulator showed the path descended **diagonally**, so the laser (which only sees the drone's own column) never saw the goal's column 0.18 m away. When stalled within ≤ 1.5 m horizontally and ≥ 0.25 m above the goal, it switches to an **L-shaped** descent: first horizontally to directly overhead (strictly through observed free, non-inflated voxels), then straight down (where the laser *does* see). 7 unit tests.
- **Heading on near-vertical segments** (after attempt 1): `horizontal_segments_3d` (> 0.02 m in xy and ≤ 63° slope). 2 unit tests. Total **496 tests**.

| | Attempt 1 (16:09) | Attempt 2 (16:17) |
|---|---|---|
| `Làser cap avall` | **7** (`dist_bottom` 2.83 → 1.99 m) | 0 |
| `Aproximació final` | **1** (horizontal 0.13 m, laser 1.94 m) | 0 |
| Outcome | `ENCALLAT` 25 s → LAND at (−9.05, −2.96) | `ATERRAT` 0.19 m from **shifted** goal (−9.12, −3.88, 1.62) |
| Distance to requested goal (xy, calculated) | 0.22 m (but no `Objectiu assolit`) | 1.17 m |
| 175–180° turns-in-place | 7 (~45 s lost) | 0 |
| Failsafes / max vision / vigilant xy / min clearance | 0 / 116 ms / 0.176 m / 0.92 m | 0 / 112 ms / 0.146 m / 1.10 m |

**Why it fails (numbers):** the corridor is 2.36 m wide between the wall (x −10.30) and `hesco_w` (x −7.94). Inflation subtracts 0.90 m on each side → **0.56 m left**: just 1–2 columns of 0.25 m voxels. On every new cloud the inflation boundary shifts by 1 voxel and the planner re-snaps the goal to the nearest free voxel, bouncing around: **8 and 9 goal shifts** measured. In attempt 1 it ran out of path (`max_expansions`); in attempt 2 the goal was pushed out of the corridor altogether. *Hypothesis*: the map is not logged, so it could not be inspected voxel by voxel.

**What is demonstrated and what is not:**
- **Demonstrated in flight:** `clear_column_below` and the L-shaped final approach activate and step the drone down directly above the goal (true z steps 3.1 → 2.9 → 2.5 → 2.14 → 1.87 m).
- **NOT demonstrated:** a passing `c4` flight (Criteria 1 and 11: **FAIL**). The yaw fix was only verified in unit tests (attempt 2 had no vertical descent).
- **Rule:** do not run a 3rd attempt tweaking the goal or criteria after seeing the outcome. A fair test requires a corridor ≥ 2 × 0.90 + 0.75 = **2.55 m** (≥ 3 free columns) or a cap on goal snapping distance.

### Known Limitations of the 3D Follower (Commit `033b9bf`, Found in Flight `c4`)

1. **Goal instability in narrow corridors:** if the goal falls inside inflation, the planner snaps it to the nearest free voxel **without a distance limit or operator warning**. With 0.56 m left after inflation (2.36 m corridor), it shifted 8 and 9 times and once landed it 1.17 m away, outside the corridor. A fair test needs a gap ≥ 2 × 0.90 + 0.75 = **2.55 m**.
2. **~179° turns during vertical descents:** the B-spline zigzags by millimeters over 0.13 m in xy, and `path_yaws_3d` computes yaw from any segment with > 1e-6 m horizontal length. Heading flips from +64° to −101° and the drone executes a turn-in-place on every step (7 turns, ~45 s wasted in `c4` attempt 1).
3. **Diagonal descent to a low goal behind an obstacle:** the 1D laser sees only the drone's own column, not the goal's column (calculated with the emulator: 0 activations and stall). The drone can stall near the goal without reaching it.
4. **Planner returning no path near the goal:** in `c4` attempt 1, A* exhausted `max_expansions` (2,500 + 2,500) for 25 s → clean LAND.
5. **Previously known (D.6):** the laser is a 1D beam (propeller radius 0.386 m) and `dist_bottom` is EKF2-filtered.

**Fixes tested and MANUALLY DISCARDED (Dec 9 ~16:40):** L-shaped final approach (`final_approach_3d`, 7 tests) and `horizontal_segments_3d` (yaw only from segments > 0.02 m in xy and ≤ 63° slope, 2 tests). Total passing with them: 496 tests. Not committed to the repo; the 391-line diff is preserved at `vols_fita5/c4_eines/c4_codi_descartat.patch` in case they are revisited.
