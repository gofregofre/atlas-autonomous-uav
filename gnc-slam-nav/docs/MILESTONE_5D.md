> **Language:** **English** | [Català](ca/EXPLICACIO_FITA_5D.md)

# Milestone 5 Engineering Guide (Part 5d): Volumetric Smoke, 77 GHz mmWave Radar, Doppler, and 2-Layer Sensor Fusion

This guide does not walk through the Python code line by line. It explains **which processes are running, how data flows between them (over which transport, at what rate, how many bytes, and on which clock)** and **what equations and design decisions** sit behind every component. Every number is tagged with its provenance: **measured** (in an offline experiment using the real nodes, in the 160 s ground test, or in flight `d1`, December 9–10, 2026), **calculated** (here, by unit tests, or from closed-form formulas), or **not measured**. Full investigations, including rejected hypotheses, live in [ERROR_LOG.md](ERROR_LOG.md) §3–§5.

**Guide status:** Phase 36 (smoke), 37 (radar + Doppler), 38 (fusion, A/B comparison, and 160 s ground test), and 39 (flight `d1` + experiment `d2`) completed in autonomous execution (night of Dec 9–10, 2026), reviewed on Dec 11 ([ERROR_LOG.md](ERROR_LOG.md) §61), and **closed at commit `6b80377`**. New code lives inside `ros2_ws/src/drone_slam_nav/`; zero changes to `PX4-Autopilot/`, `px4_msgs/`, `px4_ros_com/`, or `kiss-icp/`.

> **Results in 6 lines:**
> - **Flight `d1` (GPS-denied, smoke curtain in front of `hesco_w`, smoke-degraded LiDAR feeding odometry, radar fused into map): 10/10 criteria** on attempt 2. Lands **0.19 m** from the effective goal; horizontal PX4 − ground-truth error **RMS 0.085 m** (max 0.270); max vision interval **111.4 ms**; minimum obstacle clearance **0.86 m**; 0 failsafes (measured).
> - Attempt 1 (9/10) uncovered **our own bug** (180° turns-in-place caused by near-vertical path segments, §7.2): fixed with 3 new unit tests before re-flying.
> - **Ground A/B test (offline, real nodes):** LiDAR alone → **509 phantom-wall voxels** and path **0.55 m** from `hesco_w` (< 0.90 m safety margin); LiDAR + radar → 32 phantoms inside the curtain and path at **0.93 m** (measured).
> - **Experiment `d2` (offline, 360° smoke):** KISS-ICP gets lost (**7.14 m RMS** over 14.9 m); integrated radar Doppler ego-velocity drifts only **0.106–0.120 m RMS** (0.8–0.9% of distance) (measured).
> - Smoke and radar are **software-emulated** (not native Gazebo sensors) and the radar is **geometric** (no EM wave propagation). The "brain" (mapper, planner, follower) **never knows where the smoke is** (§9).
> - **Not implemented:** fusing Doppler velocity into PX4 EKF2 (`EvCtrl::VEL`, optional). FAST-LIO2 and thermal camera were rejected during audit.

---

## 0. Quick Answers

**"Volumetric smoke"**: the smoke is not a Gazebo mesh; it is a **mathematical cloud** (an ellipsoid whose density peaks at the center and tapers to zero at the boundary) that our `smoke_sim_node` applies to each LiDAR sweep before any downstream node sees it. It reproduces what real smoke does to a 905 nm laser: **attenuates** returns passing through it, **injects** false returns inside it (backscatter), and **drops** some returns completely.

**"β" (extinction coefficient, in 1/m)**: how much light is lost per meter of smoke. Koschmieder's law: visibility $V \approx 3.912 / \beta$. Our smoke has $\beta_0 = 1.0$/m at the core → **V ≈ 3.9 m** (calculated): dense smoke.

**"Backscatter"**: smoke aerosols (~1 µm, comparable to the 0.905 µm laser wavelength) scatter light back toward the receiver. The LiDAR thinks "something solid" sits 1–3 m into the smoke: a **weak, spatially dispersed false return**.

**"77 GHz mmWave radar"**: a millimeter-wave radar like those used in automotive ADAS (and some UAVs). Wavelength $\lambda = c/f = 3\cdot10^8 / 77\cdot10^9 = $ **3.9 mm** (calculated), ~3,900× larger than a smoke particle: smoke is invisible to it (negligible Rayleigh scattering). The trade-off is **low angular resolution**: 5° × 10° cells versus 1° × 2° for LiDAR, and 50–60 detections per sweep versus 5,760.

**"Doppler"**: beyond range, radar measures the **radial velocity with which each echo approaches or recedes** ($v_r$). In a static world, all radial velocities arise purely from the drone's own motion: with ≥ 3 echoes along distinct bearings, you can solve for the **drone's 3D velocity** ("ego-velocity") without GPS and without LiDAR visibility.

**"2-layer fusion"**: Milestone 5c's 3D occupancy map (0.25 m log-odds voxels) now maintains **two layers**: one from LiDAR (sharp, but blinded by smoke) and one from radar (coarse, but sees through smoke). A fusion rule decides which layer governs each voxel (§5).

1). All applied; table of where each is verified in §9.

---

## 1. Running Processes and Communication Architecture

### 1.1 New Processes in 5d (Layered on Top of the Full 5a + 5c Stack)

`fita5d_smoke.launch.py` includes 5c's launch (`fita5c_nav3d.launch.py`, which in turn includes 5a's) and adds 3 nodes plus RViz2. In the 160 s ground test (§6, `follower:=false`), the launch started **17 long-lived processes** (all later reported «finished cleanly», §57); adding `gz sim`, `px4`, and `MicroXRCEAgent` (launched externally) gives **20 running processes** (measured). In flight `d1` (`follower:=true`), `path_follower_3d` adds one more (18 + 3 = 21); the 15 `create` entries in the log are one-shot obstacle spawners that exit immediately.

| New process | Role | Subscribes | Publishes | Rate |
|---|---|---|---|---|
| `smoke_sim_node` | **world** (like Gazebo): applies smoke | `/lidar3d/points` (clean), `/ground_truth/pose`, `config/smoke_zones.yaml` | `/lidar3d/points_degraded`, `/smoke/markers` | 10 Hz (cloud), 0.5 Hz (markers) |
| `mmwave_radar_node` | **world**: synthesizes radar detections | `/lidar3d/points` (**clean**: smoke does not affect radar), `/ground_truth/pose` (for Doppler) | `/radar/points`, `/radar/fov_marker` | 10 Hz |
| `doppler_ego` | **brain**: ego-velocity from Doppler | `/radar/points` | `/radar/ego_velocity` | 10 Hz |
| `rviz2` (with `config/fita5d.rviz`) | visualization | all | — | 31 fps (measured in 38b) |

Two 5c nodes **re-wire their input** (fix D2, §2.6): `ground_filter` (→ KISS-ICP → EKF2) and `mapper_3d` now subscribe to **`/lidar3d/points_degraded`** (the smoke-corrupted cloud), not the clean one.

> **Key boundary:** `smoke_sim_node` and `mmwave_radar_node` act as **the simulator** (they are allowed to read ground truth: where the smoke is, where the drone is). Everything downstream of `/lidar3d/points_degraded` and `/radar/points` is **the onboard brain** and never reads `smoke_zones.yaml` or `/ground_truth`. On a real aircraft, the first two nodes would not exist: smoke and radar would be physical.

### 1.2 Milestone 5d Data-Flow Diagram

```text
 Gazebo ──gz──► lidar3d_bridge ──/lidar3d/points (clean, 10 Hz, 184 KB)──┬──► smoke_sim_node ──/lidar3d/points_degraded (10 Hz, 184 KB)──┬──► ground_filter ► lidar_stabilizer ► KISS-ICP ► ev_publisher ► PX4 EKF2
                                                                         │        ▲  (reads smoke_zones.yaml & /ground_truth/pose)       └──► mapper_3d (2 Hz)
                                                                         │                                                                     ▲   │
                                                                         └──► mmwave_radar_node ──/radar/points (10 Hz, ~1.1 KB)───────────────┘   ├─/map3d/grid_bytes (1 Hz, 663 KB)► planner_3d_node ► /plan ► path_follower_3d ► PX4
                                                                                    ▲ (/ground_truth/pose, solely to synthesize Doppler)  │        └─/map3d/radar_occupied (cyan), /map3d/occupied ► RViz2
                                                                                    └─────────────────────────────────────────────────────┴──► doppler_ego ──/radar/ego_velocity (10 Hz)  [logged; NOT sent to PX4]
```

### 1.3 Data-Rate Budget (Calculated from Measured Sizes)

| Topic | Size per message | Rate | Bandwidth | Subscribers (measured in 38b) |
|---|---|---|---|---|
| `/lidar3d/points` | 5,760 points × 32 B = 184 KB | 10 Hz | 1.84 MB/s | `smoke_sim_node`, `mmwave_radar_node` |
| `/lidar3d/points_degraded` | 184 KB (same 5,760 points, same layout) | 10 Hz | 1.84 MB/s | **2**: `ground_filter` + `mapper_3d` (D2 live) |
| `/radar/points` | ~55 points × 20 B (float32 x, y, z, rcs, doppler) ≈ 1.1 KB | 10 Hz | ~11 KB/s | `mapper_3d`, `doppler_ego` (NOT RViz2: no `map → base_link` TF) |
| `/radar/points_map`, `/radar/fov_map` | latest radar detections and FOV cone, transformed into `map` by `mapper_3d` | on each integration (~2 Hz) | < 2 KB/s | RViz2 (`config/fita5d.rviz`) |
| `/radar/ego_velocity` | `TwistWithCovarianceStamped` (~0.3 KB) | 10 Hz | ~3 KB/s | (logging) |
| `/smoke/markers` | ≤ 25 spheres (D8) | 0.5 Hz | < 10 KB/s | RViz2 |

Smoke **adds no new heavy topic to the EKF2 critical path**: the degraded cloud simply replaces the clean cloud at `ground_filter`'s input. What it does add is **one extra hop** (one process) on the critical path: §2.7.

### 1.4 QoS and Clocks

- Point clouds and radar: `sensor_data` (BEST_EFFORT, KEEP_LAST): if one drops, the next arrives 100 ms later.
- `/smoke/markers`, `/radar/fov_marker`, `/map3d/*`: RELIABLE + TRANSIENT_LOCAL (RViz2 receives them even if opened late).
- **Clocks (D8):** `/lidar3d/points` carries Gazebo's **simulation clock**; `/ground_truth/pose` carries ROS **wall clock**. `smoke_sim_node` copies the original cloud's `header.stamp` **verbatim**, and radar and `doppler_ego` preserve the same timestamp. Verified: **406/406** KISS-ICP odometry messages timestamp-matched through smoke → `ground_filter` → KISS-ICP, and **594/594** Doppler velocities matched to their source cloud (measured, §54–§55). Altering the stamp would make `ev_publisher` (which matches by timestamp) send mis-timed poses to PX4.

---

## 2. Volumetric Smoke: Ray-by-Ray Mathematics

### 2.1 Smoke Zones (`config/smoke_zones.yaml`)

Each zone is an ENU ellipsoid centered at $(x_c, y_c, z_c)$ with semi-axes $(r_x, r_y, r_z)$ and yaw $\psi$. Extinction profile:

$$\beta(\mathbf{p}) = \beta_0 \cdot \max\!\left(0,\; 1 - u^2(\mathbf{p})\right)^{\gamma}, \qquad u^2 = \left(\tfrac{\Delta x'}{r_x}\right)^2 + \left(\tfrac{\Delta y'}{r_y}\right)^2 + \left(\tfrac{\Delta z'}{r_z}\right)^2$$

| Scenario | Center (m) | Semi-axes (m) | β₀ (1/m) | γ | Usage |
|---|---|---|---|---|---|
| `cap` | — | — | — | — | control (synthetic intensity only, D1) |
| `sector_hesco` | (−5.7, −1.5, 1.6) | 0.9 × 4.0 × 2.0 | 1.0 | 1 | **flight `d1`**: 1.8 m-thick curtain 0.27 m in front of `hesco_w` (x −7.4); from the origin it occludes **68 of 360 LiDAR columns** (calculated, unit test) |
| `sector_building` | (6.3, −1.5, 1.6) | 0.9 × 4.0 × 2.0 | 1.0 | 1 | alternative in front of `building_frame_e` (63 columns); **discarded for `d1`** (§5.5) |
| `immersio_360` | (0, 0, 2.0) | 14 × 14 × 6 | 1.0 | 1 | **offline only** (`d2`): drone immersed in 360° smoke |

### 2.2 Step 1: Ray Entry and Exit (Ray–Ellipsoid Intersection)

For each of the 5,760 rays (sensor origin $\mathbf{o}$, unit direction $\hat{\mathbf{d}}$, measured range $R$), the ray is transformed into unit-sphere coordinates (a single **3 × 3 matrix** rotating by −ψ and scaling by inverse semi-axes) and a quadratic $a t^2 + b t + c = 0$ is solved. Its roots $t_{\text{in}}$ and $t_{\text{out}}$ clip against $[0, R]$ to yield the active segment $[t_{\text{in}}, t_{\text{out}}] \cap [0, R]$. Fully vectorized: **0 Python loops per ray**.

### 2.3 Step 2: Optical Depth $\tau$

$$\tau = \int_{t_{\text{in}}}^{t_{\text{out}}} \beta(\mathbf{o} + t\hat{\mathbf{d}})\,dt$$

Inside the smoke, $1 - u^2(t)$ is a degree-2 polynomial in $t$. Centering at the segment midpoint ($s = t - t_{\text{mid}}$, half-width $h$) cancels odd terms and yields an **exact closed form** (calculated; [ERROR_LOG.md](ERROR_LOG.md) §54):

- $\gamma = 1$: $\tau = \beta_0\,(2h\,w_0 + \tfrac{2}{3}h^3 w_2)$
- $\gamma = 2$: $\tau = \beta_0\,(2h\,w_0^2 + \tfrac{2}{3}h^3(w_1^2 + 2w_0 w_2) + \tfrac{2}{5}h^5 w_2^2)$

This matches the design's 5-point Gauss-Legendre quadrature (exact up to degree 9): a unit test verifies agreement over 400 oblique rays to relative tolerance `1e-10`. Other $\gamma$ values fall back to Gauss-Legendre.

**Example (calculated):** a ray piercing `sector_hesco` straight through its center along the thin axis ($r_x = 0.9$ m, $\gamma = 1$): $\tau = \beta_0 \cdot \tfrac{4}{3} r_x = 1.0 \cdot 1.2 = $ **1.2**.

### 2.4 Step 3: Two-Way Beer–Lambert Attenuation and Return Dropout

Light travels the path **twice** (outbound to target and back):

$$T = e^{-2\tau}$$

- **D1 (synthetic intensity):** Gazebo's LiDAR does not model surface reflectivity (outputs intensity 0 everywhere). Left unfixed, the entire world would look "low intensity" and the smoke classifier would flag everything as smoke. Hence every solid hit receives random $I_0 \in [180, 220]$ **before** smoke attenuation, then $I = I_0 \cdot T$.
- **Probability of keeping the true return:** $P_{\text{ret}} = \text{clip}\big(T\,(1 - \alpha\,(R/R_{\max})^2),\,0,\,1\big)$ with $\alpha = 0.30$, $R_{\max} = 30$ m; if $T < T_{\min} = 0.08$ the true return is dropped.

**Example (calculated), the Step-2 ray hitting `hesco_w` at 7.4 m:** $T = e^{-2.4} = 0.091$ → the wall returns with $I \approx 200 \cdot 0.091 = $ **18** (below the "weak" threshold of 45) and only **~9%** of the time ($P_{\text{ret}} \approx 0.091 \cdot (1 - 0.3 \cdot 0.061) = 0.089$). Behind the curtain, the wall practically vanishes from LiDAR.

### 2.5 Step 4: Backscatter (False Returns)

When a ray traverses sufficiently dense smoke ($\tau > 0.15$):

$$P_{\text{bs}} = p_{\text{bs,max}} \cdot (1 - e^{-2\tau}), \qquad p_{\text{bs,max}} = 0.45$$

the true hit is replaced by a **false return** at $r_{\text{bs}} = \text{clip}\big(t_{\text{in}} + \text{Exp}(2\bar\beta) + \mathcal{N}(0,\,0.20\text{ m}),\ t_{\text{in}},\ \min(t_{\text{out}}, R)\big)$ with **intensity 8–28**.

**Example (calculated):** the center ray ($\tau = 1.2$) has $P_{\text{bs}} = 0.45 \cdot (1 - 0.091) = $ **0.41**: in 4 out of 10 sweeps, that ray reports a "wall" inside the smoke, jumping to a different depth every sweep.

**D5 (no-return sky rays):** ~50% of beams pointing at open sky arrive as `±inf` ([ERROR_LOG.md](ERROR_LOG.md) §47). A real beam aiming at the sky **through smoke** still experiences backscatter. To preserve that (without NaN/inf arithmetic), they are assigned $R_{\text{eff}} = 30$ m along Gazebo's 16 × 360 beam grid.

### 2.6 D2: Odometry Sees the Smoke Too

In the initial design, KISS-ICP received the **clean** cloud while only the mapper got degraded points — claiming "flight in smoke" while odometry enjoyed clear air would be misleading. Now `ground_filter` subscribes to `/lidar3d/points_degraded` (`smoke_odom:=true` by default). Results (measured):

| Setup | Smoke | KISS-ICP xy RMS error |
|---|---|---|
| Offline, `c2`-like route (§54) | none / `sector_hesco` | 0.033 / **0.027 m** (criterion < 0.15) |
| Offline, 4 × 4 m square (§54) | `immersio_360` | **4.885 m** (max 8.48), yaw up to 179.9° |
| 160 s ground test (§58) | `sector_hesco` | 0.005 m (stationary drone) |
| **Flight `d1`** (§59) | `sector_hesco` | **0.073 m** (max 0.18) over 22.1 m, yaw 0.29° |

**Why it survives sector smoke:** the curtain blocks ~68 of 360 columns (~19%); the remaining ~300° still lock onto crisp walls. **Why it fails in 360° smoke:** no true surfaces remain; backscatter points hover 1–3 m **from the drone**, riding along with it, so ICP "sees" a stationary world.

### 2.7 Computational Cost (D8: Smoke Now Sits on EKF2's Critical Path)

| Measurement (10 Hz node) | Before optimization | After |
|---|---|---|
| Smoke kernel, sector, p50 | 1.8–2.3 ms | **1.46–1.96 ms** (max 2.56) |
| Smoke kernel, 360°, p50 | 3.42 ms | 2.70 ms (offline only, never in flight) |
| No smoke, p50 | — | 0.62 ms |
| Full stack (38b) | — | p50 1.95 ms (full callback 2.86 ms), **4.3% of a core** |
| Flight `d1` | — | p50 1.85–2.23 ms (max 4.14); full callback p50 2.65–3.11 ms (max 5.33) |

Optimization ([ERROR_LOG.md](ERROR_LOG.md) §54) came from the closed-form $\tau$ and the fused 3 × 3 transform. **Benchmarking lesson:** the exact same function took **1.46 ms** in a tight loop versus **3.02 ms** called every 100 ms: a "cold" CPU/cache between clouds makes Python ~2× slower. Always benchmark at the live cadence.

---

## 3. Emulated 77 GHz mmWave Radar

### 3.1 How Each Radar Sweep Is Synthesized

`mmwave_radar_node` takes the **clean** LiDAR cloud (smoke does not affect 77 GHz radar) and emulates a UAV radar modeled on the TI IWR6843 (spec in `mmwave_core.DEFAULT_RADAR`):

| Step | Setting |
|---|---|
| 1. Crop to FOV | azimuth **±60°**, elevation **±15°** (D4), range 0.5–15 m |
| 2. Bin into angular cells | **5° × 10°** → 24 × 3 = **72 cells** (D4: 3 vertical bands, not 4) |
| 3. First echo per cell | nearest return (radar beam hits the closest reflector) |
| 4. Probability of detection | $P_D$ sampled uniformly in [0.75, 0.92] per sweep |
| 5. Measurement noise | $\sigma_r = 0.08$ m, $\sigma_{az} = 2.5°$, $\sigma_{el} = 4.5°$ |
| 6. Clutter (false echoes) | 1–3 per sweep, random Doppler ±3 m/s, RCS −15..−5 dBsm |
| 7. Doppler | $v_r = -\hat{\mathbf{d}}\cdot\mathbf{v}_{\text{radar}} + \mathcal{N}(0,\,0.05\text{ m/s})$ |
| 8. RCS | synthetic 0–15 dBsm (**non-physical**: explicitly disclosed) |

Output: **43–59 detections per sweep** (~2 clutter) (measured: 47.8 offline, 58.6 on ground, 43.1–58.7 in flight).

**What "coarse" means in meters (calculated):** at 10 m, angular noise spans $10 \cdot \tan 2.5° = $ **0.44 m** laterally and $10 \cdot \tan 4.5° = $ **0.79 m** vertically (~3 voxels of 0.25 m). That is why radar alone cannot thread between the pillars of `building_frame_e` (§5.5).

### 3.2 D3: Radar Mounting Offset (The 33 cm Shift)

The radar is emulated at the LiDAR's mounting point, **0.33 m above** the drone center (`base_link`). Detections are published in `base_link` by **adding** $(0, 0, 0.33)$ (`RADAR_ORIGIN`), and `doppler_ego` computes bearings from that same origin. Without this offset, every radar obstacle would sit 0.33 m (1.3 voxels) below LiDAR obstacles. Unit test: LiDAR point (5, 0, 0) appears at (5, 0, 0.33) in `base_link`.

### 3.3 D6: Where Velocity Comes From to Synthesize Doppler

The emulator needs true drone velocity to synthesize $v_r$. `/ground_truth/pose` runs on a **50 Hz timer that repeats Gazebo's latest pose**; naive sample-to-sample differentiation yields huge spikes. Fix (`PoseVelocity`): discard duplicates (identical pose < 40 ms apart) and **fit a straight line** over poses from the past 0.2 s (extending to 0.4 s if fewer than 3 unique poses).

| Method (40 Hz Gazebo, unit test) | RMS error | Max |
|---|---|---|
| Raw 50 Hz finite difference | 0.59 m/s | 1.14 m/s |
| Linear fit over ≥ 0.1 s | **0.041 m/s** | 0.091 m/s |

(Calculated, unit test.) On a real UAV none of this exists: the radar **directly measures** Doppler shift.

### 3.4 Cost ([ERROR_LOG.md](ERROR_LOG.md) §55, §58)

| | Standalone offline | Full stack (38b) |
|---|---|---|
| `mmwave_radar_node` | 1.85–2.01% of a core (callback p50 1.18–1.21 ms) | **3.6%** (callback p50 1.74 ms) |
| `doppler_ego` | 1.26–1.52% | 1.9% |

Honest note: Phase 37's < 2% criterion barely passed offline (~1.2% actual compute + **1.05%** baseline cost of an empty node with the same subscriptions); with 20 processes running, every node uses more CPU (likely cache contention, unproven). Does not affect vision (§6).

---

## 4. Doppler Ego-Velocity (`doppler_ego`)

### 4.1 Measurement Equation

In a static environment, every detection $i$ satisfies:

$$v_{r,i} = -\hat{\mathbf{d}}_i^\top \mathbf{v} + \varepsilon_i$$

$M$ detections → $M$ linear equations in 3 unknowns ($v_x, v_y, v_z$). With ~50 detections the system is heavily overdetermined.

**Example (calculated):** drone flying forward at 0.7 m/s; an echo at 30° azimuth and 0° elevation has $v_r = -0.7 \cos 30° = -0.61$ m/s (approaching). An echo at 90° (abeam) has $v_r = 0$.

### 4.2 RANSAC + Least Squares

1. **RANSAC:** 40 random triplets of detections; each triplet solves a 3 × 3 system for candidate $\mathbf{v}$ (near-coplanar triplets with $|\det| < 10^{-3}$ are skipped). Count inliers satisfying $|\text{residual}| < \mathbf{0.15\text{ m/s}}$ (3σ). Keep the highest-consensus candidate.
2. **Least squares** refinement over all inliers, 2 passes.
3. **Covariance:** $\text{Cov}(\mathbf{v}) = s^2 (A^\top A)^{-1}$, $s^2 = \sum r^2 / (n-3)$. Marked valid only if ≥ 6 inliers, ≥ 50% inlier ratio, and **σ_xy ≤ 0.10 m/s**. If all echoes come from a single head-on wall, lateral velocity is unobservable and flagged invalid rather than fabricated.

### 4.3 Single-Sweep Moving-Object Rejection

Any detection with $|\text{residual}| \ge 0.15$ m/s does not belong to the static world: it is a person, vehicle, or clutter echo, rejected **statelessly** within the single sweep. Under true radar noise ($\sigma_v = 0.05$ m/s, 3σ gate), rejection is **not 100% right at the threshold** (calculated, 2,000-sweep Monte Carlo, 5 target echoes among 40 static):

| Target radial speed | Rejected echoes (pure chain) | Sweeps rejecting all 5 | End-to-end with `simulate_radar` (angle noise, $P_D$, clutter) |
|---|---|---|---|
| 0.20 m/s | 72.2% | 23.9% | 75.0% / 26.6% |
| 0.26 m/s | 96.4% | 84.3% | 95.7% / 80.8% |
| 0.30 m/s | 99.5% | 97.8% | 99.1% / 95.7% |
| ≥ 0.40 m/s | **100%** | **100%** | **100% / 100%** |

Unit tests (`test_doppler_ego.py`, 11/12): clean rejection at 0.40 / 0.5 / 1.0 / −2.0 m/s with $\sigma = 0.05$; ≥ 90% rate at 0.26 and ≥ 97% at 0.30 (300 sweeps); end-to-end ≥ 95% at 0.30 and 100% at 0.50 (200 sweeps). Drone velocity estimate stays unperturbed (`err_xy` p99 < 0.07 m/s). *(The first draft of the test lowered noise to 0.03 m/s so 0.26 passed cleanly every time: fixed.)* **Honest limit:** a 0.05 m/s target is indistinguishable from noise and accepted as static (unit test). Our simulation world contains no moving objects: this is verified in unit tests only.

**Honest caveat (disclose if asked):** this Doppler rejection lives **exclusively inside `doppler_ego`**, which uses the static inliers to compute ego-velocity. **`mapper_3d` does not read the `doppler` field of `/radar/points`**: it unpacks x, y, z and discards `rcs` and `doppler` (`mapper_3d.py`, `xyz, _, _ = unpack_radar_points(...)`). In the map, radar clutter and false echoes are rejected by **temporal persistence** (log-odds layer `L_radar`, §5.2: requires ≥ 2 consistent detections), not single-sweep Doppler gating. In flight `d1`, `doppler_ego` strictly **measures and logs** (`/radar/ego_velocity`): it neither feeds EKF2 nor filters the map.

### 4.4 Accuracy (Criterion RMS v_xy ≤ 0.08 m/s)

| Setup | RMS v_xy | Notes |
|---|---|---|
| Pure chain (500 sweeps, unit test) | 0.017 m/s | calculated |
| Offline, `hesco` route (594 sweeps) | **0.031 m/s** (p95 0.056, max 0.089) | measured |
| Offline, square with 30°/s turns | **0.028 m/s** (max 0.091) | measured |
| Ground test (38b) and flight (`d1`) | — (100% valid, σ_xy p50 0.013–0.018 m/s) | measured: reported σ, not error vs. truth |

1).

---

## 5. Two-Layer Fusion (`sensor_fusion_3d` inside `mapper_3d`)

### 5.1 How the Map Identifies Smoke (Without Reading the YAML)

From the organized 16 × 360 cloud we build a range image and compute each point's **local dispersion** = median of $|r - r_{\text{neighbor}}|$ across its 4 neighbors.

| Class | Rule | Hit weight |
|---|---|---|
| `CLEAN` | intensity ≥ 45 | 1 (full hit, +1.7) |
| `LOW` | intensity < 45 but dispersion ≤ 0.30 m | 1 (could be a real wall seen through smoke: $I = I_0 T$) |
| `SMOKE` | intensity < 45 **and** dispersion > 0.30 m | **0.05** (+0.085: never builds a wall on its own) |

A per-voxel counter (`S`) increments on every **weak** hit (class `LOW` **or** `SMOKE`, i.e., anything not `CLEAN`) and resets to 0 on any clean hit: **suspect** = $S \ge 1$. Thus a real wall observed through smoke (`LOW`, weight 1) is also flagged suspect and can receive D7 ray-clearing (§5.3) if radar sees free space up to 1 m in front of it. Safety net: if > 90% of points are weak (a sensor without intensity, like raw Gazebo clouds), classification disables automatically (better not to detect smoke than to erase real walls).

### 5.2 The Two Layers

| Layer | l_hit / l_miss | Clamps | Rationale |
|---|---|---|---|
| `L_lidar` (from 5c) | +1.7 / −0.4 | [−2, 3.5] | high-precision sensor |
| `L_radar` (new) | **+0.65 / −0.25** | [−3, +4] | conservative: confirmed at **L > 0.85** ($p \approx 0.70$) → requires ≥ 2 consistent hits; a single clutter echo never blocks. **Hysteresis:** releases below 0.0 ([ERROR_LOG.md](ERROR_LOG.md) §56) |

### 5.3 Safe Ray-Clearing (D7)

If radar sees an echo at $r_{\text{radar}}$, the space in front of it is free. Voxels along the ray up to $r_{\text{radar}} - 1.0$ m that are marked **suspect** receive $L_{\text{lidar}} \mathrel{-}= 1.2$. A voxel with a recent clean LiDAR hit ($S = 0$) is **never** touched. Why the 1 m margin (calculated): the radar beam has ±0.44 m × ±0.79 m angular uncertainty at 10 m; without the margin and suspect guard, it could erase a thin 0.6 m pillar. Unit test: 0.6 m pillar remains intact, 0 voxels cleared.

Measured: on the ground (38b), **0 clearings** (drone not looking closely enough through the smoke); **in flight `d1`, 9,928 clearings**.

### 5.4 Final Fusion Rule for the Planner

$$L_{\text{fused}} = \begin{cases} \max(L_{\text{lidar}}, L_{\text{radar}}) & \text{if radar confirmed it and LiDAR does not veto} \\ L_{\text{lidar}} + 0.35\cdot\min(0, L_{\text{radar}}) & \text{if suspect of smoke} \\ L_{\text{lidar}} & \text{otherwise} \end{cases}$$

Three new radar filters ([ERROR_LOG.md](ERROR_LOG.md) §56), all relying solely on data available to a real drone (sensor datasheet and own altitude):

1. **Clean-LiDAR veto:** if LiDAR clearly observed the voxel free ($L_{\text{lidar}} \le -1.0$, ≥ 3 clean rays) and it is not suspect, radar cannot mark it occupied. Where LiDAR is blind ($L \approx 0$), radar rules.
2. **Ground-echo rejection:** with radar at height $h$, a ray of length $r$ strikes the ground at elevation $el_g = -\arcsin(h/r)$. Discard echoes with $el < el_g + 2\sigma_{el}$ (= +9°). **Example (calculated):** at $h = 2.3$ m and $r = 10$ m, $el_g = -13.3°$: echoes below −4.3° are rejected.
3. **Out of FOV** ($|az| > 60°$, $|el| > 15°$) or below z = 0.3 m.

Honest trade-off (measured): sitting on the ground ($h = 0.33$ m), nearly all echoes look like ground; and beyond ~8 m the radar **cannot distinguish ground from a low obstacle**.

**Flat-ground assumption (explicit disclosure):** filters 2 and 3 assume a **fixed** `ground_z = 0.0` in `map` (`sensor_fusion_3d.py`), not local terrain height. `baylands` is not flat: at `d1`'s landing spot the drone rests at Gazebo **z = +0.31 m** (measured, `vol_d1.txt`, (−9.03, −3.81, 0.313)). Consequences: (a) a ground echo at z ≥ 0.31 m already clears `radar_z_min = 0.30 m` and passes filter 3; (b) filter 2 thinks the radar is 0.31 m higher than it really is, shrinking the 2σ (9°) margin (calculated at 2.3 m altitude) to **5.1° at 5 m, 7.2° at 10 m, 7.8° at 15 m**. On the western slope, ground echoes can therefore leak into the map as low obstacles (contributing to the caveat above). The proper fix — estimating local terrain height via the downward rangefinder or `ground_filter` — was not implemented.

### 5.5 A/B Comparison (Phase 38a, Offline, Real Nodes, Drone Hovering at (0, 0, 2.0) Facing the Curtain, 25 s)

"False" = occupied voxels > 0.40 m from any real obstacle. Distance = minimum distance from the path (sampled every 0.1 m) to the **true** boxes in `obstacles.yaml`. Planner safety inflation: 0.90 m. All **measured**.

| Configuration | False (inside curtain) | `hesco_w` occupied | A* path (60 ms budget) | Min true clearance |
|---|---|---|---|---|
| Smoke-free baseline | 0 (0) | 131 | 10.46 m over top (z 3.38), 22.4 ms | 0.95 m |
| **A — LiDAR alone** (`use_radar:=false`) | **509 (509): phantom wall** | 122 | 13.78 m south detour, 34.0 ms | **0.55 m** ✗ |
| C — smoke filter alone (no radar) | 43 (43) | **31: loses real wall** | 10.67 m, 29.3 ms | 0.74 m |
| **B — LiDAR + radar** (`use_radar:=true`) | 164 (**32**) | **123** | 10.9–13.7 m, **31–49 ms** (< 60 ✓) | **0.93 m** ✓ |

How to read this:
- **A:** smoke creates a phantom wall while simultaneously **hiding the far corner of `hesco_w`**: the path cuts within 0.55 m, inside the safety envelope.
- **C:** filtering smoke without a second sensor is dangerous: it erases the real wall along with the smoke (131 → 31 voxels).
- **B:** radar restores the real wall (123 voxels) and keeps clearance at 0.93 m. The 133 false voxels outside the curtain sit at z 2.5–5 m within < 1 m of real obstacles (beam smearing vertically makes obstacles appear taller — fails safe).
- **`building_frame_e`:** both A and B find **no path**. Under B, radar itself seals the opening: 5° × 10° cells smear shut the 2.6 m gap between pillars and under the 3.4 m slab. That is why flight `d1` places the curtain in front of `hesco_w` (pre-approved decision: cleanest A/B contrast).

---

## 6. 160 s Full-Stack Ground Test (Phase 38b, Dec 10, 2026 01:14–01:29)

Fresh simulation and DDS agent, `PX4_PARAMS=sense_gps_rng`, `x500_lidar3d_rng`, drone **disarmed**, `follower:=false`, RViz2 open. All **measured**. Processes: **17 from launch** (all 17/17 «finished cleanly» in §57) + `gz sim`, `px4`, and `MicroXRCEAgent` = **20** (matching §1.1).

| Metric (160 s window) | `r2` (60 ms A* budget) | `r3` (100 ms) | Criterion |
|---|---|---|---|
| Vision `ev_monitor`: max interval (p50 / p99) | 114.0 ms (100.1 / 110.4) | **113.4 ms** (100.2 / 110.7) | < 150 ✓ |
| Gaps > 150 ms | 0 | 0 | 0 ✓ |
| EKF2 `cs_ev_pos` / `cs_gnss_pos` | True / never | True / never | GPS-denied ✓ |
| Total CPU (16 threads = 1,600%) | 372.1% | **372.7%** | healthy ✓ |
| `gz sim` / `px4` / `rviz2` | 157.6 / 31.2 / 31.0% | 157.9 / 31.3 / 30.9% | — |
| `mapper_3d` / smoke / radar / Doppler / planner | 7.47 / 4.33 / 3.61 / 1.86 / 2.71% | 7.46 / 4.29 / 3.60 / 1.87 / 2.37% | — |
| "No path" plans | **19 (timeout)**, streaks of 7 s | **0** | — |

Two issues surfaced before/during this test:

- **§57 — a process that refuses to die:** when shutting down an earlier stack, `mmwave_radar_node` hung for **1 h 48 min** (0% CPU, SIGINT handler already torn down). Most likely cause: a race inside `rclpy`'s `EventsExecutor` shutdown (upstream, cannot patch). Fix: `spin_util.spin_events` (explicit executor shutdown + **3 s OS kernel alarm**: if teardown hangs, Linux kills the process). Validated: **17/17 processes "finished cleanly"**, 0 alive at 13 s. 6 unit tests.
- **§58 — planner runs out of time:** with the radar layer, `hesco_w` grows "taller" and A* requires 2,500 + 1,400–2,500 expansions (vs. 2,500 + 55 in 5c). At 60 ms, 19 timeouts occurred. **Fix:** `plan_budget_ms` argument: **5c keeps 60 ms, 5d uses 100 ms**. Not on EKF2's critical path (separate process, 1 Hz, `nice 5`): worst case 0.1 s compute per second. Afterwards: 0 timeouts, A* 40–67 ms, **20 of 22 ground plans vaulted over `hesco_w`**.

**Important observation (measured):** after the official window ended, running `ros2 topic info/echo` to inspect topics caused a **294.2 ms vision dropout** — the exact effect from [ERROR_LOG.md](ERROR_LOG.md) §24/§25/§28 (new DDS participant = stall). Rule: zero `ros2` CLI commands while the stack is running and armed, and run `ros2 daemon stop` afterwards.

---

## 7. Flight `d1`: Sector Smoke + Radar, GPS-Denied (Phase 39, Dec 10, 2026)

### 7.1 Setup

`SPAWN=1 RVIZ=1 vol_fita5d_smoke.sh d1 -9.125 -2.75 2.0` (`sector_hesco` smoke, `use_radar:=true`, `smoke_odom:=true`, 100 ms A* budget). Same goal as 5c flight `c2` (flat ground, [ERROR_LOG.md](ERROR_LOG.md) §50). Fresh simulation and DDS agent per attempt; `Monitor is On`; QGC joystick 240–241 messages per 10 s with max gap 85–86 ms ([ERROR_LOG.md](ERROR_LOG.md) §49). The script spawns **zero** ROS 2 / PX4 / gz processes from 5 s before arming until disarm; shutdown sends SIGINT **only** to `ros2 launch` (§57).

### 7.2 Attempt 1 (01:34, 9/10): The 180° Turn-in-Place Bug

- **Symptom (measured):** above the goal at true z ~3.05 m, **4 turns-in-place of 180°, 178°, 173°, and 177°** over ~46 s before descending; vigilant xy **RMS 0.143 m** (> 0.12 ✗), max 0.277 m.
- **Root cause of the turns (reproduced offline):** the B-spline overshot by **9 mm** in y at the horizontal-to-vertical corner and curved back. Yaw computation treated **any segment longer than `1e-6` m** as horizontal: those 9–11 mm segments produced yaw **−90°** sandwiched between **+90°** segments. Whenever the carrot landed on the descent, yaw flipped 180° → a 6 s turn-in-place at 30°/s.
- **Fix:** pure function `horizontal_mask_3d`: a segment defines heading only if it spans **> 0.05 m in xy and > 0.5·|dz|** (slope < ~63°); remaining segments inherit yaw from the next horizontal segment. Shared by planner and follower. **3 unit tests** replaying the actual flight plan → **607 tests, 0 failures**.
- **Root cause of the RMS (calculated, `rot_fit.py`):** fitting a rotation to PX4 − ground truth yields **−0.75°**, dropping residual error to 0.094 m. That is the known **initial heading** limit ([ERROR_LOG.md](ERROR_LOG.md) §26: varies per simulation boot, RMS 0.52°). At 9.4 m from the origin: $9.4 \cdot \tan 0.75° = $ **0.12 m**; and the drone lingered there for ~70 of its 101 armed seconds (hovering through those turns), dominating RMS. **No parameters or criteria were altered.**

### 7.3 Attempt 2 (01:42) = OFFICIAL: 10/10

Ulog `2026-12-10/00_42_03.ulg`; logs in `vols_fita5/*_d1.*` and `vol_d1.txt`. All **measured** (via `ulog_seg.py`, `ulog_rng.py`, `ev_monitor`, `vigilant`, `nav_monitor`).

| # | Criterion (limit, `PLA_FITA_5C.md` §4) | `d1` (smoke + radar) | Reference `c2` (5c, smoke-free) |
|---|---|---|---|
| 1 | `ATERRAT` ≤ 0.30 m from effective goal | **0.19 m** from (−9.12, −3.62, 2.12) ✓ | 0.19 m |
| 2 | failsafes = 0 | **0** ✓ | 0 |
| 3 | setpoints until LAND < 300 ms | **148 ms** ✓ | 148 ms |
| 4 | vision arrival < 200 ms (ideal < 150) | **111.4 ms** (716 samples, 0 > 150) / 112 ms ulog ✓ | 114.0 ms |
| 5 | vision rejections = 0 | **0** (654/654, max test ratio 0.056) ✓ | 0 |
| 6 | vigilant xy max ≤ 0.35, RMS ≤ 0.12 m | **0.270 / 0.085 m** ✓ | 0.100 / 0.056 |
| 7 | vigilant z max ≤ 0.35 m | **0.254 m** ✓ | 0.251 m |
| 8 | DZ 4; `rng_terrain`; `gnd_effect` off; 0 jumps > 0.3 m | DZ 4, `rng_terrain` 100%, `gnd_effect` 0/57, jumps 0 (max 0.006), laser 2,889/2,889 ✓ | ✓ |
| 9 | min true clearance ≥ 0.70 m | **0.86 m** (`hesco_w`) ✓ | 0.79 m |
| 10 | 0 new processes in flight | **0** ✓ | 0 |

**Additional flight metrics (measured):** 14 inflight plans (A* 2.8–46.2 ms, **0 no-path**); 3 turns-in-place (131°, 35°, and 160° — the last legitimate as the planner shifted the goal south), **zero 180° turns on descent**; fitted yaw rotation **−0.36°** (residual 0.070 m, calculated); QGC max gap 244 ms, `manual_lost` 0.

**Requested vs. effective goal:** the planner snapped the goal to (−9.12, −3.62) (nearest free landing voxel). Distance to requested (−9.125, −2.75): **0.71 m** xy per follower; using Gazebo's final ground-truth pose (−9.03, −3.81), **1.06 m**. Both numbers are always disclosed (as in 5c, D.7).

### 7.4 What Smoke and Radar Did During Flight (Measured, `launch_d1.log`)

| Component | Measurement |
|---|---|
| KISS-ICP on smoke-degraded cloud (D2) | RMS xy **0.073 m** (max 0.18) over 22.1 m; yaw 0.29° |
| Smoke (`smoke_sim_node`) | smoke kernel p50 1.85–2.23 ms (max 4.14 ms), full callback p50 2.65–3.11 ms (max 5.33 ms); backscatter up to **6.9%** of rays (attenuated up to **12.3%**), dropped up to **17.3%** (12 ten-second windows across full flight) |
| Drone inside smoke | **33 samples** inside the ellipsoid (min $u^2 = 0.84$, at (−5.42, −4.93, 1.48)): grazes the **southern edge** of the curtain |
| `mapper_3d` | up to **11%** of points classified as smoke; **9,928 D7 clearings**; 1,619 radar-confirmed voxels |
| Radar | 43–59 detections/sweep (43.1–58.7; ~2 clutter) |
| `doppler_ego` | 100% valid, σ_xy p50 0.013–0.018 m/s |

### 7.5 The Route: South Around, Not Over Top (State Explicitly in Presentation)

In the ground test (38b), 20 of 22 plans routed **over** `hesco_w` (like `c2`). Airborne in flight `d1`, the planner chose **south around**: crossing the `hesco_w` x-band (−7.94..−6.87) at y −5.57..−4.90 and z 1.77–2.13 m, followed by a final climb to **3.12 m** true altitude to approach the goal from the south. **It is not `c2`'s "vault".** What `d1` *does* prove is that the drone flies with LiDAR partially blinded, odometry fed by the smoke-degraded cloud, radar fused into the map, and the map clearing smoke autonomously, maintaining 0.86 m clearance to the real wall.

---

## 8. Experiment `d2`: 360° Smoke Immersion (Offline, No Gazebo or PX4)

**Setup:** **real** nodes (`smoke_sim_node` → `ground_filter` → `kiss_icp_node`, and `mmwave_radar_node` → `doppler_ego`) driven by a Python runner emulating Gazebo: a `d1`-like **14.9 m** trajectory over 55 s (0.7 m/s, 30°/s turns, climb to 3 m and descent), synthetic 16 × 360 sweeps against `obstacles.yaml`. Doppler velocity is integrated **using ground-truth yaw** (on a real drone EKF2 supplies yaw via gyro; **heading drift is not modeled**). Isolated DDS domain 77.

| Scenario | KISS-ICP (degraded cloud) RMS / max / final | Integrated Doppler RMS / max / final (% of 14.9 m) | Smoke: backscatter / dropped |
|---|---|---|---|
| `cap` (control) | **0.023** / 0.078 / 0.028 m | 0.109 / 0.145 / 0.120 m (0.80%) | — |
| `sector_hesco` | **0.024** / 0.092 / 0.017 m | 0.135 / 0.174 / 0.152 m (1.02%) | (curtain) |
| `immersio_360` (a) | **7.142** / 12.304 / 12.304 m | **0.106** / 0.145 / 0.116 m (0.78%) | 42% / 54% |
| `immersio_360` (b) | 7.142 / 12.304 / 12.304 m (identical: fixed seeds) | 0.120 / 0.159 / 0.138 m (0.93%) | 42% / 55% |

(All measured.) Key takeaways:
- **In 360° smoke KISS-ICP freezes in place:** error grows almost 1:1 with distance traveled (9.9 m error at 35 s). False backscatter echoes travel with the drone.
- **Doppler sees straight through smoke:** ~41–50 static echoes per sweep, σ_xy 0.014–0.016 m/s; integrated position drifts only **0.8–0.9%** of distance traveled.
- **In clear air KISS-ICP is 5× more accurate** (0.023 vs. 0.109 m): radar does **not replace** LiDAR — it **complements** it.
- **A false measurement from our own runner (§60):** the 1st smoke-free control run reported **5.69 m** (impossible). The runner was publishing clouds during the 3 s DDS discovery period and then "jumping" 45° in yaw in a single frame. Fixed (no clouds published before trajectory start): **0.023 m**. Tool bug, not package bug. Lesson: always re-run the control.

**What was NOT done:** fusing Doppler velocity into EKF2 (`EKF2_EV_CTRL` bit 2, `EvCtrl::VEL`) and flying live inside 360° smoke. Estimated during audit: 0.2–0.5 m drift over 10 s; **not measured**.

---

## 9. The 8 Audit Fixes: Where Each Is Verified

| # | Issue | Implementation | Verification |
|---|---|---|---|
| D1 | Gazebo intensity = 0 | $I_0 \in [180, 220]$ on solid hits before Beer–Lambert | unit test + 38b (3.3% of points flagged smoke on ground, not 100%) |
| D2 | KISS-ICP did not see smoke | `ground_filter` subscribes to `/lidar3d/points_degraded` | 38b: 2 subscribers on topic; `d1`: KISS-ICP 0.073 m in smoke |
| D3 | Radar shifted 0.33 m | `RADAR_ORIGIN` = (0, 0, 0.33) in publisher and `doppler_ego` | unit test |
| D4 | ±20° vertical FOV impossible | ±15°, 3 bands of 10° (72 cells) | unit test |
| D5 | `±inf` rays in smoke | $R_{\text{eff}} = 30$ m | unit test |
| D6 | Unused Doppler + noisy derivative | `doppler_ego` consumes it; linear fit over ≥ 0.1 s | unit test (0.59 → 0.041 m/s) + offline |
| D7 | Over-aggressive ray-clearing | suspect voxels only, 1.0 m margin | unit test (0.6 m pillar intact); `d1`: 9,928 clearings |
| D8 | Clocks, RViz2, inflight processes | exact stamp copy, ≤ 25 spheres, 0 new processes | 406/406 and 594/594 matched; 25 spheres; flight Criterion 10 |

---

## 10. What Is Realistic and What Is Not (Honesty Matrix)

| Component | Realistic / defensible | Simplification (disclose publicly) |
|---|---|---|
| Smoke | Two-way Beer–Lambert, spatial density gradient, weak dispersed backscatter, return dropouts | **Software-emulated**, static, no wind or rotor downwash; synthetic LiDAR intensity (D1) |
| Radar | λ = 3.9 mm ≫ smoke; ±60° × ±15° FOV; 5° × 10° cells; 50–60 detections; noise & clutter; Doppler | **Geometric**, derived from clean Gazebo cloud: no EM propagation, multipath, or physical RCS; vertical FOV capped by parent LiDAR |
| Doppler | Standard measurement model & RANSAC from literature (Kellner 2013; Doer & Trommer 2020) | Doppler **synthesized** from ground-truth pose (a real radar measures it directly) |
| Brain | Never reads `smoke_zones.yaml`; infers smoke solely from intensity + dispersion + radar | — |
| `d1` | Real Gazebo + PX4 flight, 10/10 | **1 passing flight only** (demo, not statistics); south detour route; sector curtain so LiDAR retains references |
| `d2` | Real ROS 2 nodes | **Offline**, synthetic sweeps, ground-truth yaw for integration; Doppler **not** fused in EKF2 |
| `building_frame_e` in smoke | — | **Radar closes the gap** (resolution limit): not flown |
| Doppler in the map | `doppler_ego` rejects moving targets in 1 sweep (unit tests) | **`mapper_3d` does not use Doppler**: clutter is filtered via log-odds persistence (`L_radar`); in `d1` Doppler is only measured and logged (§4.3) |
| Ground model for radar | Height and ground-echo filters using onboard data (altitude and FOV) | **Flat ground assumed** (`ground_z = 0.0` fixed): on `baylands`' west slope (z ≈ +0.31 m at `d1`'s landing spot), ground echoes can clear `radar_z_min = 0.30 m` (§5.4) |

---

## 11. Key Milestone 5d Parameters

| Parameter | Value | Rationale |
|---|---|---|
| `smoke_scenario` | `sector_hesco` | cleanest A/B comparison (§5.5) |
| `use_radar` | `true` | `false` = LiDAR alone (A/B) |
| `smoke_filter` | = `use_radar` | mapper smoke classifier |
| `smoke_odom` | `true` | D2: KISS-ICP on smoke-degraded cloud |
| `doppler` | `true` | `doppler_ego` (logged only) |
| `follower` | **`false`** | method rule 5: flight-capable node enabled only via explicit flag |
| `plan_budget_ms` | **100** (5c: 60) | [ERROR_LOG.md](ERROR_LOG.md) §58 |
| Smoke: β₀, γ, $p_{\text{bs,max}}$, $\sigma_{\text{bs}}$, $I_{\text{bs}}$ | 1.0 /m, 1, 0.45, 0.20 m, 8–28 | V ≈ 3.9 m; weak false returns |
| Radar: FOV, cell, range, σ | ±60° × ±15°, 5° × 10°, 0.5–15 m, 0.08 m / 2.5° / 4.5° / 0.05 m/s | IWR6843-class datasheet, D4 |
| Fusion: `i_smoke_th`, `disp_th`, `w_smoke` | 45, 0.30 m, 0.05 | §5.1 |
| Fusion: `l_radar_confirm` / `release` | 0.85 / 0.0 | hysteresis, §56 |
| D7: `clear_step`, `clear_margin` | 1.2, 1.0 m | §5.3 |
| `doppler_ego`: `inlier_th`, `iterations`, `max_sigma_xy` | 0.15 m/s, 40, 0.10 m/s | §4.2 |

---

## 12. Real Pitfalls from This Part ([ERROR_LOG.md](ERROR_LOG.md))

- **§54:** cold CPU at 10 Hz makes Python 2× slower than a tight benchmark loop; altitude is unobservable in the synthetic world (0.74 m z error **even without smoke**: limitation of synthetic sweeps, not smoke).
- **§55:** a deduplicating pose filter must handle "nothing is moving" (14 of 594 sweeps had no Doppler while stationary); `rclpy` costs ~0.5% per 50 Hz topic.
- **§56:** fusing a coarse sensor with "occupied always wins" turns noise into walls; smoke filtering without radar erases real walls; always evaluate against true obstacle boxes, not raw voxel counts.
- **§57:** a process can survive after `ros2 launch` claims everything exited: always verify with `ps`; send SIGINT only to the launch process.
- **§58:** adding a sensor reshapes the map and eats into planner time budgets; running `ros2` CLI commands on a live stack causes a 294 ms vision gap.
- **§59:** a floating-point "> 0" threshold (`1e-6` m) cannot separate real horizontal segments from spline overshoot noise; a 0.75° yaw error produces 12 cm at 9.4 m.
- **§60:** always re-run the control before believing a surprising result; in sim time, never publish data before the experiment clock starts.

---

## 13. Recommended Experiments (On the Ground, Disarmed, `follower:=false`)

1. **Live A/B in RViz2:** launch `fita5d_smoke.launch.py use_radar:=false` and, in a fresh session, `use_radar:=true`. Compare the yellow smoke wall against cyan radar voxels and the green planned path. (Never toggle `use_radar` mid-run: D8.)
2. **Smoke with neither radar nor classifier:** `use_radar:=false smoke_filter:=false` → observe how many phantom voxels the curtain spawns.
3. **Curtain in front of `building_frame_e`:** `smoke_scenario:=sector_building` → verify that radar seals the gap between pillars (resolution limit, §5.5).
4. **Clean vs. smoke-degraded odometry:** `smoke_odom:=false` vs. `true`, comparing `odom_monitor` RMS.
5. **A* time budget:** `plan_budget_ms:=60` vs. `100`, counting `"sense camí (temps)"` (no-path timeouts) in the log.

How to launch: [GETTING_STARTED.md](GETTING_STARTED.md) (section 5d).
