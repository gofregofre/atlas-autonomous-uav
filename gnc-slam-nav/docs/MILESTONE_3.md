> **Language:** **English** | [Català](ca/EXPLICACIO_FITA_3.md)

# Engineering Guide to Milestone 3: 2D Occupancy Grid Mapping with a Depth Camera

This guide does not walk through Python line by line. It explains **which programs are running, how data move between them (over which transport, at what rate, how many bytes)**, and **what mathematical transformations each stage performs**. All figures were measured in simulation on 2026-12-04 or calculated directly here.

> **Flight-validated result (2026-12-04):** UAV at 2 m altitude, 4 waypoints (±2, ±2) facing each column.
> **54 occupied cells, all lying on the 4 columns** from `config/beacons.yaml`; mean cell distance to column center 0.24–0.31 m (true radius 0.30 m, 0.10 m cell size); **0 false obstacles**. 63.5% of the map remains unknown (never observed).

---

## 0. Quick Answers to Questions That Came Up

**"P12 with no code"**: Phase 12 was *measurement*, not programming. We started `ros_gz_bridge` manually along with a temporary inspection script (outside the package) to read a message and extract its numbers: rate, size, `frame_id`, axes. No package file changed. Those numbers are the design inputs (Section 3.1).

**"The cloud"**: the depth camera does not output colors; it outputs **one distance per pixel**. Gazebo converts every pixel into a 3D point $(x, y, z)$: 640 × 480 = 307,200 points per frame, 29 frames per second. That set of points is the **point cloud**, topic `/depth_camera/points`.

**"FLU"**: *Forward-Left-Up*, axes attached to the UAV (x forward, y left, z up). Full table in Section 3.2.

**"The map"** = the **occupancy grid**: a 300 × 300 matrix of 10 cm cells (30 × 30 m), each cell holding its occupancy probability. Topic `/map`, type `nav_msgs/OccupancyGrid`. This is the input to Milestone 4's A* planner.

---

## 1. Running Processes and How They Communicate

### 1.1 Processes and Terminals

Each "program" is an OS **process** (with a PID visible via `ps`). A ROS 2 node is a process. A *launch* file is simply a program that spawns several of them at once.

| Where | Process | Started By | Role |
|---|---|---|---|
| Host | QGroundControl | user (terminal pts/1) | Ground control station: map, modes, arm/land |
| Container | `MicroXRCEAgent udp4 -p 8888` | user (pts/0) | PX4 ↔ ROS 2 bridge |
| Container | `px4` (+ `make px4_sitl`) | user (pts/2) | Autopilot (the same firmware as on a real UAV, compiled for PC) |
| Container | `gz sim -s` (server) | PX4 on startup | Physics and simulated sensors |
| Container | `gz sim -g` (window) | PX4 on startup | Visualization only; closing it does not stop the simulation |
| Container | ROS 2 nodes (`ekf_node`, `mapper`, …) | `ros2 launch …` | Our code |

`docker exec` = "run this process inside the container". With `-it` it stays attached to your terminal (Ctrl+C stops it); with `-d` it runs detached in the background (how the launch and RViz2 were started during validation).

The container uses `network_mode: host`: **it shares the host network stack**. That is why `localhost:8888` or QGC's port are identical inside and outside, and QGC (on the host) talks directly to PX4 (inside the container).

### 1.2 Four Communication "Languages"

Four distinct messaging systems are in play. Knowing which link uses which explains most "nothing arrives" bugs.

| System | Speakers | Transport | Key Detail |
|---|---|---|---|
| **gz-transport** | Gazebo, PX4's `gz_bridge` module, `ros_gz_bridge`, `ground_truth` node | Local TCP/UDP | Requires matching `GZ_IP` (=127.0.0.1) on both ends |
| **uXRCE-DDS** | PX4 ↔ `MicroXRCEAgent` | UDP port 8888 | Lightweight protocol designed for microcontrollers |
| **DDS (ROS 2)** | All ROS 2 nodes, the agent, the bridge | Shared memory / local UDP | Pub/sub over topics with QoS matching |
| **MAVLink** | PX4 ↔ QGroundControl | UDP (standard QGC port, 14550) | Classic UAV telemetry/command protocol |

### 1.3 Full Milestone 3 Diagram

```text
 HOST                         CONTAINER px4_ros2_sim
 ┌─────────┐  MAVLink   ┌────────────────────────────────────────────────────────────────────┐
 │   QGC   │◄──────────►│  PX4 (autopilot) ◄──gz-transport──► Gazebo (physics + sensors)      │
 └─────────┘   UDP      │     │  IMU, GPS, barometer, magnetometer ►                 │         │
                        │     │  ◄ 4 motor speeds                                    │         │
                        │     │ uXRCE-DDS (UDP 8888)                                 │         │
                        │     ▼                                                      │         │
                        │  MicroXRCEAgent                          gz-transport      │         │
                        │     │ DDS                       ┌──────────────────────────┤         │
                        │     ▼                           ▼                          ▼         │
                        │  /fmu/out/*  /fmu/in/*     ground_truth          ros_gz_bridge      │
                        │                            (Reality)             (/depth_camera/    │
                        │                                                   points)           │
                        └────────────────────────────────────────────────────────────────────┘
```

And inside ROS 2 (all separate processes communicating strictly over topics):

```text
 REALITY                               BRAIN                                     JUDGE / VIEW
 ground_truth ──/ground_truth/pose 50 Hz──┬────────────────────────────────────► ekf_monitor
       │                                  │                                          ▲
       └──► beacon_sensor ──/beacons/measurements 5 Hz (156 B)──► ekf_node ──/ekf/pose 15 Hz──┤
                                                                     ▲      (360 B)          │
 PX4 ──/fmu/out/vehicle_local_position_v1 50 Hz (220 B)──────────────┘          │           │
 PX4 ──/fmu/out/vehicle_attitude 50 Hz (60 B)────────────────┐                  ▼           │
 ros_gz_bridge ──/depth_camera/points 29 Hz (7.4 MB!)───────►  mapper ──/map 1 Hz (90 KB)──► RViz2
                                                                  └──/depth_scan/points 2 Hz──► RViz2
```

**Milestone 2 rule preserved:** `mapper` is part of the "brain", so it uses `/ekf/pose` (estimated) and **never** `/ground_truth/pose`. If the EKF is off by 10 cm, the map shifts by 10 cm, just as on a real UAV.

### 1.4 Data Budget (Measured)

| Topic | Rate | Size | Bandwidth |
|---|---|---|---|
| `/depth_camera/points` | 29 Hz | 7.37 MB | **≈ 210 MB/s** |
| `/map` | 1 Hz | 90.1 KB | 90 KB/s |
| `/fmu/out/vehicle_local_position_v1` | 50 Hz | 220 B | 11 KB/s |
| `/fmu/out/vehicle_attitude` | 50 Hz | 60 B | 3 KB/s |
| `/ground_truth/pose` | 50 Hz | 80 B | 4 KB/s |
| `/ekf/pose` | 15 Hz (10 predict + 5 correct) | 360 B | 5 KB/s |
| `/beacons/measurements` | 5 Hz | 156 B | 0.8 KB/s |

The point cloud weighs **~20,000 times** more than everything else combined. Several design decisions follow from this:
- 7,372,800 B = 307,200 points × 24 B (x, y, z, and rgb as 4 B `float32` each, plus 8 B padding).
- `mapper` only **processes 2 per second** (out of 29 received) and subsamples 1 of every 2 rows and columns (`stride = 2`): 320 × 240 = **76,800 points** per update.
- Measured CPU load: bridge ≈ 34% of one core and `mapper` ≈ 32%. Much of that 32% is merely *receiving* the 29 clouds/s it subsequently drops. This could be optimized, though not needed yet.

### 1.5 QoS: When a Message Can Be Dropped and When It Cannot

| Topic | Reliability | Durability | Why |
|---|---|---|---|
| `/fmu/out/*` | BEST_EFFORT | TRANSIENT_LOCAL | Required by PX4 |
| `/depth_camera/points` | BEST_EFFORT (*sensor data* profile) | VOLATILE | If a 7 MB cloud drops, another arrives in 34 ms: not worth retransmitting |
| `/map` | RELIABLE | **TRANSIENT_LOCAL** | The map is "state". TRANSIENT_LOCAL caches the last message for late subscribers: opening RViz2 shows the map immediately without waiting |

### 1.6 Two Different Clocks

- Gazebo stamps its messages with **simulation time**: the cloud carried `stamp.sec = 13754`, the seconds elapsed since Gazebo started.
- ROS 2 nodes use **wall-clock time**: seconds since 1970, ~1.8·10⁹.

They cannot be compared directly. Therefore `mapper` does not match data by *timestamp*, but with a **snapshot**: when a point cloud arrives, the EKF pose and PX4 attitude **from that instant** are latched to it. The cloud may be processed up to 0.5 s later, but always with the pose from the instant the frame was captured. Without this, at 1 m/s the map would smear by up to 50 cm.

---

## 2. Milestone 3 in One Line

$$
\underbrace{307\,200 \text{ 3D points}}_{\text{camera}}
\xrightarrow{\text{extrinsics}}
\xrightarrow{\text{leveling}}
\xrightarrow{\text{height slice}}
\underbrace{140\text{ }(r, \varphi)\text{ readings}}_{\text{"2D LiDAR"}}
\xrightarrow{\text{EKF pose}}
\underbrace{90\,000\text{ log-odds cells}}_{\text{map}}
$$

We turn the 3D depth camera into a **virtual 2D LiDAR** because `grid_map.py` already knows how to integrate $(r, \varphi)$ readings—the same format as Milestone 2's beacons.

---

## 3. Mathematics of Each Stage

### 3.1 The Sensor (SDF Model Specs + Phase 12 Measurements)

| Quantity | Value |
|---|---|
| Resolution | 640 × 480 px, *organized* cloud (can be indexed like an image) |
| Horizontal field of view | 1.274 rad = 73.0° |
| Vertical field of view | $2\arctan\!\left(\tan(36.5°)\cdot\tfrac{480}{640}\right) = 58.1°$ |
| Range | 0.2 – 19.1 m; no return = $\pm\infty$ |
| Rate | 30 Hz nominal, 29 Hz measured |
| Position relative to UAV center | $t = (0.132,\ 0.000,\ 0.261)$ m, zero rotation |
| `frame_id` / axes | `camera_link` / **FLU** |

Geometry cross-check on real data: with the UAV ~1.1 m above ground, the center pixel of the bottom row gave $(x, z) = (2.44,\ -1.30)$. Angle: $\arctan(1.30/2.44) = 28°$ ≈ half the vertical FOV (29°). ✔

### 3.2 The Five Coordinate Frames of the Project

| Name | x | y | z | Fixed to… | Used By |
|---|---|---|---|---|---|
| **ENU** | East | North | Up | world | ROS 2, Gazebo, RViz, `/map`, `/ekf/pose` |
| **NED** | North | East | Down | world | PX4 (positions) |
| **FLU** | Forward | Left | Up | UAV | ROS 2 (`base_link`), **Gazebo point cloud** |
| **FRD** | Forward | Right | Down | UAV | PX4 (attitude) |
| Optical | Right | Down | Forward | camera | Typical camera convention (NOT used here) |

FLU is the "body ENU" and FRD is the "body NED". Phase 12 had to determine whether the cloud came in FLU or optical coordinates. Proof:
- In the bottom rows of the image, $z < 0$: the ground sits below, which is FLU. In optical coordinates, "down" would be $+y$.
- The leftmost pixel has $y > 0$: left is $+y$, also FLU.

Had we guessed wrong, the ground would have appeared as a wall right in front of the UAV.

### 3.3 Step 1: Camera → UAV Body (Extrinsics)

Since the camera is unrotated relative to the UAV body, a pure translation suffices:

$$p_{\text{body}} = p_{\text{camera}} + t,\qquad t = (0.132,\ 0,\ 0.261)$$

### 3.4 Step 2: Leveling (Removing Roll and Pitch)

The UAV's orientation relative to the world is:

$$R_{\text{world}\leftarrow\text{body}} = R_z(\psi)\, R_y(\theta)\, R_x(\phi)$$

with $\psi$ = yaw, $\theta$ = pitch, and $\phi$ = roll. Applying only the pitch and roll part yields a "leveled" frame: same yaw as the UAV, but with $z$ truly vertical:

$$p_{\text{leveled}} = R_y(\theta)\, R_x(\phi)\; p_{\text{body}}$$

**Where $\phi$ and $\theta$ come from:** `/fmu/out/vehicle_attitude`, a quaternion PX4 publishes in FRD→NED. Converting to FLU/ENU gives:

$$R_{\text{ENU}\leftarrow\text{FLU}} = T\; R_{\text{NED}\leftarrow\text{FRD}}\; D,\qquad
T=\begin{pmatrix}0&1&0\\1&0&0\\0&0&-1\end{pmatrix},\quad D=\mathrm{diag}(1,-1,-1)$$

Expanding this yields $R_z(90°-\psi_{\text{NED}})\,R_y(-\theta_{\text{FRD}})\,R_x(\phi_{\text{FRD}})$, i.e.:

$$\phi_{\text{FLU}} = \phi_{\text{FRD}},\qquad \theta_{\text{FLU}} = -\theta_{\text{FRD}},\qquad \psi_{\text{ENU}} = 90° - \psi_{\text{NED}}$$

The third identity is the exact formula used since Milestone 1. A unit test checks this closed form against the full matrix product across 50 random orientations.

**Why use PX4's roll/pitch but not its yaw:** roll and pitch come from the accelerometer and gyroscope (gravity defines "down") and are accurate. Yaw relies on the magnetometer and already showed bias (−3° to −31°). Thus yaw is supplied by the EKF.

**When leveling matters.** A ground point at horizontal distance $d$, with the camera at height $h = 2.26$ m and nose pitched down by angle $\theta$, appears in the body frame at height:

$$z_{\text{body}} = d\sin\theta - h\cos\theta$$

It enters the height slice ($z \ge -0.5$) beyond $d^\ast = (h\cos\theta - 0.5)/\sin\theta$:

| Pitch tilt $\theta$ | $d^\ast$ (false ground starting at…) | Inside the 8 m range? |
|---|---|---|
| 5° | 20.1 m | no |
| 10° | 9.9 m | no |
| 12° | 8.2 m | right at the limit |
| 15° | **6.5 m** | **yes: false obstacles between 6.5 and 8 m** |

Under hard braking, a quadrotor easily exceeds 15° pitch. Without leveling, the map would fill up with phantom "walls" (verified by `test_tilted_drone_needs_levelling`).

### 3.5 Step 3: Height Slice and Polar Scanner

1. Keep only points with $-0.5 \le z_{\text{leveled}} \le +0.5$ m—the **height slice relative to the UAV**. Flying at 2 m, this covers 1.5 to 2.5 m above ground. This is the **2.5D navigation** idea: only obstacles at flight altitude matter.
2. Convert each point to horizontal polar coordinates: $r = \sqrt{x^2+y^2}$, $\varphi = \operatorname{atan2}(y, x)$.
3. Divide the usable FOV (70°, slightly narrower than the sensor's 73° to avoid edge artifacts) into **140 sectors of 0.5°**.
4. In each sector, keep the **minimum** $r$—the closest point, which occludes everything behind it.
5. If a sector has no point inside the slice within 8 m, assign $r = \infty$, meaning "clear up to 8 m".

Real-data check: from (2, 2), the column at (6, 6) is at $d = 5.66$ m. Its angular width is:

$$2\arcsin(0.3/5.66) = 6.1° \;\Rightarrow\; \approx 12\text{ sectors}$$

And the visible arc of the column from there is:

$$2\arccos(0.3/5.66) = 174° \approx \text{half-circle} = \pi\cdot 0.3 = 0.94\text{ m} \approx 10\text{–}18\text{ cells}$$

Measured: 11–18 cells per column. ✔

### 3.6 Step 4: From Scanner to Map (Log-Odds)

Each reading $(r_i, \varphi_i)$, combined with the EKF pose $(x, y, \psi)$:

$$\text{hit} = \big(x + r_i\cos(\psi+\varphi_i),\; y + r_i\sin(\psi+\varphi_i)\big),\qquad
\text{cell} = \left\lfloor \tfrac{\text{coord}}{0.1} \right\rfloor + 150$$

- Cells **between** the UAV and the hit are marked free: the ray passed through them. Stepped every 10 cm, up to 80 cells per ray, up to ~11,200 cells per update.
- The **hit** cell is marked occupied.
- If $r = \infty$: only free cells up to 8 m, no occupied cell (handled by the `max_range` parameter added to `grid_map.update`).

Each cell stores $l = \ln\frac{p}{1-p}$ (log-odds), turning Bayesian updates into **addition**:

$$l_{\text{occupied}} = \ln\tfrac{0.85}{0.15} = +1.73,\qquad l_{\text{free}} = \ln\tfrac{0.15}{0.85} = -1.73,\qquad l \in [-10,\ +10]$$

| Consecutive "occupied" hits | $l$ | $p$ |
|---|---|---|
| 0 | 0 | 0.50 (unknown → −1 in OccupancyGrid) |
| 1 | 1.73 | 0.85 |
| 2 | 3.47 | 0.97 |
| 6 | 10 (clamped) | 0.99995 |

Numerical consequences:
- **A single observation** already exceeds A*'s 0.65 threshold. With a noisy sensor, one would raise the threshold or lower 0.85.
- **Clamping at ±10** sets the map's memory. A cell saturated at +10 requires 6 "free" observations to return to 0.5. This keeps a single glitch from erasing a wall, while also making moving obstacles take a few seconds to clear.
- At 2 Hz, staring at a column for 5 s produces 10 observations: the column saturates.

### 3.7 Step 5: From Matrix to `nav_msgs/OccupancyGrid`

- `data` is a flat list of 300 × 300 = 90,000 integers: $\text{data}[c_y\cdot 300 + c_x] = \operatorname{round}(100\,p)$, or −1 if never observed. That is 90,000 B ≈ 90 KB, matching measurement.
- `origin` is the world coordinate of the **corner** of cell (0, 0): $(-150\cdot 0.1,\ -150\cdot 0.1) = (-15, -15)$ m. It is NOT the cell center: confusing them shifts the entire map by half a cell (5 cm). Verified by unit test.

### 3.8 When `mapper` Skips Integrating a Cloud

| Condition | Threshold | Why |
|---|---|---|
| Altitude (from PX4, in `/ekf/pose`) | < 1.0 m | Near the ground, the ±0.5 m slice hits the floor |
| Tilt | > 20° | Leveling depends on attitude; at steep tilts, any attitude or synchronization error amplifies |
| EKF yaw σ | > 5° | With poor yaw, an obstacle at 8 m gets drawn off by $8\cdot\tan 5° = 0.7$ m |

Angular error is the most expensive: a yaw error $\delta\psi$ displaces an obstacle at range $r$ by $r\,\delta\psi$. With Milestone 2's yaw RMS (0.43° = 0.0075 rad), at 8 m that is 6 cm—less than one cell.

---

## 4. How Realistic Is the Depth Camera?

**Realistic:** geometry. Resolution, FOV, rate, and mounting match a real Luxonis OAK-D Lite. Occlusions too: only the face of a column visible from the UAV appears. The pipeline (point cloud → 2D scan → occupancy map from estimated pose) is standard on real UAVs; ROS even ships `depthimage_to_laserscan` for this exact concept.

**Not realistic:** measurement noise. The SDF sensor model **has no `<noise>` block**, so Gazebo returns exact range.

A real OAK-D Lite uses **stereo vision**: two cameras separated by baseline $b = 7.5$ cm. Depth comes from disparity $d$ (in pixels):

$$z = \frac{f\,b}{d} \quad\Rightarrow\quad \sigma_z = \frac{z^2}{f\,b}\,\sigma_d$$

with $f = 320/\tan(36.5°) \approx 432$ px. Assuming typical disparity noise $\sigma_d = 0.1$–$0.25$ px (an estimate, not a datasheet spec):

| Distance | Estimated $\sigma_z$ | In Gazebo |
|---|---|---|
| 2 m | 1–3 cm | 0 |
| 4 m | 5–12 cm | 0 |
| 8 m | 20–50 cm | 0 |

Error grows with the **square** of distance. Other real-world effects absent from Gazebo:
- **Holes** on textureless surfaces (plain walls, sky, water): stereo needs features to match, and the Lite has no IR projector.
- **Flying pixels** along object edges.
- Artifacts on glass, reflections, and backlighting.
- Frame-to-frame temporal noise.

**Consequence:** Phase 15's spotless map is partly due to our code and partly to the noiseless camera. On a real camera, the map is blurrier and speckled with false hits, which is where log-odds accumulation becomes indispensable. A natural extension—following Milestone 2's pattern (reality → noisy sensor → brain)—would be a node degrading the cloud before `mapper` (noise ∝ $z^2$, holes, 8 m cutoff).

---

## 5. `mapper` Parameters and Rationale

| Parameter | Value | Rationale |
|---|---|---|
| `rate` | 2 Hz | CPU budget (Section 1.4) |
| `resolution` / `size_m` | 0.1 m / 30 m | 10 cm cell (Milestone 3 choice); ±15 m covers beacons (±6) with margin |
| `z_min`, `z_max` | −0.5 / +0.5 m | 2.5D slice around flight altitude |
| `fov_deg` / `n_bins` | 70° / 140 | 0.5° bins: at 8 m, 0.5° = 7 cm, less than one cell |
| `max_range` | 8 m | Useful range of a real OAK-D Lite; columns sit 8.5 m from origin, hence validation waypoints at (±2, ±2) |
| `min_range` | 0.3 m | Sensor minimum range |
| `stride` | 2 | 76,800 points per cloud instead of 307,200 |
| `min_altitude` | 1 m | Section 3.8 |
| `max_tilt_deg` | 20° | Section 3.8 |
| `max_sigma_theta_deg` | 5° | Section 3.8 |

---

## 6. Real Traps in This Milestone

- **Yaw in `offboard_test`:** it always held initial yaw, yet the camera only sees 73°. We added `yaw_deg` (ENU: 0 = East, 90 = North) to aim the camera.
- **Stopping `offboard_test` with Ctrl+C:** PX4 loses Offboard *setpoints* and falls back to Position mode: the UAV hovers in place. You can immediately launch the next waypoint.
- **Processes started with `docker exec -d`:** they have no attached terminal and ignore Ctrl+C. Kill them with `docker exec px4_ros2_sim pkill -INT -f <name>`.
- **`GZ_IP=127.0.0.1`:** without this env var, the bridge cannot find Gazebo and silently publishes nothing (no visible error).
- **Comparing Gazebo timestamps to ROS timestamps:** different clocks (Section 1.6).

---

## 7. Recommended Experiments

For experiments 1 and 2, with `fita3.launch.py` running, launch a **second** mapper publishing on another topic (`-r` = *remap*, renaming topics without changing code). Then in RViz2, switch the "Occupancy Map" layer topic to `/map_prova`:
```bash
ros2 run drone_slam_nav mapper --ros-args -r __node:=mapper_prova -r /map:=/map_prova -r /depth_scan/points:=/depth_scan/prova -p z_min:=-2.5
```
1. **Remove the height slice** (`-p z_min:=-2.5`, the command above). Predict first: the ground 2.26 m below the camera enters the slice and floods the map.
2. **Disable the tilt guard** (same command with `-p max_tilt_deg:=90.0` instead of `z_min`) and command abrupt waypoint jumps. Look for phantom obstacles at 6.5–8 m and compare with the table in Section 3.4.
3. **Degrade the EKF:** `ros2 launch drone_slam_nav fita3.launch.py sigma_r:=0.5`. Watch the map blur—Section 3.8 in action.
4. **Count by hand:** in RViz2's top-down view, count the black cells of a column and compare against the half-circle estimate in Section 3.5.
