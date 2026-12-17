> **Language:** **English** | [Català](ca/EXPLICACIO_FITA_2.md)

# Engineering Guide to Milestone 2: 2D Localization with EKF (`drone_slam_nav`)

This guide explains **how Milestone 2 works under the hood** without walking through the Python code line by line. We focus on system architecture, the role of each tool in the ROS 2 / Gazebo ecosystem, the real mathematics governing state estimation, and the engineering decisions (and real traps!) encountered during flight validation.

> **Flight-validated result (forward/backward flight at ~3 m/s in `baylands`):**
> Position RMS error **3.7 cm**, yaw RMS error **0.43°** (max 5.6°), **mean NEES = 2.87**, and **95.4%** of samples inside the 95% confidence ellipse.

---

## 1. Architecture and Data Flow

### 1.1 The Golden Rule: Separating "Reality", "Brain", and "Judge"

In robotics, the easiest sin to commit in simulation is letting the navigation algorithm accidentally read the simulator's true pose (*data leakage*, just like `self.theta` in the original Milestone 1 code). To prevent this by construction, Milestone 2 splits the system into **three completely isolated blocks** that communicate solely over ROS 2 topics:

1. **Reality** (`Gazebo` → `ground_truth` → `beacon_sensor`): knows exactly where the UAV is and synthesizes imperfect (noisy) sensor readings.
2. **Brain** (`ekf_node`): **never subscribes to `/ground_truth/pose`**. It receives only what a real UAV would have: PX4 odometry increments (with added noise) and noisy beacon measurements.
3. **Judge** (`ekf_monitor`): the only node that sees both Reality and Brain simultaneously, strictly to compute error and consistency metrics (NEES) and publish trajectories for visualization.

### 1.2 Full Data Flow Diagram (Milestone 2)

Everything inside ROS 2 operates in **ENU** coordinates and in the **`map`** reference frame (the Gazebo world origin, which coincides with PX4's local origin).

```text
                       config/beacons.yaml  (SINGLE SOURCE OF TRUTH: 4 columns at (±6, ±6) ENU)
                      /                         |                         \
         (1st run: SDF)              (simulate measurements)           (known map)
                    /                           |                           \
                   v                            |                            \
     +---------------------------+              |                             \
     |  ros_gz_sim (create)      |              |                              |
     |  via beacons.launch.py    |              |                              |
     +-------------+-------------+              |                              |
                   | spawns 4 columns           |                              |
                   v                            |                              |
  +===================================+         |                              |
  |  GAZEBO HARMONIC (baylands world) |         |                              |
  |  Physics, x500_depth_0 UAV, and   |         |                              |
  |  static columns                   |         |                              |
  +========+================+=========+         |                              |
           |                |                   |                              |
   physics/|        gz.transport13              |                              |
   sensors |      (GZ_IP=127.0.0.1)             |                              |
           |     /world/baylands/pose/info      |                              |
           v                v                   |                              |
  +----------------+  +---------------------+   |                              |
  |  PX4 SITL      |  |  ground_truth       |   |                              |
  |  (Internal     |  |  (REALITY)          |   |                              |
  |   EKF2 in NED) |  |  Filters x500_depth_0   |                              |
  +--------+-------+  +----------+----------+   |                              |
           |                     |              |                              |
   Micro-XRCE-DDS                | /ground_truth/pose (50 Hz, PoseStamped)     |
   (NED, BEST_EFFORT)            +-----------------------------+---------------+
           |                     |                             |               |
           | /fmu/out/           v                             |               |
           | vehicle_local_   +---------------------+          |               |
           | position_v1      |  beacon_sensor      |          |               |
           |                  |  (SIMULATED SENSOR) |          |               |
           |                  |  (r, φ) + noise Q   |          |               |
           |                  +----+-----------+----+          |               |
           |                       |           |               |               |
           |    /beacons/markers   |           | /beacons/measurements         |
           |    (1 Hz, MarkerArray)|           | (5 Hz, Float64MultiArray)     |
           |                       |           | [id, r, φ, ...]               |
           |                       |           v               |               |
           +-----------------------|---> +---------------------+---------------+
                                   |     |  ekf_node (BRAIN)                   |
                                   |     |  - NED -> ENU + odometry + noise    |
                                   |     |  - predict() at 10 Hz (+ noise R)   |
                                   |     |  - correct() on beacon arrival      |
                                   |     |  (NEVER reads /ground_truth!)       |
                                   |     +-----+-------------------------------+
                                   |           |
                                   |           | /ekf/pose (PoseWithCovarianceStamped)
                                   |           +---------------+
                                   |           |               |
                                   |           v               |
                                   |     +---------------------+---------------+
                                   |     |  ekf_monitor (JUDGE)                |
                                   |     |  Compares /ekf/pose vs /ground_truth|
                                   |     |  Computes xy/yaw error, RMS & NEES  |
                                   |     +-----+--------------------+----------+
                                   |           |                    |
                                   |  /ekf/path (2 Hz)     /ground_truth/path (2 Hz)
                                   |           |                    |
                                   v           v                    v
                    +===========================================================+
                    |  VISUALIZATION (native RViz2  or  Foxglove via WebSocket  |
                    |  foxglove_bridge at ws://localhost:8765)                  |
                    |  Shows: columns, true arrow (green), EKF arrow (blue),    |
                    |         95% covariance ellipse (yellow), and trajectories |
                    +===========================================================+
```

> **Where is `ros_gz_bridge` in this diagram?** In Milestone 2 **it is not used!** Even though `ros-jazzy-ros-gz` is installed and will be used in Milestone 3 for the depth camera point cloud (`/depth_camera/points`), it did not work for Gazebo ground-truth pose (Sections 2.1 and 4 explain exactly why). Instead, we interact with Gazebo in two ways: `ros_gz_sim` (`create`) to spawn the columns, and `gz.transport13` directly to read the true pose.

---

## 2. Software Stack: The *Why* Behind Each Piece

Rather than reviewing syntax file by file, let us understand which engineering problem each new tool introduced in Milestone 2 solves.

### 2.1 `ros_gz_bridge`, `ros_gz_sim`, and `gz.transport13`

Gazebo Harmonic and ROS 2 Jazzy are **two separate ecosystems** with their own networking protocols: ROS 2 speaks **DDS**, while Gazebo speaks **gz-transport** (Protobuf messages). Three mechanisms bridge them:

- **`ros_gz_bridge` (generic topic translator):** listens to a Gazebo topic and automatically republishes it as a ROS 2 topic (or vice versa). Ideal for standard sensors like images or point clouds (Milestone 3). **Why did we NOT use it for ground truth?** Because Gazebo publishes the poses of all objects in the world on a single `gz.msgs.Pose_V` topic (a vector of named poses). When `ros_gz_bridge` translates it to `tf2_msgs/TFMessage`, **it loses model names** (or does not cleanly filter only `x500_depth_0`).
- **Direct `gz.transport13` (inside `ground_truth`):** our Python node opens a native Gazebo subscriber, receives the raw `Pose_V` with all model names intact, picks out `x500_depth_0`, and publishes only that pose as a clean ROS 2 `PoseStamped`.
- **`ros_gz_sim` executable `create`:** a one-shot tool that sends a service request to a running Gazebo instance to spawn a new model into the world without restarting the simulator or modifying PX4 files.

### 2.2 YAML and SDF: Separating Data from Geometry

- **YAML (`config/beacons.yaml` — Single Source of Truth):** a human-readable configuration file defining where the 4 beacons `(x, y)` sit, their color, and column dimensions. The core engineering benefit is the **SSOT (*Single Source of Truth*)** principle: the launcher spawning the columns in Gazebo, the simulated sensor (`beacon_sensor`), and the EKF (`ekf_node`) all read **the exact same file**. If tomorrow you move a column by 2 meters, you change a single line in YAML and the entire system stays synchronized.
- **SDF (*Simulation Description Format*):** Gazebo's native XML format describing physical objects (visual geometry for cameras, collision geometry for physics, inertia, materials). Instead of maintaining 4 nearly identical `.sdf` files by hand, we generate each column's XML dynamically from YAML (`<static>true</static>` cylinders so they never fall or shift, with their base buried at `z_base = -1.5 m` into the terrain so they do not "float" over slight undulations in `baylands`).

### 2.3 *Launch* Files (`fita2.launch.py` and `beacons.launch.py`)

In Milestone 1 we ran a single node (`offboard_test`). In Milestone 2 we already have **4 custom nodes + RViz2/Foxglove + beacon spawning**. Opening 6 terminals and remembering every parameter manually is slow and error-prone. A ROS 2 **launch file** solves four problems at once:

1. **Orchestration:** starts all nodes with a single command and shuts them all down cleanly on `Ctrl+C`.
2. **Shared parameters:** `sigma_r` and `sigma_phi_deg` arguments are forwarded identically to both `beacon_sensor` (the actual injected noise) and `ekf_node` (the sensor noise matrix $Q$ assumed by the filter), guaranteeing consistency.
3. **Conditional execution:** flags `rviz:=true/false`, `foxglove:=true/false`, and `spawn_beacons:=true/false` select which components to start without editing code.
4. **Controlled environment:** sets `GZ_IP=127.0.0.1` automatically for all child processes so `ground_truth` finds Gazebo without the user having to remember it.

### 2.4 Frames and TF (`frame_id: 'map'`)

In robotics, a vector `(3.0, 2.0, 2.0)` **means nothing unless you specify which reference frame it is expressed in**. In ROS 2, every geometric message carries a `header.frame_id` declaring its coordinate frame:

- In Milestone 2, all of our topics (`/ground_truth/pose`, `/ekf/pose`, `/ekf/path`, `/ground_truth/path`, `/beacons/markers`) declare `frame_id = 'map'`.
- **What is `map` here?** It is the fixed **ENU coordinate frame of the Gazebo world**, with origin `(0, 0, 0)` at the UAV's spawn point.
- **What about the TF tree?** In Milestone 2 we do **not yet publish TF2 transforms** (`map → odom → base_link`) because all our data are already expressed directly in `map`. Consequently, RViz2 only needs `Fixed Frame: map` (configured in `config/fita2.rviz`) to overlay everything in the same place. When we add body-mounted sensors (depth camera in Milestone 3, or full 3D navigation in Milestone 5), transforms from sensor frame to body frame and body frame to world become essential.

### 2.5 `PoseWithCovarianceStamped` (and the 3×3 → 6×6 Mapping)

Why doesn't `ekf_node` publish a simple `PoseStamped` like `ground_truth`? Because an EKF does not output merely a point estimate $\mu$, but a **probability distribution** $(\mu, \Sigma)$. Without the covariance $\Sigma$, neither can RViz2 draw the uncertainty ellipse nor can `ekf_monitor` compute the NEES.

The standard ROS 2 message for this is `geometry_msgs/PoseWithCovarianceStamped`, which contains:
1. **`header`**: timestamp (`stamp`) and reference frame (`frame_id = 'map'`).
2. **`pose.pose`**: 3D position $(x, y, z)$ (where $z$ is taken from PX4 since we do 2.5D navigation) and orientation as a **quaternion** $(q_x, q_y, q_z, q_w)$. For a pure yaw rotation $\theta$ about the $Z$ axis:
   $$q = \left(0,\; 0,\; \sin\frac{\theta}{2},\; \cos\frac{\theta}{2}\right)$$
3. **`pose.covariance`**: a flat array of **36 numbers** (a row-major $6\times 6$ matrix) in ROS's fixed ordering:
   $$(x,\; y,\; z,\; \text{rot}_x,\; \text{rot}_y,\; \text{rot}_z)$$
   Since our 2D EKF estimates the state $[x, y, \theta]^\top$, its $\Sigma_{3\times 3}$ matrix maps directly onto **indices `[0, 1, 5]`** of the $6\times 6$ matrix ($\theta$ is $\text{rot}_z$, rotation about $Z$). The remaining three degrees of freedom ($z$, roll, pitch), which the EKF does not estimate, receive a small fixed diagonal variance (`1e-4`) so the matrix remains valid for visualizers:

```text
           x      y      z    rot_x  rot_y  rot_z(θ)
   x    [ σ_xx   σ_xy    0      0      0     σ_xθ  ]
   y    [ σ_yx   σ_yy    0      0      0     σ_yθ  ]
   z    [  0      0    1e-4     0      0      0    ]
 rot_x  [  0      0      0    1e-4     0      0    ]
 rot_y  [  0      0      0      0    1e-4     0    ]
rot_z(θ)[ σ_θx   σ_θy    0      0      0     σ_θθ  ]
```

### 2.6 RViz2 and Foxglove

- **RViz2** (`config/fita2.rviz`): ROS 2's native 3D visualizer. The `.rviz` file saves the entire display configuration (top-down view, 1 m grid, green arrow for true pose, blue arrow for EKF, yellow ellipse scaled by `2.448`, paths, and beacons) so you do not have to configure the 6 *displays* manually every time.
- **Foxglove (`foxglove_bridge`)**: a modern browser- or desktop-based alternative. The `foxglove_bridge` node exposes all ROS 2 topics over WebSocket (`ws://localhost:8765`), which is handy for live time-series plots (e.g., error or NEES) or working without X11 forwarding inside Docker.

---

## 3. The Real Mathematics of Milestone 2

### 3.1 Pose Alignment and the Gazebo vs. PX4 Yaw Bias

When we had `ground_truth` compare Gazebo against PX4 (already converted from NED to ENU via `frames.py`), we uncovered a very instructive reality about real UAVs:

- **Position $(x, y)$:** PX4's local origin matches the Gazebo world origin within just a few centimeters (simulated GPS noise).
- **Orientation (yaw $\theta$):** to extract Gazebo's true yaw from its quaternion $(q_x, q_y, q_z, q_w)$ we use the standard Z-Y-X formula:
  $$\theta_{\text{Gz}} = \operatorname{atan2}\!\Big(2(q_w q_z + q_x q_y),\; 1 - 2(q_y^2 + q_z^2)\Big)$$
  Comparing $\theta_{\text{PX4}}$ (converted to ENU) against $\theta_{\text{Gz}}$ revealed a **systematic bias**: roughly **$-31^\circ$ on the ground** and **$-3^\circ$ to $-6^\circ$ in flight**.

**Why does this happen?** It is neither a sign error nor a mirror bug, but realistic PX4 physics: the simulated magnetometer has magnetic declination and noise, and on the ground PX4's EKF2 lacks accelerations and GPS motion to refine heading (once airborne and moving, PX4's EKF2 corrects most of the bias).

**How did we solve this mathematically in the EKF?**
1. **Do not trust PX4's absolute yaw:** we initialize the EKF with PX4's first pose, but assign a **huge initial yaw uncertainty** ($\sigma_{0,\theta} = 45^\circ$, while $\sigma_{0,xy} = 0.5\text{ m}$):
   $$\Sigma_0 = \operatorname{diag}\!\big(0.5^2,\; 0.5^2,\; (45^\circ)^2\big)$$
   Thus, on the very first beacon correction, the Kalman gain $K$ places full trust in the beacon geometry and wipes out the $-31^\circ$ bias within tenths of a second.
2. **Do trust PX4's yaw *increments*:** if the bias $\beta$ is nearly constant between two consecutive instants separated by $0.1\text{ s}$, taking the difference to compute odometry **cancels the bias**:
   $$\Delta\theta = (\theta_t + \beta) - (\theta_{t-1} + \beta) = \theta_t - \theta_{t-1}$$

---

### 3.2 From Two PX4 Poses to `(rot1, trans, rot2)`, `alphas` Noise, and Process Noise `R`

The EKF carried over from Milestone 1 uses **Thrun's odometry motion model** (*Probabilistic Robotics*, Ch. 5): any displacement from a previous pose $(x_{t-1}, y_{t-1}, \theta_{t-1})$ to a new pose $(x_t, y_t, \theta_t)$ is decomposed into three elementary steps: turn by $\delta_{\text{rot1}}$ toward the destination, translate straight by $\delta_{\text{trans}}$, and turn by $\delta_{\text{rot2}}$ to the final heading.

#### Step 1: Odometry Extraction (`odometry_from_poses`)

Given $\Delta x = x_t - x_{t-1}$, $\Delta y = y_t - y_{t-1}$, and $\Delta\theta = \operatorname{wrap}(\theta_t - \theta_{t-1})$:

$$\delta_{\text{trans}} = \sqrt{\Delta x^2 + \Delta y^2}$$

- **Case A — Stationary UAV ($\delta_{\text{trans}} < 0.005\text{ m}$):** when the UAV is hovering still, $\Delta x$ and $\Delta y$ are just millimeters of random GPS jitter, so $\operatorname{atan2}(\Delta y, \Delta x)$ points in a completely random direction! To avoid spinning noise, we set $\delta_{\text{rot1}} = 0$ and assign the entire heading change to $\delta_{\text{rot2}} = \Delta\theta$.
- **Case B — Moving UAV ($\delta_{\text{trans}} \ge 0.005\text{ m}$):**
  $$\delta_{\text{rot1}} = \operatorname{wrap}\!\big(\operatorname{atan2}(\Delta y, \Delta x) - \theta_{t-1}\big)$$
  **Critical UAV adaptation (backward flight):** a wheeled robot turns $180^\circ$ to reverse, whereas a quadrotor flies backward *without yawing*. If $|\delta_{\text{rot1}}| > 90^\circ$, we rewrite it as backward translation with a small turn:
  $$\delta_{\text{rot1}} \leftarrow \operatorname{wrap}(\delta_{\text{rot1}} - \pi), \qquad \delta_{\text{trans}} \leftarrow -\delta_{\text{trans}}$$
  This guarantees $|\delta_{\text{rot1}}| \le 90^\circ$ at all times. Finally:
  $$\delta_{\text{rot2}} = \operatorname{wrap}(\Delta\theta - \delta_{\text{rot1}})$$
  Applying the motion model $g(\mu_{t-1}, u_t)$ with these three values recovers $\mu_t$ exactly.

#### Step 2: Odometry Noise (`alphas` and Matrix $M_t$)

Because PX4's pose is already GPS-filtered, to make Milestone 2 didactic and genuinely stress-test the EKF, we inject Gaussian noise proportional to motion following the exact same law $M_t$ that the EKF uses in prediction:

$$M_t = \begin{pmatrix}
\alpha_1 \delta_{\text{rot1}}^2 + \alpha_2 \delta_{\text{trans}}^2 & 0 & 0 \\
0 & \alpha_3 \delta_{\text{trans}}^2 + \alpha_4 (\delta_{\text{rot1}}^2 + \delta_{\text{rot2}}^2) & 0 \\
0 & 0 & \alpha_1 \delta_{\text{rot2}}^2 + \alpha_2 \delta_{\text{trans}}^2
\end{pmatrix}$$

Each $\alpha$ has a concrete physical meaning:
- $\alpha_1$: rotation noise caused by rotation (*rot ← rot*).
- $\alpha_2$: rotation noise caused by translation (*rot ← trans*).
- $\alpha_3$: translation noise caused by translation (*trans ← trans*).
- $\alpha_4$: translation noise caused by rotation (*trans ← rot*).

On a **UAV** (unlike a wheeled robot), flying sideways or backward causes no wheel slip and does not corrupt the gyroscope; therefore the UAV `alphas` are `[1e-5, 5e-4, 0.01, 1e-5]` (much smaller in rotation than the original wheeled values `[0.05, 0.06, 0.02, 0.01]`).

#### Step 3: EKF Prediction and Process Noise $R$

At every prediction step (at 10 Hz, and also right before each beacon correction):

$$\bar{\mu}_t = g(\mu_{t-1}, \hat{u}_t)$$
$$\bar{\Sigma}_t = G_t \Sigma_{t-1} G_t^\top + V_t M_t V_t^\top + R_t$$

What is this new term **$R_t$** introduced in Milestone 2?
$$R_t = \operatorname{diag}\!\big(q_{xy}^2,\; q_{xy}^2,\; q_\theta^2\big) \cdot \Delta t$$
with $q_{xy} = 0.03\text{ m}/\sqrt{\text{s}}$ and $q_\theta = 1.0^\circ/\sqrt{\text{s}}$.

**Physical intuition (random walk):** even when the UAV is completely motionless ($\delta_{\text{trans}} = 0 \Rightarrow M_t = 0$), PX4/GPS position and the gyroscope slowly drift over time. In a *random walk*, **variance** grows linearly with time ($\sigma^2 = q^2 \Delta t$), and therefore standard deviation grows as $\sqrt{\Delta t}$ (hence the units $\text{m}/\sqrt{\text{s}}$). The $R_t$ term prevents $\Sigma$ from collapsing to zero during hover or when parked on the ground.

---

### 3.3 Beacon Measurements `(r, φ)`, Noise `Q`, and EKF Correction

#### How Measurements Are Generated in `beacon_sensor`

From the UAV's **true** pose $(x, y, \theta)$ (in ENU) and the known position of each beacon $m_i = (m_{ix}, m_{iy})$ from YAML, the sensor computes exact *range-bearing* geometry:

$$\Delta x_i = m_{ix} - x, \qquad \Delta y_i = m_{iy} - y$$
$$r_i^{\text{real}} = \sqrt{\Delta x_i^2 + \Delta y_i^2}, \qquad \varphi_i^{\text{real}} = \operatorname{wrap}\!\big(\operatorname{atan2}(\Delta y_i, \Delta x_i) - \theta\big)$$

Notice the crucial detail in $\varphi_i$: subtracting $\theta$ reflects that the sensor is **mounted on the UAV body** (it measures bearing **relative to the UAV nose**: $0^\circ$ = straight ahead, $+90^\circ$ = left, $-90^\circ$ = right). This is precisely what enables the EKF to correct heading $\theta$ as well!

Next, the sensor adds independent Gaussian noise with covariance matrix $Q$:
$$z_i = \begin{pmatrix} r_i^{\text{real}} \\ \varphi_i^{\text{real}} \end{pmatrix} + \mathcal{N}(0, Q), \qquad Q = \begin{pmatrix} \sigma_r^2 & 0 \\ 0 & \sigma_\varphi^2 \end{pmatrix}$$
(by default $\sigma_r = 0.05\text{ m}$ and $\sigma_\varphi = 1.0^\circ$), and wraps $\varphi_i$ back into $[-\pi, \pi)$. Measurements are published packed as `[id_0, r_0, φ_0, id_1, r_1, φ_1, ...]` so the format already supports partial visibility (limited field of view in future milestones).

#### How `ekf_node` Fuses Them

When a measurement packet arrives:
1. First calls `_predict()` up to the current instant (because the measurement corresponds to *now*, not the last 10 Hz tick).
2. For each observed beacon $i$, computes expected measurement $h(\bar{\mu}_t, m_i)$ and Jacobian $H_t = \frac{\partial h}{\partial \mu}$.
3. Computes the **innovation** (residual): $y_i = z_i - h(\bar{\mu}_t, m_i)$, applying **`angle_wrap`** to the angular component $y_{i,\varphi}$.
4. Computes innovation covariance $S_t = H_t \bar{\Sigma}_t H_t^\top + Q$ and **Kalman gain** $K_t = \bar{\Sigma}_t H_t^\top S_t^{-1}$.
5. Updates state and covariance:
   $$\mu_t = \bar{\mu}_t + K_t y_i, \qquad \Sigma_t = (I - K_t H_t)\bar{\Sigma}_t$$
   (keeping $\theta \in [-\pi, \pi)$ and symmetrizing $\Sigma_t \leftarrow \frac{1}{2}(\Sigma_t + \Sigma_t^\top)$ against numerical rounding).

---

### 3.4 How the Covariance Ellipse Is Derived and What NEES Measures

#### The 2D Uncertainty Ellipse (the Yellow Circle in RViz2)

Take the $2\times 2$ position sub-block of the covariance matrix:
$$\Sigma_{xy} = \begin{pmatrix} \sigma_x^2 & \sigma_{xy} \\ \sigma_{xy} & \sigma_y^2 \end{pmatrix}$$

Because $\Sigma_{xy}$ is symmetric positive semi-definite, its **eigenvalues** $\lambda_1, \lambda_2 \ge 0$ and **orthogonal eigenvectors** $v_1, v_2$ (computed with `np.linalg.eigh`) have a direct geometric meaning:
- The **eigenvectors** $(v_1, v_2)$ give the **directions of the two ellipse axes** (when $\sigma_{xy} \neq 0$, the ellipse is tilted).
- The square roots of the **eigenvalues** $(\sqrt{\lambda_1}, \sqrt{\lambda_2})$ are the $1\sigma$ standard deviations along each axis.

To draw the contour enclosing **95%** of the probability mass of a **2D** Gaussian, you do not scale by $2$ (that only holds in 1D!), but by the square root of the $\chi^2$ quantile with **2 degrees of freedom**:
$$s = \sqrt{\chi^2_{2,\; 0.95}} = \sqrt{5.9915} \approx \mathbf{2.448}$$

Hence the semi-axes of the 95% ellipse have lengths $2.448\sqrt{\lambda_1}$ and $2.448\sqrt{\lambda_2}$. That `2.448` is the exact scale factor appearing both in `covariance_ellipse()` (`ekf.py`) and as `Scale: 2.448` in `config/fita2.rviz`.

#### NEES: How Do We Know If the EKF Is "Telling the Truth" About Its Uncertainty?

A very common mistake is looking only at meter error. Yet an EKF can have small error (e.g., 5 cm) while simultaneously claiming absurdly tiny uncertainty ($\sigma = 3\text{ mm}$): in that case the filter is **inconsistent (overconfident)** and in real flight would ignore good sensor measurements and eventually diverge.

To judge overall statistical consistency across all 3 dimensions $(x, y, \theta)$, `ekf_monitor` computes the **NEES** (*Normalized Estimation Error Squared*):

$$e_t = \begin{pmatrix} \hat{x}_t - x_t^{\text{real}} \\ \hat{y}_t - y_t^{\text{real}} \\ \operatorname{wrap}(\hat{\theta}_t - \theta_t^{\text{real}}) \end{pmatrix}, \qquad \text{NEES}_t = e_t^\top \Sigma_t^{-1} e_t$$

Intuitively, NEES is the **squared error measured in "units of the filter's own uncertainty $\Sigma$"** (squared Mahalanobis distance). If the filter is statistically consistent, NEES follows a $\chi^2$ distribution with **3 degrees of freedom**:
- **Expected mean $\approx 3.0$** (our flight: **2.87**).
- **95% of samples below $\chi^2_{3,\;0.95} = 7.815$** (our flight: **95.4%**).
- If $\text{NEES} \gg 3$: the filter is **overconfident** ($\Sigma$ too small → missing process noise $R$, or EKF's $Q$ is smaller than actual sensor noise).
- If $\text{NEES} \ll 3$: the filter is **overly pessimistic** ($\Sigma$ unnecessarily inflated).

---

## 4. Engineering Decisions and Real Traps (What Would Have Failed Otherwise)

This table summarizes real problems that arose (or would have arisen) while building Milestone 2 and why each design choice was made:

| Decision Made in Milestone 2 | What Would Have Failed Otherwise |
| :--- | :--- |
| **Read Gazebo via `gz.transport13` instead of `ros_gz_bridge`** | `ros_gz_bridge` translates `Pose_V` into `TFMessage`, losing model names; and `/model/x500_depth_0/odometry_with_covariance` has no active publisher in `baylands`. We would have been left without ground truth. |
| **Set `GZ_IP=127.0.0.1` before importing `gz.transport13` (and in launch)** | Since `start_sim.sh` starts Gazebo bound to `127.0.0.1`, any `gz` client without this env var sits in total silence with no error. |
| **`0.5 s` timeout in `ground_truth`** | If Gazebo freezes or closes, the 50 Hz timer would keep republishing the last frozen pose as if it were live, fooling the sensor and monitor. |
| **Initialize the EKF with $\sigma_{0,\theta} = 45^\circ$ (not $1^\circ$)** | PX4 starts on the ground with a $-31^\circ$ magnetometer yaw bias. With a tight $\sigma_{0,\theta}$, the EKF would cling to PX4's wrong heading and converge slowly or diverge. |
| **Allow backward motion (`\|rot1\| ≤ 90°`, `trans < 0`) and UAV `alphas`** | With the wheeled-robot model and original `alphas` (`[0.05, 0.06, 0.02, 0.01]`), whenever the UAV flew backward or sideways without yawing, `rot1` jumped to $\pm 180^\circ$ and $M_t$ injected phantom **$20^\circ$ yaw noise spikes**. |
| **Threshold `min_trans = 0.005 m` when stationary** | Without this threshold, millimeter-level position jitter made $\operatorname{atan2}(\Delta y, \Delta x)$ swing wildly between $-\pi$ and $+\pi$, generating bogus `rot1` and `rot2` rotations on every step. |
| **Add process noise $R = \operatorname{diag}(q_{xy}^2, q_{xy}^2, q_\theta^2)\Delta t$** | While stationary, $M_t = 0$. Without $R$, repeated beacon corrections shrank $\Sigma$ down to $\sigma \approx 5\text{ mm}$ while true position drifted by 7 cm: the filter became **overconfident** and NEES blew up. |
| **Call `_predict()` right before `ekf.correct()`** | Predicting only on the 10 Hz timer meant a beacon measurement could arrive up to 100 ms after the last prediction. At 3 m/s that is a **30 cm mismatch** between predicted pose and true measurement! |
| **Apply `angle_wrap` to every angle difference and innovation** | Without wrapping to $[-\pi, \pi)$, when the UAV or a beacon crosses the $\pm 180^\circ$ seam, a true $2^\circ$ error (e.g., $+179^\circ - (-179^\circ)$) looks like $358^\circ$ and blows up the EKF update. |
| **Keep `ekf_monitor` as a separate node (and `beacons.yaml` as SSOT)** | Placing comparison inside `ekf_node` would break Brain/Reality isolation. Duplicating beacon coordinates across files would cause silent bugs whenever a column is moved. |
| **Pass `spawn_beacons:=true` only on the 1st run per Gazebo session** | Columns persist in Gazebo until the simulator restarts. Launching `spawn_beacons:=true` a second time tries to spawn duplicate models with the same name (`beacon_0`...). |

---

## 5. Recommended Experiment to Consolidate Theory

To see firsthand the difference between **error** and **consistency (NEES)** without modifying a single line of code:

1. **Experiment A (higher true noise, and the EKF knows it):** launch Milestone 2 with `sigma_r:=0.3` (`fita2.launch.py` passes the same value to both the sensor and the EKF). In RViz2 you will see the **yellow ellipse grow**, RMS error rises slightly, yet **mean NEES stays around 3** because the EKF is honest about its lower accuracy.
2. **Experiment B (the EKF lies about the sensor):** keep `beacon_sensor` at normal noise (`sigma_r=0.05`), but run `ekf_node` with `-p sigma_r:=0.01` (making it believe the sensor is 5× more accurate than it really is). Watch **NEES skyrocket** and `% inside 95%` collapse: you have deliberately created an overconfident filter!
