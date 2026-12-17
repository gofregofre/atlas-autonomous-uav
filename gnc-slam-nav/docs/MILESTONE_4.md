> **Language:** **English** | [Català](ca/EXPLICACIO_FITA_4.md)

# Engineering Guide to Milestone 4: Planning with A* and Flying the Path

Like the Milestone 3 guide, this document does not walk through Python line by line. It explains **which programs are running, how data flow between them**, and **the mathematics of each step**. Figures were measured in simulation on 2026-12-04/05, or calculated directly here (explicitly noted).

> **Validated result (2026-12-05):** the UAV flies from A to B at 2 m altitude avoiding columns it has **never seen before** (empty map at startup). Worst case tested: starting 1.12 m from the center of the yellow column, facing away from it, with the goal on the opposite side → true minimum surface distance **0.65 m** (propeller tip clearance +0.26 m), goal reached within 0.01 m. Getting there involved one **near-miss** and one **real collision** (Section 4)—the most important part of this guide.

---

## 0. Quick Answers

**"Planning"**: searching the map (`/map`) for the shortest sequence of cells from the UAV to the goal without stepping on obstacles. Done by **A\*** ("A-star"), which has lived in `planner.py` since Phase 1.

**"Following"**: converting that path into PX4 position setpoints 20 times per second in Offboard mode (like `offboard_test`, but with a continuously moving target).

**"Inflating"**: expanding every obstacle on the map by the UAV's radius so the UAV can be treated as a **point**, freeing A* from reasoning about vehicle geometry.

**"Unknown"**: a cell the camera has never seen (−1 in `/map`, gray in RViz). A* is allowed to route through it (with a penalty), but the follower **refuses to fly into it until it has been observed free** (Section 3.7).

---

## 1. Running Processes and How They Communicate

### 1.1 New Processes

Everything from Milestone 3 remains unchanged (PX4, Gazebo, DDS agent, QGC, `ground_truth`, `beacon_sensor`, `ekf_node`, `ekf_monitor`, point-cloud bridge, `mapper`). Milestone 4 adds three processes:

| Process | Role | Subscribes To | Publishes |
|---|---|---|---|
| `planner_node` | **brain** | `/map`, `/ekf/pose`, `/goal_pose` | `/plan`, `/map_inflated` |
| `path_follower` | **brain → PX4** | `/plan`, `/map`, `/ekf/pose`, PX4 (`vehicle_local_position_v1`, `vehicle_status_v4`) | `/fmu/in/offboard_control_mode`, `/fmu/in/trajectory_setpoint`, `/fmu/in/vehicle_command` |
| `nav_monitor` | **judge** | `/ground_truth/pose`, `/plan`, `config/beacons.yaml` | log output only (true distance to columns) |

`ros2 launch drone_slam_nav fita4.launch.py` launches all of the above except `path_follower`. The follower is **the only node that flies the UAV** and starts only when explicitly requested (`follower:=true`). Without it, the system plans and renders the path in RViz2 while the UAV stays parked.

### 1.2 Milestone 4 Diagram

```text
 REALITY                     BRAIN                                                     JUDGE / VIEW
 ground_truth ──/ground_truth/pose 50 Hz────────────────────────────────────────────► nav_monitor
                                                                                       ekf_monitor
 RViz2 "2D Goal Pose" ──/goal_pose (on click)──┐
 mapper ──/map 1 Hz (90 KB)─────────────────┬──►  planner_node ──/plan 1 Hz (~340 B)──┬──► RViz2
 ekf_node ──/ekf/pose 15 Hz────────────────┬┼──►      │      ──/map_inflated 1 Hz─────┼──► RViz2
                                           ││         │                               │
                                           │└────────────────────────┐                ▼
                                           └───────────────────────► path_follower ◄──┘
 PX4 ──/fmu/out/vehicle_local_position_v1 50 Hz─────────────────────►   │
 PX4 ◄──/fmu/in/trajectory_setpoint 20 Hz + offboard_control_mode 20 Hz─┘
```

**Same rule as always:** `planner_node` and `path_follower` **never read** `/ground_truth`. Only `nav_monitor` does, strictly to log proximity to columns.

### 1.3 Data and CPU Budget (Measured)

| Topic | Rate | Size | How Obtained |
|---|---|---|---|
| `/plan` | 1.00 Hz | ≈ 340 B (4-point plan) | `ros2 topic hz` / `bw` |
| `/map_inflated` | 1 Hz | ≈ 90 KB | calculated: same as `/map` (300 × 300 × 1 B) |
| `/fmu/in/trajectory_setpoint` | 20.0 Hz | ≈ 64 B | rate measured; size calculated (8 B timestamp + 14 `float32`) |
| `/goal_pose` | on click | ≈ 60 B | — |

`/plan` is tiny: a path is just 2–5 waypoints. Republishing it every second costs virtually nothing.

| Process | CPU (of one core, UAV stationary) |
|---|---|
| `mapper` | 36% |
| point-cloud bridge | 35% |
| `path_follower` | 14% (mostly receiving the 90 KB `/map` every second plus the 20 Hz loop) |
| `nav_monitor` | 6% |
| `planner_node` | 5% between plans; each new plan takes 4–816 ms of compute (Section 3.3) |

### 1.4 QoS

| Topic | Reliability | Durability | Why |
|---|---|---|---|
| `/plan`, `/map_inflated` | RELIABLE | TRANSIENT_LOCAL | "State" topics, like `/map`. A late-starting follower or RViz2 gets the latest plan immediately |
| `/goal_pose` | RELIABLE | VOLATILE | RViz2 default |
| `/fmu/in/*` | BEST_EFFORT | TRANSIENT_LOCAL | PX4 requirement |

### 1.5 The Latency Chain (Key to the Collision, Section 4.3)

From the moment an obstacle enters the field of view until the follower receives a plan avoiding it, each stage waits for its timer:

$$
\underbrace{\le 0.5\text{ s}}_{\text{mapper integrates at 2 Hz}}
+ \underbrace{\le 1\text{ s}}_{\text{/map published at 1 Hz}}
+ \underbrace{\le 1\text{ s}}_{\text{planner at 1 Hz}}
+ \underbrace{0.04\text{–}0.8\text{ s}}_{\text{A*}}
\;\approx\; \text{up to } 3\text{ s}
$$

Measured on the blue-column flight: the UAV finishes turning toward the column, and the avoidance plan arrives **0.7 s** after waiting begins (2.0 s after starting the turn). In the worst case, at 1 m/s, 3 s equals **3 m** of travel.

---

## 2. Milestone 4 in One Line

$$
\underbrace{/map}_{0..100,\,-1}
\xrightarrow{\text{log-odds}}
\xrightarrow{\text{inflate } 0.9\text{ m}}
\underbrace{\text{A*}}_{\sim 100\text{ cells}}
\xrightarrow{\text{line-of-sight}}
\underbrace{/plan}_{2\text{–}5\text{ points}}
\xrightarrow{\text{carrot + look before moving}}
\underbrace{\text{NED setpoints}}_{20\text{ Hz}}
\xrightarrow{\text{PX4}}
\text{motors}
$$

---

## 3. Mathematics of Each Stage

### 3.1 From `/map` to Log-Odds

A* works in log-odds (like `grid_map.py`), whereas `/map` carries percentages. For each cell:

$$
p = \operatorname{clip}\!\left(\tfrac{\text{value}}{100},\ 0.01,\ 0.99\right)\ (\text{or } 0.5 \text{ if value} = -1),\qquad
l = \ln\frac{p}{1-p}
$$

Clipping to `[0.01, 0.99]` prevents $\ln(1/0) = \infty$ on 0% and 100% cells. A cell is an **obstacle** if $p \ge 0.65$ (`a_star`'s threshold).

### 3.2 Inflation: Turning the UAV into a Point

**How big is the UAV?** From PX4's SDF model (`x500_base/model.sdf`): rotors sit at $(\pm 0.174,\ \pm 0.174)$ m from center, i.e., $0.174\sqrt2 = 0.246$ m, and each blade diameter is 0.279 m. The farthest propeller tip lies at:

$$r_{\text{drone}} = 0.246 + 0.279/2 = 0.386\text{ m}$$

**The idea (configuration space):** "the center of a disk of radius $r$ must stay at least $r$ away from an obstacle" is equivalent to "a point must stay outside the obstacle inflated by $r$". Inflation is a morphological **dilation** with a disk of radius $r/0.1$ cells:

$$\text{inflated}[c_y, c_x] = \bigvee_{d_x^2 + d_y^2 \le (r/\Delta)^2} \text{obstacle}[c_y - d_y,\ c_x - d_x]$$

At $r = 0.9$ m (9-cell radius), the disk has **253 cells** (at 0.7 m it had 149). Computed via 253 vectorized NumPy array shifts—no per-cell Python loops.

**Why 0.9 m instead of 0.7 m: the half-seen column.** The camera only sees the facing side of a column: an arc of cells $\approx 0.27$ m from its center. If only a sliver has been seen (first glance while turning), inflation pads that sliver, not the hidden backside. A path skirting it passes at:

$$d_{\text{center}} \approx \sqrt{0.27^2 + r^2}$$

| Inflation $r$ | Theoretical $d_{\text{center}}$ | Measured (test, ±20° seen arc) | Surface clearance | Margin over prop tip (0.386 m) |
|---|---|---|---|---|
| 0.7 m | 0.75 m | **0.74 m** | 0.44 m | +0.05 m (before tracking error) |
| 0.9 m | 0.94 m | **0.98 m** | 0.68 m | +0.29 m |

The 0.7 m case is exactly what happened in flight (plan vertex at 0.76 m from center, Section 4.2). Verified by `test_partially_seen_column_needs_bigger_inflation`.

### 3.3 A\*: Minimum-Cost Path

Every step to a neighbor (8-connected) costs:

$$c = \underbrace{d}_{1 \text{ or } \sqrt2} \cdot (1 + K\,p),\qquad K = 5$$

| Cell Type | $p$ | Multiplier $1 + 5p$ |
|---|---|---|
| Observed free (saturated) | 0.01 | 1.05 |
| Observed free once | 0.15 | 1.75 |
| **Unknown** | 0.5 | **3.5** |
| Obstacle or inflated | ≥ 0.65 | ∞ (forbidden) |

Unknown cells are not forbidden: if they were, the UAV could go nowhere on an empty map. Instead they cost 3.5× more, so A* prefers known free space unless the detour is huge.

The heuristic is Euclidean distance: $h = \sqrt{\Delta c_x^2 + \Delta c_y^2}$. It is **admissible** because no step costs less than its length ($1 + Kp \ge 1$), guaranteeing an optimal path.

**Measured runtimes:** from 4 ms (short path across known space) up to **816 ms** (17 m across unknown space). In large unknown areas, true cost is ~3.5× the heuristic, giving weak guidance and forcing A* to expand many more cells.

### 3.4 Path Simplification: From 100 Cells to 4 Waypoints

A* outputs a staircase of grid cells: 105 cells from (0, 0) to (9, 9). Tracking them one by one would make the UAV jerk along. Instead, we **pull the string taut**: from each waypoint, jump to the farthest path cell reachable by a straight line-of-sight segment clear of inflated obstacles.

Line-of-sight walks the cells traversed by the segment (Amanatides–Woo algorithm, a Bresenham variant). Moving from one cell to the next, the boundary crossed first is the closer one:

$$t_x = \frac{0.5 + i}{\Delta x},\quad t_y = \frac{0.5 + j}{\Delta y}\quad\Rightarrow\quad \text{sign of } (1+2j)\,\Delta x - (1+2i)\,\Delta y$$

If both boundaries tie, the segment passes **exactly through a grid vertex**. It is blocked only if **both** corner-adjacent cells are obstacles (two diagonally touching obstacles form a wall). If only one is occupied, the segment grazes it at a single point, just like a diagonal A* step. Without this rule, simplification could not shortcut diagonal A* steps hugging an inflated obstacle, leaving 8 waypoints instead of 4.

| Case (synthetic map, 0.7 m inflation) | A* Cells | Waypoints | Length | Straight Line |
|---|---|---|---|---|
| (0, 0) → (9, 9) with column (6, 6) in between | 105 | 4 | 12.91 m | 12.73 m |

### 3.5 Replanning Without Zig-Zagging

`planner_node` runs at 1 Hz. Every second:

1. Finds the segment of the active plan closest to the UAV (projection onto segments; ties go to the farther segment).
2. Checks line-of-sight along `[UAV → remaining vertices]` on the **new** map.
3. If completely clear, **keeps the existing plan** (trimming passed vertices). Otherwise, reruns A*.

Why not rerun A* every second? With a goal directly behind a column, both sides cost nearly the same and the plan could flip left/right every second. This way it replans only when **needed**.

**Escape step.** If the UAV is already inside the inflated zone (having approached an obstacle before observing it), A* starts from the nearest free cell and prepends a short segment **UAV → free cell** (outward). Without this step, the first segment went straight to the next vertex and could graze the obstacle.

### 3.6 The Follower: Carrot Chasing

The *setpoint* is not the next vertex: it is a point along the active segment **1 m (`lookahead`) ahead** of the UAV's projection.

**Why this caps speed:** in Offboard position mode, PX4's outer loop approximates $v = K_p \cdot \text{error}$ with $K_p =$ `MPC_XY_P` $= 0.95$ (default). Holding the error near 1 m yields:

$$v \approx 0.95 \cdot 1 = 0.95\text{ m/s}$$

Measured: **max 1.06–1.13 m/s, moving average 0.86–0.88 m/s**—without touching any PX4 parameter. (`offboard_test` sent the final point directly, hitting ~3 m/s.)

**Corners:** the carrot **never advances past the end of the segment** until the UAV is within 0.3 m of the vertex. Letting the carrot "cut the corner" would pull the UAV right toward the obstacle that created that vertex.

**Yaw:** the UAV faces along the active segment (the camera must see where it is going). Two rules:
- If the required turn exceeds **30°**, it turns in place first (holding position) and does not advance until yaw error drops below 10°. Camera FOV is 73° (±36.5°), so within 30° the path is already in view.
- Within 0.5 m of a segment's end, yaw freezes: the bearing "UAV → vertex" becomes noisy at short range. A lateral error $e$ at distance $d$ produces $\arctan(e/d)$: 10 cm at 30 cm is **18°**.

**Frames:** the plan is in ENU `map`; PX4 expects NED. Since `map` coincides with PX4's local origin, $(x, y, z)_{\text{NED}} = (y, x, -z)_{\text{ENU}}$ and $\psi_{\text{NED}} = 90° - \psi_{\text{ENU}}$ (`frames.py` from Milestone 1).

### 3.7 Look Before You Move

Before advancing the carrot, the follower samples **the next 2 m of the path** on `/map` every 5 cm (half a cell). If any cell is **unknown** (−1) or **occupied** (≥ 65%), it halts: hovering in place facing the path until `mapper` marks it free or `planner_node` computes a new plan.

**Why 2 m:** given the latency chain in Section 1.5, a UAV moving blindly can cover up to 3 m before an avoidance plan arrives. By never entering unobserved cells, latency stops being dangerous—it merely causes a pause. Measured: **1.3 s** pause at the blue column; two pauses (≈ 1.5 s including an 80° turn, and 0.35 s) at the yellow column.

**Why this is realistic:** it is the core rule of robotic exploration ("never move where you have not looked"). A* is optimistic and plans through unknown space; the executor enforces safety.

---

## 4. The Flights: Results and Two Failures

`nav_monitor` (judge) always measures against **true** position: $d = |p - c| - 0.30$ to the column surface, and margin $d - 0.386$ to the propeller tip.

| Flight | Inflation | Look Ahead | Scenario | Min to Surface | Margin | Outcome |
|---|---|---|---|---|---|---|
| 1. Initial validation | 0.7 | no | (0, 0) → (9, 9), column (6, 6) in between, seen early | 0.76 m | +0.37 m | OK |
| 2. Free flights (user) | 0.7 | no | goals behind columns | **0.38 m** | **−0.01 m** | **near-miss** |
| 3. Repeat | 0.9 | no | start 1.65 m from yellow column, facing away | **0.34 m** | **−0.05 m** | **collision** |
| 4. Blue column | 0.9 | yes | start 3.2 m away, facing away, goal behind | 1.00 m | +0.61 m | OK |
| 5. Yellow column | 0.9 | yes | start **1.12 m** away, inside inflated zone | 0.65 m | +0.26 m | OK |

### 4.1 Flight 1: As Expected

From (0, 0) to (9, 9). Column (6, 6) was 8.5 m away, beyond the 8 m camera range: unknown. Plan #1 was a straight line. When the UAV reached (0.61, 0.89), the column entered the map and triggered replanning (Plan #3), with a refinement at Plan #4. True path length: 12.90 m in 15.9 s (including a 1.6 s in-place 91° turn). Goal reached within 0.02 m.

### 4.2 Flight 2: The Near-Miss (Half-Seen Column)

The goal was behind the red column, which lay **4.3 m behind** the UAV. While turning 136°, the camera caught only a few pixels of it and Plan #3 placed a vertex **0.76 m** from the column center (Section 3.2). Plans #3–#6 flipped sides as more cells appeared, and the UAV (at 1 m/s) closed to 0.675 m from center. **Lesson: inflation must also cover the unseen side of an obstacle** → 0.9 m.

### 4.3 Flight 3: The Collision (Moving Before Looking)

With 0.9 m inflation. The UAV started at (5.49, −7.57), **1.65 m** from the yellow column and facing away; fresh empty map. Plan #1: straight through the column. The UAV turned 154° and **started moving immediately upon finishing the turn**. The avoidance plan arrived late (Section 1.5), when the UAV was already on top of the column.

Evidence of physical contact:
- True minimum distance **0.34 m** (< 0.386 m propeller tip radius);
- Within 1 s, position jumped from (5.24, −6.68) to (5.19, −8.91): 2.2 m. The judge recorded **3.10 m/s**, while the follower never commands more than ~1.1 m/s. That was the bounce;
- EKF yaw error spiked to 11.9° (normal flights: 2–3.5°).

The UAV recovered and reached both goals. **Lesson: no geometric margin can save a UAV flying into unseen space. Perception latency must be weighed against travel distance** → Section 3.7.

### 4.4 Flights 4 and 5: Validation

Timeline of Flight 4 (blue column), in seconds from click:

| t | Event |
|---|---|
| 0.0 | goal (−4.23, −4.37); Plan #1 straight (44 unknown cells) |
| 1.3 | 167° in-place turn |
| 2.6 | **Stopped: unknown cell within 2 m** |
| 3.3 | column enters map → Plan #2 routes around it |
| 3.9 | **Path observed and clear: resuming** |
| 14.1 | goal reached (0.01 m true error) |

In Flight 5, the UAV started *inside* the inflated zone (1.12 m from center < 0.3 + 0.9 m). The plan opened with the **escape step**, and the follower paused twice to look before skirting the column.

EKF during Flights 4–5: xy RMS 2.4–2.7 cm, max yaw 2.4–3.5°, mean NEES 2.4–2.5 (consistent, matching Milestone 2).

---

## 5. Parameters and Rationale

| Node | Parameter | Value | Rationale |
|---|---|---|---|
| `planner_node` | `inflation_radius` | 0.9 m | Propeller tip (0.386 m) + half-seen column (Section 3.2) |
| | `occupied_threshold` | 0.65 | Matches `a_star` (Phase 1) |
| | `unknown_penalty` (K) | 5 | Unknown ×3.5: traversable but avoided |
| | `rate` | 1 Hz | Map updates at 1 Hz; A* can take up to 0.8 s |
| `path_follower` | `altitude` | 2.0 m | 2.5D navigation (Milestone 3) |
| | `lookahead` | 1.0 m | ≈ 1 m/s (Section 3.6) |
| | `tol_vertex` / `tol_goal` | 0.3 / 0.2 m | PX4 tracking accuracy + PX4–Gazebo bias (~0.1 m) |
| | `turn_in_place_deg` | 30° | < half-FOV (36.5°) |
| | `clear_ahead` | 2.0 m | Distance covered during perception latency (Section 1.5) |
| | `plan_timeout` / `ekf_timeout` | 3 / 1 s | If the brain goes silent, stop |
| | `max_sigma_xy` / `max_sigma_theta_deg` | 0.5 m / 10° | If EKF uncertainty grows too high, stop |
| `nav_monitor` | `drone_radius` | 0.386 m | SDF model (Section 3.2) |

---

## 6. Real Traps in This Milestone

- **Launch arguments leak across included launches.** `fita4.launch.py` passed `rviz:=false` into the included Milestone 3 launch, which also turned off Milestone 4's RViz2: RViz2 silently never opened. Fix: wrap `IncludeLaunchDescription` inside a `GroupAction` (scoped context). `fita3.launch.py` had the same bug with Milestone 2.
- **`ros2 launch ... --print` does not evaluate conditions:** it lists all nodes even if disabled. Always run to verify conditions.
- **`pkill` prints nothing on success.** In Linux, silence means "done".
- **The map lives in `mapper`'s memory.** Stopping the launch erases the map. Conversely, testing obstacle discovery requires an empty map: relaunch.
- **PX4 and Gazebo differ by ~0.1–0.2 m.** The follower declares goal reached from PX4's pose (at 0.18 m) while the judge measures 0.01–0.10 m true error.
- **Node logs** with `output='screen'` do not go into `launch.log`. Each `rclpy` node writes its own log under `~/.ros/log/python3_<pid>_*.log` (inside the container, `/root/.ros/log`).

---

## 7. How Realistic Is This?

**Realistic:**
- The full pipeline **estimated map → planner → follower → autopilot** matches a real UAV. The planner sees only what the camera saw, placed where the EKF believes it is.
- The PX4 interface (Offboard, 20 Hz position setpoints) is identical to a real companion computer.
- Both failures in Section 4 (inflation failing to cover unseen obstacle depth, and perception latency exceeding obstacle distance) are classic real-robot failures.

**Unrealistic or simplified:**
- The camera is noiseless (Milestone 3, Section 4). Real noise creates spurious obstacles and unnecessary detours.
- 2.5D navigation: only a ±0.5 m height slice. Wires or branches above or below do not exist.
- At 1 m/s with columns 12 m apart, kinematics are easy. Faster flight requires smooth velocity/acceleration trajectories, not pure waypoints.
- Full-grid A* (90,000 cells) at 1 Hz works here; larger maps require local replanning or incremental search (D* Lite).

---

## 8. Recommended Experiments

1. **Inspect configuration space:** in RViz2 enable the "A* Inflated Map" layer. Count the gray circles around each column (radius ≈ 0.3 + 0.9 = 1.2 m, 12 cells).
2. **Revert to 0.7 m inflation** (`inflation_radius:=0.7`) and repeat Flight 2. Predict first: the plan will pass ~0.75 m from center.
3. **Disable "look before moving"**: launch `fita4.launch.py` without `follower:=true` and, in another terminal, run `ros2 run drone_slam_nav path_follower --ros-args -p clear_ahead:=0.0` with a fresh map and the UAV near a column facing away. **Warning: this reproduces Flight 3—the UAV will collide.** Run only if you want to observe it.
4. **Speed:** `lookahead:=2.0` → predict ~1.9 m/s. Check `nav_monitor`'s `v max` and observe whether look-ahead pauses lengthen.
5. **The cost of unknown space, in NumPy (no flight):** using the synthetic map in `test/test_path_utils.py` (`_column_prob`), set half the map to $p = 0.5$ and call `planner.a_star(..., K=5)` vs. `K=50`. Compare path length and runtime: at $K = 50$ the path hugs known space and A* expands far more cells (Section 3.3).
