> **Language:** **English** | [Català](ca/EXPLICACIO_FITA_1.md)

# Complete Guide to Milestone 1: `drone_slam_nav` (ROS 2 + PX4)

This document is a study guide designed for someone comfortable with core Python (NumPy/Matplotlib) who is starting from scratch with **Linux, Docker, ROS 2 Jazzy, and PX4**. It explains everything built during **Milestone 1** of the project: converting the original EKF, occupancy grid, and A* code into a real ROS 2 package and flying the simulated UAV (`x500_depth`) in **Offboard** mode to `(3.0, 2.0, 2.0)` ENU.

---

## 1. Global Overview and File Map

### 1.1 Why a "ROS 2 Package" Instead of a Single `.py` Script?

Initially, everything lived in a single file (`codi_a_transformar.txt`) combining the EKF, occupancy map, A* planner, robot simulator, and Matplotlib plots. That works well in a Jupyter notebook, but in real robotics you need to:
- **Separate responsibilities**: pure mathematics (without ROS 2) can be tested in milliseconds with `pytest`, without having to launch Gazebo or PX4.
- **Run independent processes** (*nodes*) that communicate over the network (one node reads sensors, another performs SLAM, another sends commands to the UAV).
- **Install and declare dependencies** so ROS 2 knows how to locate your executables when you run `ros2 run drone_slam_nav offboard_test`.

### 1.2 Map of All Files in the `ros2_ws/src/drone_slam_nav/` Package

```text
ros2_ws/src/drone_slam_nav/
├── package.xml                 # Package manifest for ROS 2 (name, version, dependencies)
├── setup.py                    # How the Python code is installed and which executables it creates
├── setup.cfg                   # Where to place installed scripts (lib/drone_slam_nav)
├── .gitignore                  # Prevents committing temporary files (__pycache__) to Git
├── resource/
│   └── drone_slam_nav          # Mandatory empty marker file so ROS 2 discovers the package
├── drone_slam_nav/             # Package source code (importable Python module)
│   ├── __init__.py             # Marks the directory as a Python package
│   ├── ekf.py                  # Pure 2D Extended Kalman Filter (EKF) (NumPy only)
│   ├── grid_map.py             # Pure 2D log-odds occupancy grid map (NumPy only)
│   ├── planner.py              # Pure 8-connected A* path planner
│   ├── frames.py               # ENU <-> NED coordinate conversions (position and yaw)
│   └── offboard_test.py        # ROS 2 node that takes off and flies the UAV to a setpoint (Milestone 1)
└── test/                       # Automated tests (pytest)
    ├── test_core.py            # Verifies EKF (Jacobians and convergence), GridMap2D, and A*
    └── test_frames.py          # Verifies ENU <-> NED conversions and physical equivalence
```

> **Note on Milestone 2 (in progress):** If you inspect the folder now, you will also see `drone_slam_nav/beacons.py`, `config/beacons.yaml`, `launch/beacons.launch.py`, and `test/test_beacons.py`. They belong to Milestone 2 (columns/beacons in Gazebo for localization), are already committed to Git (commit `cdd759f`, see Section 1.4), and are not covered in this guide. Milestone 2 design decisions are detailed in [`MILESTONE_2.md`](MILESTONE_2.md).

### 1.3 What Each File Does and How They Connect

| File | Primary Role | Connects With |
| :--- | :--- | :--- |
| **`package.xml`** | XML manifest read by `colcon` and ROS 2. Declares the package name (`drone_slam_nav`), build type (`ament_python`), and dependencies (`rclpy`, `px4_msgs`, `python3-numpy`, `python3-pytest`...). | Read by `colcon build` and `colcon test`. |
| **`setup.py`** | Standard Python installation script (`setuptools`). Specifies which directories to install, declares `pytest` in `extras_require={'test': ['pytest']}` (essential so `colcon test` discovers tests), and registers entry points (`console_scripts`): `'offboard_test = drone_slam_nav.offboard_test:main'`. | Thanks to `entry_points`, you can run `ros2 run drone_slam_nav offboard_test` from anywhere. |
| **`setup.cfg`** | 4-line file instructing `setuptools` to place generated executables under `lib/drone_slam_nav` instead of `bin/`. This is the exact path where `ros2 run` searches for them. | Works together with `setup.py`. |
| **`resource/drone_slam_nav`** | Completely empty file. `setup.py` copies it to `share/ament_index/resource_index/packages/`. It serves as the "ID card" allowing ROS 2 to recognize the package in the global index (`ament_index`). | Read internally by `ros2 pkg list` and `ros2 run`. |
| **`drone_slam_nav/__init__.py`** | Empty file telling Python that `drone_slam_nav/` is an importable package (`from drone_slam_nav.frames import enu_to_ned`). | Required for all internal and test imports. |
| **`drone_slam_nav/ekf.py`** | Implements 2D EKF localization (`angle_wrap`, `motion_model`, `measurement_model`, `motion_jacobians`, `measurement_jacobian`, `EKF` class, and `covariance_ellipse`). Zero ROS 2 dependencies. | `frames.py` imports `angle_wrap` from here. Tested by `test_core.py`. |
| **`drone_slam_nav/grid_map.py`** | Implements `GridMap2D`, `prob_to_logodds`, and `logodds_to_prob` to build the 2D occupancy map from *range-bearing* measurements. | `planner.py` imports `logodds_to_prob` from here. Tested by `test_core.py`. |
| **`drone_slam_nav/planner.py`** | Implements 8-connected `a_star` over the log-odds grid, with `heuristic` and `transition_cost`. | Uses `logodds_to_prob` from `grid_map.py`. Tested by `test_core.py`. |
| **`drone_slam_nav/frames.py`** | Isolates all conversions between **ENU** (ROS 2/Gazebo world) and **NED** (PX4 world): `enu_to_ned`, `ned_to_enu`, `yaw_enu_to_ned`, `yaw_ned_to_enu`. | Imported by `offboard_test.py` (and any future node communicating with PX4). Tested by `test_frames.py`. |
| **`drone_slam_nav/offboard_test.py`** | First real **ROS 2 node** of the project. Connects to PX4, validates the ENU target, converts it to NED via `frames.py`, and executes a 10 Hz state machine to take off and fly to the target. | Imports `frames.py`, `rclpy`, and `px4_msgs`. Registered in `setup.py`. |
| **`test/test_core.py`** and **`test/test_frames.py`** | Automated unit tests. Verify math, EKF convergence, map updates, A* edge cases (including a `Timeout(5)` against infinite loops), and ENU ↔ NED conversions. | Executed via `colcon test --packages-select drone_slam_nav`. |

### 1.4 Historical Evolution of the Package (Git Commits)

The Git history reflects the philosophy of building in small, verifiable layers:
1. **`Fase 1: EKF, GridMap2D i A* verificats`** (`b08e1ee`): extracts pure mathematical logic from the original code, fixes the 3 critical bugs, and locks it down with `test/test_core.py`.
2. **`Fase 2: esquelet del paquet ROS 2 (ament_python)`** (`3b601e4`): adds `package.xml`, `setup.py`, `setup.cfg`, `resource/drone_slam_nav`, and `.gitignore` so `colcon build` and `colcon test` recognize the package.
3. **`Fase 3: conversions ENU <-> NED (frames.py) amb tests`** (`05cf1af`): isolates coordinate conversion into pure functions and verifies them with `test/test_frames.py` before touching the UAV.
4. **`Fase 4: node offboard_test (Fita 1 validada a Gazebo)`** (`80ca130`): creates the `offboard_test.py` ROS 2 node, registers it in `setup.py`, and validates the real flight in Gazebo.
5. **`Fase 5: balises (columnes) a Gazebo des de config/beacons.yaml`** (`cdd759f`): **first step of Milestone 2** (outside the scope of this guide).

> **Note on commit 1:** That commit mistakenly included `__pycache__/` directories (`.pyc` files automatically regenerated by Python). Commit 2 removed them from the repository and added `.gitignore` so they do not re-enter version control.

### 1.5 Data Flow Diagram: PX4 ↔ DDS ↔ `offboard_test` Node

How do commands travel from our Python script to the motors of the simulated UAV in Gazebo? Four main components are involved (all running inside the `px4_ros2_sim` Docker container with `network_mode: host`, except QGroundControl which runs on the host):

```text
  [ HOST: Ubuntu 24.04 ]
  +-----------------------------------+
  |  QGroundControl (GCS)             |  <-- Mandatory to pass PX4 "Preflight Check"
  |  (MAVLink over UDP 14550)         |      and to land manually if needed
  +-----------------+-----------------+
                    | MAVLink (telemetry / safety)
                    v
  ==================+===========================================================
  [ DOCKER CONTAINER: px4_ros2_sim (ROS 2 Jazzy + Gazebo Harmonic + PX4 1.18) ]
                    |
  +-----------------+-----------------+         +------------------------------+
  |  PX4 Autopilot SITL               | <=====> |  Gazebo Harmonic (world      |
  |  (Flight brain: PID controllers,  |  motors |  baylands, model x500_depth) |
  |   EKF2 estimator, failsafes)      |  & IMU  |  Simulates physics, gravity, |
  |                                   |         |  sensors, and camera         |
  |  [Internal client:                |         +------------------------------+
  |   uxrce_dds_client]               |
  +--------+-----------------+--------+
           |                 ^
           | UDP (port 8888) |  Lightweight XRCE-DDS protocol
           v                 |  (translates PX4 internal uORB messages)
  +--------+-----------------+--------+
  |  Micro-XRCE-DDS-Agent (v2.4.3)    |  <-- Bridge between PX4 and ROS 2
  +--------+-----------------+--------+
           |                 ^
           | ROS 2 DDS Bus   |  (Publishes and subscribes to topics with matching QoS)
           |                 |
      OUTPUT TOPICS          |   INPUT TOPICS (in NED!)
      (PX4 -> ROS 2)         |   (ROS 2 -> PX4)
      - /fmu/out/vehicle_    |   - /fmu/in/offboard_control_mode  (10 Hz heartbeat)
        local_position_v1    |   - /fmu/in/trajectory_setpoint    (10 Hz NED position)
      - /fmu/out/vehicle_    |   - /fmu/in/vehicle_command        (arm / Offboard mode)
        status_v4            |
           v                 |
  +--------+-----------------+--------+
  |  ROS 2 Node: offboard_test        |
  |  (drone_slam_nav/offboard_test.py)|
  |   - Callbacks store pos/status    |
  |   - frames.py: ENU <-> NED        |
  |   - 10 Hz timer: state machine    |
  +-----------------------------------+
```

**Key idea:** Our node **does not control the 4 motors directly**. It tells PX4: *"I want to go to this position (x, y, z) in NED."* Computing velocities, attitude angles (*roll/pitch*), and individual propeller thrust at hundreds of Hz is handled by **PX4**.

---

## 2. Step-by-Step Anatomy of `offboard_test.py`

This file is only 210 lines long, yet it contains every fundamental pattern of a production-grade ROS 2 node. Let us dissect it block by block.

### 2.1 Imports and Constants (Lines 7–31)

```python
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from px4_msgs.msg import (OffboardControlMode, TrajectorySetpoint, VehicleCommand,
                          VehicleLocalPosition, VehicleStatus)

from .frames import enu_to_ned, ned_to_enu
```

- **`rclpy`**: the official Python client library for ROS 2 (*ROS Client Library for Python*).
- **`Node`**: base class inherited by our node (`class OffboardTest(Node)`). It provides access to publishers, subscribers, timers, parameters, and the logger.
- **`px4_msgs.msg`**: message classes generated from PX4 `release/1.18` definitions. Each message is like a typed form (`float`, `bool`, `uint64`, arrays...).
- **`from .frames import ...`**: relative import within our package to isolate ENU ↔ NED conversions.

Next come the constants:

```python
TOPIC_LOCAL_POSITION = '/fmu/out/vehicle_local_position_v1'
TOPIC_STATUS = '/fmu/out/vehicle_status_v4'
TOPIC_OFFBOARD_MODE = '/fmu/in/offboard_control_mode'
TOPIC_SETPOINT = '/fmu/in/trajectory_setpoint'
TOPIC_COMMAND = '/fmu/in/vehicle_command'
```

- **Why `_v1` and `_v4`?** In PX4 1.18, some output topics carry a version suffix when the message format has changed compared to previous releases. If you subscribed to `/fmu/out/vehicle_status` without `_v4`, the node would run with no Python errors, yet **would never receive a single message**. Always verify live topics with `ros2 topic list | grep /fmu/`.

```python
PERIODE = 0.1            # s -> 10 Hz
CICLES_ESCALFAMENT = 10  # ~1 s of setpoints before requesting Offboard
CICLES_REINTENT = 10     # resend mode+arm every ~1 s
TOL_XY = 0.2             # m
TOL_Z = 0.15             # m

NAN3 = [math.nan] * 3
```

- **`PERIODE = 0.1`**: 10 times per second (10 Hz). PX4 requires receiving `OffboardControlMode` and `TrajectorySetpoint` at **≥ 2 Hz**. If it stops receiving them for longer than `COM_OF_LOSS_T` seconds (PX4 parameter, **1.0 s** default in 1.18), it triggers the Offboard loss failsafe action defined in `COM_OBL_RC_ACT`. By default this is *Position mode*, which requires an RC transmitter; since we have none, PX4 falls back to an automatic safety action (visible in QGroundControl). At 10 Hz we have plenty of margin.
- **`NAN3 = [math.nan] * 3`**: in PX4, setting `NaN` (*Not a Number*) in a `TrajectorySetpoint` field (such as velocity or acceleration) means **"ignore this field, control position only"**. If you passed `[0.0, 0.0, 0.0]`, PX4 would interpret it as a zero *feedforward* velocity: not a fatal error, but an unintended extra command. Using `NaN` makes it explicit that we are commanding position only.

### 2.2 The Constructor `__init__`: Parameters, Safety, and Communications (Lines 36–75)

1. **Parameter declaration and retrieval (lines 39–47):**
   ```python
   self.declare_parameter('target_x', 3.0)
   self.declare_parameter('target_y', 2.0)
   self.declare_parameter('altitude', 2.0)
   self.declare_parameter('max_distance', 20.0)
   ```
   This lets you change the target from the terminal without touching the code:
   `ros2 run drone_slam_nav offboard_test --ros-args -p target_x:=3.0 -p target_y:=2.0`
   If no `-p` flags are passed, it uses the defaults (`3.0`, `2.0`, `2.0`, `20.0`).

2. **Safety validation (lines 49–53):**
   ```python
   if math.hypot(tx, ty) > max_dist or not 0.5 <= self.altitude <= 10.0:
       raise ValueError(...)
   self.target_ned = enu_to_ned(tx, ty, self.altitude)
   ```
   Before connecting anything, it rejects absurd targets (farther than 20 m or outside `[0.5, 10.0]` m altitude) and converts the target from ENU to NED once.

3. **Mandatory QoS profile (lines 55–58):**
   ```python
   qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                    durability=DurabilityPolicy.TRANSIENT_LOCAL,
                    history=HistoryPolicy.KEEP_LAST,
                    depth=1)
   ```
   **Why would we receive NOTHING without `BEST_EFFORT` + `TRANSIENT_LOCAL`?**
   ROS 2 uses a networking middleware called **DDS**. When a *publisher* and a *subscriber* want to communicate on the same topic, DDS checks that their Quality of Service (**QoS**) policies are **compatible** (*Request vs Offered* rule):
   - **Reliability (`BEST_EFFORT` vs `RELIABLE`)**:
     - `RELIABLE` (ROS 2 default) requires acknowledgments and retransmission of every lost packet (like TCP).
     - `BEST_EFFORT` sends data as fast as possible and moves on if a packet is dropped (like UDP). In 50–100 Hz flight telemetry, retransmitting a stale position from 200 ms ago makes no sense: we always want the newest sample!
     - **The trap**: PX4 publishes all `/fmu/out/*` topics with **`BEST_EFFORT`**. In DDS, a `RELIABLE` subscriber **refuses to match** a `BEST_EFFORT` publisher (because it demands a guarantee the publisher does not offer). Result: your node raises no error, yet the callback never fires!
   - **Durability (`TRANSIENT_LOCAL` vs `VOLATILE`)**:
     - `TRANSIENT_LOCAL` instructs the publisher to cache the last published message and deliver it immediately to late-joining subscribers. PX4 publishes its status topics as `TRANSIENT_LOCAL`, so when our node starts it receives the current state immediately without waiting for a state change.
   - **History (`KEEP_LAST`) and `depth=1`**:
     - We only care about the newest sample in the queue (size 1). We do not want to process a backlog of stale positions.

4. **Publishers, Subscribers, Internal State, and Timer (lines 60–75):**
   - Creates 3 *publishers* (`pub_mode`, `pub_setpoint`, `pub_command`) to send commands to PX4.
   - Creates 2 *subscriptions* (`_on_position` and `_on_status`) to listen to PX4.
   - Initializes internal state: `self.position = None`, `self.status = None`, `self.estat = 'ESPERA_POSICIO'`, `self.cicles = 0`, `self.inici_ned = None`, `self.yaw_ned = 0.0`.
   - Creates the timer: `self.create_timer(PERIODE, self._tick)`. From this point on, ROS 2 automatically calls `self._tick()` every `0.1` seconds.

### 2.3 Callbacks and Publishing Functions (Lines 79–118)

```python
def _on_position(self, msg):
    self.position = msg

def _on_status(self, msg):
    self.status = msg
```

**Callbacks** are kept extremely short and fast: whenever a new message arrives from PX4, they simply store it in `self.position` or `self.status`. Never put `time.sleep()` or heavy computations inside a callback, as they would block the ROS 2 executor and stall the 10 Hz loop.

The publishing helpers populate each message and publish it:
- **`_now_us()`**: converts the ROS 2 clock from nanoseconds to microseconds (`// 1000`), the unit expected by PX4's `msg.timestamp` field.
- **`_publish_heartbeat()`**: publishes `OffboardControlMode` with `msg.position = True`. This is the "heartbeat" telling PX4: *"I am alive and I want to control you in position mode."*
- **`_publish_setpoint(x, y, z)`**: publishes `TrajectorySetpoint` with `position = [x, y, z]` (in NED), `velocity/acceleration/jerk = NAN3`, `yaw = self.yaw_ned` (holding the UAV's initial heading), and `yawspeed = math.nan`.
- **`_publish_command(command, param1, param2)`**: sends a discrete `VehicleCommand` (standard MAVLink format) addressed to system 1, component 1 (the UAV) with `from_external = True`.

### 2.4 State Machine Helpers (Lines 122–135)

- **`_canvia_estat(nou)`**: logs the transition (`ESPERA_POSICIO -> ESCALFAMENT`), updates `self.estat`, and resets the cycle counter `self.cicles = 0`.
- **`_armat_i_offboard()`**: checks two conditions simultaneously on `self.status`:
  1. `arming_state == VehicleStatus.ARMING_STATE_ARMED` (motors are armed).
  2. `nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD` (PX4 accepts our external setpoints).
- **`_error_fins(x, y, z)`**: returns a tuple `(horizontal_error, vertical_error)` in meters using `math.hypot(p.x - x, p.y - y)` and `abs(p.z - z)`.

### 2.5 The Heart of the Node: `_tick()` and the State Machine (Lines 136–190)

A **Finite State Machine (FSM)** is a clean way to avoid an unreadable tangle of `if/else` branches. At each instant (every 0.1 s), the node is in **exactly one state** and knows precisely what to publish and which condition transitions it to the next state:

```text
  [ ESPERA_POSICIO ]  (Wait for position)
         |  (valid position arrives: xy_valid & z_valid + status)
         v
  [  ESCALFAMENT   ]  <-- 10 cycles (~1 s) sending heartbeat + initial setpoint (Warmup)
         |  (cicles >= 10)
         v
  [    ACTIVAR     ]  <-- resends Offboard + Arm every ~1 s until PX4 confirms (Activate)
         |  (_armat_i_offboard() == True)
         v
  [    ENLAIRAR    ]  <-- climbs vertically to (x0, y0, zt) (Takeoff)   \
         |  (vertical error < 0.15 m)                                    |
         v                                                               | If the user changes
  [   ANAR_A_PUNT  ]  <-- flies horizontally to (xt, yt, zt) (Go to pt)  +--> mode or a failsafe
         |  (XY error < 0.20 m and Z error < 0.15 m)                     |    triggers:
         v                                                               |    [ INTERROMPUT ]
  [    MANTENIR    ]  <-- holds (xt, yt, zt) until Ctrl+C / QGC (Hold)  /     (Interrupted)
```

Let us examine each state in detail:

1. **`INTERROMPUT` (Interrupted)** (lines 137–138):
   - Returns immediately. Publishes neither heartbeat, setpoints, nor commands. The node stays silent for safety.
2. **`ESPERA_POSICIO` (Wait for Position)** (lines 140–148):
   - Waits until at least one position message arrives with `xy_valid == True` and `z_valid == True` (indicating that PX4's EKF2 estimator has converged) and at least one `VehicleStatus`.
   - Once received, saves the takeoff position `self.inici_ned = (p.x, p.y, p.z)` and initial heading `self.yaw_ned = p.heading`.
   - Transitions to `ESCALFAMENT` and returns (does not publish setpoints on this tick yet).
3. **In-flight safety watchdog** (lines 150–154):
   - Before publishing anything, if we are in a flight state (`ENLAIRAR`, `ANAR_A_PUNT`, or `MANTENIR`) and the UAV **is no longer armed in Offboard** (for example, you pressed *Land* or *Hold* in QGroundControl, or a battery/GPS failsafe triggered), it immediately transitions to **`INTERROMPUT`** and stops sending commands. This prevents "fighting" the human pilot!
4. **Heartbeat publication** (lines 156–159):
   - In all active states (`ESCALFAMENT` through `MANTENIR`), calls `self._publish_heartbeat()` and increments `self.cicles += 1`.
5. **`ESCALFAMENT` (Warmup)** (lines 161–164):
   - **Why does it exist?** PX4 **rejects** switching to Offboard mode unless it is already receiving a steady stream of setpoints prior to the request.
   - For `CICLES_ESCALFAMENT = 10` ticks (~1 second), it sends the initial position setpoint `(x0, y0, z0)`. Upon reaching 10 cycles, it transitions to `ACTIVAR`.
6. **`ACTIVAR` (Activate)** (lines 166–173):
   - Continues sending the `(x0, y0, z0)` setpoint at 10 Hz.
   - If `_armat_i_offboard()` is already true, transitions to `ENLAIRAR`.
   - Otherwise, every 10 cycles (`self.cicles % 10 == 1`, i.e., cycles 1, 11, 21... -> every ~1 s) it sends two commands:
     - `VEHICLE_CMD_DO_SET_MODE` with `param1=1.0` (custom mode enabled) and `param2=6.0` (PX4 internal code for **Offboard** mode).
     - `VEHICLE_CMD_COMPONENT_ARM_DISARM` with `param1=1.0` (1 = arm, 0 = disarm).
   - *Modulo trick:* checking `== 1` instead of `== 0` sends the first attempt immediately on cycle 1 (without waiting 1 second) and retries every second thereafter.
7. **`ENLAIRAR` (Takeoff)** (lines 175–179):
   - Publishes `(x0, y0, zt)`: same takeoff X and Y, but target altitude `zt` (e.g., `-2.0` m in NED = 2 m up).
   - This ensures a **safe vertical takeoff** before moving horizontally (preventing dragging the UAV along the ground).
   - Once vertical error `ez < 0.15` m, transitions to `ANAR_A_PUNT`.
8. **`ANAR_A_PUNT` (Go to Point) and `MANTENIR` (Hold)** (lines 181–189):
   - Publishes the final target `(xt, yt, zt)` at 10 Hz.
   - When in `ANAR_A_PUNT` and both horizontal error (`exy < 0.20` m) and vertical error (`ez < 0.15` m) are within tolerance, converts the current position from NED to ENU to print it in human-readable form in the log, and transitions to `MANTENIR`.
   - In `MANTENIR`, continues sending the heartbeat and `(xt, yt, zt)` setpoint continuously so the UAV hovers stably at the target until the user presses `Ctrl+C` or lands via QGroundControl.

### 2.6 The Entry Point `main()` (Lines 192–207)

```python
def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = OffboardTest()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except ValueError as e:
        print(f'[offboard_test] ERROR: {e}')
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
```

- `rclpy.init()`: initializes ROS 2 DDS communications.
- `rclpy.spin(node)`: enters an infinite event loop managed by ROS 2 that **waits for events** (incoming messages -> callbacks; timer expiration -> `_tick()`) and dispatches them sequentially.
- `except (KeyboardInterrupt, ExternalShutdownException)`: catches `Ctrl+C` cleanly without dumping a red Python *traceback* to the screen.
- `finally`: guarantees that the node is destroyed and ROS 2 shuts down cleanly no matter what happens (even if a `ValueError` is raised for invalid parameters).
- **Known limitation:** when the target is rejected (e.g., `target_x:=30.0`), the node prints `[offboard_test] ERROR: Objectiu rebutjat...` but exits with **exit code 0**, as if everything succeeded. For a human at the terminal this does not matter (the message is visible), but a script or *launch* file checking the exit code would not detect the error.

---

## 3. Mathematics and Coordinate Frames (`frames.py`)

One of the most classic (and dangerous!) mistakes in aerial robotics is mixing up coordinate frames. If you send a positive altitude of `+2.0 m` to PX4 thinking it means "up", PX4 will try to drive the UAV **2 meters underground**!

### 3.1 ENU vs. NED: Two Ways of Looking at the Same World

| Characteristic | **ENU** (ROS 2, Gazebo, RViz, our EKF/A*) | **NED** (PX4, aviation, navigation) |
| :--- | :--- | :--- |
| **X Axis** | **E**ast | **N**orth |
| **Y Axis** | **N**orth | **E**ast |
| **Z Axis** | **U**p -> **positive** altitude | **D**own -> **negative** altitude |
| **Yaw origin (0 rad)** | Pointing **East** (+X ENU) | Pointing **North** (+X NED) |
| **Positive yaw direction** | **Counter-clockwise** (right-hand rule with Z up) | **Clockwise** (compass convention: North=0°, East=90°, South=180°) |

```text
          ENU (top-down view)                    NED (top-down view)
              +Y (North)                             +X (North, yaw=0)
                  ^                                         ^
                  |  +yaw (CCW)                             |  +yaw (CW)
                  |    \                                    |    /
                  +-----> +X (East, yaw=0)                  +-----> +Y (East)
               (Z points out at you)                  (Z points into the ground)
```

### 3.2 Position Conversion with the Real Example `(3.0, 2.0, 2.0)`

In `frames.py`:

```python
def enu_to_ned(x_enu, y_enu, z_enu):
    """(East, North, Up) -> (North, East, Down)."""
    return y_enu, x_enu, -z_enu

def ned_to_enu(x_ned, y_ned, z_ned):
    """(North, East, Down) -> (East, North, Up)."""
    return y_ned, x_ned, -z_ned
```

As you can see, it is a completely symmetric operation (an involution): swap X and Y, and negate Z.

**Real numerical example from our Milestone 1 flight:**
When we run:
```bash
ros2 run drone_slam_nav offboard_test --ros-args -p target_x:=3.0 -p target_y:=2.0
```
with `altitude = 2.0` (default):

1. **Target in ENU** (what humans, Gazebo, and RViz understand):
   - $x_{\text{ENU}} = 3.0\text{ m}$ (3 meters **East**)
   - $y_{\text{ENU}} = 2.0\text{ m}$ (2 meters **North**)
   - $z_{\text{ENU}} = 2.0\text{ m}$ (2 meters **above** ground)
2. **Conversion to NED** (`enu_to_ned(3.0, 2.0, 2.0)`):
   - $x_{\text{NED}} = y_{\text{ENU}} = 2.0\text{ m}$ (2 meters **North**)
   - $y_{\text{NED}} = x_{\text{ENU}} = 3.0\text{ m}$ (3 meters **East**)
   - $z_{\text{NED}} = -z_{\text{ENU}} = -2.0\text{ m}$ (2 meters **above** ground, since +Z points down)
   - Result sent to PX4: `(2.0, 3.0, -2.0)`.
3. **Actual sequence of setpoints sent to PX4** (assuming start at `(0, 0, 0)`):
   - State `ENLAIRAR`: sends `(0.0, 0.0, -2.0)` → the UAV climbs 2 m vertically.
   - State `ANAR_A_PUNT`: sends `(2.0, 3.0, -2.0)` → the UAV flies 2 m North and 3 m East.
4. **Conversion back to ENU for logging** (`ned_to_enu(2.0, 3.0, -2.0)`):
   - Returns `(3.0, 2.0, 2.0)` — the exact point we requested!

### 3.3 Why Does *Yaw* Change Both Origin and Sign?

In `frames.py`:

```python
def yaw_enu_to_ned(yaw_enu):
    return float(angle_wrap(math.pi / 2.0 - yaw_enu))

def yaw_ned_to_enu(yaw_ned):
    return float(angle_wrap(math.pi / 2.0 - yaw_ned))
```

Why is the formula $\psi_{\text{NED}} = \frac{\pi}{2} - \psi_{\text{ENU}}$ (wrapped into $[-\pi, \pi)$)?
1. **Origin shift ($\frac{\pi}{2} = 90^\circ$)**: in ENU, $0$ is **East**, whereas in NED East lies at $+90^\circ$ ($+\frac{\pi}{2}$ rad) from North. Thus when $\psi_{\text{ENU}} = 0$, we must have $\psi_{\text{NED}} = \frac{\pi}{2}$.
2. **Sign flip ($-\psi_{\text{ENU}}$)**: in ENU, turning **left (counter-clockwise)** increases the angle (from East $0^\circ$ toward North $+90^\circ$). In NED, turning left **decreases** the angle (from East $+90^\circ$ toward North $0^\circ$).

Let us verify with all 4 cardinal directions (the exact check in `test_yaw_known_cases` in `test/test_frames.py`):

| Physical Direction | $\psi_{\text{ENU}}$ (from East, CCW) | $\frac{\pi}{2} - \psi_{\text{ENU}}$ | $\psi_{\text{NED}}$ (from North, CW, in $[-\pi, \pi)$) |
| :--- | :---: | :---: | :---: |
| **East** | $0^\circ$ ($0$) | $+90^\circ$ | $+90^\circ$ ($+\pi/2$) |
| **North** | $+90^\circ$ ($+\pi/2$) | $0^\circ$ | $0^\circ$ ($0$) |
| **West** | $+180^\circ$ ($\pi$) | $-90^\circ$ | $-90^\circ$ ($-\pi/2$) |
| **South** | $-90^\circ$ ($-\pi/2$) | $+180^\circ$ | $-180^\circ$ ($-\pi$, equivalent to $+\pi$) |

**Definitive proof of physical equivalence (`test_forward_step_is_same_physical_motion`):**
If the UAV faces angle $\psi_{\text{ENU}}$ and takes a 1-meter step forward:
- In ENU it moves: $(\Delta x_{\text{ENU}}, \Delta y_{\text{ENU}}) = (\cos \psi_{\text{ENU}}, \sin \psi_{\text{ENU}})$.
- In NED it moves: $(\Delta x_{\text{NED}}, \Delta y_{\text{NED}}) = (\cos \psi_{\text{NED}}, \sin \psi_{\text{NED}})$.
Since $\cos(\frac{\pi}{2} - \alpha) = \sin(\alpha)$ and $\sin(\frac{\pi}{2} - \alpha) = \cos(\alpha)$, we obtain:
$$\Delta x_{\text{NED}} = \sin \psi_{\text{ENU}} = \Delta y_{\text{ENU}}, \qquad \Delta y_{\text{NED}} = \cos \psi_{\text{ENU}} = \Delta x_{\text{ENU}}$$
That is, `enu_to_ned(step_enu) == step_ned` for **any angle**!

---

## 4. The 3 Bugs in the Original Code and Extra Improvements

Before porting the algorithms from `codi_a_transformar.txt` to ROS 2, we audited and tested them with `test/test_core.py`. The **3 known bugs** flagged for repair were fixed:

| Bug | Module | Summary |
| :--- | :--- | :--- |
| **(a)** | `planner.py` | Infinite loop in `A_star` when no path exists. |
| **(b)** | `planner.py` | Unknown cells (`p = 0.5`) were blocked by `>= 0.5`, and nodes with cost `inf` were inserted into the open list. |
| **(c)** | `ekf.py` | Jacobians evaluated at `self.theta` (ground truth) instead of `mu[2, 0]`, and `rot1`/`rot2` swapped in $M_t$. |

`grid_map.py` **did not have any of the requested bugs**. The improvements made to it (log-odds clamping and cell centers) are explained separately in Section 4.3, along with other non-bug enhancements.

### 4.1 Bug (c) in `ekf.py`: Jacobians Using True `theta` ("Cheating") and Swapped Noise Matrix $M_t$

**What the original code did (`codi_a_transformar.txt`, lines 41–55):**
```python
def matrius_prediction(self, mu, transicio, rotacio_1, rotacio_2):
    G_t = np.array([[1, 0, -transicio * np.sin(self.theta + rotacio_1)],
                    [0, 1, transicio * np.cos(self.theta + rotacio_1)],
                    [0, 0, 1]])
    ...
    M_t[[0], [0]] = self.a1 * rotacio_1**2 + self.a2 * rotacio_2**2       # <-- ERROR!
    M_t[[1], [1]] = self.a3 * transicio**2 + self.a4 * (rotacio_1**2 + rotacio_2**2)
    M_t[[2], [2]] = self.a1 * rotacio_1**2 + self.a2 * transicio**2       # <-- ERROR!
```

**Why it failed conceptually:**
1. **Ground-truth leakage (*data leakage*)**: the function took `mu` (the EKF estimated state) as an argument, yet **never used it**! Instead, it used `self.theta` from the `robotet` object (the *true* world pose). Worse still, the main loop called `robotet.actualitzar_posicio(...)` *before* `predict(...)`, so `self.theta` was even the *future* true heading. On a real UAV, the brain (EKF) never knows its exact true orientation; it only knows its estimate $\mu_{t-1}$. Feeding it ground truth makes the filter look accurate in simulation by "cheating", only to diverge when real heading error is present.
2. **Swapped noise terms in $M_t$** (Thrun's odometry motion model, *Probabilistic Robotics*):
   - `M_t[0, 0]` (variance of `rot1`) had `a2 * rotacio_2**2` instead of `a2 * transicio**2`.
   - `M_t[2, 2]` (variance of `rot2`) had `a1 * rotacio_1**2` instead of `a1 * rotacio_2**2`.
   - Consequence: if the robot drove straight ahead (`rot1 = rot2 = 0`, `trans > 0`), the variance of `rot1` became **zero** instead of `a2 * trans**2`, making the EKF overconfident in its heading.

**What the current fix does (`drone_slam_nav/ekf.py`, lines 30–51 and 74–97):**
- `motion_jacobians(mu, trans, rot1, rot2, alphas)` is a pure function evaluating `s = np.sin(mu[2, 0] + rot1)` and `c = np.cos(mu[2, 0] + rot1)` strictly at the **estimated `theta` `mu[2, 0]`**, and inside `EKF.predict()` it is computed **before** updating `self.mu`.
- `M` is now properly defined as:
  ```python
  M = np.diag([a1 * rot1**2 + a2 * trans**2,
               a3 * trans**2 + a4 * (rot1**2 + rot2**2),
               a1 * rot2**2 + a2 * trans**2])
  ```
- Furthermore, `EKF.correct()` adds division-by-zero protection if a landmark is at distance `< 1e-6`, enforces symmetry via `self.sigma = 0.5 * (self.sigma + self.sigma.T)` to prevent numerical drift, and `covariance_ellipse()` uses `np.linalg.eigh` (specialized for symmetric matrices).
- **Verification:** `test_jacobians_match_numerical` compares $G$, $V$, and $H$ against finite-difference numerical derivatives to a tolerance of $10^{-5}$, and `test_ekf_converges` proves the EKF converges to `< 0.10 m` and `< 3°` from a massive initial uncertainty ($\Sigma_0 = 500 I$).

---

### 4.2 Bugs (a) and (b) in `planner.py`: Infinite Loop with No Path and Blocked Unknown Cells

**What the original code did (`codi_a_transformar.txt`, lines 191 and 357–367):**
```python
# 1) Inside calcular_cost_transicio:
if probabilitat_desti >= 0.5:
    return float('inf')

# 2) At the end of A_star, outside the main while loop:
goal_aux = goal
while goal_aux != origen:
    for comp in c:
        if comp[0] == goal_aux:
            pos = comp[0]
            goal_aux = comp[2]
            trajectoria.append(pos)
            break
```

**Why it failed conceptually:**
1. **Bug (b), part 1 — inability to explore an unknown map**: initially, all unobserved cells have `probabilitat = 0.5` (`log_odds = 0.0`). Because the condition was `>= 0.5`, the planner treated **the entire unknown world as an impenetrable wall**! A SLAM-enabled UAV must be able to plan paths through unknown space (penalizing it so it prefers known free space, without prohibiting it).
2. **Bug (a) — infinite loop when no path exists**: if a wall completely blocks the path, the open list `o` empties (`es_possible = False`) and the search loop terminates without ever reaching `goal`. Yet the code still entered `while goal_aux != origen:`! Since `goal` was not in the closed list `c`, the `for` loop never found it, `goal_aux` never changed, and the program **hung forever** at 100% CPU.
3. **Bug (b), part 2 — infinite-cost nodes**: the original code still pushed neighbors with cost `inf` onto open list `o`, wasting memory and time even though they could never belong to a valid path.
4. *(Not a requested bug, but improved alongside)*: it performed linear scans through Python lists on every iteration ($O(N^2)$ slowness) and returned the path reversed (`goal -> start`).

**What the current fix does (`drone_slam_nav/planner.py`):**
- Raises the obstacle threshold to `llindar_ocupat = 0.65`: unknown cells (`p = 0.5`) are now traversable with a penalty factor of `1.0 + 5.0 * 0.5 = 3.5x`, whereas free cells (`p ≈ 0.1`) cost `1.5x` and occupied cells (`p >= 0.65`) return `math.inf` and are **immediately discarded** (`if math.isinf(pas): continue`).
- Only reconstructs the path **when `actual == goal` is actually reached**, returning it in natural `start -> goal` order (`cami[::-1]`). If the queue empties without reaching the goal, it exits `while oberts:` and immediately returns `[]`.
- Replaces slow lists with a binary min-heap (`heapq`) for open nodes and a `set`/`dict` for closed nodes and $g$-costs, improving complexity from $O(N^2)$ to $O(N \log N)$.
- **Verification:** `test/test_core.py` has 4 dedicated tests (`test_astar_unknown_map_finds_path`, `test_astar_avoids_wall_through_gap`, `test_astar_no_path_returns_quickly` with `Timeout(5)`, and `test_astar_start_equals_goal`).

---

### 4.3 Extra Improvements (Not Requested Bugs)

While splitting the code into modules, additional changes were made that **do not correspond to bugs (a), (b), or (c)**, but make the code more robust for ROS 2.

#### 4.3.1 `grid_map.py`: Log-Odds Clamping and Cell Centers

**What the original code did (`codi_a_transformar.txt`, lines 273–281 and 449–450):**
```python
for (cx, cy) in celes_lliures_globals:
    if 0 <= cx < self.columnes and 0 <= cy < self.files:
        l_cel[cy, cx] += prob_to_logodds(0.15) - prob_to_logodds(0.5)

for (cx, cy) in celes_ocupades_globals:
    if 0 <= cx < self.columnes and 0 <= cy < self.files:
        l_cel[cy, cx] += prob_to_logodds(0.85) - prob_to_logodds(0.5)
```
And when converting cells back to meters in the main loop:
```python
x_nova = (seguent_node[0] - 50) * 0.1
```

**Why it was worth improving:**
1. **Unbounded log-odds (no clamping)**: every time the sensor observes the same wall or empty space (in ROS 2, dozens of times per second!), `grid_logodds[cy, cx]` adds `+1.73` or `-1.73` **without limit**.
   - **Numerical problem**: once a log-odds value exceeds $\approx 709$, `np.exp(l)` inside `logodds_to_prob(l)` overflows (`inf`), potentially breaking probability calculations with warnings or `NaN`.
   - **Robotics problem**: if a cell reaches `l = +500` (due to a spurious reading or a moving obstacle), it would take nearly 300 consecutive clean readings to clear it back to free. The map becomes "frozen".
2. **Cell corner instead of center, and hardcoded parameters**: `res = 0.1` and `O = 50` were hardcoded inside the method, and `(cx - 50) * 0.1` returned the cell corner rather than its center (5 cm bias). Moreover, the corner sits right on the boundary between two cells, so floating-point rounding occasionally causes `floor` to land in the **neighboring** cell (in Python, `0.7 / 0.1 = 6.999…` → `floor` yields `6`, not `7`). Verified: on a 100-cell grid, **7** cells fail to round-trip cell → meters → cell. Using the cell center places the point safely in the middle of the cell, eliminating this issue.

**What the current code does (`drone_slam_nav/grid_map.py`):**
- Adds bounds `l_min = -10.0` and `l_max = 10.0`, applying at the end of every `update()`:
  ```python
  np.clip(self.grid_logodds, self.l_min, self.l_max, out=self.grid_logodds)
  ```
  Log-odds of $\pm 10$ correspond to probabilities between $0.000045$ and $0.999955$: very high confidence, zero risk of overflow, and the map can still adapt within seconds if the world changes.
- Encapsulates `world_to_cell(x, y)` and `cell_to_world(cx, cy)` (returning the **center** `(cx - origen + 0.5) * res`), precomputes `self.l_lliure` and `self.l_ocupada` once in the constructor, and updates the array *in-place* without copying the entire matrix every iteration.
- **Verification:** `test_grid_update_marks_free_and_occupied` checks that the obstacle rises to `p > 0.5`, the intermediate free cell drops to `p < 0.5`, and `world_to_cell(*cell_to_world(57, 43)) == (57, 43)`.

#### 4.3.2 API Changes Compared to the Original Code

| Before (`codi_a_transformar.txt`) | Now (`drone_slam_nav/`) | Why |
| :--- | :--- | :--- |
| `predict()` and `correct()` accessed the global `robotet` variable to compute matrices. | Everything lives inside the `EKF` class (`ekf.predict(trans, rot1, rot2)`, `ekf.correct(z, landmarks)`), which knows nothing about the true robot. | Separates the "brain" (EKF) from "reality", allowing `robotet` to be replaced by Gazebo in Milestone 2. |
| `A_star` returned the path **reversed** and the next step was `trajectoria[-2]`. | `a_star` returns `[start, ..., goal]`; the next step is **`cami[1]`**, and `cami == [start]` means we have arrived. | Natural order; fewer bugs when dispatching waypoints in Milestone 4. |
| When no path existed, the program hung indefinitely. | `a_star` returns `[]`. | Callers must check `if not cami:` before using the result. |
| `mu` was initialized with integers (`np.array([[0],[0],[0]])`). | `EKF(mu0=...)` always casts to `float`. | Prevents silent integer truncation/division bugs. |

---

## 5. Practical Lessons from the Environment (What Is Not in the Code)

### 5.1 How We Found the Real PX4 1.18 Topic Names

The official example `px4_ros_com/src/examples/offboard_py/offboard_control.py` uses `/fmu/out/vehicle_local_position` and `/fmu/out/vehicle_status` **without suffixes**. Under PX4 1.18 that example **would never receive anything**. That is why we did not copy it verbatim.

The suffix comes from the `MESSAGE_VERSION` constant inside each `.msg` file in `px4_msgs`:

| Message | `MESSAGE_VERSION` | Actual Topic |
| :--- | :---: | :--- |
| `VehicleLocalPosition` | 1 | `/fmu/out/vehicle_local_position_v1` |
| `VehicleStatus` | 4 | `/fmu/out/vehicle_status_v4` |
| `VehicleCommand`, `TrajectorySetpoint` | 0 | no suffix (`/fmu/in/...`) |
| `OffboardControlMode` | (none) | no suffix |

Rule: **version 0 or unversioned → no suffix; version N ≥ 1 → `_vN`**. Always verify live with `ros2 topic list | grep /fmu/` while PX4 and the DDS agent are running.

### 5.2 Listening to a PX4 Topic from the Terminal

To echo a PX4 topic from the terminal in Milestone 1, we always passed QoS flags explicitly matching the node (`best_effort` + `transient_local`). That avoids relying on `ros2 topic echo` guessing QoS and uses the exact same contract as our code:

```bash
ros2 topic echo --qos-reliability best_effort --qos-durability transient_local \
    --field-filter z /fmu/out/vehicle_local_position_v1
```

(`--field-filter z` prints only the `z` field; omit it to print the entire message.)

### 5.3 PX4 Will Not Arm Without a Ground Control Station (GCS)

On the first test, `vehicle_status_v4` reported `pre_flight_checks_pass: false`. To diagnose why:
- The PX4 console log printed: `WARN [health_and_arming_checks] Preflight Fail: No connection to the GCS`.
- The `/fmu/out/failsafe_flags` topic (using the QoS from Section 5.2) showed `gcs_connection_lost: true`.

**Solution:** launch QGroundControl on the host before starting the node. Thanks to `network_mode: host`, it connects automatically to PX4. **We chose not to disable any PX4 parameter** to bypass this check: it is a safety protection.

Other flags appearing in `failsafe_flags` that are **normal** before flight:
- `offboard_control_signal_lost`: no node is publishing yet.
- `manual_control_signal_lost`: no RC transmitter connected (not needed for Offboard).

### 5.4 Where Is the Origin `(0, 0)`?

- The origin of PX4's local position is the **point where the estimator initialized**, i.e., the takeoff point. `target_x:=3.0, target_y:=2.0` means "3 m East and 2 m North **from the takeoff spot**".
- In our simulation, PX4 does not set a custom spawn pose (`PX4_GZ_MODEL_POSE` is empty), so the UAV spawns at the **Gazebo world origin**. Therefore, here the Gazebo world frame (ENU) and PX4's local position converted to ENU coincide.
- **Pending verification (Milestone 2):** PX4 reported `heading = 2.11 rad` (121°) with the UAV visually pointing East (90° expected). This did not affect Milestone 1 because the node simply holds the initial heading, but it must be clarified before using yaw in the EKF.

### 5.5 Flight Test and Landing Procedure

1. On the host: `~/drone_sim_ws/start_sim.sh`.
2. **Terminal 1**: DDS bridge (`MicroXRCEAgent udp4 -p 8888`).
3. **Terminal 2**: PX4 + Gazebo (`PX4_GZ_WORLD=baylands make px4_sitl gz_x500_depth`). Wait for `Ready for takeoff`.
4. **Open QGroundControl** and wait for connection (see Section 5.3).
5. **Terminal 3**: `ros2 run drone_slam_nav offboard_test --ros-args -p target_x:=3.0 -p target_y:=2.0`.
6. *(Optional)* **Terminal 4**: `ros2 topic echo` on local position (see Section 5.2). At the end you should see roughly `x≈2, y≈3, z≈−2` (NED).

What should appear in Terminal 3: `ESPERA_POSICIO -> ESCALFAMENT -> ACTIVAR -> ENLAIRAR -> ANAR_A_PUNT -> MANTENIR` followed by `Objectiu assolit. Posició ENU (≈3.0, ≈2.0, ≈2.0)`.

**To land:** first press **Land** in QGroundControl (the node detects the mode change, switches to `INTERROMPUT`, and stops sending commands), then press `Ctrl+C`. If you press `Ctrl+C` first, PX4 loses the Offboard stream and after `COM_OF_LOSS_T` (1 s) triggers its failsafe action (see Section 2.1).

Quick diagnostics:
- Stuck in `ACTIVAR` repeating "Demanant..." → PX4 refuses to arm; check QGroundControl messages (usually Section 5.3).
- Never leaves `ESPERA_POSICIO` → the DDS bridge is not connected to PX4.

### 5.6 Docker Container Quirks

- **`root`-owned files:** everything inside the container runs as `root`, so files it generates (e.g., `__pycache__/` during build or tests) end up owned by `root` in the bind-mounted folder. After building or testing, clean them from inside the container:
  `docker exec px4_ros2_sim rm -rf /workspace/ros2_ws/src/drone_slam_nav/drone_slam_nav/__pycache__ /workspace/ros2_ws/src/drone_slam_nav/test/__pycache__`
- **`colcon test` reported "NO TESTS RAN":** `colcon` only invokes `pytest` if `setup.py` declares it as a test dependency. Otherwise it falls back to `unittest`, which ignores plain `test_*` functions. That is why `setup.py` includes `extras_require={'test': ['pytest']}`.
- **PX4 in the background and `HEADLESS=1`:** `HEADLESS=1` launches Gazebo **without a GUI window** (useful for quick checks like listing topics). Independently of this, if PX4 runs in the background without an interactive TTY (`docker exec` without `-it`), its console spams `pxh>` nonstop and fills up logs; therefore, in automated checks PX4 is terminated as soon as the check finishes. To watch flights visually, start normally with `start_sim.sh` and `docker exec -it`.

---

## 6. Beginner's Glossary (with Examples from Our Code)

| Term | Clear Definition | Concrete Example in Our Project |
| :--- | :--- | :--- |
| **Node** | An independent program performing a specific task inside ROS 2 (like a specialized worker in a factory). A complete robot typically runs many nodes simultaneously. | The `OffboardTest(Node)` class in `offboard_test.py`, registered under the name `'offboard_test'`. |
| **Topic** | A named communication channel (like a radio frequency or broadcast group) over which data flows continuously in one direction. Any node can publish or subscribe to it. | `/fmu/out/vehicle_local_position_v1` (UAV position) or `/fmu/in/trajectory_setpoint` (desired target). |
| **Message** | The exact data structure (the typed fields of the form) traveling on a topic. Each topic accepts only one message type. | `TrajectorySetpoint` (has `position`, `velocity`, `yaw`, `timestamp`), `VehicleStatus` (has `arming_state`, `nav_state`). |
| **Publisher** | The object inside a node responsible for **sending** messages to a topic. It neither knows nor cares how many nodes are listening. | `self.pub_setpoint = self.create_publisher(TrajectorySetpoint, TOPIC_SETPOINT, qos)` and `self.pub_setpoint.publish(msg)`. |
| **Subscriber** | The object inside a node responsible for **listening** to a topic. Every time a message arrives, it notifies our code by invoking a *callback*. | `self.create_subscription(VehicleLocalPosition, TOPIC_LOCAL_POSITION, self._on_position, qos)`. |
| **Callback** | A function that **you do not call directly**, but register with ROS 2 so it is called automatically when an event occurs (a message arrives or a timer fires). | `_on_position(self, msg)`, `_on_status(self, msg)`, and `_tick(self)` in `offboard_test.py`. |
| **Timer** | An alarm clock inside a node that periodically triggers a function (*callback*) at a fixed frequency. | `self.create_timer(0.1, self._tick)` invokes `_tick` every `0.1` s (10 Hz) to keep Offboard mode alive. |
| **QoS** (*Quality of Service*) | The networking "contract rules" of a topic (reliability, persistence of the last message, queue size). Publisher and subscriber must be compatible for DDS to connect them. | `QoSProfile(reliability=BEST_EFFORT, durability=TRANSIENT_LOCAL, history=KEEP_LAST, depth=1)`, mandatory when talking to PX4. |
| **`ament_python`** | The ROS 2 package type for pure Python projects (no C++). Instructs `colcon` to install the package using `setup.py`. | Declared in `package.xml` inside `<export><build_type>ament_python</build_type></export>`. |
| **`colcon`** | The ROS 2 command-line tool that builds, installs, and tests packages in your workspace (`ros2_ws`), generating the `build/`, `install/`, and `log/` folders. | `colcon build --packages-select drone_slam_nav --symlink-install` and `colcon test --packages-select drone_slam_nav`. |
| **`--symlink-install`** | A `colcon build` flag that creates **symbolic links** (shortcuts) inside `install/` pointing to your actual `.py` files in `src/` instead of copying them. Edits to `.py` files take effect immediately without rebuilding (rebuilding is only required when adding new files or editing `setup.py`/`package.xml`). | Used in our build command inside `px4_ros2_sim`. |
