> **Language:** **English** | [Català](ca/EXPLICACIO_FITA_5B.md)

# Milestone 5 Engineering Guide (Part 5b): In-Flight GPS Attack, Detection, and Failover to Onboard Navigation

This guide does not walk through the Python code line by line. It explains **which processes are running, how data flows between them (over which transport, at what rate, with what QoS, and on which clock)** and **what equations and decision logic** enable the drone to detect that its GPS is lying and continue flying on LiDAR. Every number is tagged with its provenance: **measured** (in a flight or bench test on December 7, 2026), **calculated** (here or by unit tests), or **not measured**. Full investigations, including rejected hypotheses, live in [ERROR_LOG.md](ERROR_LOG.md) §29–§38; commit and flight details live in [MILESTONE_HISTORY.md](MILESTONE_HISTORY.md) (Milestone 5b section).

> **Flight-validated results (Route E, 8 waypoints, 0.7 m/s, healthy GPS until attack, fresh simulation per flight):**
> - **Jamming** (GPS goes silent): `ALARMA_GPS` **+256 ms** after attack onset, EKF2 fusing vision **565 ms** after attack onset, max PX4−ground-truth error **0.227 m**.
> - **+10 m step** (*spoofing*): `ALARMA_GPS` **+307 ms**, max error **0.363 m**. **+3.5 m step** (below the EKF2 innovation gate): **+327 ms**, max error **0.377 m**.
> - **0.40 m/s drift** ("boiling frog"): `ALARMA_GPS` **+1,465 ms**, max error **0.729 m** (how far GPS had dragged EKF2 before the alarm), **0.104 m** 2 s later.
> - **Control flights** (healthy GPS throughout the flight): **0 false alarms** with the final detector. Across all valid flights: 8/8 waypoints, autonomous landing, `xy_valid` 100%, **0 failsafes**.

---

## 0. Quick Answers to Common Questions

- **"How do we attack GPS without modifying PX4?"** The `x500_lidar3d_fdir` model is the same drone as in 5a, except its GPS (navsat) sensor publishes to `/navsat_raw` instead of the topic PX4 subscribes to. Between them sits our `gps_attacker` node, which is the **sole path** from GPS to PX4: it forwards messages unmodified (`none`), drops them (`jamming`), or forwards them with shifted coordinates (`step`, `drift`). That is the exact point where a real-world attacker operates: between the RF signal and the receiver.
- **"How does the drone know GPS is lying if it does not know ground truth?"** It cross-checks **two independent sensors**: GPS and LiDAR odometry (KISS-ICP from 5a). If GPS says one thing and LiDAR says another, one of the two is faulty. Since LiDAR does not depend on any RF signal, in this demo the suspect is GPS.
- **"What is FDIR?"** *Fault Detection, Isolation, and Recovery*: detect the fault, isolate the bad sensor, and recover navigation using the remaining sensors. It is standard aviation and aerospace terminology.
- **"Why not just fly on LiDAR all the time?"** LiDAR drifts with distance traveled (up to 0.47 m on Route E, measured) and fails in open fields without geometric structure (5a). GPS does not drift. The aircraft flies on GPS while keeping LiDAR in **hot-standby**: continuously computing odometry, but gated out of EKF2 until needed.
- **"How long does the whole failover take?"** Measured under jamming: GPS goes silent → FDIR raises the alarm at **0.26 s** → GPS-disable command and its ACK take **4 ms** → vision gate opens **38 ms** after the alarm → EKF2 reports fusing vision **0.30 s** after the command. Total from attack onset to "EKF2 navigating on LiDAR": **0.57 s**.
- **"Why not 0.1 s?"** GPS silence cannot be distinguished from normal transport jitter until around 0.3 s (rule R1), and EKF2 operates ~160 ms "in the past" (delayed fusion horizon, §35). During that half-second the drone coasts on IMU alone, which holds up to 5 s.
- **"What if the attacker drifts GPS very slowly?"** That is the hardest attack: below ~0.11 m/s the drift detector does not see it, so rule R4 catches it once the raw discrepancy exceeds 0.75 m for 1 s (calculated). At 0.40 m/s it was detected in 1.47 s (measured).

---

## 1. Running Processes and Communication Architecture

### 1.1 Processes

Everything runs inside the `px4_ros2_sim` container, except QGroundControl (on the host). Relative to 5a there are **4 new processes** (in bold).

| Where | Process | Launched by | Role |
|---|---|---|---|
| Host | `QGroundControl` | user | Ground Control Station. Without QGC, PX4 will not arm; if it goes silent > 0.5 s during GPS-denied flight, PX4 lands (§21, §38) |
| Container | `MicroXRCEAgent udp4 -p 8888` | user / script | uXRCE-DDS ↔ DDS bridge |
| Container | `gz sim -s` | `start_px4_lidar3d.sh` | Simulator (physics, LiDAR, navsat on `/navsat_raw`) |
| Container | **`gps_attacker`** | `start_px4_lidar3d.sh`, **before PX4** | GPS proxy (none / jamming / step / drift). Spawned with the simulator so no new process is ever launched while airborne (§25, §28) |
| Container | `px4` | `start_px4_lidar3d.sh` | Autopilot (EKF2, controllers, failsafes) |
| Container | 5a LiDAR chain | `fita5.launch.py` (included) | `ground_filter` → `lidar_stabilizer` → `kiss_icp_node` → `ev_publisher` |
| Container | `ev_publisher` with **gate** | `fita5.launch.py ev_gate_open:=false` | Always publishes `/ev/shadow_odometry`; forwards to PX4 **only** when the gate is open |
| Container | **`fdir_node`** | `fita5b.launch.py` | Detector: GPS vs. LiDAR residual, state machine, command 43006, EV gate |
| Container | **`fdir_monitor`** | `fita5b.launch.py` | Attack evaluator (publishes nothing; 20 Hz CSV and `VEREDICTE FDIR`) |
| Container | `vigilant` in **FDIR mode** | `fita5.launch.py fdir_mode:=true` | Supervisor: PX4 vs. ground truth; does not require vision while GPS is healthy |
| Container | `waypoint_flyer` | `fita5.launch.py route:=...` | Flies the route at 20 Hz and lands (relative altitude, §37) |
| Container | **`ros2 topic pub --once /gps_attack/cmd`** | `fita5b.launch.py attack:=...` | Arms the attack on the ground (`after_arm S <attack>`) and exits |
| Container | 5a evaluators | `fita5.launch.py` | `odom_monitor`, `ev_monitor`, `nav_monitor`, `ground_truth` |

### 1.2 Architecture Diagram

```
                         ┌──────────────── gz sim ────────────────┐
                         │ navsat ─► /navsat_raw   LiDAR 16×360 10 Hz │
                         └─────┬──────────────────────────┬─────────┘
                               │ gz-transport ~30 Hz      │ /lidar3d/points
                        ┌──────▼───────┐                  ▼
     /gps_attack/cmd ──►│ gps_attacker │      ground_filter → lidar_stabilizer → kiss_icp_node
     (after_arm S atk)  │ none/jam/    │                  │
                        │ step/drift   │                  ▼
                        └──────┬───────┘            ev_publisher ──► /ev/shadow_odometry (10 Hz, ALWAYS)
                               │ "PX4" navsat             │  gate ◄── /fdir/ev_gate (latched)
                               ▼                          │ (only when gate is open)
                        ┌─────────────────────────────────▼──────────┐
                        │ PX4: EKF2 (IMU + GPS  ─o─ vision + baro)   │
                        └──┬──────────────┬───────────────▲───────────┘
   /fmu/out/vehicle_gps_position ~31 Hz   │ estimator_status_flags 5 Hz
                           │              │               │ /fmu/in/vehicle_command (43006)
                           ▼              ▼               │
                        ┌───────────────────────────────┐ │   /fmu/out/vehicle_command_ack_v1
                        │ fdir_node: GPS−LiDAR residual,├─┘◄──────────────────────────────
                        │ NIS, R1–R4, states, sequence  │──► /fdir/state (latched), /fdir/info 10 Hz
                        └───────────────────────────────┘
       fdir_monitor (evaluator): subscribes to ALL + /ground_truth/pose + /gps_attack/status → 20 Hz CSV
```

### 1.3 Rates and QoS per Link

| Link | Rate | QoS | Provenance |
|---|---|---|---|
| navsat → `gps_attacker` → PX4 | **29.97 Hz** at proxy output | gz-transport (not DDS) | measured on the ground |
| `/fmu/out/vehicle_gps_position` | ~31 Hz (31.25 Hz nominal in SITL; ~10 Hz on a real receiver) | BEST_EFFORT, TRANSIENT_LOCAL, KEEP_LAST | PRE_AUDITORIA C3; max interval before attack 37–53 ms (measured in flight) |
| `/ev/shadow_odometry` | 10 Hz | PX4 default | max interval 108–147 ms (measured) |
| `/fmu/out/estimator_status_flags` | **5 Hz** (bridge `rate_limit`) | PX4 default | PRE_AUDITORIA C8: observing a state transition can take up to 200 ms |
| `/fdir/state`, `/fdir/ev_gate` | on every change + every 0.5 s | RELIABLE + **TRANSIENT_LOCAL** (latched) | late-joining nodes receive the latest value (gate state cannot be "lost") |
| `/fdir/info` | 10 Hz | JSON | for logs and evaluator |
| `/fmu/in/vehicle_command` (43006) | every **50 ms** until ACK | PX4 default | measured in `atac_jamming_v2` and `atac_step35` (ulog): 1 single command, ACK in 4–5 ms |
| `waypoint_flyer` → PX4 | 20 Hz | PX4 default | max setpoint interval 101–148 ms (measured) |
| Message size in bytes | — | — | **not measured** in this milestone |

### 1.4 Clocks (Where People Make Mistakes)

There are three clocks, and you need to know which clock each number belongs to:
- **ROS clock** of `fdir_node` and `fdir_monitor` (seconds since node startup). GPS silence is measured using message **arrival** timestamps.
- **PX4 clock** (ulog): figures like "`cs_ev_pos` +295 ms" come from here, referenced to command 43006.
- **Measurement timestamp** (`timestamp_sample`). Measured pitfall (§33): PX4 backdates GPS by **110 ms** (assuming a slow real-world receiver), whereas in Gazebo the position corresponds to `timestamp`. If FDIR used `timestamp_sample`, at 0.7 m/s it would see $0.7 \times 0.11 = 0.08$ m of false residual (calculated). `fdir_node` timestamps GPS at `timestamp − gps_delay_s` (0 in SITL; 0.11 on a real drone).

---

## 2. Milestone 5b in One Sentence

> **GPS and LiDAR should agree; when they disagree in a statistically impossible way for long enough, GPS is disabled in EKF2, confirmation is awaited, and the LiDAR vision gate is opened.**

```
attack → GPS−LiDAR residual → NIS → rule R1/R2/R3/R4 → ALARMA_GPS → 43006 → ACK → +30 ms → EV gate → EKF2 on vision
             (10 Hz)         (χ²)     (time-based)     (0.26–1.47 s) (4 ms)       (+38 ms)   (+0.30–0.35 s)
```

---

## 3. The Mathematics of Each Step

### 3.1 The Attack: Shifting a Position in Degrees (`gps_attack_core.py`)

Navsat outputs latitude and longitude. To shift it by $d_N$ meters North and $d_E$ meters East on a spherical Earth ($R = 6{,}371{,}000$ m):

$$\Delta\text{lat} = \frac{d_N}{R}\cdot\frac{180}{\pi},\qquad \Delta\text{lon} = \frac{d_E}{R\cos(\text{lat})}\cdot\frac{180}{\pi}$$

At Baylands, 1° of latitude ≈ 111 km and 1° of longitude ≈ 88 km: a 10 m northward step is $8.99\cdot10^{-5}$ degrees (calculated). Bench-measured: `step 10 0` → **+10.00 m** with no intermediate sample; `drift 0.40 0` → +4.00 m in 10 s (0.393 m/s by linear regression) and GPS **velocity** also shifts by +0.40 m/s, because a spoofed receiver reports consistent position and velocity. Altitude is never altered.

**Why the attack is scheduled on the ground (`after_arm S`):** sending it mid-flight via `ros2 topic pub` would spawn a new DDS process while airborne, which stalls vision by 260–430 ms ~1 out of 10 times (§25). The schedule is sent at stack startup and triggered internally by `gps_attacker` once the drone has been armed for $S$ seconds.

### 3.2 The Residual: Comparing Two Measurements at the Same Instant

LiDAR arrives at 10 Hz and GPS at ~31 Hz, asynchronously. For each LiDAR sample (timestamp $t$), `fdir_node` **linearly interpolates** GPS between the two bracketing samples (~32 ms apart) and subtracts:

$$\mathbf r(t) = \mathbf p_{GPS}(t) - \mathbf p_{LiDAR}(t)\quad\text{(North, East; meters)}$$

If $t$ is newer than the latest GPS sample, it waits for the next sample (`ESPERA`); if it falls inside a GPS dropout, the sample is discarded (`PERDUT`). GPS is converted from lat/lon to meters using EKF2's local origin (`ref_lat`, `ref_lon` from `vehicle_local_position`), which is the same frame to which LiDAR is anchored (5a).

### 3.3 NIS: Quantifying How Unlikely a Residual Is

With healthy GPS and LiDAR, the residual is small zero-mean noise. It is normalized by its standard deviation $\sigma_r = 0.15$ m (measured in 5a):

$$\text{NIS} = \frac{r_N^2 + r_E^2}{\sigma_r^2}$$

If each component is Gaussian, NIS follows a $\chi^2$ distribution with 2 degrees of freedom, and the tail probability of exceeding a threshold $x$ is $e^{-x/2}$:

| Threshold | $e^{-x/2}$ | Meaning | Equivalent residual |
|---|---|---|---|
| **5.99** | 5% | suspicious | 0.37 m |
| **8.0** | 1.8% | high 1 s mean: drift | 0.42 m |
| **18.42** | 0.01% | impossible by chance: step | 0.64 m |

(Calculated: $r = \sigma_r\sqrt{\text{NIS}}$.) Measured example: the 3.5 m step produced NIS 522–551 (calculated: $3.5^2/0.0225 = 544$). The 10 m step would yield $10^2/0.0225 = 4{,}444$ (calculated).

### 3.4 The Four Alarm Rules (All in Seconds, Never in Sample Counts)

| Rule | What it detects | Condition | Rationale |
|---|---|---|---|
| **R1_GAP** | jamming (silence) | no GPS for **≥ 0.30 s** | nominal: 32 ms between samples; startup sees 329 ms DDS gaps → `ARRENCANT` state for 10 s (§32) |
| **R1_SALUT** | receiver self-reporting unhealthy | `fix_type` < 3, < 6 satellites, or high `eph`, for 0.25 s | |
| **R2_SALT** | step (*abrupt spoofing*) | NIS > 18.42 for **0.25 s** | 0.25 s rather than 0.30 s: at 10 Hz, 3 intervals with jitter can span 0.298 s, forcing a 5th sample (measured in `atac_step_v1`: alarm at 467 ms) |
| **R3_DERIVA** | fast drift | **clipped** 1 s mean NIS > 8.0 | each sample enters as $\min(\text{NIS}, 18.42)$: a single 2 m glitch (NIS 177.8) contributes at most 1.84 and does not trigger (§30) |
| **R4_ABSOLUT** | slow drift | \|raw residual\| > **0.75 m** for **1 s** | safety net for the detrended residual (§36) |

**Why "in seconds":** SITL GPS runs at 31.25 Hz whereas a real receiver runs at ~10 Hz. A "3-sample" rule would be 96 ms in one case and 300 ms in the other. Calculated in unit tests: step detected in 0.300 s at 10 Hz and 0.320 s at 31.25 Hz; the difference is at most one sample period.

### 3.5 Detrended Residual (The Problem of an Imperfect Reference Sensor)

In the first control flight (`control_sa_v1`, healthy GPS), the detector entered `SOSPITA` (suspicion) **7 times** (measured). The culprit was not GPS (max GPS−truth 0.086 m), it was LiDAR: LiDAR−truth reached **0.468 m** on Route E, varying slowly (p50 0.03 m/s). Solution (chosen manually, §36): R2, R3, and suspicion evaluate the residual **minus its mean between 6 s ago and 1.5 s ago**:

$$\tilde{\mathbf r}(t) = \mathbf r(t) - \overline{\mathbf r}_{[t-6,\ t-1.5]}$$

Slow LiDAR drift cancels out; a step or fast drift has not yet entered the baseline window when the rules trigger (which is why the window ends 1.5 s prior). **What is traded off (calculated):** a drift of $v$ m/s leaves a steady-state detrended residual of $v \times 3.75$ s (the lag to the window midpoint). Below $v \approx 0.11$ m/s, the detrended residual stays < 0.42 m (NIS < 8) and R3 never sees it. Such slow drifts are caught by R4: at 0.11 m/s, $0.75/0.11 + 1 \approx 7.8$ s (calculated, not flown). Measured result in the control flight with the final detector: **0 suspicions**.

### 3.6 The State Machine

```
ARRENCANT (10 s) → NOMINAL ⇄ SOSPITA → ALARMA_GPS → ISOLAT → RECUPERAT_SENSE_GPS
```
- `NOMINAL → SOSPITA`: a single indicator (NIS > 5.99, silence ≥ 0.25 s, unhealthy GPS). Returns to `NOMINAL` if readings calm down.
- `→ ALARMA_GPS`: any of rules R1–R4 triggers. Latched — does not self-clear.
- `→ ISOLAT`: EKF2 has accepted the disable command and the EV gate has been opened.
- `→ RECUPERAT_SENSE_GPS`: EKF2 reports `cs_ev_pos` True and `cs_gnss_pos` False. Remains here until the end of the flight: **re-enabling GPS in the same flight is not enabled** (PRE_AUDITORIA C8).

### 3.7 Isolation Sequence: Why "Disable First, Open Gate Second"

If a vision sample reaches EKF2 while GPS is still active, EKF2 immediately computes an **offset/bias** between vision and its current state estimate (which is already dragged by the spoofed GPS) and locks it in permanently (PRE_AUDITORIA C1). Therefore:

1. `ALARMA_GPS` → send command **43006** (`VEHICLE_CMD_ESTIMATOR_SENSOR_ENABLE`, param1 = 0 GPS, param3 = 0 disable) every 50 ms, **gate closed**.
2. ACK `ACCEPTED` → wait an additional **30 ms**.
3. Open the gate (`/fdir/ev_gate` = True) and `ev_publisher` begins forwarding vision to PX4.

Measured in flight: ACK at **4–5 ms**, gate open at **+34–42 ms** after the alarm. In the ulogs of `atac_jamming_v2` and `atac_step35`, the first vision sample seen by EKF2 was measured **+26 and +74 ms** after `cs_gnss_pos` dropped; in the 3 bench tests, +42 to +128 ms after the command. In all analyzed runs, **zero vision samples arrived while GPS was active** (race condition C1 resolved).

### 3.8 Why Failover Takes 0.3 s Rather Than 0.05 s (Delayed Fusion Horizon)

EKF2 does not fuse a measurement on arrival, but rather once it has IMU data for that timestamp: it operates **~155–165 ms in the past**. And it needs 2 vision samples (100 ms at 10 Hz) to start fusing. Timing budget (calculated, §35):

$$40\ \text{ms (gate)} + \le 100\ \text{ms (1st sample)} + 160\ \text{ms (horizon)} + 100\ \text{ms (2nd sample)} \approx 300\text{–}400\ \text{ms}$$

Measured: `cs_ev_pos` True **+295 to +380 ms** after the command (ulog). The blueprint asked for < 250 ms: **that target is not met, and it is not a defect**. During this interval EKF2 coasts on IMU alone (tolerates up to 5 s, `EKF2_NOAID_TOUT`): `xy_valid` remains True 100% of the time.

### 3.9 EKF2's Innovation Gate Has a Blind Spot: The 3.5 m Step

EKF2 has its own built-in defense: it rejects a GPS measurement if its innovation (difference between GPS and predicted state) is too large, measured by `test_ratio` ($> 1$ = rejected). Measured in the ulog (`estimator_aid_src_gnss_pos`) over the 9 spoofed samples before isolation:

| Step | `test_ratio` | Rejected / fused | What happens |
|---|---|---|---|
| +10 m | 4.86–4.89 | **9 / 0** | EKF2 defends itself |
| +3.5 m | 0.48–0.59 | **0 / 9** | EKF2 swallows the lie for ~290 ms: position shifts +0.21 m and velocity is corrupted (+0.086 m/s); error reaches **0.34 m** until the 1st vision sample resets it to 0.04 m |

Since $\text{test\_ratio} \propto \text{innovation}^2$, the gate lies at $3.5/\sqrt{0.59} = 4.56$ m and $10/\sqrt{4.87} = 4.53$ m: **≈ 4.5 m** (calculated). This matches what the pre-audit read in the source code: `EKF2_GPS_P_GATE` = 5 standard deviations, ≈ 4.64 m (calculated with the simulated GPS noise). Whether the value stored in `parameters.bson` is the default has **not been verified**. **Takeaway:** an attacker who stays below 4.5 m slips past EKF2's gate; FDIR stopped it in **0.33 s** (measured).

### 3.10 Altitude: Relative Setpoint (§37)

In the first 8 flights, true cruise altitude ranged from **1.50 to 2.42 m** even though PX4 always believed it was flying at 2.0 m (measured). Cause: `waypoint_flyer` commanded absolute $z_{NED} = -2.0$ m, while EKF2's vertical origin (barometer) was already offset on the ground between −0.37 and +0.44 m. The prediction "true altitude = 2.0 − ground z" matches all 8 flights within ±0.10 m (calculated). The setpoint is now:

$$z_{\text{setpoint}} = z_{\text{ground}} - 2.0\ \text{m}$$

latched when taking control (and if $|z_{\text{ground}}| > 1$ m, takeoff is aborted). Measured afterwards: **2.04 m** and **2.00 m** true altitude in two separate simulations. Why EKF2's vertical origin shifts on the ground: **not measured**.

---

## 4. All Milestone 5b Flights

Route E (`2,4.5 -4,4.5 -4.8,-4.5 2.5,-5.5 5.5,-1.5 8.2,-1.5 5.5,-1.5 0,0`), 0.7 m/s, fresh simulation and DDS agent per flight. Detection times per the evaluator; `cs_ev_pos` referenced to command 43006 in the ulog.

| Flight | `SOSPITA` / `ALARMA` | `cs_ev_pos` T | attack → EKF2 on vision | PX4−truth max / RMS | obstacle margin | QGC max | Verdict |
|---|---|---|---|---|---|---|---|
| `control_sa_v1` (raw residual) | **7 false** / 0 | — | — | 0.131 / 0.058 m | +0.80 m | 240 ms | FAIL → §36 |
| `atac_jamming` (before §36) | +219 / +270 ms | +365 ms | 640 ms | 0.184 / 0.097 m | +0.67 m | 228 ms | pass |
| `control_sa` | 0 / 0 | — | — | 0.135 / 0.066 m | +1.06 m | 232 ms | pass |
| `atac_step_v1` (0.30 s persistence) | +70 / +467 ms | +336 ms | 806 ms | 0.414 / 0.113 m | +0.92 m | 236 ms | FAIL (> 0.4 s) |
| `atac_step` (+10 m N) | −29 / **+307 ms** | +312 ms | 638 ms | 0.363 / 0.143 m | +0.94 m | 240 ms | **pass** |
| `atac_rana_bullida` (0.40 m/s N) | +966 / **+1,465 ms** | +331 ms | 1,796 ms | 0.729 / 0.097 m | +1.09 m | 228 ms | **pass** |
| `atac_jamming_v2` (final detector) | +206 / **+256 ms** | +295 ms | 565 ms | 0.227 / 0.081 m | +0.82 m | 228 ms | **pass** |
| `atac_step35` (+3.5 m N) | +28 / **+327 ms** | +344 ms | 674 ms | 0.377 / 0.111 m | +0.66 m | 220 ms | **pass** |
| `control_alt` (relative altitude) | 0 / 0 | — | — | 0.153 / 0.073 m | +1.04 m | **4,844 ms** (§38) | pass (2.04 m) |
| `control_alt2` (QGC restarted) | 0 / 0 | — | — | 0.158 / 0.073 m | +1.13 m | 248 ms | **pass** (2.00 m) |

Honest caveats:
- "PX4−truth" in the boiling-frog run measures how far EKF2 was dragged before the alarm. Cross-track deviation of the drone from the planned path was **not measured** separately.
- The boiling-frog margin is 0.73 m against a 0.80 m limit.
- `SOSPITA −29 ms` means the evaluator and FDIR observe the attack onset via different paths (evaluator tolerance 0.10 s, §35).
- Each attack was flown **once** with the final detector: there is no dispersion statistics.

---

## 5. What Is Realistic and What Is Not

- **Realistic:** cross-checking independent sensors (standard integrity-monitoring principle), $\chi^2$ testing on the residual, time-based rules with persistence, the "disable before enabling" isolation sequence, PX4's native command 43006 (not a hack), and the measured physical/architectural limits (delayed fusion horizon, EKF2 innovation gate, slow drift of the reference sensor).
- **Simplified:**
  - Gazebo simulates the GPS **solution**, not the RF signal. Jamming here means "no messages arrive"; on a real receiver SNR degrades first, `eph` rises, and fix is lost (rule `R1_SALUT` would cover this, but has not been tested on real receiver data).
  - Spoofing attacks are idealized: clean step or perfectly linear drift, with no added noise.
  - The reference sensor (LiDAR) is not attacked and is reliable in this structured environment. In an open field it would not be (5a).
  - Only a single flight per attack with the final detector; this is not a statistical false-positive campaign (hours of flight are required to claim a false-alarm rate).
- **Honest summary sentence:** "In simulation, the drone detects a lying or silent GPS via cross-sensor consistency in 0.26–1.5 s and continues the mission on LiDAR."

---

## 6. Key Parameters

**PX4 (`scripts/px4_fita5b.env`, persisted in `parameters.bson`):**

| Parameter | Value | Rationale |
|---|---|---|
| `SIM_GPS_USED` | 10 | healthy GPS (10 satellites) until the attack |
| `EKF2_GPS_CTRL` | 7 | EKF2 fuses GPS (position, altitude, and velocity) |
| `EKF2_EV_CTRL` | 9 | vision configured, but receives nothing until the gate opens |
| `EKF2_HGT_REF` | 0 | altitude reference: barometer |
| `EKF2_GND_EFF_DZ` | 0 | no ground-effect deadzone (§26) |
| `EKF2_EV_DELAY` | 0 | vision timestamped at raw point-cloud arrival |
| `EKF2_SENS_EN` | 8191 | all sources enabled; command 43006 persists **8188** (§31) and this restores it on every startup |
| `SIM_GZ_EN_MAG` / `SENS_EN_MAGSIM` | 0 / 1 | magnetometer aligned with Earth's field (§15) |

**`fdir_node`:** `sigma_r` 0.15 m · `detrend_from_s` / `detrend_to_s` 6.0 / 1.5 s · `abs_limit_m` 0.75 m (1 s) · `persist_s` 0.25 s · `warmup_s` 10 s · `cmd_period_s` 0.05 s · `ack_margin_s` 0.03 s · `gps_delay_s` 0 (0.11 on a real drone) · R1 silence 0.30 s · NIS thresholds 5.99 / 8.0 / 18.42.

---

## 7. Real Pitfalls from This Milestone ([ERROR_LOG.md](ERROR_LOG.md))

| § | Pitfall | Lesson |
|---|---|---|
| 30 | A 1 s mean with a 1-sample glitch triggered or not depending on sample rate | clip samples and express thresholds in seconds |
| 31 | Isolated `EKF2_SENS_EN` is 8188, not 8190 | always read a bitmask bit by bit |
| 32 | 329 ms GPS gap at stack startup | warm-up state (`ARRENCANT`, 10 s) before trusting a silence detector |
| 33 | GPS backdated by 110 ms | know which instant each measurement belongs to |
| 34 | `pkill -f` killed the command that invoked it | match patterns against the executable path |
| 35 | ulog subscribes late and logs GPS at 1 Hz; actual failover is 0.3–0.4 s | distinguish measurement / arrival / processing times; revise criteria against measured numbers |
| 36 | 7 false suspicions in the control flight | calibrate the detector on the actual route |
| 37 | True altitude 1.50–2.42 m | command setpoints relative to takeoff ground level |
| 38 | QGC silent for 4.84 s (OPEN) | monitor the GCS as well; restart it before flying |

---

## 8. Recommended Experiments

1. **EKF2 innovation-gate threshold:** fly steps of 4.0, 4.5, and 5.0 m and inspect the ulog to see where EKF2 starts rejecting samples (calculated prediction: ~4.5 m).
2. **Slow drift:** `ATTACK="drift 0.10 0"` and verify that R4 fires (calculated prediction: ~7.8 s from attack onset).
3. **False positives:** 5 consecutive control flights with the final detector and count `SOSPITA` events (currently: 0 in 3 flights).
4. **10 Hz GPS** (like a real receiver): repeat the 10 m step and compare alarm latency against the unit-test prediction (0.300 s).
5. **Real-receiver delay:** set `gps_delay_s` to 0.11 and measure how much the residual rises in a control flight (prediction: +0.08 m at 0.7 m/s).
