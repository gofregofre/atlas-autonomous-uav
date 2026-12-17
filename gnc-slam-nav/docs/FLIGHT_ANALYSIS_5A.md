> **Language:** **English** | [Català](ca/ANALISI_VOLS_5A.md)

# In-Depth Analysis of Milestone 5a Flights (`docs/FLIGHT_ANALYSIS_5A.md`)

> **Objective:** Close with **directly measured** figures from PX4 ulogs (`2026-12-06/*.ulg`), ROS 2 CSVs (`vols_fita5/*.csv`), and per-node logs (`/root/.ros/log/`) the diagnosis of the 2 open Milestone 5a items:
> 1. **[`ERROR_LOG.md`](ERROR_LOG.md) §22:** vision arrival gaps vs. sample timestamps (including the exact root cause of `b4` and `timesync` clipping inside PX4), plus a concrete improvement proposal for `ev_monitor` (not yet applied).
> 2. **[`ERROR_LOG.md`](ERROR_LOG.md) §26:** statistical characterization of initial ground-heading random walk (autocorrelation over 155 continuous minutes, actual effectiveness of static ground averaging, and decomposition of horizontal flight error).
> **Flights analyzed:** `v1`, `v2`, `v2b`, `v2c`, `b4`, `b7d`, and `b7e` (plus cross-references from `b6`, `b7`, `b7c`, `15_44_35.ulg` [E1/E1b/E2'], `18_39_18.ulg`, and `20_04_19.ulg`).
> **Methodology:** 100 % read-only analysis inside Docker (`pyulog 1.4.0`, `scripts/ulog_seg.py`, `scripts/ulog_yaw.py`, and temporary scripts in `tmp_fita5/` deleted upon completion).

---

## 1. Executive Summary of Verdicts

| Open Item | Closed Diagnosis (Measured) | Actual Impact for Milestones 5b–5c |
|---|---|---|
| **[`ERROR_LOG.md`](ERROR_LOG.md) §22 — B4 (`197` and `396 ms`)** | **ROOT CAUSE FOUND AND CLOSED:** `/root/.ros/log/` for B4 shows **5 new ROS 2 processes (`python3_69935..70010`)** spawned every 7.3 s between `t = +30.2 s` and `+59.3 s`. Both B4 gaps (`197 ms` and `396 ms`) occur **2–4 s after two of those spawns**; across the subsequent 120 s with no new processes (with `depth_points_bridge` + `mapper` + `planner_node` running), **0 gaps > 116 ms**. **This is the exact same Fast DDS shared-memory phenomenon from §25/§28**, NOT steady-state `mapper` load. | **100 % explained / resolved.** Across 6/6 clean flights (`v1`, `v2`, `v2b`, `v2c`, `b7d`, `b7e`) with no new in-flight processes, the true max in-flight interval is **110–133.5 ms** (0 gaps > 150 ms). |
| **[`ERROR_LOG.md`](ERROR_LOG.md) §22 — `timestamp_sample` Clipping in PX4** | **MECHANISM MEASURED:** the fraction of clipped samples (`timestamp_sample == timestamp`, ranging from 0 % to 100 % across flights) is directly explained by `timesync_status.estimated_offset − observed_offset`. Whenever that error exceeds pipeline latency (`~7 ms`), the converted timestamp lands in PX4's future and `ucdr/msg.h.em` clamps it to **arrival** time (93–100 % in `v2`, `v2b`, `v2c`, `b7e`). | **Must measure ARRIVAL interval in `ev_monitor`** and split armed-segment stats (so `RESUM TOTAL` is not polluted by the `~200 ms` gap triggered by `gz model -p` 5.6 s after landing). |
| **[`ERROR_LOG.md`](ERROR_LOG.md) §26 — Initial Ground-Heading Drift** | **CHARACTERIZED OVER 10,547 s (9 sessions, 155 continuous min):** slow random walk of the magnetometer bias filter on the ground: mean `+0.29°`, $\sigma = 0.44^\circ$, RMS `0.52°`, range `[−1.99°, +1.69°]`, with **autocorrelation time $\tau \approx 6\text{ min}$** (`r(60 s) = 0.700`, `r(300 s) = 0.542`). | **Short static averaging refuted:** averaging 60–120 s on the ground cuts heading RMS by only **4–6 %** (`0.504° → 0.484°/0.474°`). In real flight (and in **Milestone 5b**!), the genuine remedy is aligning heading with GPS/motion before losing it, or accepting it as a physical compass limit (±1°). |

---

## 2. Full Diagnosis of §22: Arrival vs. Sample Gaps, B4, and `timesync` Clipping

### 2.1 Master Table of All 7 Cases (`v1`, `v2`, `v2b`, `v2c`, `b4`, `b7d`, `b7e`) — All Figures MEASURED

| Case | Ulog / Log File | Armed Segment (s) | CSV Window `[esc−5s..ATERRAT]` Max Arrival / Sample | PX4 Ulog `[armed±5s]` Max Arrival / Sample | EKF2 Max Between Fusions (`armed`) | PX4 Clipping (`ts_smp==ts`) | `timesync` `(est−obs)` p50 (ms) | Post-Landing CSV Gap (`gz model -p`) |
|---|---|---|---|---|---|---|---|---|
| **`v1`** | `23_37_00.ulg` | 39.6 s | **109.9** / 110.2 ms | **110.2** / 110.2 ms | 112.0 ms | **0.0 %** | **−0.43 ms** | 192.8 ms (`+5.94 s` post-`ATERRAT`) |
| **`v2`** | `23_41_28.ulg` | 113.6 s | **123.8** / 121.5 ms | **112.0** / 112.3 ms | 112.0 ms | **97.1 %** | **+25.96 ms** | 196.5 ms (`+5.87 s` post-`ATERRAT`) |
| **`v2b`** | `23_47_50.ulg` | 113.2 s | **121.7** / 112.8 ms | **116.0** / 116.0 ms | 120.0 ms | **100.0 %** | **+31.82 ms** | 197.7 ms (`+6.02 s` post-`ATERRAT`) |
| **`v2c`** | `23_53_16.ulg` | 113.4 s | **123.0** / 114.4 ms | **120.0** / 119.4 ms | 124.0 ms | **93.1 %** *(71.4 % total)* | **+9.81 ms** | 202.2 ms (`+5.61 s` post-`ATERRAT`) |
| **`b7d`** | `22_00_20.ulg` | 35.2 s | **125.2** / 126.3 ms | **124.0** / 124.0 ms | 120.0 ms | **85.2 %** *(63.5 % total)* | **+0.01 ms** *(+31.9 clipped)* | 205.6 ms (`+5.64 s` post-`ATERRAT`) |
| **`b7e`** | `22_21_21.ulg` | 43.5 s | **133.5** / 121.2 ms | **116.0** / 116.0 ms | 120.0 ms | **100.0 %** | **+74.88 ms** | 203.9 ms (`+5.63 s` post-`ATERRAT`) |
| **`b4`** | `/root/.ros/log/*6966*` *(disarmed, no ulog)* | 0 s *(180 s on ground)* | **197 ms** (t=30–40 s) & **396 ms** (t=50–60 s); **≤ 116 ms** in t=60–180 s | *N/A (not armed)* | *N/A* | *N/A* | *N/A* | *N/A* |

*Historical references (with new processes in flight, measured with the same script):*
- `b7` (`17_19_15.ulg`): `clip = 0.3 %` (`timesync p50 = +3.16 ms`), `dt_arr_max = 344.0 ms` vs. `dt_smp_max = 199.4 ms` (EKF2 fused at 200 ms because it did NOT clip!).
- `b7c` (`18_10_17.ulg`): `clip = 56.1 %` (`timesync med_err(clip) = +12.93 ms`), `dt_arr_max = 368.0 ms` and `dt_smp_max = 368.0 ms` (EKF2 went 372 ms without fusing).
- `E1/E1b/E2'` (`15_44_35.ulg`, 31 min on ground): `clip = 54.6 %`, single startup gap `376.0 ms` (`dt_smp_max = 372.5 ms`).

### 2.2 Forensic Reconstruction of `b4` (Definitive Closure of the §22 Mystery)
The original `/root/.ros/log/` files from test `b4` (2026-12-06 `09:35:01 UTC`, PIDs `69660`–`69673`, no ulog because the UAV was disarmed and PX4 only opens a ulog upon arming) contain direct evidence of what occurred:

1. **Five new Python ROS 2 processes spawned during `t = +30 s .. +60 s` of B4**, spaced exactly `7.3 s` apart (CLI diagnostic commands like `ros2 topic hz` run during the test):
   - `python3_69935_1796549731252.log` (`t = +30.2 s`)
   - `python3_69954_1796549738465.log` (`t = +37.4 s`)
   - `python3_69973_1796549745745.log` (`t = +44.7 s`)
   - `python3_69992_1796549753036.log` (`t = +52.0 s`)
   - `python3_70010_1796549760305.log` (`t = +59.3 s`)
2. **Gap #1 (`197 ms`, window `t = 30..40 s`):**
   - `2.4–4.4 s` after `python3_69935` spawned (`+30.2 s`), `odom_monitor` (`69665`) records a sudden jump in KISS-ICP latency from **`7.0 ms → 308.9 ms`** (between `1796549733.63` and `1796549735.63`).
   - `ev_publisher` (`69667`) drops **1 sample** as stale (`> 300 ms`: `descartats: vells 1`) and sends the next with **209 ms** delay (`9.8 Hz`). `ev_monitor` (`69668`) counts `99 mesures` and `interval màx 197 ms`.
3. **Gap #2 (`396 ms`, window `t = 50..60 s`):**
   - `2.6–4.6 s` after `python3_69992` spawned (`+52.0 s`), `odom_monitor` records 2 stale clouds dropped (`n`: `523 → 541`, `omesos: 1 → 3 velles`), while `ground_filter` (`69662`, `10.0 Hz`, max `3.1 ms`), `lidar_stabilizer` (`69663`, `10.0 Hz`, max `6.7 ms`), and `ev_publisher` (`10.0 Hz`, `0 vells`, max latency **`16 ms`**) process all 100 clouds with no internal stalls!
   - **Why did `ev_monitor` report `100 mesures (10.0 Hz), interval màx 396 ms`?** Because the stall happened **upstream of `ground_filter` (`lidar3d_bridge` over Fast DDS shared memory)**, which held 3 clouds for ~300 ms and released them in a burst: `ev_publisher` stamped `t_sample_us` = the late arrival time of the raw cloud (hence its internal latency stayed ≤ 16 ms), yet the jump between consecutive samples was **396 ms** (identical to case `b7c` in [`ERROR_LOG.md`](ERROR_LOG.md) §25!).
4. **Steady state (`t = 60..180 s`, 120 s with zero new processes, while `depth_points_bridge` + `mapper` + `planner_node` remained active):**
   - `ev_monitor` across 12 consecutive windows: `108, 109, 104, 115, 106, 104, 116, 106, 103, 111 ms` (**0 gaps > 116 ms**).
- **Definitive B4 conclusion (§22):** the B4 gaps (`197` and `396 ms`) **were not caused by steady-state `mapper` load**, but by the **5 new DDS participants** launched between `t = 30 s` and `t = 60 s` (2 stalls out of 5 spawns, consistent with the Fast DDS shared-memory cause proven in §25!).

### 2.3 Why the `timestamp_sample` Clipping Rate Varies Between Flights (0 % vs. 100 %)
Cross-referencing `vehicle_visual_odometry` against `timesync_status` across all 10 ulogs:
- `ev_publisher` transmits `timestamp_sample` with a typical latency of **`p50 = 6.7–7.2 ms`** (`p95 = 8.4–9.6 ms`) relative to send time.
- PX4's uXRCE client (`ucdr/msg.h.em:167-169`) converts `t_px4 = min(t_ros − estimated_offset, now_px4)`. Therefore, the sample is clamped to `now_px4` (arrival time) precisely when **`estimated_offset − observed_offset > pipeline_latency (~7 ms)`**!
- **Verified across 10 ulogs:**
  - `v1` (`est−obs p50 = −0.43 ms`) → **0.0 % clipped** (`delay p50 = 5.5 ms`).
  - `b7` (`est−obs p50 = +3.16 ms`) → **0.3 % clipped** (which is why the 344 ms arrival gap appeared to EKF2 as 200 ms!).
  - `v2c` (`+9.81 ms`), `v2` (`+25.96 ms`), `v2b` (`+31.82 ms`), `b7e` (`+74.88 ms`) → **93.1 % to 100.0 % clipped** (`delay p50 = 0.0 ms`), so EKF2 sees **the exact arrival interval**.
- **Physical reason for `timesync` drift:** in Gazebo lockstep (`RTF ≈ 0.99` or micro-pauses), the PX4 clock lags behind the host clock (ROS `system_clock`), causing the `timesync` filter to accumulate a positive offset lag across successive flights in the same session (`v1`: −0.43 ms → `v2`: +25.96 ms → `v2b`: +31.82 ms; `b7d`: +0.01 ms → `b7e`: +74.88 ms).

### 2.4 Systematic Post-Landing Artifact (`6/6` Flights)
In **all 6 flights** (`v1`, `v2`, `v2b`, `v2c`, `b7d`, `b7e`), `ev_monitor` printed `RESUM TOTAL: interval màx 197–205 ms` at shutdown, giving the false impression of a ~200 ms in-flight gap. Exact timestamp analysis proves that:
- Throughout the entire flight (`[ESCALFAMENT − 5 s .. ATERRAT]`): maximum **109.9–133.5 ms** (0 gaps > 134 ms!).
- The sole jump of **`192.8–205.6 ms`** systematically occurs **`+5.61 s` to `+6.02 s` AFTER `-> ATERRAT`** (UAV already disarmed on the ground), coinciding to the millisecond with `sleep 5; gz model -m x500_lidar3d_0 -p` in `vol_sense_gps.sh:101-102` and `vol_nav_sense_gps.sh`!

---

## 3. Concrete Change Proposal for `ev_monitor` (Not Applied Yet)

Based on the 4 findings in §2, here are the minimal, surgical edits proposed for `drone_slam_nav/ev_monitor.py` and `drone_slam_nav/ev_check.py` (preserving 100 % compatibility with existing scripts):

1. **Measure and report actual ARRIVAL interval (`gap_arr_max`) as the primary safety metric:**
   - In `EvMonitor.__init__`: add `self.t_ara_ant = None`.
   - In `_on_ev`: compute three intervals in ms:
     - `dt_smp = (t - self.t_ev_ant) / 1000.0` (sample)
     - `dt_env = (t_env - self.t_env_ant) / 1000.0` (`ev_publisher` send)
     - **`dt_arr = (ara - self.t_ara_ant) / 1000.0`** (true DDS arrival at `ev_monitor`)
   - Store `gap_arr_max` in `_stats_buides()` and count `n_gap_150`, `n_gap_200`, `n_gap_300` over `max(dt_arr, dt_env, dt_smp)`.
   - In the 10 s log line (`_text`), explicitly print `interval màx arr {gap_arr_max:.0f} ms (env {gap_env_max:.0f}, mostra {gap_max:.0f})` and emit `self.get_logger().warn(...)` immediately if `dt_arr > 200.0` ms while armed!
2. **Split `ARMAT` vs. `TOTAL` statistics (eliminate startup and `gz model -p` contamination):**
   - Subscribe to `/fmu/out/vehicle_status_v4` (`VehicleStatus`, PX4 QoS) in `EvMonitor` to track `self.armat = (msg.arming_state == VehicleStatus.ARMING_STATE_ARMED)`.
   - Add an accumulator `self.armat_st = self._stats_buides()` updated only when `self.armat` is `True` (resetting `t_ev_ant_arm` / `t_ara_ant_arm` on arming transition so ground idle time is not counted as a gap!).
   - In `finally` (`resum()`), print two clean lines:
     - `RESUM TOTAL: ...` (existing format, breaking no current `grep`)
     - `RESUM ARMAT: ...` (clean flight verdict, free of the +5.6 s post-landing gap!).
3. **Extend CSV with `t_env_us` and `armat` (backward-compatible column order):**
   - Proposed new columns: `t_sample_us,arribada_us,ev_n,...,cs_ev_pos,cs_ev_yaw,cs_gnss_pos,t_env_us,armat`.
   - *Critical note for `vol_sense_gps.sh:57`!* Watch out: `vol_sense_gps.sh:57` extracts the 3 flags via `awk -F, '{print $(NF-2), $(NF-1), $NF}'`! Therefore, to avoid breaking `vol_sense_gps.sh` or `vol_nav_sense_gps.sh`, **the last 3 columns must remain `cs_ev_pos,cs_ev_yaw,cs_gnss_pos`** (insert `t_env_us,armat` *before* them, or update `vol_sense_gps.sh` in the same commit!). Catching this detail prevents an immediate regression.
4. **Angular interpolation in `ev_check.py` (reduce yaw exaggeration during turns, [`ERROR_LOG.md`](ERROR_LOG.md) §27):**
   - Add pure function `interp_angle_at(times, angles, t)` to `ev_check.py` (linear interpolation using `angle_diff(a1, a0)`), replace `self.ekf_yaw[k]` with `interp_angle_at(self.ekf_t, self.ekf_yaw, t)` at `ev_monitor.py:162`, and cover it with 4–5 new unit tests in `test/test_ev_check.py`.

---

## 4. Full Diagnosis of §26: Ground Initial-Heading Drift and Error Decomposition

### 4.1 Characterization of Ground Heading Random Walk (10,547 s Measured)
We analyzed **9 pre-EV sessions (magnetometer only, UAV stationary on the ground, discarding the first 15 s of boot alignment)** in `2026-12-06/*.ulg`, totaling **10,547 s (2.93 hours)**, including two consecutive continuous stationary sessions (`18_39_18.ulg` + `20_04_19.ulg` = **9,295 s = 154.9 minutes**):

| Pre-EV Session (Mag Only) | Usable Duration | Mean (NED) | $\sigma$ | RMS | Min / Max | p5 / p95 Percentiles |
|---|---|---|---|---|---|---|
| `demo` (`08_49_28.ulg`) | 241 s | −0.16° | 0.39° | 0.43° | −0.88° / +0.75° | −0.82° / +0.44° |
| `b6` (`17_01_27.ulg`) | 105 s | −0.26° | 0.14° | 0.29° | −0.60° / +0.02° | −0.50° / −0.06° |
| `b7c` (`18_10_17.ulg`) | 197 s | **−1.14°** | 0.49° | **1.24°** | **−1.99°** / +0.16° | −1.76° / −0.04° |
| `18_39_18.ulg` (85 min) | 5,086 s | +0.42° | 0.45° | 0.62° | −0.84° / **+1.69°** | −0.33° / +1.05° |
| `20_04_19.ulg` (70 min) | 4,209 s | +0.22° | 0.23° | 0.32° | −0.51° / +0.96° | −0.18° / +0.57° |
| `b7d` (`22_00_20.ulg`) | 510 s | +0.30° | 0.27° | 0.41° | −0.37° / +1.58° | −0.10° / +0.74° |
| `23_18_54.ulg` (ground) | 100 s | +0.68° | 0.20° | 0.71° | +0.21° / +1.03° | +0.33° / +0.95° |
| `v1` (`23_37_00.ulg`) | 53 s | +0.61° | 0.16° | 0.63° | +0.32° / +0.89° | +0.38° / +0.85° |
| `v2c` (`23_53_16.ulg`) | 46 s | +0.04° | 0.11° | 0.12° | −0.26° / +0.27° | −0.13° / +0.20° |
| **TOTAL (9 sessions)** | **10,547 s** | **+0.29°** | **0.44°** | **0.52°** | **−1.99° / +1.69°** | — |

### 4.2 Temporal Autocorrelation and Empirical Test of Ground Averaging (Over 154.9 Continuous Min)
From the continuous 9,295 s series at 1 Hz (`18_39_18` + `20_04_19`), we directly measured the autocorrelation function and the effect of a moving-average window $W$ prior to anchoring:

| Lag $\Delta t$ | Autocorrelation $r(\Delta t)$ | Averaging Window $W$ | Resulting $\sigma$ | Resulting RMS | Max $|e|$ | $P(|e| > 1.0^\circ)$ |
|---|---|---|---|---|---|---|
| 10 s | **+0.915** | 1 s (instantaneous) | 0.381° | **0.504°** | 1.69° | 4.7 % |
| 30 s | **+0.799** | 30 s | 0.366° | 0.492° (−2.4 %) | 1.35° | 3.4 % |
| 60 s | **+0.700** | **60 s** | 0.354° | **0.484° (−4.0 %)** | 1.23° | 2.7 % |
| 120 s | **+0.683** | **120 s** | 0.340° | **0.474° (−6.0 %)** | 1.14° | 1.7 % |
| 300 s (5 min) | **+0.542** | 300 s (5 min) | 0.320° | 0.460° (−8.7 %) | 1.03° | 1.2 % |
| 600 s (10 min) | +0.314 | 600 s (10 min) | 0.295° | 0.440° (−12.7 %) | 0.99° | 0.0 % |
| 900 s (15 min) | +0.088 | — | — | — | — | — |

- **Closed physical diagnosis:** the correlation time constant is **$\tau \approx 5\text{–}6\text{ minutes}$** ($r(300\text{ s}) = 0.54$). This is not high-frequency white noise, but the **slow random walk of EKF2's magnetometer bias states** while the UAV sits stationary on the ground (without rotations or translation, 3D mag bias and heading are weakly observable and slowly trade error).
- **Quantitative lesson:** waiting and averaging for 1–2 min on the ground (suggested in [`ERROR_LOG.md`](ERROR_LOG.md) §26 as a possible fix) **does not solve the problem**: it reduces RMS by only **4–6 %** (over 10 min stationary would be needed to drop below the 1° threshold!).

### 4.3 Exact Decomposition of Horizontal Error Across All 6 Flights (`v1`, `v2`, `v2b`, `v2c`, `b7d`, `b7e`)
To separate the effect of initial heading (`dyaw_0` when `ev_publisher` anchors) from KISS-ICP's own drift (`odom_monitor`), we fitted the optimal 2D rotation (Procrustes) between PX4's trajectory and ground truth (`vig_*.csv`):

| Flight | Max Dist. from Origin | Armed `dyaw_NED` Start / Mean | `odom_monitor` (KISS) xy Max / RMS; `eyaw` Min..Max | True `vigilant` xy Max / RMS | Procrustes Rotation PX4→GT (NED) | `vigilant` **Without Fixed Rotation** xy Max / RMS | % Attributable to Rotation (Max / RMS) |
|---|---|---|---|---|---|---|---|
| **`v1`** | 3.06 m | +0.49° / +0.56° | 0.107 / 0.045 m; −0.70°..+0.85° | **0.149 / 0.060 m** | +1.02° | 0.135 / 0.055 m | 10 % / 9 % |
| **`v2`** | 8.55 m | **+0.30°** / +0.72° | 0.284 / 0.092 m; **−1.86°**..+0.49° | **0.369 / 0.124 m** ❌ | **+1.04°** | **0.268 / 0.088 m** ✅ | **27 % / 30 %** |
| **`v2b`** | 8.49 m | **+0.56°** / +0.75° | 0.240 / 0.074 m; **−1.55°**..+0.64° | **0.315 / 0.116 m** ❌ | **+1.04°** | **0.213 / 0.076 m** ✅ | **32 % / 35 %** |
| **`v2c`** | 8.50 m | **−0.06°** / +0.14° | 0.248 / 0.081 m; **−1.60°**..+0.58° | **0.235 / 0.083 m** ✅ | **+0.32°** | 0.203 / 0.078 m | 13 % / 5 % |
| **`b7d`** | 9.86 m | +0.43° / +0.43° | 0.099 / 0.049 m; −1.43°..+0.92° | **0.162 / 0.092 m** ✅ | +0.66° | **0.083 / 0.044 m** | **49 % / 52 %** |
| **`b7e`** | 9.99 m | +0.04° / −0.07° | 0.171 / 0.074 m; −0.74°..+1.02° | **0.194 / 0.082 m** ✅ | **−0.01°** | 0.195 / 0.082 m | 0 % / 0 % |

**What this table proves (closing the §26 diagnosis):**
1. **Across `v2`, `v2b`, and `v2c`, KISS-ICP behaved almost identically** (`odom_monitor` RMS `0.074–0.092 m`, `eyaw` on the south leg `−1.55° to −1.86°`, the small residual local bias from distant trees).
2. **The difference between failing (`v2` 0.369 m, `v2b` 0.315 m) and passing with margin (`v2c` 0.235 m) is purely the sign alignment between initial heading (`+0.30°` / `+0.56°` NED) and KISS-ICP's south-leg yaw bias** (net rotation `+1.04°` in `v2`/`v2b` vs. `+0.32°` in `v2c`). Removing that fixed 1.04° rotation brings both `v2` (`0.268 / 0.088 m`) and `v2b` (`0.213 / 0.076 m`) comfortably inside the `≤ 0.30 / 0.10 m` criterion!
3. **Implications for Milestones 5b and 5c:**
   - In **Milestone 5b**, the UAV starts **with healthy GPS**: initial motion under GPS refines heading before the attack, reducing this effect (and since the GPS−LiDAR residual is anchored on the ground, monitoring the rotation in `fdir_monitor` is advisable).
   - In **Milestone 5c** (GPS-denied flights), this dispersion of ~`±0.5°` RMS (`±1.0°` p95) is a **real, honest physical limitation** of ground compass alignment (1–3° on a real UAV); we must never cheat with `/ground_truth`, and the 3D inflation radius (`R_xy = 0.90 m`) + `vigilant` (`1.0 m`) easily absorb this `0.15–0.25 m` offset at 10 m range.
