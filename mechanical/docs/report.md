---
title: "ATLAS · Lil-Hopper — Diagnostics, Redesign, and Conversion to an Autonomous UAV"
subtitle: "New Member Integration Program · Individual Deliverable (Tasks F1, F2, 4.1, 4.2, 4.3, and Integration with Optional GNC Work)"
author: "Jofre Lázaro"
date: "December 14, 2026"
lang: en
---

> **Language:** **English** | [Català](informe.md)

# Summary

The Lil-Hopper is a 4″ quadcopter built around a single 3.3 mm carbon-fiber (CF) monolithic plate with integrated arms. It carries a **Pixhawk 4**, a 4-in-1 DShot600 ESC, and four Flywoo NIN 1404 II 2750 KV motors.

In the initial workshop notes, the rear-left motor (C) did not spin. When I personally tested it in the workshop, **motor C spun properly on its own channel**: all four motors and the ESC are functional, as are the IMU, barometer, and compass.

**My proposal is to convert it into an indoor AUTONOMOUS UAV**, equipped with a 360° 2D LiDAR (LDROBOT LD19), SLAM over ROS 2, and **PX4** firmware, which fuses external odometry with the IMU inside its EKF2 estimator. I decided to reuse the Pixhawk 4 because it is the most coherent choice for the existing hardware: **Betaflight has no target for the Pixhawk 4**, whereas PX4 officially supports it, integrates natively with ROS 2, and connects directly to my optional GNC stack.

| Key Result | Value |
|---|---|
| Estimated all-up weight (AUW) | **346 g** (T/W = **2.10**) |
| Ideal hover endurance | **≈ 3.6 min** (4S 650 mAh battery) |
| Purchase cost | **€186.83** + 2 PENDING line items (BEC and hardware) |
| Mechanical assembly designed (4.1) | 3 PETG parts (52.4 g, €1.47 filament), FS = 20.5 at 20 g |
| Real arm at max thrust × FS 2 (4.2) | Tip deflection δ **0.576 mm**, σ **17.95 MPa**, FS ≈ **34**; method validated in Ansys (FEM vs. analytical **+0.2 %**) |
| Firmware (4.3) | **PX4** (QGroundControl), EKF2 with external odometry via uXRCE-DDS |
| Optional GNC work (Section 5) | ROS 2 + PX4 + Gazebo stack (`6b80377`): **8.3 cm RMS** GPS-denied (5a), FDIR **0.57–1.80 s** against 4 attacks (5b), 3D navigation (5c), and **−77 %** ghost points in smoke with 77 GHz radar (5d) |

## My Role as Systems Architect and Transparent Use of AI Tools

I want to make my role in this project and how each block was executed completely transparent from the outset. My role has been that of **systems architect**: I defined the overall technical direction (converting the Lil-Hopper into an autonomous platform unifying hardware, mechanics, structural analysis, and GNC), set the requirements, physical constraints, design assumptions, software architecture, and above all the **acceptance criteria and independent verification checks** so that nothing is ever accepted blindly.

To accelerate implementation and automation — in Python, in the SolidWorks VBA macro (4.1), in the Ansys Mechanical scripts (4.2), and in scaling my initial GNC prototype to real-time ROS 2 nodes (Section 5) — **I used AI as a technical support and programming tool**, just as an engineering team delegates repetitive coding while the architect leads the design and audits every deliverable.

This required me to be even more rigorous about verification:

- **Full traceability:** every decision, reference (with URL and access date), assumption, and calculation is logged and automated; no key figure in this report is hand-typed without a generating script or a verified source. Anything without a source is explicitly labeled **ASSUMPTION**, and anything not yet physically verified is marked **PENDING**.
- **Automated verification:** the propulsion, structural, BOM, CAD, and report-consistency checks pass **177 automated tests** (`pytest`), including adversarial tests (F = 0, linearity, δ ∝ L³, invalid inputs, and ±10 % sensitivity). In the GNC stack (`drone_slam_nav`), the package has **610 passing unit tests** and **63 entries** documented in `DIARI_ERRORS.md`.
- **Complete deliverable package:** in addition to this report, I deliver the offline interactive presentation (`01_INFORME_I_PRESENTACIO/presentacio_web/index.html`), CAD/SolidWorks files (`02_MECANICA_CAD_I_BOM/`), Ansys project and scripts (`03_FEM_ANSYS/`), GNC dossier, videos, and flight logs (`04_GNC_SLAM_NAV/`), and both code repositories (`05_REPOSITORIS_CODI/`).

# F1 — Reverse Engineering and Diagnostics

## Inventory and Condition

I reconstructed the state of the drone from the workshop notes (`02_MECANICA_CAD_I_BOM/notes_taller/diagnosi_notes.md`, English: `inputs/diagnosis_notes.md`), the physical inspection I conducted in the workshop on December 10, QGroundControl readouts, and official manufacturer documentation.

| Component | Identification | Observed Condition | My Decision |
|---|---|---|---|
| Flight controller (FC) | Holybro **Pixhawk 4** (FMUv5, STM32F765; discontinued but supported by PX4) | IMU, barometer, and compass detected and working in QGC | **Reuse** |
| ESC | 4-in-1 **DShot600**, unidentified model | All 4 channels drive motors (verified in workshop) | **Reuse** |
| Motors | Flywoo **NIN 1404 II 2750 KV** ×4 | A, B, and D work. C did not spin in the initial test, but **spins on its own channel** in my workshop test | **Reuse all 4** (+1 spare) |
| Propellers | Gemfan **4024** 2-blade ×4 | Minor nicks, usable for bench tests | Reuse for tests; replace before flight (price PENDING) |
| RC Receiver | Antenna connected to FC (port 4 TBS / 5 ELRS) | Pending bind with transmitter | Reuse (safety pilot) |
| Camera | "FX nano 46" (camera antenna, no explicit VTX) | Untested | **Remove**: adds no value to autonomy and saves mass |
| GPS | None installed (GPS1 port free on FC) | — | Not needed indoors; optional outdoors |
| Power Module (PM) | None installed: FC connected directly to ESC | — | **Add a PM** (see below) |
| Frame | Single-piece CF plate, **3.3 mm** (measured), 10.25 mm arms integrated (`mides_dron.jpg`); 25.9 g calculated | Visually sound | Reuse |

**Is any critical component missing? Yes: FC power supply.** According to PX4 documentation (F-PX4HW), the Pixhawk 4 is powered exclusively via POWER1/POWER2 or USB; the servo rail does **not** power it. Without a power module, the flight controller cannot boot from the battery and cannot measure voltage or current, both of which are essential for battery failsafes. Therefore, I add a **Holybro PM06 V2**. Most likely, previous workshop tests were performed with the FC powered over USB.

## Fault Diagnostics: Motor C

**Initial observation:** in the first motor test (one by one), the rear-left motor (C) failed to spin while the other three worked. Physically, **pins 3 and 4 were crossed** between the Pixhawk and the ESC (Pixhawk 3 → ESC 4, Pixhawk 4 → ESC 3), and the notes flagged a **disconnected black wire** "to be verified".

**My reasoning:** in PX4/ArduPilot Quad X configuration, the rear-left motor corresponds to **motor 2**. Therefore, the 3↔4 pin swap alone did not explain why motor C failed (ASSUMPTION). Possible root causes were the motor itself, the ESC channel, or a wiring/configuration fault. To isolate them systematically, I defined the following swap protocol (with propellers removed):

| Step | If It Fails… | Conclusion |
|---|---|---|
| 1. Visual inspection, spin by hand, and measure phase-to-phase resistance | Open phase or binding | Faulty motor |
| 2. Test motor C on its own channel and on a known-good channel | Fails to spin anywhere | Faulty motor |
| 3. Connect a known-good motor to channel C | Fails to spin | Faulty ESC channel or FC output |
| 4. QGC motor test: mapping, AUX 1-4 outputs (DShot, F-PX4HW), and 3↔4 swap | Wrong motor order | Configuration or wiring fault |

**Result verified in the workshop (2026-12-10): motor C spins on its own channel.** Both the motor and the ESC are healthy, so **no replacement motor needs to be bought to fix it** (I only include one in the BOM as a spare due to stock risk).

The initial failure was therefore a **wiring or configuration issue**. I could not isolate which exact cause triggered it (ASSUMPTION), but the two prime suspects are the disconnected black wire noted earlier and the output mapping used in the prior test.

**Mandatory pre-flight checklist:**

- mechanically secure all connectors;
- undo the 3↔4 pin swap between FC and ESC;
- move motor outputs to AUX 1-4 (required for DShot on the Pixhawk 4);
- repeat the QGroundControl motor test, verifying both motor order and spin direction.

## Reuse Assessment and Improvement Opportunities

- **Reusable:** Pixhawk 4, ESC, all 4 motors, frame, RC receiver, and propellers (bench testing only).
- **To remove:** analog FPV camera, which adds no value to a LiDAR-based autonomous UAV.
- **Inconsistencies identified in the original notes** (documented rather than guessed): "Chivy" and "ArduDec" could not be reliably identified (possibly referring to PX4 and Mission Planner?); "Front right" (*Dreta superior*) is listed twice for motors A and D; and the sentence "Detects pitch, yaw nor roll" (*Detecta pitch, yaw ni roll*) is ambiguous. These points should be re-checked with the drone on the bench.
- **Primary improvement lever:** beyond adding the power module and moving the motors to AUX 1-4, the biggest mass-reduction opportunity is the flight controller itself: **Pixhawk 4 + PM06 weigh 55 g (16 % of the aircraft)**. In the medium term, migrating to a 20 × 20 mm PX4-compatible FC would significantly improve T/W and flight time (mass source PENDING).

# F2 — Redesign, Architecture, and Budget

## Selected Role: Autonomous UAV

The two options in the assignment pull the design in opposite directions: a *freestyle* drone prioritizes very high thrust-to-weight ratio and crash durability, whereas an autonomous drone prioritizes stability, sensing, and software integration. I chose the **autonomous** option for three specific reasons:

1. **Leverage existing hardware.** Betaflight, the natural firmware for *freestyle*, has no target for the Pixhawk 4 (F-BF). Building a *freestyle* quad would have forced discarding the existing flight controller; building an autonomous UAV plays directly to what the Pixhawk 4 was engineered for.
2. **The Pixhawk 4 already includes the core autopilot sensors** (redundant IMU, barometer, and compass). It only needs an indoor positioning source.
3. **Direct coherence with my optional GNC work (Section 5).** The physical drone shares the exact same ecosystem (PX4 + uXRCE-DDS + ROS 2) developed and validated in simulation. At the same time, I maintain a completely honest platform distinction: SITL runs an `x500` (~2 kg) with a `16×360` 3D LiDAR, whereas the physical Lil-Hopper (346 g) carries a 2D LiDAR (LD19); deploying on this hardware therefore entails tilt-compensated 2D SLAM, or scaling up the airframe for full 3D navigation.

## System Architecture

```
 LD19 (2D 360° LiDAR, UART 230400, 10 Hz)
        │ UART
        ▼
 Raspberry Pi Zero 2 W ── WiFi ──► Ground PC: SLAM (ROS 2)
        │  ▲                              │ odometry (pose)
        │  └──────────────────────────────┘
        │ UART (uXRCE-DDS)  /fmu/in/vehicle_visual_odometry
        ▼
 Pixhawk 4 · PX4 · EKF2 (IMU + barometer + external odometry)
        │ DShot600 (AUX 1-4)
        ▼
 4-in-1 ESC ──► 4 × NIN 1404 2750 KV + Gemfan 4024
 4S 650 mAh Battery ──► PM06 (5 V + V/I sensing to FC) · 5 V BEC (Pi + LiDAR)
 RC Receiver ──► FC (safety pilot, mode switch, and kill switch)
```

The Raspberry Pi Zero 2 W has only **512 MB of RAM**, too tight to run a full onboard SLAM pipeline comfortably. I therefore propose using the Pi as a lightweight bridge (reading the LiDAR and streaming scans over WiFi) while running SLAM **on the ground PC**. The obvious risk of this architecture is WiFi latency: it can be compensated via PX4's `EKF2_EV_DELAY` parameter, but must be measured experimentally before flight (DECISION PENDING). For ROS 2 ↔ PX4 communication, I use the native **uXRCE-DDS** bridge documented by PX4 (F-PX4).

## Hardware Selection

| New Component | Rationale |
|---|---|
| **LDROBOT LD19 LiDAR** | 360°, 10 Hz, 47 g, 5 V / 180 mA, UART (F-LD19) with ROS 1/2 support included in the kit. Primary positioning sensor for GPS-denied indoor flight |
| **Raspberry Pi Zero 2 W** | Lightest viable companion computer (≤ 12 g): reads the LD19 and manages the uXRCE-DDS link |
| **Holybro PM06 V2** | Supplies 5 V to the Pixhawk 4 and monitors voltage/current for battery failsafes. Direct connector compatibility with Pixhawk 4 is flagged as an ASSUMPTION |
| **5 V 3 A BEC** | Powers the Pi and LiDAR on a dedicated rail to avoid loading the PM output (model and price PENDING) |
| **GNB 4S 650 mAh LiHV 120C Battery** | Motor manufacturer recommends 4S 650–1000 mAh (FPV24); I selected the lightest pack in range (70 g) to protect T/W |
| **NIN 1404 V2 Motor** ×1 (spare, not onboard) | Motor C works, but given scarce stock I include one spare to avoid being grounded |
| **"Autonomy Layer" Assembly** (4.1) | The 3 PETG parts designed to mount the Pixhawk, Pi, and LiDAR without drilling the carbon-fiber frame |

## BOM and Budget

The full bill of materials is in **`02_MECANICA_CAD_I_BOM/bom/bom.xlsx`** (and `bom/bom.xlsx` in the repository), including unit price, vendor, URL, availability with check date, mass, and justification for every line item. All totals are computed via **Excel formulas** automatically generated from `bom/bom_model.py`, just like the table below:

<!-- BOM_TABLE -->

Transparent notes on pricing:

- The LiDAR (103.99 USD) and PM06 (20.99 USD) are converted using the official ECB exchange rate (1 EUR = 1.0880 USD, 2026-12-09).
- **The PM06 price is INDICATIVE:** retrieved from search-engine snippets because Holybro's website returned HTTP 429 and could not be fetched directly.
- The microSD price is a reference price (Bechtle sells B2B only).
- The BEC and M3 hardware remain **PENDING** quotation (small amount).
- **Stock risk:** the Pi Zero 2 W was listed as out of stock (*Currently not available*) at BerryBase, and FPV24 had only 1 unit left of the spare motor.

## Estimated Performance: T/W and Endurance

For maximum thrust per motor I obtain **1.784 N** (181.9 gf), derived from the Tyto Robotics bench test for this exact motor and propeller at 16 V (F-TYTO), linearly extrapolated from 1900 to 2000 µs (ASSUMPTION, as the test stops around ≈ 90 %).

| Quantity | Value | Source |
|---|---|---|
| All-up weight (AUW) | 346.0 g | Sum of BOM (with flagged mass ASSUMPTIONS) |
| T/W | **2.10** (2.34 at −10 % mass; 1.91 at +10 % mass) | 4·F100 / (m·g) |
| Hover thrust per motor | 0.85 N | m·g/4 |
| Hover throttle | ≈ 1618 µs | Interpolation on Tyto test data |
| Total hover current | 8.6 A | Interpolation on Tyto test data |
| Ideal hover endurance | **≈ 3.6 min** | 650 mAh × 80 % usable (ASSUMPTION) / 8.6 A |

**Mass estimate evolution.** In an initial iteration I obtained 408 g because I counted four separate arms matching `brac.STEP` (15 × 5 mm, 15.7 g each) plus a 25 g central plate (ASSUMPTION). Measuring the drone in the workshop confirmed that the entire frame is **a single 3.3 mm plate with integrated arms**, reducing the calculated frame mass (planform area × thickness × CF density in `calc/frame.py`) from 87.8 g down to **25.9 g**.

**Honest assessment:** a T/W of 2.10 satisfies the standard T/W ≈ 2 rule of thumb for an autonomous UAV (engineering criterion, unsourced), but margin is tight: if actual mass grows by 10 %, T/W drops to 1.91. Moreover, 3.6 min of ideal hover is short for a comfortable mapping mission. The three levers to improve this, ranked from highest to lowest impact, are:

1. **Reduce FC mass:** Pixhawk 4 + PM06 weigh 55 g (16 % of total mass); migrating to a smaller PX4-compatible FC offers the largest gain.
2. **Iterate battery sizing:** a 4S 1000 mAh pack (within the motor's recommended range) would extend endurance at the expense of lower T/W; the existing model (`bom/bom_model.py`, `performance` function) enables optimizing this trade-off quantitatively without guesswork.
3. **Task 4.1 parts:** the 52.4 g figure uses solid volume (upper bound); printed at 25 % infill they will weigh less.

<!-- INCLUDE: report_4_1.md -->

# 4.2 Simulation Department — Arm Bending Analysis

For the structural analysis I followed a **two-step strategy**:

1. **Ansys FEA simulation** on the arm modeled in `inputs/brac.STEP`, cross-checked point-by-point against an independent analytical model to validate the methodology, load application, and boundary conditions.
2. **Direct application to the real arm.** In the workshop I confirmed that the actual arms are thinner and narrower (3.3 × 10.25 mm monolithic plate) than the provided STEP file (5 × 15 mm). Because my analytical model matches the FEM results within ≤ 0.6 %, I applied it directly to the measured geometry. **The valid numbers for design decisions are those of the real arm.**

## How I Approached Ansys with AI (My Role as Systems Architect)

Just as with SolidWorks, in the structural simulation block I kept a clear separation between engineering judgment and AI-assisted automation. I had no intention of clicking through menus at random on a university PC and trusting the first colorful stress contour Ansys produced.

My role as architect was to **define the physical model and error-control mechanisms**: selecting carbon-fiber 3K material properties from manufacturer datasheets (explicitly acknowledging from minute zero that modeling a laminate as an equivalent isotropic material is a simplification), defining the design load (extrapolated Tyto max thrust × FS 2 = 3.567 N), specifying the fixed support and load faces, and **verifying that the FEM was not misleading me**:

- enforcing a **3-mesh convergence study** (2.5 / 1.5 / 1.0 mm);
- verifying that **clamped-root reactions** exactly satisfy static equilibrium ($F_z$ and moment $M$);
- extracting a **$\sigma_y$ stress path** away from the sharp corner at the fixed support so as not to be misled by the von Mises numerical singularity;
- cross-validating everything against an **independent variable-width Euler–Bernoulli beam model** (`calc/beam.py`).

Because Ansys was only available in the university computer labs, **I used AI as an implementation tool to automate the entire setup and post-processing into reproducible scripts** (`03_FEM_ANSYS/scripts_ansys/`: `1_workbench_setup.wbjn`, `2_mechanical_brac.py`, and `3_media_export.py`). On December 10 I executed the scripts in Ansys Mechanical 2025 R1 at the university, personally verified equilibrium and convergence in the log (`resultats/log.txt`), saved the clean Workbench project (`atlas_brac.wbpj`), and exported the screenshots and 3D turntable sequences later integrated into the web presentation.

## Model (Step 1, Validation on `brac.STEP`)

| Item | Definition | Source / Status |
|---|---|---|
| Geometry | `inputs/brac.STEP`: cross-section b × h = 15 × 5 mm; R12.5 root fillets; L = **125 mm** from fixed face to motor center; mass 15.7 g | Measured from STEP (VERIFIED) |
| Material | 3K T300 CF / epoxy, **equivalent isotropic**: E = 55.2 GPa, ρ = 1407 kg/m³, ν = 0.1 | Customised Composites & Easy Composites TDS (F-CF1, F-CF2); ν = ASSUMPTION |
| Boundary condition | **Fixed Support** on the frame-joining end face (y = −62.5 mm) | Simplification (frame assumed rigid) |
| Load | Max motor thrust × FS: **F_d = 2.0 × 1.784 = 3.567 N** vertical, applied to the motor mount hole | F-TYTO (extrapolated) · FS = 2 (DECISION, ASSUMPTION) |
| Software | **Ansys Mechanical 2025 R1**, Static Structural, quadratic elements, 3 meshes (2.5 / 1.5 / 1.0 mm), fully scripted (`03_FEM_ANSYS/scripts_ansys/`) | Executed by me at university (2026-12-10) |
| Independent validation | Variable-width b(x) Euler–Bernoulli beam via numerical integration (`calc/beam.py`) | Verified within the 177 tests |

## Results

![Ansys: total deformation (h = 1.0 mm mesh). Maximum 0.349 mm at the arm tip](figures/deformacio_total_h1.00.png)

![Ansys: equivalent von Mises stress (h = 1.0 mm mesh). Maximum 7.77 MPa at the clamped corner](figures/vonmises_h1.00.png)

**Mesh convergence.** Deformation is completely converged: the change between the two finest meshes is 0.00 %. Across all three meshes, root reactions match static equilibrium exactly (Fz = −3.567 N; M = 3.567 N × 125 mm = 445.9 N·mm).

| h [mm] | Nodes | Max VM [MPa] | Max Deformation [mm] |
|---|---|---|---|
| 2.5 | 4,819 | 7.63 | 0.34936 |
| 1.5 | 21,435 | 7.77 | 0.34943 |
| 1.0 | 58,773 | 7.77 | 0.34945 |

**FEM vs. analytical cross-validation** (`calc/postprocess.py` → `03_FEM_ANSYS/comparacio_fem_analitic/comparacio.md`, English: `ansys/comparison/comparison.md`):

| Quantity | FEM (h = 1.0 mm) | Analytical | Error |
|---|---|---|---|
| Maximum deformation (tip) | 0.3494 mm | 0.3487 mm | +0.2 % |
| σ_y bottom face, x = 10 mm | 6.525 MPa | 6.564 MPa | −0.6 % |
| σ_y bottom face, x = 20 mm | 5.990 MPa | 5.993 MPa | −0.1 % |
| σ_y bottom face, x = 40 mm | 4.851 MPa | 4.852 MPa | −0.0 % |

![σ_y along the arm: FEM (bottom-face path) vs. analytical model](figures/fem_vs_analytic_en.png)

**My interpretation of the results:**

- **Maximum deformation: 0.349 mm** at the arm tip (0.267 mm at the motor center), barely 0.3 % of arm length: the STEP arm is extremely stiff.
- **Actual bending stresses:** the analytical stress profile places the peak of **6.79 MPa at x = 5.6 mm** from the root, inside the fillet where the cross-section narrows, rather than at the clamped face itself. The FEM yields ≈ 6.6 MPa at the same location: the 1D model is slightly conservative in the transition region because it assumes the full width carries load uniformly.
- **Why I discard the von Mises peak (7.77 MPa):** it occurs directly at the sharp corner of the idealized fixed boundary and grows as the mesh is refined (from 7.63 to 7.77 MPa). It is a **numerical stress singularity**, and von Mises also combines local triaxial boundary stresses that are not pure bending. **I do not use it as a design stress**; instead, I validate against the converged path at 10–40 mm and tip deflection.
- **Safety factor (STEP arm):** σ_c / σ_max = 615 / 6.79 ≈ **91**.
- **±10 % sensitivity:** varying E by ±10 % shifts motor-center deflection across 0.296 / 0.267 / 0.242 mm; varying F by ±10 % scales peak stress linearly across 6.11 / 6.79 / 7.47 MPa.

## Real Arm (Step 2): 3.3 mm CF Plate, 10.25 mm Arm Width

Once the analytical model was validated against Ansys, I applied it directly to the real geometry measured in the workshop (`calc/frame.py`, verified in `calc/tests/test_frame.py`):

- Constant-section cantilever 10.25 × 3.3 mm (thickness **measured**, width from planform `mides_dron.jpg`).
- **Fixed root** where the arm edge exits the straight side of the central body: s = 23.2 mm along the diagonal.
- **Load F_d = 3.567 N applied at the arm tip** (s = 116.8 mm), giving L = 93.6 mm.

Both geometric assumptions are **conservative**: the opposite arm edge is nearly tangent to the Ø110 central-body arc (0.02 mm overlap), forming a generous root fillet, and the actual motor center sits slightly inboard of the tip.

| Quantity | Real Arm (10.25 × 3.3 mm, L = 93.6 mm) | STEP Arm (15 × 5 mm, L = 125 mm) |
|---|---|---|
| Max bending stress σ | **17.95 MPa** | 6.79 MPa |
| Tip deformation | **0.576 mm** | 0.349 mm |
| FS against σ_c = 615 MPa | **≈ 34** | ≈ 91 |
| 1st bending frequency (9.5 g motor) | **≈ 122 Hz** | ≈ 159 Hz |
| Thickness sensitivity ±10 % | σ 22.16 / 17.95 / 14.84 MPa · δ 0.790 / 0.576 / 0.433 mm | — |

**Structural conclusion:** the real arm deflects more and experiences higher stress than the STEP arm because it is substantially thinner (I ∝ h³). Even so, under doubled maximum thrust it retains a safety factor of **FS ≈ 34** and small deflection (0.6 % of arm length). The engineering takeaway is clear: **the arm is not sized by flight thrust, but by stiffness and crash impacts**.

**Recommended next step:** re-run the Ansys simulation on the exact STEP geometry of the real frame; the scripts in `03_FEM_ANSYS/scripts_ansys/` are already structured for direct reuse.

## Why This Simulation Was Valuable

1. **Validate before flying:** quantitatively confirms that thrust — even doubled — is far below carbon-fiber failure, while quantifying structural stiffness.
2. **Couple structures with control (GNC):** an overly flexible arm tilts the thrust vector and injects vibration into the IMU. The real arm's first bending natural frequency (Rayleigh estimate, with 9.5 g motor) falls at **≈ 122 Hz**, while the motors spin up to ≈ 399 Hz (23,932 rpm). During throttle-up, the rotor therefore **crosses this resonance**: this technically justifies mounting the Pixhawk 4 on vibration-damping foam in Section 4.1 and flags modal analysis and PX4 IMU notch/low-pass filtering as key pre-flight tasks.
3. **Iterate rapidly without blind prototyping:** once I measured 3.3 mm in the workshop, having an Ansys-validated analytical model enabled recalculating the real arm immediately.

## Declared Limitations

- **Equivalent isotropic material:** carbon fiber is orthotropic and laminated. Von Mises **is not a valid failure criterion for composites**: certification requires **Tsai–Wu** (or ply-by-ply maximum stress) using the true laminate layup schedule.
- **Static load case:** drone arms do not break under motor thrust, but during **impacts and hard landings**; an impact analysis or justified dynamic amplification factor is needed.
- **Extrapolated F100** (ASSUMPTION) and omission of motor mounting screw holes from the CAD, which introduce local stress concentrations.
- **Real arm computed analytically (1D):** indirectly validated via the STEP FEM, but not yet directly meshed as a full-frame FEM (planform comes from a ±3 mm photo and the root fillet is not modeled).

# 4.3 GNC Department — Firmware

## Comparison of Main Flight-Controller Firmwares

| | **Betaflight** | **INAV** | **ArduPilot** | **PX4** |
|---|---|---|---|---|
| Primary use | Freestyle and racing (manual acrobatic flight) | FPV with GPS navigation (RTH, waypoints) | Full autopilot: multirotor, fixed-wing, VTOL, rover, boat… | Full autopilot, widely adopted in research and industry |
| Hardware | FPV FCs (F4/F7/H7) | FPV FCs (F4/F7/H7) | Pixhawk and many FPV FCs | Pixhawk (FMU) and others |
| **Pixhawk 4** | **No** (no target, F-BF) | **No** (not in official `Boards.md` list) | **Yes** (ArduPilot supported autopilots list) | **Yes** (FMUv5, discontinued but supported, F-PX4HW) |
| Ground station | Betaflight Configurator | INAV Configurator | Mission Planner / QGC | **QGroundControl** |
| Autonomy (missions, external pose) | Not the goal | Limited (GPS) | Yes | Yes: EKF2 with external odometry |
| ROS 2 integration | — | — | Yes (MAVROS; qualitative) | **Native (uXRCE-DDS)**, documented (F-PX4) |
| License | GPL-3.0 | GPL-3.0 | GPL-3.0 or later | **BSD-3-Clause** |

The "primary use", "autonomy", and "ROS 2" (except PX4) rows are qualitative; hardware support and licenses come from official sources (Appendix B, F-FW).

## My Choice: PX4

**Why I selected it for this UAV:**

- Directly supports the Pixhawk 4 without buying a new flight controller.
- Its **EKF2** state estimator natively accepts external odometry (vision or LiDAR) on `/fmu/in/vehicle_visual_odometry`, the exact interface used by my SLAM stack.
- Integrates **natively with ROS 2 via uXRCE-DDS** (no MAVROS middleware layer) and provides SITL simulation with **Gazebo Harmonic**, the exact environment where I validated the optional GNC stack.
- Permissive BSD-3-Clause license and thorough technical documentation.

**Trade-offs I accept:**

- The Pixhawk 4 is discontinued and relatively heavy for a 4″ quadcopter.
- Out of the box, PX4 is less tuned for small agile quads than Betaflight: I will need to tune PIDs and IMU filters (especially given the ≈ 122 Hz arm resonance identified in Section 4.2).
- Steeper learning curve, and on the Pixhawk 4 the DShot protocol works only on FMU/AUX 1-4 outputs.

**Why not ArduPilot?** It would also be a solid alternative (supports Pixhawk 4 and provides full autonomous modes), but I preferred PX4 for its native ROS 2 uXRCE-DDS integration and 100 % architectural continuity with the simulation stack in Section 5.

## Installation (QGroundControl)

Following official PX4 documentation (F-PX4):

1. Disconnect the battery and any USB or telemetry links.
2. Open QGroundControl → **Q** icon → **Vehicle Setup → Firmware**.
3. Connect the Pixhawk **directly over USB**, without an intermediate USB hub (discouraged by PX4).
4. Select **"PX4 Stable Release"**: QGC auto-detects the board, downloads and flashes the firmware, and reboots the FC.

## Planned Configuration in QGroundControl

Inside *Vehicle Setup*:

1. **Airframe:** generic Quadrotor X.
2. **Sensors:** calibrate accelerometer, gyroscope, compass, and level horizon.
3. **Radio:** calibrate the RC transmitter. **Flight modes:** Stabilized, *Position*, and *Offboard*, plus assign a dedicated hardware **kill switch**.
4. **Power:** configure 4S battery and calibrate PM06 voltage and current scaling.
5. **Actuators:** assign DShot600 to AUX 1-4 outputs and verify motor order and spin direction (permanently resolving the 3↔4 swap found in F1).
6. **Safety:** enable RC loss, low battery, and external odometry loss failsafes.
7. **External odometry (SLAM):**
   - `EKF2_EV_CTRL`: enable fusion of external position, velocity, and/or yaw.
   - `EKF2_HGT_REF`: select height reference.
   - `EKF2_EV_DELAY`: match measured SLAM latency (critical when SLAM runs on the ground PC over WiFi).
   - `EKF2_EV_POS_X/Y/Z`: enter the LiDAR lever arm relative to the center of gravity.
   - Enable the uXRCE-DDS client on the serial port connected to the Pi Zero 2 W.
8. **Flight tuning:** tune PIDs and IMU filters, first in simulation (SITL + Gazebo) and then in tethered physical bench/flight tests.

## Sensors Required to Fly

| Sensor | Function | Where It Lives |
|---|---|---|
| **IMU** (accelerometer + gyroscope) | Attitude and stabilization. Essential | Integrated: ICM-20689 + BMI055 or ICM-20602 (redundant) |
| **Barometer** | Barometric altitude | Integrated: MS5611 |
| **Magnetometer** | Heading (yaw). Suffers magnetic interference indoors; can be replaced by SLAM yaw | Integrated: IST8310 |
| **External position** | **Essential for GPS-denied indoor autonomous flight**: LiDAR SLAM odometry | LD19 + Pi + ROS 2 (new) |
| **GPS** (optional) | Outdoor positioning | Not installed; GPS1 port free |
| **Battery voltage and current** | Low-battery failsafe | PM06 (new) |
| *Recommended (future work):* 1D downward laser rangefinder or *optical flow* | Accurate low-altitude height (ground effect) and velocity redundancy | Not included in current BOM |

For **stabilized manual flight**, the IMU, barometer, and RC receiver suffice. For **Position or autonomous flight**, an external positioning source is indispensable: SLAM indoors or GPS outdoors.

# 5. Optional GNC Work — Autonomous Simulation Stack (Milestones 1–5d) and Bridge to Hardware

Although the complete GNC dossier is delivered with its own documentation, metrics, and videos in `04_GNC_SLAM_NAV/`, I include an up-to-date summary here to show how it connects to the hardware, mechanical (4.1), and firmware (4.3) decisions in this report.

## From My Python Prototype to a Real-Time Flight Stack

The starting point for the optional GNC work was a **516-line Python script** I wrote (`04_GNC_SLAM_NAV/reproduccio_entorn/codi_a_transformar.txt`) for a 2D robot on a 10 × 10 m grid, combining a 2D EKF, a *log-odds* occupancy grid, and an A\* planner in a single loop.

Before porting it to a UAV, I audited it and caught three structural bugs that I fixed from the ground up: A\* entered an infinite loop when no path existed, unknown cells (p = 0.5) were treated as walls, and the EKF Jacobians cheated by reading the simulator's true heading instead of the estimated state (*data leakage*).

From there, following the same workflow as in SolidWorks and Ansys — **me defining the architecture, core algorithms, test cases, and acceptance criteria, while using AI as an implementation tool** — I scaled that prototype into a distributed stack of **20–21 processes** running on **Ubuntu 24.04 · ROS 2 Jazzy · Gazebo Harmonic 8.15 · PX4 `release/1.18` (C++) · Micro-XRCE-DDS v2.4.3 · KISS-ICP v1.3.0** (`05_REPOSITORIS_CODI/drone_slam_nav/`, commit `6b80377`).

The single most important architectural decision was enforcing **three strict isolation layers**:

1. **Reality:** Gazebo, UAV physics, and simulated sensors (the only layer where `/ground_truth/pose` exists).
2. **Brain:** all onboard nodes (estimation, mapping, planning, FDIR, and control), which **never read ground truth**.
3. **Judge:** independent audit nodes (`ekf_monitor`, `odom_monitor`, `ev_monitor`, `nav_monitor`, `fdir_monitor`, and the `vigilant` safety supervisor) that measure true error, statistical consistency, and 3D obstacle clearance.

## Verified Results (Milestones 1–5d, 610 Tests, and 63 `DIARI_ERRORS.md` Entries)

| Milestone | Implemented Capability | Verified SITL Flight Metrics | Status |
|---|---|---|---|
| **1** | PX4 Offboard control + ENU↔NED transforms + pure-Python core | EKF convergence < 0.10 m; Offboard at 10–20 Hz | Closed |
| **2** | Custom 2D EKF adapted to quadrotor + 4 beacons + NEES | **3.7 cm RMS xy**, **0.43° yaw**, NEES **2.87** (95.4 % inside 95 % CI) | Closed |
| **3–4** | Tilt-leveled depth camera + 2D occupancy map + A\* + *string-pulling* | **54 cells**, **0 false positives**; arrival **0.03–0.07 m**, min **0.92–0.95 m** obstacle clearance, EKF **2.7 cm RMS** | Closed |
| **5a** | **100 % GPS-denied** flight (3D LiDAR + ground filter + KISS-ICP + PX4 EKF2) | Route E (48.7 m flown, 15 obstacles): **8.3 cm RMS** (max 23.5 cm), **0/1,556** EV measurements rejected (`v2c`), 0 failsafes | Closed |
| **5b** | Statistical **FDIR** supervisor (NIS $\chi^2_2$) + PX4 isolation (`43006`) against 4 GPS attacks | **0 false alarms** on control; switchover in **0.57–1.80 s** and max error **0.227 m** (jamming), **0.363 m** (+10 m jump), **0.377 m** (sub-gate +3.5 m, where standalone EKF2 swallowed 9/9), and **0.729 m** (0.40 m/s ramp drift) | Closed |
| **5c** | **GPS-denied 3D** navigation (`VoxelMap3D` 663,552 voxels + Weighted A\* + B-spline + 1D laser) | Over 2.20 m wall (`c2`): **7.2 cm RMS**, altitude **3.24 m**; under 3.40 m slab (`c3`): **9.8 cm RMS**, min clearance **1.21 m** *(with documented defect §63 in 2/3 repeats)* | Closed |
| **5d** | Beer–Lambert volumetric smoke + 77 GHz mmWave radar + Doppler RANSAC + 2-layer fusion | Flight `d1`: **8.5 cm RMS**, min clearance **0.86 m** (1.08 m repeat `d1m`), ghost points **1,050 → 243 (−77 %)** in live flight (509 → 32 offline); Doppler **0.013–0.03 m/s**; 360° smoke offline test: KISS-ICP **7.14 m** vs. Doppler **0.106–0.120 m** | Closed (`6b80377`) |

## Honest Bridge Between Simulation (SITL) and the Physical Lil-Hopper

I will not claim that the entire 3D stack can be deployed verbatim onto the workshop quadcopter. The *sim-to-real* boundary is crystal clear:

- **Directly transferable to the physical Lil-Hopper (346 g + 2D LD19):** the uXRCE-DDS bridge, ENU↔NED transforms, Offboard state machine, scan-plane tilt leveling using PX4 roll/pitch (replacing Milestone 3's depth camera with the LD19 `/scan`), 2D *log-odds* occupancy grid + A\*, and FDIR logic (`43006`).
- **Requires a larger physical airframe:** 3D voxel navigation (5c) and 77 GHz mmWave radar fusion (5d), which require a 3D LiDAR or stereo camera and a more capable onboard computer (e.g., Jetson class) that cannot fit within a 346 g payload budget.

Full technical details, 1080p30 videos (`G1`–`G4`), recomputed metric tables (`METRIQUES.md`), and the offline interactive presentation are available in `04_GNC_SLAM_NAV/` and `01_INFORME_I_PRESENTACIO/presentacio_web/index.html`.

# Limitations, Risks, and Future Work

I prefer to lay out explicitly every real boundary measured so far and everything that remains open on both the hardware and software sides:

- **Hardware and physical workshop verification:**
  - *Verified (2026-12-10):* motor C spins on its own channel; the frame is **3.3 mm** thick and the arms are part of the same monolithic plate.
  - *Still PENDING measurement or closure:* exact height of the motor + propeller stack; exact frame planform dimensions (currently extracted from a ±3 mm photo); component masses marked ASSUMPTION; exact root cause of the initial motor C failure; purchasing the BEC and hardware (prices PENDING), verifying the PM06 price (indicative), and managing limited stock of the Pi Zero 2 W and spare motor.
- **Tight performance margin:** T/W = 2.10 (drops to 1.91 at +10 % mass) and ≈ 3.6 min ideal hover. Clear improvement levers are reducing FC weight or iterating battery capacity.
- **Structures and FEA (4.2):** FEA was run on `brac.STEP` and the real arm was evaluated using the validated analytical model; future work includes re-running FEA on the real frame CAD, applying a composite failure criterion (**Tsai–Wu**), conducting modal analysis, and evaluating realistic impact load cases.
- ***Sim-to-real* boundary (GNC ↔ hardware):** SITL flies an `x500` (~2 kg) with a `16×360` 3D LiDAR, whereas the physical Lil-Hopper (346 g) carries a 2D LD19. Additionally, with SLAM running on the ground PC over WiFi, real link latency must be measured and tuned in `EKF2_EV_DELAY` (or migrated to an onboard computer with higher RAM and mass budget).
- **Measured limits in the GNC stack (summary of the 63 `DIARI_ERRORS.md` entries):**
  - *Open terrain and loose coupling (5a):* without vertical obstacles, KISS-ICP drifts 3.7–4.8 m over 39 m, and initial heading anchoring relies on the magnetometer (0.52° RMS, ~9 cm per 10 m). On a real UAV, tightly coupled LiDAR–IMU odometry plus camera or optical flow is advisable.
  - *3D planner repeatability (5c, §63):* in 2/3 repeat flights over the wall (`c2m` and `c2n`), despite reaching 0.19–0.20 m from the effective goal, the goal oscillates across 8 cells and the drone lands due to stall detection. The bug is diagnosed and its fix (goal hysteresis + landing priority) is the top open item.
  - *Smoke, radar, and Doppler (5d, §62):* smoke is static and the radar is a 5°×10° geometric emulation (no RF wave propagation or multipath); at t = 62 s a transient occurs where the planned path approaches within 0.25 m of the wall before self-replanning out to 1.12 m (actual min clearance 1.08 m). Furthermore, the 360° smoke Doppler test is offline and direct Doppler velocity fusion into EKF2 remains to be wired up.
  - *Real-time behavior and sample size:* I measured DDS bus stalls of 260–430 ms (close to EKF2's 400 ms timeout) and a QGC link drop > 0.5 s triggers forced landing; furthermore, each route has a single official flight (and Gazebo does not model GPS RF physics). Production deployment requires real-time C++ critical nodes, redundant links, and multi-flight test campaigns.

# Appendix A — Reproducibility and Deliverable Map

## Deliverable Folder Map (`ATLAS_LILHOPPER_FINAL`)

| Folder | Main Contents |
|---|---|
| `01_INFORME_I_PRESENTACIO/` | This report (`informe.docx` and `informe_complet.md`) and the 100 % offline interactive web presentation (`presentacio_web/index.html`) |
| `02_MECANICA_CAD_I_BOM/` | Budget `bom.xlsx`, final STEP/STL files (3.3 mm), native SolidWorks assembly (`Assem2.SLDASM` + `Part1–3.SLDPRT`), macro `MacroLilHopper.bas`, `SOLIDWORKS_GUIDE.md` (`GUIA_SOLIDWORKS.md`), analytical calculations, and workshop notes |
| `03_FEM_ANSYS/` | Clean Ansys Workbench project (`atlas_brac.wbpj`), scripts (`1_workbench_setup.wbjn`, `2_mechanical_brac.py`, `3_media_export.py`), `brac.STEP`, mesh convergence, FEM–analytical comparison, and animations |
| `04_GNC_SLAM_NAV/` | Complete technical teaser (Milestones 1–5d), recomputed metrics (`METRIQUES.md`), 1080p30 videos (`G1`–`G4`), `DIARI_ERRORS.md`, flight logs, and Docker files (`px4_ros2_sim`) |
| `05_REPOSITORIS_CODI/` | Repository `atlas-lilhopper/` (177 tests) and ROS 2 package `drone_slam_nav/` (610 tests, commit `6b80377`) |

## Commands to Reproduce All Results

| Deliverable | Command |
|---|---|
| Mechanical, FEM, BOM, and report tests (177) | `.venv/Scripts/python -m pytest calc -q` *(or `python3 -m pytest calc -q`)* |
| Analytical arm calculation (STEP and real) | `.venv/Scripts/python calc/run_all.py` → `calc/results/analytic.json` |
| Ansys FEA | `ansys/1_workbench_setup.wbjn` + `ansys/2_mechanical_brac.py` (guide: `ansys/ANSYS_GUIDE.md`) → `ansys/results/`; comparison: `calc/postprocess.py` |
| Task 4.1 parts and SolidWorks macro | `.venv/Scripts/python -m cad.mount_set` → `cad/out/*.step` and `*.stl`; macro: `cad/solidworks/MacroLilHopper.bas` |
| Formula-driven BOM | `.venv/Scripts/python bom/build_bom.py` → `bom/bom.xlsx` |
| This report (MD + DOCX) | `.venv/Scripts/python docs/build_docs.py` → `docs/out/informe.docx` |
| GNC stack tests (610) | Inside Docker container `px4_ros2_sim` (`04_GNC_SLAM_NAV/reproduccio_entorn/`): `pytest` on `drone_slam_nav` |

# Appendix B — Main References (Accessed 2026-12-10)

All references, data, and assumptions are traced in the code repository and deliverable files:

- **F-TYTO** · Thrust bench test Flywoo NIN 1404 II 2750 KV + Gemfan 4024, 16 V:
  <https://database.tytorobotics.com/tests/4x94/flywoonin-1404-ii-2750kv16v-wi-gemfan-4024x2-kiss>
- **F-CF1** · 3K CF laminate TDS: <https://customisedcomposites.squarespace.com/s/Technical-data-sheet-Veneer.pdf>
- **F-CF2** · CF density TDS: <https://media.easycomposites.co.uk/datasheets/EC-TDS-Double-Sided-High-Strength-Carbon-Sheet.pdf>
- **F-PX4HW** · Pixhawk 4 (sensors, power, DShot):
  - <https://docs.px4.io/main/en/flight_controller/pixhawk4.html>
  - <https://docs.px4.io/main/en/peripherals/dshot.html>
- **F-PX4** · PX4 & ROS 2, external odometry, firmware installation:
  - <https://docs.px4.io/main/en/ros2/user_guide.html>
  - <https://docs.px4.io/main/en/ros/external_position_estimation.html>
  - <https://docs.px4.io/main/en/config/firmware.html>
- **F-BF** · Betaflight targets: <https://github.com/betaflight/config/tree/master/configs>
- **F-FW** · Hardware support and licenses:
  - ArduPilot: <https://ardupilot.org/copter/docs/common-autopilots.html>
  - INAV (supported boards): <https://github.com/iNavFlight/inav/blob/master/docs/Boards.md>
  - Repositories:
    - <https://github.com/PX4/PX4-Autopilot>
    - <https://github.com/ArduPilot/ardupilot>
    - <https://github.com/betaflight/betaflight>
    - <https://github.com/iNavFlight/inav>
- **F-LD19** · LD19 datasheet: <https://botland.com.pl/img/art/inne/21991_Karta%20katalogowa.pdf>
- Prices and availability: URL in each row of `02_MECANICA_CAD_I_BOM/bom/bom.xlsx`. Currency conversion: ECB,
  <https://www.ecb.europa.eu/stats/eurofxref/eurofxref-daily.xml>
