# ATLAS · Lil-Hopper — GPS-Denied Autonomous UAV Stack, CAD & FEM

An end-to-end autonomous UAV engineering project developed from scratch as the direct evolution of my [2D Differential Robot Kinematic Simulator](https://github.com/gofregofre/2D-Differential-Robot-Simulator). Starting from a single 2D Python/NumPy prototype, I built a full 6-DoF autonomous quadrotor stack in **ROS 2 Jazzy + PX4 Autopilot (C++) + Gazebo Harmonic** capable of flying **100 % GPS-denied**, detecting and isolating live GPS jamming/spoofing attacks via statistical **FDIR**, navigating in 3D over/under obstacles, and fusing **3D LiDAR + 77 GHz mmWave radar** through dense smoke — paired with the physical **SolidWorks CAD**, **BOM**, **analytical mechanics**, and **ANSYS Workbench FEM** validation of the *Lil-Hopper* airframe and autonomy deck.

- **Interactive Web Presentation (GitHub Pages):** [gofregofre.github.io/atlas-autonomous-uav](https://gofregofre.github.io/atlas-autonomous-uav/)
- **Full Technical Report (PDF):** [report/informe.pdf](report/informe.pdf)
- **GNC Technical Teaser & Flight Metrics:** [gnc-slam-nav/teaser/TEASER_ATLAS_DRON_SLAM_NAV.md](gnc-slam-nav/teaser/TEASER_ATLAS_DRON_SLAM_NAV.md) · [gnc-slam-nav/metrics/METRIQUES.md](gnc-slam-nav/metrics/METRIQUES.md)

---

## Visual Overview

| Gazebo Harmonic — Combat Zone (`x500_lidar3d`) | RViz2 — 100 % GPS-Denied 3D LiDAR + KISS-ICP |
| :---: | :---: |
| ![Gazebo Combat Zone](gnc-slam-nav/teaser/05_fita5a_gazebo_zona_combat.png) | ![RViz2 GPS-Denied SLAM](gnc-slam-nav/teaser/05_fita5a_rviz_lidar_sense_gps.png) |

| Statistical FDIR — 4 Live GPS Attacks | RViz2 — 3D Autonomous Flight over HESCO Wall (3.24 m) |
| :---: | :---: |
| ![FDIR GPS Attacks](gnc-slam-nav/teaser/06_fita5b_grafica_fdir_atacs_gps.png) | ![RViz2 3D Flight](gnc-slam-nav/teaser/07_fita5c_rviz_vol3d_hesco.png) |

| Volumetric Smoke + 77 GHz mmWave Radar Fusion | SolidWorks CAD — Autonomy Layer Assembly |
| :---: | :---: |
| ![Smoke and 77 GHz Radar Fusion](gnc-slam-nav/teaser/08_fita5d_rviz_fum_radar_fusio.png) | ![SolidWorks Assembly](mechanical/cad/solidworks/intent_assembly.jpeg) |

| ANSYS Mechanical FEM — Von Mises Stress ($h = 1.0\text{ mm}$) | FEM vs. Analytical Beam Validation ($\pm 0.2\,\%$) |
| :---: | :---: |
| ![ANSYS Von Mises](mechanical/ansys/results/vonmises_h1.00.png) | ![FEM vs Analytical](mechanical/ansys/comparison/fem_vs_analitic.png) |

---

## System Features

### 1. GNC, 3D SLAM & Resilient Autonomy (`ros2-ws/` & `gnc-slam-nav/`)
- **Strict 3-Layer Architecture (*Reality / Brain / Judge*):** The autonomy stack never reads `/ground_truth`; independent judge nodes (`vigilant`, `odom_monitor`, `ev_monitor`, `nav_monitor`, `fdir_monitor`) measure real-time error, obstacle clearance, and statistical consistency against ground truth.
- **100 % GPS-Denied Localization (Milestone 5a):** Roll/pitch-leveled ground filter + pre-stabilized **KISS-ICP v1.3.0** (`voxel_size = 1.0 m`) loosely coupled into **PX4 EKF2 (C++)** via External Vision (`EKF2_EV_CTRL = 9`). Measured on full 48.7 m Route E: **8.3 cm RMS xy** (max 23.5 cm), **0/1,556 EV rejections**, 0 failsafes.
- **Anti-Jamming / Anti-Spoofing Statistical FDIR (Milestone 5b):** Detrended GPS−LiDAR residual with $\chi^2_2$ NIS gating and 4 time-based rules (`R1_GAP`, `R2_SALT`, `R3_DERIVA`, `R4_ABSOLUT`). Isolates GPS via PX4 command `43006` before opening the EV gate to prevent spoofer bias contamination. Validated on 4 live attacks (**jamming**, **+10 m step**, **+3.5 m sub-gate step**, **0.40 m/s slow drift**): **0 false alarms**, switchover in **0.57–1.80 s**, **100 % mission completion**.
- **True 3D Navigation & 1D Laser Altimeter (Milestone 5c):** Dense NumPy `VoxelMap3D` ($144 \times 144 \times 32$ at 0.25 m, OctoMap log-odds), separable cylindrical inflation in 3.8 ms, 26-neighbor Weighted A\* with exact 3D octile heuristic, Amanatides-Woo string-pulling, and verified cubic B-splines. Flies over a 2.20 m HESCO barrier (**7.2 cm RMS**, max z 3.24 m) and under a 3.40 m concrete slab (**9.8 cm RMS**, max z 1.77 m).
- **Volumetric Smoke + 77 GHz mmWave Radar + Doppler Ego-Velocity (Milestone 5d):** Beer-Lambert double-path smoke model degrading 905 nm LiDAR paired with a 77 GHz mmWave radar model, RANSAC + LSQ Doppler ego-velocity ($\sigma_{xy} = 0.013\text{–}0.018\text{ m/s}$), and 2-layer Bayesian fusion with radar ray-clearing and clean-LiDAR veto. Reduces phantom smoke voxels by **72–94 %** while preserving real obstacles (**8.5 cm RMS** in live flight `d1`).

### 2. Mechanical Design, CAD, BOM & ANSYS FEM (`mechanical/`)
- **Parametric CAD & SolidWorks Assembly:** Complete autonomy layer (*deck*, *underplate*, *mast*) in CadQuery (STEP/STL) and SolidWorks (`Assem2.SLDASM` + `Part1–3.SLDPRT` + automated VBA macro `MacroLilHopper.bas`).
- **Analytical Mechanics & BOM Verification:** Automated Python pipeline (`calc/`, `bom/`) using real thrust-stand CSV data (`T/W`, flight time, beam bending under $F_{\text{design}} = 3.567\text{ N}$ with $\text{FS} = 2.0$, natural frequency $f_1 \approx 159\text{ Hz}$, and 20 g shock load on the PETG autonomy mount with $\text{FS} \approx 20.5$).
- **ANSYS Workbench FEM Validation:** Mesh convergence study ($h = 2.5 \rightarrow 1.5 \rightarrow 1.0\text{ mm}$, 58,773 nodes) on the 3K T300 carbon-fiber arm (`brac.STEP`). Tip deflection matches analytical Euler-Bernoulli theory within **+0.2 %** (0.3494 mm FEM vs. 0.3487 mm analytical) and normal stress $\sigma_y$ within **0.0–0.6 %**.

---

## Verified Quantitative Summary

| Subsystem / Milestone | Demonstrated Capability | Measured Accuracy / Result | Safety / Real-Time Performance |
| :--- | :--- | :--- | :--- |
| **GNC · Fita 1–2** | PX4 Offboard + ENU/NED + 2D EKF | **3.7 cm RMS xy**, 0.43° yaw, NEES **2.87** | 95.4 % inside $\chi^2_3$ 95 % CI |
| **GNC · Fita 3–4** | 2D depth occupancy map + A\* | **2.7 cm RMS**, 0 false positives | Min obstacle clearance **0.95 m** |
| **GNC · Fita 5a** | 100 % GPS-denied (LiDAR + PX4 EKF2) | **8.3 cm RMS** (max 23.5 cm) over 48.7 m | **0/1,556** EV rejections, 0 failsafes |
| **GNC · Fita 5b** | Statistical FDIR vs. 4 live GPS attacks | Max error **0.23–0.73 m**, **0 false alarms** | Switchover **0.57–1.80 s**, 8/8 waypoints |
| **GNC · Fita 5c** | 3D Voxel SLAM + Weighted A\* + 1D laser | **7.2 cm RMS** (`c2`), **9.8 cm RMS** (`c3`) | Clears 2.2 m wall / passes under 3.4 m slab |
| **GNC · Fita 5d** | Smoke + 77 GHz radar + Doppler fusion | **8.5 cm RMS** (`d1`); ghosts **−72 to −94 %** | A\* **31–49 ms**, Doppler **0.013–0.018 m/s** |
| **Mech · FEM** | CF 3K arm convergence ($h = 1.0\text{ mm}$) | $\delta = 0.3494\text{ mm}$ (**+0.2 %** vs. theory) | $\sigma_{\text{VM}} = 7.77\text{ MPa}$ ($\text{FS} \gg 30$) |

---

## Repository Structure

```text
atlas-autonomous-uav/
├── docs/                  # Interactive web presentation served via GitHub Pages
├── report/                # Final technical report (informe.pdf, informe.docx)
├── mechanical/            # Unified mechanical engineering workspace (no duplicates)
│   ├── bom/               # Bill of Materials model, Excel generator & verifier
│   ├── cad/               # CadQuery parametric scripts, STEP/STL, SolidWorks & VBA macro
│   ├── calc/              # Analytical beam/frame/mount calculations + unit tests
│   ├── ansys/             # ANSYS Workbench project, scripts, convergence & animations
│   ├── docs/              # Reproducible report source & FEM plotting scripts
│   └── inputs/            # Workshop & technical design notes
├── gnc-slam-nav/          # Flight evidence, metrics, docs, videos & Docker setup
│   ├── teaser/            # Key milestone captures (01–08) & technical teaser
│   ├── metrics/           # Recomputed G6 CSV/JSON datasets & METRIQUES.md
│   ├── docs/              # Milestone guides (Fita 1–5d), COM_ENGEGAR.md & DIARI_ERRORS.md
│   ├── flight-evidence/   # Raw flight CSVs & judge logs (5a, 5b, 5c, 5d)
│   ├── videos/            # Simulation & RViz2 MP4 recordings (G1–G4)
│   └── docker-env/        # Dockerfile, docker-compose.yml, start_sim.sh & original prototype
└── ros2-ws/
    └── drone_slam_nav/    # Complete ROS 2 Jazzy package (55 modules, 610 unit tests)
```

---

## Technologies Used

- **Robotics & Autonomy:** ROS 2 Jazzy, PX4 Autopilot (`release/1.18`, C++ EKF2), Gazebo Harmonic 8.15, Micro-XRCE-DDS, KISS-ICP v1.3.0, QGroundControl, Docker
- **Programming & Verification:** Python 3, NumPy, SciPy, OpenCV, Matplotlib, Pytest (**610** GNC unit tests + **177** mechanical/report/web tests)
- **Mechanical CAD & Structural FEM:** SolidWorks (VBA Macro + Assembly), CadQuery (OpenCASCADE), ANSYS Workbench / Mechanical (Python/IronPython scripting)

---

## About the Author

Developed with the analytical and systems-engineering approach of an Aerospace Engineering student building progressively from foundational kinematics ([2D-Differential-Robot-Simulator](https://github.com/gofregofre/2D-Differential-Robot-Simulator)) to a full multi-sensor, GPS-denied 3D autonomous UAV architecture and its physical airframe validation. Every design choice prioritizes mathematical rigor, strict separation between estimation and ground truth, reproducible testing, and honest documentation of real physical limits.

---

## How to Run the Project

### 1. Mechanical Calculations, BOM & Unit Tests
```bash
cd mechanical
python3 -m venv .venv && source .venv/bin/activate
pip install -r requirements.txt

# Run all analytical calculations (beam, frame, autonomy mount)
python3 -m calc.run_all

# Run mechanical, CAD, BOM & report consistency unit tests
pytest calc/tests/
```

### 2. ROS 2 `drone_slam_nav` Unit Tests (610 tests)
```bash
cd ros2-ws/drone_slam_nav
pytest test/
```

### 3. Full PX4 + Gazebo Harmonic + ROS 2 Simulation (Docker)
All Docker build files and launch scripts are in `gnc-slam-nav/docker-env/` and step-by-step flight procedures are documented in [gnc-slam-nav/docs/COM_ENGEGAR.md](gnc-slam-nav/docs/COM_ENGEGAR.md).

```bash
# Build and start the simulation container
cd gnc-slam-nav/docker-env
docker compose build
./start_sim.sh

# Inside the container (Terminal 1 — DDS Agent):
docker exec -it px4_ros2_sim MicroXRCEAgent udp4 -p 8888

# Inside the container (Terminal 2 — PX4 SITL + Gazebo, e.g. Milestone 5c/5d GPS-denied):
docker exec -it -e PX4_PARAMS=sense_gps_rng -e PX4_GZ_MODEL_SDF=x500_lidar3d_rng \
  px4_ros2_sim /workspace/ros2_ws/src/drone_slam_nav/scripts/start_px4_lidar3d.sh

# Inside the container (Terminal 3 — ROS 2 launch):
docker exec -it px4_ros2_sim bash -c \
  'source /opt/ros/jazzy/setup.bash && source /workspace/ros2_ws/install/setup.bash && \
   ros2 launch drone_slam_nav fita5d_smoke.launch.py spawn_obstacles:=true smoke_scenario:=sector_hesco use_radar:=true'
```

---
---

# ATLAS · Lil-Hopper — Pila de Dron Autònom Sense GPS, CAD i FEM (Català)

Un projecte integral d'enginyeria de dron autònom desenvolupat des de zero com a evolució directa del meu [Simulador Cinemàtic de Robot Diferencial 2D](https://github.com/gofregofre/2D-Differential-Robot-Simulator). Partint d'un únic prototip 2D en Python/NumPy, he construït una pila completa de vol autònom 6-DoF en **ROS 2 Jazzy + PX4 Autopilot (C++) + Gazebo Harmonic** capaç de volar **100 % sense GPS**, detectar i aïllar atacs en directe al GPS (*jamming* i *spoofing*) mitjançant **FDIR estadístic**, navegar en 3D sobrevolant o passant per sota d'obstacles, i fusionar **LiDAR 3D + radar mmWave de 77 GHz** a través de fum dens — integrat amb el disseny físic en **SolidWorks**, el **BOM**, el **càlcul analític** i la validació **FEM a ANSYS Workbench** de l'estructura *Lil-Hopper*.

- **Presentació Web Interactiva (GitHub Pages):** [gofregofre.github.io/atlas-autonomous-uav](https://gofregofre.github.io/atlas-autonomous-uav/)
- **Informe Tècnic Complet (PDF):** [report/informe.pdf](report/informe.pdf)
- **Teaser Tècnic GNC i Mètriques de Vol:** [gnc-slam-nav/teaser/TEASER_ATLAS_DRON_SLAM_NAV.md](gnc-slam-nav/teaser/TEASER_ATLAS_DRON_SLAM_NAV.md) · [gnc-slam-nav/metrics/METRIQUES.md](gnc-slam-nav/metrics/METRIQUES.md)

## Característiques del Sistema

### 1. GNC, SLAM 3D i Autonomia Resilient (`ros2-ws/` i `gnc-slam-nav/`)
- **Arquitectura estricta en 3 capes (*Realitat / Cervell / Jutge*):** La pila d'autonomia no llegeix mai `/ground_truth`; nodes jutge independents (`vigilant`, `odom_monitor`, `ev_monitor`, `nav_monitor`, `fdir_monitor`) mesuren en temps real l'error, la distància a obstacles i la coherència estadística contra la posició real.
- **Localització 100 % sense GPS (Fita 5a):** Filtre de terra anivellat amb *roll/pitch* + **KISS-ICP v1.3.0** pre-estabilitzat (`voxel_size = 1,0 m`) acoblat dins l'**EKF2 C++ de PX4** com a *External Vision* (`EKF2_EV_CTRL = 9`). Mesurat a la Ruta E completa (48,7 m reals): **8,3 cm RMS xy** (màx 23,5 cm), **0/1.556 mesures EV rebutjades**, 0 *failsafes*.
- **FDIR Estadístic Anti-Jamming / Anti-Spoofing (Fita 5b):** Residu GPS−LiDAR sincronitzat i sense tendència amb test NIS $\chi^2_2$ i 4 regles basades en temps (`R1_GAP`, `R2_SALT`, `R3_DERIVA`, `R4_ABSOLUT`). Aïlla el GPS amb l'ordre nativa PX4 `43006` abans d'obrir la porta EV per evitar contaminar el biaix de l'EKF2. Validat en 4 atacs en directe (*jamming*, salt $+10\text{ m}$, salt sub-porta $+3{,}5\text{ m}$ i deriva lenta de $0{,}40\text{ m/s}$): **0 falses alarmes**, commutació en **0,57–1,80 s** i **100 % dels punts completats**.
- **Navegació 3D Real i Altímetre Làser 1D (Fita 5c):** Mapa dens NumPy `VoxelMap3D` ($144 \times 144 \times 32$ a 0,25 m en *log-odds*), inflat cilíndric separable en 3,8 ms, Weighted A\* 26-veïns amb heurística octil 3D exacta, *string-pulling* 3D i corbes B-spline cúbiques verificades. Sobrevola el mur HESCO de 2,20 m (**7,2 cm RMS**, z màx 3,24 m) i passa per sota la llosa de 3,40 m (**9,8 cm RMS**, z màx 1,77 m).
- **Fum Volumètric + Radar mmWave 77 GHz + Doppler (Fita 5d):** Model de fum Beer-Lambert doble camí degradant el LiDAR de 905 nm, radar mmWave 77 GHz, ego-velocitat Doppler per RANSAC + mínims quadrats ($\sigma_{xy} = 0{,}013\text{–}0{,}018\text{ m/s}$) i fusió bayesiana de 2 capes amb neteja per raig radar i veto del LiDAR net. Redueix els vòxels fantasma del fum un **72–94 %** preservant els obstacles reals (**8,5 cm RMS** al vol real `d1`).

### 2. Disseny Mecànic, CAD, BOM i FEM a ANSYS (`mechanical/`)
- **CAD Paramètric i Assemblatge SolidWorks:** Capa d'autonomia completa (*deck*, *underplate*, *mast*) generada amb CadQuery (STEP/STL) i assemblada a SolidWorks (`Assem2.SLDASM` + `Part1–3.SLDPRT` + macro VBA automatitzada `MacroLilHopper.bas`).
- **Mecànica Analítica i BOM Reproduïble:** Càlculs automatitzats en Python (`calc/`, `bom/`) a partir d'assajos reals en banc d'empenta (`T/W`, autonomia, flexió del braç sota $F_{\text{disseny}} = 3{,}567\text{ N}$ amb $\text{FS} = 2{,}0$, freqüència pròpia $f_1 \approx 159\text{ Hz}$ i càrrega d'impacte de 20 g sobre el suport en PETG amb $\text{FS} \approx 20{,}5$).
- **Validació FEM a ANSYS Workbench:** Estudi de convergència de malla ($h = 2{,}5 \rightarrow 1{,}5 \rightarrow 1{,}0\text{ mm}$, 58.773 nodes) sobre el braç de fibra de carboni 3K T300 (`brac.STEP`). La fletxa a la punta coincideix amb la teoria d'Euler-Bernoulli amb un error de **+0,2 %** (0,3494 mm FEM vs. 0,3487 mm analític) i la tensió normal $\sigma_y$ dins **0,0–0,6 %**.

## Tecnologies Utilitzades

- **Robòtica i Autonomia:** ROS 2 Jazzy, PX4 Autopilot (`release/1.18`, EKF2 en C++), Gazebo Harmonic 8.15, Micro-XRCE-DDS, KISS-ICP v1.3.0, QGroundControl, Docker
- **Programació i Verificació:** Python 3, NumPy, SciPy, OpenCV, Matplotlib, Pytest (**610** tests unitaris GNC + **177** tests de mecànica/informe/web)
- **CAD Mecànic i FEM Estructural:** SolidWorks (Macro VBA + Assemblatge), CadQuery (OpenCASCADE), ANSYS Workbench / Mechanical (scripts Python/IronPython)

## Sobre l'Autor

Desenvolupat amb l'enfocament analític i d'enginyeria de sistemes d'un estudiant d'Enginyeria Aeroespacial que ha evolucionat des dels fonaments de la cinemàtica ([2D-Differential-Robot-Simulator](https://github.com/gofregofre/2D-Differential-Robot-Simulator)) fins a una arquitectura completa de dron autònom 3D multi-sensor sense GPS i la validació estructural del seu xassís. Cada decisió prioritza el rigor matemàtic, la separació estricta entre estimació i *ground truth*, la verificació automatitzada i la documentació honesta dels límits físics reals.

## Com executar el projecte

1. **Càlculs mecànics, BOM i tests unitaris:**
   ```bash
   cd mechanical
   python3 -m venv .venv && source .venv/bin/activate
   pip install -r requirements.txt
   python3 -m calc.run_all
   pytest calc/tests/
   ```
2. **Tests unitaris del paquet ROS 2 (`drone_slam_nav`, 610 tests):**
   ```bash
   cd ros2-ws/drone_slam_nav
   pytest test/
   ```
3. **Simulació completa PX4 + Gazebo Harmonic + ROS 2 (Docker):**
   Tots els fitxers Docker (`Dockerfile`, `docker-compose.yml`, `start_sim.sh`) són a `gnc-slam-nav/docker-env/` i la guia pas a pas de cada fita és a [gnc-slam-nav/docs/COM_ENGEGAR.md](gnc-slam-nav/docs/COM_ENGEGAR.md).
