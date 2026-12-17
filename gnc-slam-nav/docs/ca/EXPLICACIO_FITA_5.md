> **Idioma:** [English](../MILESTONE_5A.md) | **Català**

# Guia d'Enginyeria de la Fita 5 (part 5a): navegar SENSE GPS amb un LiDAR 3D i PX4 EKF2

Aquesta guia no explica el Python línia a línia. Explica **quins programes hi ha en marxa, com es passen les dades (per on, a quina freqüència, quants bytes, amb quin QoS i quin rellotge)** i **quines transformacions matemàtiques i decisions de disseny** fan possible que el dron voli sense GPS. Totes les xifres són **mesurades** a la simulació del 5–7 de desembre de 2026 o **calculades** aquí mateix (s'indica explícitament quan una magnitud és calculada o no mesurada). Les investigacions completes i les hipòtesis descartades són a `DIARI_ERRORS.md` (§1–§28) i `ANALISI_VOLS_5A.md`.

> **Resultats validats en vol sense GPS (`SIM_GPS_USED=3`, `EKF2_EV_CTRL=9`, `EKF2_HGT_REF=0`):**
> - **Navegació autònoma 2.5D (Fase 27, `fita5_nav.launch.py`, vols `b7d`, `b7e` i `epica`):** el dron s'enlaira sense GPS, construeix el mapa `/map` amb la càmera de profunditat, planifica amb A* i vola sol fins a l'objectiu evitant obstacles i aterrant ell mateix. A `b7d` i `b7e` (`(5,0, 8,3)` m, 8 s d'estada): error `vigilant` xy màx **0,162 / 0,194 m** (RMS **0,092 / 0,082 m**), visió arribada CSV màx **125,2 / 133,5 ms** (ulog **124,0 / 116,0 ms**), distància mín. a obstacle **1,04 / 1,10 m**, **0 mesures rebutjades, 0 failsafes**, passa **8/8 criteris + alçada**. A `epica` (Ruta E, 8 punts, 43,43 m planificats / 48,70 m 2D armat / 52,00 m 3D): **8/8 punts**, `vigilant` **0,140 m RMS** (màx **0,328 m**, retorn a **0,038 m**), `odom_monitor` **0,087 m RMS** (màx **0,257 m**), `ev_monitor` **0/1.629 rebutjades** (*test ratio* màx **0,098**), `nav_monitor` mín. a superfície **1,37 m** (marge net sobre punta d'hèlix `+0,98 m`).
> - **Tancament de la Fita 5a (Fase 28, commit `365829f`, 230 tests, §24 RESOLT):** vol per punts en un sol procés (`waypoint_flyer` a 20 Hz, aterra sol). En els 4 vols (`v1`, `v2`, `v2b`, `v2c`), setpoints màx **101–152 ms** (enfront de **1.036 ms** al relleu entre processos de `b6`), visió d'arribada dins l'armat **109,9–123,8 ms** (CSV) / **110,2–120,0 ms** (ulog), **0 failsafes, 0 rebutjades**. `v1` i `v2c` passen **10/10 criteris**; `v2` i `v2b` passen **9/10** només per la deriva lenta del rumb inicial (§26, caracteritzada forensement).

---

## 0. Respostes ràpides a les preguntes que van sortir

- **"Per què un LiDAR 3D en lloc de seguir amb balises?"** Les balises de les Fites 2–4 només existeixen en un banc de proves amb posició coneguda a priori. En un entorn sense infraestructura ni GPS, el dron mesura el moviment respecte de l'entorn real: el LiDAR de `x500_lidar3d` dispara **16 × 360 = 5.760 rajos** per escombrada a **10 Hz** (184.320 B per núvol).
- **"Què és KISS-ICP?"** *Keep It Small and Simple — Iterative Closest Point* (v1.3.0, paquet de tercers en C++/TBB). Encaixa cada núvol 3D nou contra un mapa local de vòxels d'**1,0 m** i en dedueix la pose $(x, y, z, \text{roll}, \text{pitch}, \text{yaw})$ sense cap mapa previ.
- **"Què vol dir acoblament feble (*loosely coupled*)?"** KISS-ICP calcula una pose acabada només amb el LiDAR a **10 Hz** i l'envia a l'EKF2 de PX4 com a mesura de visió externa (`VehicleVisualOdometry`), perquè l'EKF2 la fusioni amb la IMU (centenars de Hz) i el baròmetre. En un acoblament fort (*tightly coupled*, com FAST-LIO2), els punts del LiDAR i les lectures en brut de la IMU s'optimitzen junts dins d'un únic filtre.
- **"Estabilitzar el núvol amb l'actitud de PX4 contamina el bucle?"** No. Abans de KISS-ICP girem cada núvol amb l'actitud de PX4 cap a un marc anivellat; un cop KISS-ICP retorna la pose, hi apliquem la rotació inversa amb exactament el mateix segell temporal (`unstabilize`). Si PX4 s'equivoca de 2°, el gir entra i surt multiplicant-se per la seva inversa i l'error no s'acumula.
- **"Com s'apaga el GPS de debò?"** Posant `SIM_GPS_USED=3` (receptor encallat sense *fix*: `fix_type=0`, `eph=100 m`), **no** apagant `SIM_GZ_EN_GPS`. Així el magnetòmetre simulat de PX4 (`SENS_EN_MAGSIM=1`) continua coneixent la posició real per calcular el camp magnètic terrestre, i a la Fita 5b podem recuperar el GPS en calent amb `SIM_GPS_USED=10` (o `CMD 43006`).
- **"Si la visió arriba a 10 Hz i PX4 en recomana 30–50, no cau?"** No: l'EKF2 arrenca la fusió si les mostres arriben amb < 200 ms entre elles i s'atura als **400 ms**. Mesurat en tots 6 vols nets (`v1`–`b7e`): **109,9–133,5 ms** màx en vol armat.
- **"Qui vigila que tot això no menteixi?"** Tres jutges passius (`odom_monitor`, `ev_monitor`, `nav_monitor`) i un supervisor actiu a 20 Hz (`vigilant`), cap dels quals forma part del cervell. A més, els vols `q26` i `p27_hover` van revelar que, sense GPS, un silenci > 0,5 s de QGroundControl dispara `manual_control_signal_lost` i força *Land* automàtic (`NAV_RCL_ACT=2`).

---

## 1. Quins programes hi ha en marxa i com es parlen

### 1.1 Processos i terminals

Cada node ROS 2, el simulador i l'autopilot són processos independents del sistema operatiu amb el seu propi PID. Tota la pila ROS 2 i Gazebo corren dins el contenidor `px4_ros2_sim` (`network_mode: host`, `ipc: host`, GPU pass-through), de manera que QGroundControl (al host) comparteix xarxa directa amb PX4 per UDP local.

| On | Procés | Qui l'engega | Què fa |
|---|---|---|---|
| Host | `QGroundControl` | usuari (T1) | Estació de terra MAVLink: mapa, telemetria, comandament manual i *Land* |
| Contenidor | `MicroXRCEAgent udp4 -p 8888` | usuari (T1) | Traductor bidireccional uXRCE-DDS (PX4) ↔ DDS (ROS 2) |
| Contenidor | `gz sim -s` (+ `-g`) | `start_px4_lidar3d.sh` (T2) | Motor físic + sensor `gpu_lidar` + càmera de profunditat (+ finestra GUI opcional) |
| Contenidor | `px4` (airframe `4002`) | `start_px4_lidar3d.sh` (T2) | Firmware oficial PX4 `release/1.18` (EKF2 C++, controladors, *failsafes*) |
| Contenidor | `ground_truth` | `fita5.launch.py` | Pont `gz-transport` → `/ground_truth/pose` (només per als jutges) |
| Contenidor | `lidar3d_bridge` (`parameter_bridge`) | `fita5.launch.py` | Converteix `/lidar3d/points` de `gz.msgs.PointCloudPacked` a ROS 2 `PointCloud2` |
| Contenidor | `ground_filter` | `fita5.launch.py` | Anivella amb `vehicle_attitude` i elimina el terra ($z \le -1{,}0\text{ m}$) |
| Contenidor | `lidar_stabilizer` | `fita5.launch.py` | Pre-gira el núvol amb l'actitud de PX4 i desfà el gir a la sortida de KISS-ICP |
| Contenidor | `kiss_icp_node` | `fita5.launch.py` | Odometria LiDAR 3D (`voxel_size=1.0`, `max_range=30.0`, C++/TBB) |
| Contenidor | `ev_publisher` | `fita5.launch.py ev:=true` | LiDAR→cos, ancoratge únic, ENU→NED, segell `ArrivalClock` → PX4 |
| Contenidor | `odom_monitor`, `ev_monitor`, `nav_monitor` | `fita5.launch.py` | Tres jutges passius (LiDAR vs realitat, visió vs EKF2, realitat vs obstacles) |
| Contenidor | `vigilant` | `fita5.launch.py ev:=true` | Supervisor de seguretat a 20 Hz (`/vigilant/estat`, envia `LAND` si error > 1 m) |
| Contenidor | `px4_pose`, `mapper`, `planner_node`, `path_follower` | `fita5_nav.launch.py` | Pila de navegació 2.5D de la Fita 4 connectada a `/px4/pose` (Fase 27) |
| Contenidor | `waypoint_flyer` | `fita5.launch.py` / `fita5_nav.launch.py` | Vol per punts a 20 Hz en un sol procés si es dona `route` (incompatible amb `follower:=true`; Fase 28) |

### 1.2 Quatre «idiomes» de comunicació

| Sistema | Qui el parla | Transport | Particularitat crítica |
|---|---|---|---|
| **gz-transport** | Gazebo, mòdul `gz_bridge` de PX4, `ros_gz_bridge`, `ground_truth` | TCP/UDP local | Exigeix `GZ_IP=127.0.0.1` a totes dues bandes; si falta, calla sense error visible |
| **uXRCE-DDS** | PX4 ↔ `MicroXRCEAgent` | UDP port `8888` | Protocol lleuger per a microcontroladors; transporta `px4_msgs` i sincronitza rellotges (`timesync`) |
| **DDS (ROS 2)** | Tots els nodes ROS 2, ponts, KISS-ICP, `MicroXRCEAgent` | Memòria compartida (SHM) / UDP local | Un participant SHM nou pot encallar publicadors actius 260–430 ms (§4.1); el QoS ha de ser compatible |
| **MAVLink** | PX4 ↔ QGroundControl | UDP port `14550` | Enllaç de terra; sense QGC PX4 no arma (`NAV_DLL_ACT=2`) i un silenci > 0,5 s del comandament manual força `Land` |

### 1.3 Diagrama complet de la Fita 5a

```text
  REALITAT / SIMULADOR                           CADENA D'ESTIMACIÓ (CERVELL)                              AUTOPILOT & JUTGES
  ====================                           ============================                              ==================
  Gazebo (x500_lidar3d_0)
   ├── gz-transport ──► ground_truth ──/ground_truth/pose (50 Hz)──────────────────────────┬──────────────► odom_monitor (Jutge 1)
   │                                                                                       ├──────────────► nav_monitor  (Jutge 3)
   │                                                                                       └──────────────► vigilant (Seguretat 20 Hz)
   │                                                                                                            ▲
   └── /lidar3d/points (10 Hz, 184 KB)                                                                          │ /fmu/out/vehicle_local_position_v1
        │                                                                                                       │ /fmu/out/estimator_status_flags
        ├──► ground_filter (anivella amb roll/pitch PX4, talla z ≤ -1.0 m)                                      │ /fmu/out/vehicle_status_v4
        │       └── /lidar3d/points_filtered (10 Hz)                                                            │
        │             └──► lidar_stabilizer (pre-gira amb R_SL de PX4)                                          │
        │                     └── /lidar3d/points_stabilized (10 Hz)                                            │
        │                           └──► kiss_icp_node (voxel 1.0 m)                                            │
        │                                  └── /kiss/odometry (10 Hz)                                           │
        │                                        └──► lidar_stabilizer (desfà R_SL)                             │
        │                                               └── /lidar_odom/odometry (10 Hz)                        │
        │                                                     └──► ev_publisher (ENU→NED, ArrivalClock)         │
        │                                                            └── /fmu/in/vehicle_visual_odometry ───────┴──► PX4 EKF2 (C++)
        │                                                                        │                                       ▲
        └────────────────────────────────────────────────────────────────────────┼──► ev_monitor (Jutge 2: ν, ratio)   │ uXRCE-DDS
                                                                                 │                                       ▼
  Navegació (P27 / P28):                                                         └── /fmu/out/vehicle_odometry (~100 Hz)─► px4_pose (20 Hz)
    - P27: /px4/pose + /depth_camera/points (22,1 Hz) ─► mapper ─► /map ─► planner_node ─► /plan ─► path_follower (20 Hz) ─► /fmu/in/trajectory_setpoint
    - P28: /px4/pose + /vigilant/estat + ruta fixa ─► waypoint_flyer (20 Hz, un sol procés, aterra sol) ────────────────────► /fmu/in/trajectory_setpoint
```

### 1.4 Pressupost de dades i CPU (mesurat)

| Tòpic | Freqüència mesurada | Mida per missatge | Ample de banda | Observació / latència mesurada |
|---|---|---|---|---|
| `/lidar3d/points` | 9,8–10,0 Hz | **184,3 KB** (5.760 × 32 B) | **1,80 MB/s** | 50,7 % retorns a terra; 43,8 % punts verticals a 2 m amb obstacles |
| `/lidar3d/points_filtered` | 10,0 Hz | ~80–100 KB (sense terra) | ~0,9 MB/s | Càlcul del filtre: 1–2 ms/núvol (`p50`) |
| `/lidar3d/points_stabilized` | 10,0 Hz | ~80–100 KB | ~0,9 MB/s | Cost d'estabilització: ~0,6 ms/núvol |
| `/kiss/odometry` i `/lidar_odom/odometry` | 10,0 Hz | ~720 B | 7,2 KB/s | Latència KISS-ICP (`epica`): **p50 5,3 ms**, **p95 6,8 ms** (mitjana 5,4 ms) |
| `/fmu/in/vehicle_visual_odometry` | 10,0 Hz | ~160 B | 1,6 KB/s | Latència mostra→enviament (`ev_publisher`): **p50 6,7–7,2 ms**, **p95 8,4–9,6 ms** |
| `/fmu/out/vehicle_odometry` | ~100 Hz | ~160 B | ~16 KB/s | Base per interpolar a `ev_monitor` i publicar `/px4/pose` (20 Hz) |
| `/depth_camera/points` (només `fita5_nav` / `NAV=1`) | 22,1 Hz (P27 B4) | 7,37 MB | **~163 MB/s** | ~100× més dades que tota la cadena del LiDAR |

**Pressupost de CPU mesurat a terra (Fase 27 `b4`, Ryzen 7 2700X de 16 fils, càrrega ~4):** servidor Gazebo (`ruby`) **169 %**, `mapper` **46 %**, `px4` **38 %**, pont de la càmera **31 %**, `odom_monitor` **23 %**, QGC **23 %**. Compareu-ho amb el cabal del LiDAR (**1,80 MB/s**) enfront de la càmera (**163–210 MB/s**).

### 1.5 QoS: fiabilitat i durabilitat per enllaç

| Tòpic | Reliability | Durability | Motiu tècnic |
|---|---|---|---|
| `/fmu/out/*` i `/fmu/in/*` | `BEST_EFFORT` | `TRANSIENT_LOCAL` | Exigit per `MicroXRCEAgent` / PX4 1.18 per evitar bloquejos a la FMU |
| `/lidar3d/points*` i `/depth_camera/points` | `BEST_EFFORT` | `VOLATILE` | Perfil `SensorDataQoS` compatible amb KISS-ICP; un núvol perdut no es reenvia |
| `/vigilant/estat`, `/map`, `/plan` | `RELIABLE` | `TRANSIENT_LOCAL` | Estat *latched*: qui s'hi subscriu tard rep l'últim valor a l'instant |
| `/px4/pose`, `/kiss/odometry`, `/lidar_odom/odometry` | `RELIABLE` | `VOLATILE` | Fluxos continus a 10–20 Hz consumits en local per nodes ROS 2 |

### 1.6 Tres rellotges, `ArrivalClock` i el retall de `timesync` a PX4

1. **Rellotge de simulació de Gazebo:** `header.stamp` dels núvols `/lidar3d/points` compta els segons des que es va obrir el món (p. ex. `13754 s`). Si el factor de temps real baixa a `0,99`, aquest rellotge deriva **10 ms/s** respecte de la paret.
2. **Rellotge de paret ROS 2:** microsegons Unix de l'ordinador (`system_clock`).
3. **Rellotge intern de PX4:** l'agent XRCE manté l'offset amb ROS via `timesync_status`.

Si enviéssim el segell de Gazebo a PX4, l'EKF2 rebutjaria la mostra a l'instant per estar fora de la finestra `EKF2_DELAY_MAX` (~200 ms). **Solució (`px4_ev.ArrivalClock`):** `ev_publisher` anota l'hora ROS (`now_us`) quan arriba cada núvol cru `/lidar3d/points`, indexada per la tupla `(stamp.sec, stamp.nanosec)` de Gazebo. Quan l'odometria surt de `lidar_stabilizer` (~7 ms després) amb el mateix segell, recupera aquella hora d'arribada i la posa a `timestamp_sample` (al vol `demo`, **3.088/3.088 encerts**, 0 aproximats).

**Mecanisme forense mesurat sobre 10 ulogs (`ANALISI_VOLS_5A.md` §2.3):** el client uXRCE de PX4 (`ucdr/msg.h.em:167-169`) converteix la marca a `t_px4 = min(t_ros − estimated_offset, now_px4)`. En *lockstep* amb Gazebo, el rellotge de PX4 queda endarrerit respecte del host i `timesync` arrossega un desfasament positiu `estimated_offset − observed_offset` entre vols d'una mateixa sessió. Quan aquest error supera la latència de la cadena (**~7 ms**; mesurat `p50 = 6,7–7,2 ms`), PX4 **retalla** `timestamp_sample` a l'hora d'arribada `now_px4`:
- `v1` (`est−obs p50 = −0,43 ms`) → **0,0 % retallades** (delay p50 `5,5 ms`).
- `b7` (`+3,16 ms`) → **0,3 % retallades** (per això l'EKF2 va veure 200 ms quan l'arribada havia saltat a 344 ms).
- `v2c` (`+9,81 ms`), `v2` (`+25,96 ms`), `v2b` (`+31,82 ms`), `b7e` (`+74,88 ms`) → **93,1 % a 100,0 % retallades** (`delay p50 = 0,0 ms`), de manera que l'EKF2 veu **directament l'interval d'arribada (`dt_arr`)**.

---

## 2. La Fita 5a en una línia

$$
\underbrace{5\,760 \text{ punts 3D (10 Hz)}}_{\text{LiDAR } \texttt{lidar3d\_link}}
\xrightarrow{\text{anivellar + tallar } z>-1\text{ m}}
\underbrace{\sim 3\,000 \text{ punts}}_{\text{sense terra}}
\xrightarrow{\text{pre-gir PX4 } R_{SL}}
\underbrace{\text{KISS-ICP (vòxel } 1\text{ m)}}_{\text{latència } 5{,}3\text{ ms}}
\xrightarrow{\text{desfer } R_{SL} \text{ + ancorar}}
\underbrace{\text{ENU}\to\text{NED}}_{\text{ArrivalClock}}
\xrightarrow{\text{EV } (0{,}1\text{ m},\ 2^\circ)}
\underbrace{\text{PX4 EKF2 C++}}_{\text{IMU + baro + EV}}
$$

---

## 3. Les matemàtiques de cada pas

### 3.1 El sensor LiDAR 3D (`models/x500_lidar3d/model.sdf`) i el món

| Magnitud | Valor verificat |
|---|---|
| Tipus / disposició | `gpu_lidar`, **16 capes** verticals ($\pm 15^\circ$, pas $2^\circ$) × **360 rajos** horitzontals ($1^\circ$) = **5.760 punts/escombrada** |
| Abast i soroll | **0,5 – 30,0 m**, resolució 0,01 m, soroll gaussià $\sigma = 0{,}02\text{ m}$ |
| Freqüència nominal / mesurada | **10 Hz** / **9,8–10,0 Hz** |
| Format del missatge | `PointCloud2`, **32 bytes/punt** (`x, y, z` float32 als offsets `0, 4, 8`; `intensity` a `16`; `ring` uint16 a `24`) → **184.320 B/núvol** |
| Posició extrínseca (`T_bl`) | $(0{,}00,\ 0{,}00,\ +0{,}33)\text{ m}$ sobre `base_link`, **sense rotació**, massa $0{,}25\text{ kg}$ |

Un detall físic de l'offset vertical: amb $0{,}33\text{ m}$ sobre el centre de masses, un pitch de $20^\circ$ desplaça el LiDAR $0{,}33 \cdot \sin 20^\circ \approx 11{,}3\text{ cm}$ (calculat) respecte de `base_link`; sense desfer $T_{\text{bl}}$, KISS-ICP atribuiria aquesta translació al centre del dron.

El món és `baylands` + **15 obstacles asimètrics** (98 caixes: murs en T, contenidors, ruïnes, vehicles, un edifici amb llosa a 3,4 m entre pilars separats 4,0 m). Amb aquests obstacles, el **43,8 %** dels rajos toquen parets en els 12 sectors de $30^\circ$; en camp obert, només el **7 %** en 7 sectors.

### 3.2 Els sistemes d'eixos i les matrius de permutació

- **Món:** ROS 2 / Gazebo treballen en **ENU** ($x=\text{Est}, y=\text{Nord}, z=\text{Amunt}$); PX4 treballa en **NED** ($x=\text{Nord}, y=\text{Est}, z=\text{Avall}$).
- **Cos:** ROS 2 / LiDAR treballen en **FLU** ($x=\text{Endavant}, y=\text{Esquerra}, z=\text{Amunt}$); PX4 expressa l'actitud en **FRD** ($x=\text{Endavant}, y=\text{Dreta}, z=\text{Avall}$).

Les dues matrius de canvi de base són involutives ($P^2 = I$):

$$
P_{\text{NED}\leftarrow\text{ENU}} = \begin{pmatrix}0&1&0\\1&0&0\\0&0&-1\end{pmatrix},
\qquad
P_{\text{FLU}\leftarrow\text{FRD}} = \operatorname{diag}(1,-1,-1)
$$

Per a qualsevol posició, rotació i covariància 3×3:

$$
p_{\text{NED}} = P_{\text{NED}\leftarrow\text{ENU}}\, p_{\text{ENU}}, \qquad
R_{\text{NED}\leftarrow\text{FRD}} = P_{\text{NED}\leftarrow\text{ENU}}\, R_{\text{ENU}\leftarrow\text{FLU}}\, P_{\text{FLU}\leftarrow\text{FRD}}, \qquad
C_{\text{NED}} = P_{\text{NED}\leftarrow\text{ENU}}\, C_{\text{ENU}}\, P_{\text{NED}\leftarrow\text{ENU}}^\top
$$

### 3.3 Filtre de terra i anivellament (`ground_filter`)

El terra sempre encaixa amb ell mateix i "enganxa" l'ICP: mesurat a les parades del quadrat de prova, **amb terra 0,5–1,4 m d'error** en 39 m; **sense terra 0,09–0,15 m**. Però no n'hi ha prou amb tallar $z$ en eixos del dron: si el dron a $h = 2{,}3\text{ m}$ inclina el morro $\theta = 10^\circ$, un punt de terra a $d = 20\text{ m}$ endavant queda a l'alçada (calculat):

$$
z_{\text{cos}} = d\sin\theta - h\cos\theta = 20\sin 10^\circ - 2{,}3\cos 10^\circ \approx +1{,}21\text{ m}
$$

Passaria per una paret! Per això `ground_filter` gira primer els punts finits amb el roll i pitch de PX4 ($\phi_{\text{FLU}} = \phi_{\text{FRD}}$, $\theta_{\text{FLU}} = -\theta_{\text{FRD}}$), filtra $z_{\text{anivellat}} > -1{,}0\text{ m}$, i publica els punts originals intactes (conservant `lidar3d_link` i el camp `ring`).

### 3.4 Estabilització d'actitud i mida de vòxel (`lidar_stabilizer` + `voxel_size=1.0`)

En girs sobre si mateix, l'ICP punt a punt pateix dues patologies combinades (*Diari §11*):
1. La predicció de velocitat constant de KISS-ICP falla quan el dron accelera/frena un gir angular (fins a 185°/s sense rampa, 30°/s amb rampa).
2. Un LiDAR de 16×360 té separació horitzontal d'$1^\circ$. Quan el mapa té vòxels fins, els punts nous entre escombrades cauen entre rajos vells i l'ICP "enganxa" la rotació a la graella de rajos (mesurat en girs, ≥ 3 execucions): **+76°** d'error amb vòxel `0,15 m`, **−6,4°** amb `0,3 m`, **−4,9°** amb `0,5 m`, i **≤ 0,34° / 0,05 m** amb **`1,0 m`**. (KISS-ICP no és determinista en paral·lelisme TBB: un mateix rosbag pot donar 0,15 o 0,39 m, per això les mesures es repeteixen.)

Solució en dues capes:
- **Pre-estabilització:** $p_S = R_{SL}\, p_L$ amb l'actitud de PX4 en l'instant del núvol, i després de KISS-ICP $T_{\text{odom}\leftarrow L} = T_{\text{kiss}} \cdot [R_{SL} \mid 0]$. Si no arriba actitud recent ($> 0{,}5\text{ s}$), el núvol **es descarta** (un sol núvol mal girat entra al mapa a 44° i hi queda per sempre, *Diari §12*).
- **Vòxel d'1,0 m:** amb ≈ 1 punt cada 0,5 m al mapa (3–6° angulars a 5–10 m), l'ICP deixa de veure els rajos d'$1^\circ$ i encaixa només la geometria real dels obstacles.

### 3.5 Ancoratge i offset del LiDAR (`ev_publisher` / `px4_ev.py`)

KISS-ICP neix a $(0,0,0)$ al seu marc local. La cadena rígida per passar al marc `map` del dron (`base_link`) és:

$$
T_{\text{map}\leftarrow\text{odom}} = T_{\text{map}\leftarrow\text{body,ref}} \cdot T_{\text{bl}} \cdot T_{\text{kiss,ref}}^{-1}, \qquad
T_{\text{map}\leftarrow\text{body}}(t) = T_{\text{map}\leftarrow\text{odom}} \cdot T_{\text{kiss}}(t) \cdot T_{\text{bl}}^{-1}
$$

`ev_publisher` desfà primer $T_{\text{bl}}$, fa **un únic ancoratge** en translació a la primera posició vàlida de l'EKF2 (sense ancorar el rumb: vegeu §4.3), passa a NED i envia incerteses fixes: $\sigma_{xy} = 0{,}1\text{ m}$, $\sigma_z = 1{,}0\text{ m}$ i $\sigma_\psi = 2{,}0^\circ$ (KISS-ICP publica sempre 0,1, que no reflecteix el soroll real).

### 3.6 Fusió a l'EKF2, portes d'innovació i el bug del magnetòmetre de 22°

Configurem `EKF2_EV_CTRL=9` (bit 0 = posició horitzontal, bit 3 = yaw; no fusionem $z$ de la visió perquè sense terra KISS-ICP perd l'alçada, que ve del baròmetre `EKF2_HGT_REF=0`). L'EKF2 i el jutge `ev_monitor` avaluen cada mesura amb la innovació $\nu = \text{mesura} - \text{predicció}$, la variància efectiva $S = \max(\sigma_{\text{msg}}^2, \sigma_{\text{param}}^2, 0{,}01^2) + \sigma_{\text{EKF2}}^2$ i el **test ratio**:

$$
\text{test\_ratio} = \frac{\nu^2}{g^2 \cdot S}, \qquad g_{\text{pos}} = 5{,}0\ (\texttt{EKF2\_EVP\_GATE}), \quad g_{\text{yaw}} = 2{,}6\ (\texttt{EKF2\_HDG\_GATE})
$$

Si $\text{test\_ratio} > 1{,}0$, PX4 rebutja la mesura. Al vol `q4` (amb GPS actiu per auditar), `odom_monitor` marcava 0,030 m RMS però `ev_monitor` veia **490/947 rebutjades (51,7 %)** i innovacions fins a **1,891 m**. L'ajust de **Procrustes 2D** va revelar un gir pur de **−21,95°**: el magnetòmetre de Gazebo tenia declinació **−18,2°** mentre PX4 aplicava **+12,76°** del model mundial (**31° de discrepància**, *Diari §15*). En passar a `SIM_GZ_EN_MAG=0` + `SENS_EN_MAGSIM=1`:

| Mètrica (`ev_monitor`) | Vol `q4` (abans, amb GPS) | Vol `q5` (després, amb GPS) | Vol `epica` (després, **sense GPS**) |
|---|---|---|---|
| Gir del marc EV→EKF2 (Procrustes 2D) | **−21,95°** (RMS 1,238 → 0,082 m) | **−1,3°** centrat (−1,02° $t=0$) | **−0,1°** |
| Innovació axial \|màx\| (norma 2D màx) | 1,891 m (2,279 m) | 0,271 m (0,284 m) | **0,171 m** (0,195 m) |
| Yaw RMS / màx (`ev_monitor`) | 7,36° / 10,84° | 0,82° / 1,57° | **0,30° / 1,25°** |
| *Test ratio* posició p95 / màx (llindar 1,0) | **5,863 / 6,622** | **0,068 / 0,138** | **0,016 / 0,098** |
| Mesures rebutjades (> 1,0) | **490 / 947 (51,7 %)** | **0 / 959 (0,0 %)** | **0 / 1.629 (0,0 %)** |

*(Avís mesurat a §27: en girs ràpids `ev_monitor` exagera el test ratio de yaw perquè agafa el veí més proper en lloc d'interpolar l'angle: real `0,066` quan ell calculava `0,86`.)*

### 3.7 El `vigilant` i `px4_pose` (Fase 27)

- **`vigilant` (20 Hz, `vigilant_core.py`):** màquina d'estats `ESPERANT → PREPARAT → VIGILANT → ALARMA`. Fixa el desplaçament realitat−PX4 **només amb el dron desarmat**; dispara `ALARMA` (`LAND` cada 2 s) amb 1,0 s de persistència si: (1) error xy $> 1{,}0\text{ m}$ o `xy_valid=False`, (2) `|error z| > 0,5 m`, (3) `cs_ev_pos`/`cs_ev_yaw` cauen o `cs_gnss_pos` puja, o (4) dades de realitat/PX4 velles $> 1{,}0\text{ s}$ («vigilant cec», *Diari §20*). Tant `path_follower` com `waypoint_flyer` no armen si `/vigilant/estat` no és `PREPARAT`.
- **`px4_pose` (20 Hz):** converteix `/fmu/out/vehicle_odometry` (~100 Hz, NED) a `/px4/pose` (`PoseWithCovarianceStamped`, ENU). Regla crítica: PX4 marca una variància desconeguda amb `NaN`, però `NaN > llindar` avalua `False`! Per això `px4_pose` substitueix `NaN` per **`1e6 m²`** ($\sigma = 1\text{ km}$). A terra sense GPS, mesurat: $\sigma_{xy} = 0{,}040\text{ m}$, $\sigma_{\text{yaw}} = 0{,}53^\circ$.

### 3.8 `waypoints.py` i `waypoint_flyer` (Fase 28): un sol procés per a tota la ruta

- **Problema (§24, mesurat):** a `b6` cada punt de la ruta obria un procés `offboard_test` nou; cada relleu deixava fins a **1.036 ms** sense *setpoints* a l'ulog (superant `COM_OF_LOSS_T` = 1.000 ms), i nous participants DDS encallaven la visió (§25).
- **Solució:** mòdul pur `waypoints.py` (`parse_waypoints`, `check_waypoints`, `RouteTracker`; 28 tests nous, **230 tests en total**) + node `waypoint_flyer` (20 Hz, `start_delay` 45 s, espera `/vigilant/estat == PREPARAT`, aterra sol) dins del mateix `ros2 launch`.
- **Resultat mesurat:** setpoints màx **101–152 ms** (límit 300 ms), visió arribada màx **109,9–123,8 ms** dins l'armat, 0 failsafes, 0 rebutjades.

---

## 4. Quatre troballes que només es veuen mesurant (anàlisi forense 5a)

### 4.1 Un procés nou encalla la visió: resolució forense de `b4` (§22) i artefacte `+5,6 s`

Dos vols (`b7`, `b7c`) i la prova `b4` van patir forats de visió de 197–396 ms. Primer es van fer **80 arrencades controlades** a terra imitant un procés de vol:

| Prova a terra | Processos nous | Forats > 150 ms mesurats |
|---|---|---|
| Cap procés nou, 299 s | 0 | **0** |
| 40 processos ROS 2 normals | 40 | **6** (260–430 ms), en 4 arrencades (**10 %**) |
| 40 processos sense memòria compartida (només UDP) | 40 | **0** |

Un participant DDS nou que es connecta per **memòria compartida** (Fast DDS SHM, transport per defecte local) bloqueja 0,3–0,4 s els nodes que ja publicaven.

**Resolució forense de `b4` (`ANALISI_VOLS_5A.md` §2.2):** als logs `/root/.ros/log/` de `b4` (amb `depth_points_bridge` + `mapper` + `planner_node` encesos), s'ha demostrat que durant `t = +30,2 s .. +59,3 s` es van llançar **5 processos CLI ROS 2 nous** cada 7,3 s (`python3_69935..70010`):
- **Forat #1 (`197 ms`):** 2,4–4,4 s després de néixer `python3_69935`, KISS-ICP salta de `7,0 → 308,9 ms` i `ev_publisher` descarta 1 mostra (`> 300 ms`).
- **Forat #2 (`396 ms`):** 2,6–4,6 s després de néixer `python3_69992`, `lidar3d_bridge` (SHM) reté 3 núvols ~300 ms i els allibera en ràfega; `ev_publisher` té latència interna ≤ 16 ms, però `ev_monitor` mesura un salt de **396 ms** entre mostres.
- **Règim estable (`t = 60..180 s`, 120 s sense processos nous i el `mapper` encès):** **0 forats > 116 ms** (`103–116 ms`). Per tant, la causa no era la càrrega del `mapper`, sinó exactament el mateix bloqueig SHM dels processos nous.

**Artefacte sistemàtic post-aterratge (`+5,6 s`, 6/6 vols):** en tots 6 vols nets (`v1`, `v2`, `v2b`, `v2c`, `b7d`, `b7e`), `ev_monitor` imprimia `RESUM TOTAL: interval màx 192,8–205,6 ms`. L'anàlisi temporal exacta demostra que durant tot el tram armat (`[ESCALFAMENT − 5 s .. ATERRAT]`) el màxim real va ser **109,9–133,5 ms** (CSV) i **110,2–124,0 ms** (ulog). El salt de **~200 ms** passa sistemàticament **`+5,61` a `+6,02 s` després d'`ATERRAT`** (dron desarmat a terra), quan `vol_sense_gps.sh` / `vol_nav_sense_gps.sh` executen `gz model -m x500_lidar3d_0 -p`!

### 4.2 Efecte sòl baromètric (`EKF2_GND_EFF_DZ=0` en simulació vs rangefinder 1D a 5c)

Al vol `b7c`, PX4 creia volar a **1,98 m** quan el dron era a **0,47 m** del terra (*Diari §26*). La causa era la zona morta d'efecte sòl de l'EKF2 (`EKF2_GND_EFF_DZ = 4,0 m` per defecte): durant 10 s després de l'enlairament, PX4 ignora les mesures del baròmetre que farien baixar l'estimació d'alçada. En un dron real, aquesta zona morta compensa la sobrepressió de l'aire de les hèlices rebotant contra el terra; **Gazebo no simula aquest efecte aerodinàmic**, de manera que la zona morta només amagava derives reals de pressió/acceleròmetre.

Posant `EKF2_GND_EFF_DZ = 0` en simulació (i afegint la vigilància d'alçada `< 0,5 m` al `vigilant`), l'error màx d'alçada mesurat va caure a **0,037–0,166 m** a `v1`–`v2c` (i **0,28 m** a `odom_epica`). En un dron real —i tal com queda dissenyat per a la **Fita 5c** a `PLA_FITA_5C.md`— `EKF2_GND_EFF_DZ = 0` no seria vàlid sense perdre la protecció contra l'efecte sòl real: la solució genuïna és un **altímetre làser 1D cap avall** (*rangefinder*, `EKF2_RNG_CTRL=1`) recuperant `EKF2_GND_EFF_DZ = 4,0`.

### 4.3 Caracterització estadística del rumb inicial sense GPS (§26)

Com que el marc de la visió neix amb el rumb magnètic inicial de PX4 i no s'ancora en yaw, qualsevol error inicial $\delta\psi_0$ gira tota la trajectòria un angle constant: $\text{error}_{xy} \approx d\sin(\delta\psi_0)$ (calculat: a `9,7 m`, `0,07 m` amb `0,4°` i `0,25 m` amb `1,5°`).

Després de resoldre el biaix de 22° amb `SENS_EN_MAGSIM=1`, s'han analitzat **9 sessions pre-EV a terra (només magnetòmetre, descartant els primers 15 s)** totalitzant **10.547 s (2,93 h)**, incloses dues sèries estacionàries contínues consecutives (`18_39_18.ulg` + `20_04_19.ulg` = **9.295 s ≈ 155 min continus**):

- **Distribució global (10.547 s, mesurada):** mitjana **`+0,29°`**, **$\sigma = 0{,}44^\circ$**, **RMS = `0,52°`**, rang **`[−1,99°, +1,69°]`**.
- **Autocorrelació sobre 154,9 min continus (mesurada):** $r(10\text{ s}) = +0{,}915$, $r(60\text{ s}) = +0{,}700$, $r(300\text{ s}) = +0{,}542$, $r(600\text{ s}) = +0{,}314$, $r(900\text{ s}) = +0{,}088$ → **temps d'autocorrelació $\tau \approx 5\text{–}6\text{ min}$**. No és soroll blanc ràpid, sinó el passeig aleatori lent dels estats de biaix magnètic de l'EKF2 quan el dron és quiet.
- **Refutació de la mitjana curta a terra (calculat sobre la sèrie de 155 min):** fer una mitjana mòbil $W$ abans d'ancorar només redueix l'RMS de **`0,504°`** (instantani) a **`0,484°` (`−4,0 %`)** amb `W = 60 s` i **`0,474°` (`−6,0 %`)** amb `W = 120 s` (i calen 600 s per baixar a `0,440°`, `−12,7 %`).

**Descomposició Procrustes 2D dels 6 vols (`ANALISI_VOLS_5A.md` §4.3):**

| Vol | `dyaw_NED` armat inici / mitjà | `odom_monitor` (KISS) xy màx / RMS | `vigilant` real xy màx / RMS | Gir Procrustes PX4→GT (NED) | `vigilant` **sense gir fix** xy màx / RMS | % atribuïble al gir (màx / RMS) |
|---|---|---|---|---|---|---|
| `v1` | `+0,49°` / `+0,56°` | 0,107 / 0,045 m | **0,149 / 0,060 m** | `+1,02°` | 0,135 / 0,055 m | 10 % / 9 % |
| `v2` | **`+0,30°`** / `+0,72°` | 0,284 / 0,092 m | **0,369 / 0,124 m** ❌ | **`+1,04°`** | **0,268 / 0,088 m** ✅ | **27 % / 30 %** |
| `v2b` | **`+0,56°`** / `+0,75°` | 0,240 / 0,074 m | **0,315 / 0,116 m** ❌ | **`+1,04°`** | **0,213 / 0,076 m** ✅ | **32 % / 35 %** |
| `v2c` | **`−0,06°`** / `+0,14°` | 0,248 / 0,081 m | **0,235 / 0,083 m** ✅ | **`+0,32°`** | 0,203 / 0,078 m | 13 % / 5 % |
| `b7d` | `+0,43°` / `+0,43°` | 0,099 / 0,049 m | **0,162 / 0,092 m** ✅ | `+0,66°` | **0,083 / 0,044 m** | **49 % / 52 %** |
| `b7e` | `+0,04°` / `−0,07°` | 0,171 / 0,074 m | **0,194 / 0,082 m** ✅ | **`−0,01°`** | 0,195 / 0,082 m | 0 % / 0 % |

*(Nota de signe: en ENU $\psi_{\text{ENU}} = 90^\circ - \psi_{\text{NED}}$, per això el `dyaw` ENU reportat als resums de `v2`, `v2b` i `v2c` era `−0,3°`, `−0,5°` i `0,0°`, de signe oposat al `dyaw_NED`.)*

A `v2`, `v2b` i `v2c`, KISS-ICP s'ha comportat gairebé idènticament (`0,074–0,092 m` RMS). La diferència entre fallar el criteri 6 (`v2`/`v2b`) i passar (`v2c`) és únicament la suma del signe del rumb inicial amb el biaix residual de KISS-ICP al tram sud (`+1,04°` nets vs `+0,32°`). A la **Fita 5b** el dron arrenca amb GPS sa (el moviment inicial alinea el rumb abans de l'atac); a la **Fita 5c** s'assumeix com a limitació física real de la brúixola (±1°) coberta pel marge d'inflat.

### 4.4 Proposta de millora d'`ev_monitor` (pendent d'aplicar)

A partir de les dades del §4.1 i §1.6, `ANALISI_VOLS_5A.md` §3 deixa preparada una millora en 4 punts per a `ev_monitor` (sense aplicar-la a la 5a): (1) mesurar i alertar sobre l'interval d'**arribada** `gap_arr_max`, (2) separar `RESUM ARMAT` de `RESUM TOTAL` subscrivint `vehicle_status_v4` per excloure el `gz model -p` post-aterratge, (3) afegir `t_env_us` i `armat` al CSV mantenint els 3 flags com a últimes columnes, i (4) interpolar angularment el yaw de l'EKF2 a `ev_check` per eliminar l'exageració en girs ràpids (§27).

---

## 5. Tots els vols de la Fita 5a (taula completa de jutges)

| Vol | Què | Punts · aterra | Vigilant xy màx / RMS | Alçada màx | Setpoints màx † | Visió arribada CSV / ulog | Mín. superfície | Failsafes / reb. † | Veredicte |
|---|---|---|---|---|---|---|---|---|---|
| `p27_hover2` | hover 60 s | — | 0,076 / 0,036 m | — | — | 110 ms (CSV) | — | 0 / 0 | bo |
| `demo` (P26) | Ruta E (43 m, 8 punts) | 8/8 | 0,157 m màx | — | — | 115 ms (CSV) | 1,22 m | 0 / 0 | bo |
| `epica` | Ruta E (`fita5_nav`, 8 punts) | 8/8 | 0,328 / 0,140 m | — | — | 223,1 ms (p99 107,6) | 1,37 m | 0 / 0 | bo (pre-P27/28) |
| `b6` | Ruta E amb mapa i A* engegats | 8/8 | 0,199 / 0,062 m | — | **1.036 ms** (relleu) | 124 ms (CSV) | — | — | §24 (resolt al P28) |
| `b7` | `path_follower` vola sol a `(5,0, 8,3)` | 1/1 · sol | 0,191 / 0,072 m | — | — | **344,0** / 199,4 ms | 1,05 m | — | no passa (§25) |
| `b7c` | repetició | 1/1 · sol | **0,334 / 0,206 m** | Δ **1,51 m** *(calculat: 1,98 vs 0,47 m)* | — | **368,0 / 368,0 ms** | 1,07 m | — | no passa (§25, §26) |
| `b7d` | amb `EKF2_GND_EFF_DZ=0` i correccions | 1/1 · sol | 0,162 / 0,092 m | < 0,5 m | — | **125,2 / 124,0 ms** | 1,04 m | 0 / 0 | **passa (8/8 + alçada)** |
| `b7_torn` | tornada a l'origen | 1/1 · sol | 0,139 / 0,075 m | < 0,5 m | — | 112 ms armat (**377 ms** 0,9 s pre-armat) | 1,07 m | — | no passa (§28) |
| `b7e` | `path_follower` dins del launch | 1/1 · sol | 0,194 / 0,082 m | < 0,5 m | — | **133,5 / 116,0 ms** | 1,10 m | 0 / 0 | **passa (8/8 + alçada)** |
| **`v1`** (P28) | `waypoint_flyer`, 3 punts (`SPEED=1.0`) | 3/3 · sol | **0,149 / 0,060 m** | **0,037 m** | **101 ms** | **109,9 / 110,2 ms** | 3,83 m | 0 / 0 | **PASSA (10/10)** |
| **`v2`** (P28) | `waypoint_flyer`, Ruta E (`NAV=1 RVIZ=1`) | 8/8 · sol | **0,369 / 0,124 m** | 0,166 m | 152 ms | **123,8 / 112,0 ms** | 1,35 m | 0 / 0 | 9/10 (criteri 6: §26) |
| **`v2b`** (P28) | repetició Ruta E (`dyaw` −0,5° ENU) | 8/8 · sol | **0,315 / 0,116 m** | 0,130 m | 104 ms | **121,7 / 116,0 ms** | 1,43 m | 0 / 0 | 9/10 (criteri 6: §26) |
| **`v2c`** (P28) | sim nova Ruta E (`dyaw` 0,0° ENU) | 8/8 · sol | **0,235 / 0,083 m** | 0,082 m | **104 ms** | **123,0 / 120,0 ms** | 1,51 m | 0 / 0 | **PASSA (10/10)** |

*(† Fonts verificades: punts, aterratge, vigilant, alçada, mínim a superfície i visió d'arribada dins l'armat provenen dels CSV/logs de vol; setpoints fins a `LAND`, failsafes, mesures rebutjades i visió ulog provenen dels fitxers `.ulg` de PX4.)*

**Els 10 criteris de tancament de la Fita 5a (`PLA_PROMPT_28.md` §4):**
1. No arma sense `/vigilant/estat == PREPARAT`.
2. Tots els punts assolits (`≤ 0,2 m` en PX4 i `≤ 0,30 m` en realitat).
3. Aterratge autònom i desarmat (`ATERRAT`).
4. Distància real a superfície d'obstacles `≥ 0,60 m`.
5. `0` failsafes i `0` mesures EV rebutjades; interval màx de visió dins l'armat `< 300 ms`.
6. Error global `vigilant` xy màx `≤ 0,30 m` i RMS `≤ 0,10 m`.
7. Error d'alçada `< 0,50 m`.
8. Interval màx de *setpoints* fins a `LAND` `< 300 ms` a l'ulog.
9. Velocitat `≤ 1,3 m/s`.
10. Cap procés ROS 2 / CLI nou entre 5 s abans d'armar i després de desarmar.

---

## 6. Què és realista i què no

- **Realista:** l'arquitectura (odometria LiDAR + EKF2 de l'autopilot en acoblament feble), les portes i regles reals de l'EKF2 de PX4 1.18, els failsafes reals de manca de GPS (`NAV_RCL_ACT=2`, absència d'Hold/RTL), el límit físic del LiDAR en camp obert i pla (**3,7–4,8 m d'error** en 39 m amb només 7 % de rajos verticals, mesurat), i la dispersió de la brúixola a terra (±0,5° RMS, $\tau \approx 5\text{–}6\text{ min}$).
- **No realista:** l'apagada del GPS és lògica (`SIM_GPS_USED=3`, sense ràdio RF ni *multipath*); el `gpu_lidar` no té *motion skew* dins l'escombrada (`data.deskew:=False`), pols ni pluja; Gazebo no simula l'efecte sòl aerodinàmic sobre el baròmetre (per això `EKF2_GND_EFF_DZ=0` només serveix en simulació, mentre en un dron real cal un rangefinder 1D); tot corre en un PC compartit amb el simulador; i els jutges usen `/ground_truth/pose`, que un dron real no té.
- **Frase honesta:** *"implementa els mateixos principis d'estimació, supervisió i seguretat que els sistemes actuals de navegació sense GPS, en simulació"*.

---

## 7. Paràmetres clau de la Fita 5a (`scripts/px4_sense_gps.env` i nodes)

| Paràmetre | Valor | Component | Motiu (mesurat / verificat) |
|---|---|---|---|
| `z_min` | `-1.0 m` | `ground_filter` | Tallar terra un cop anivellat; evita 0,5–1,4 m d'error d'ancoratge al terra |
| `voxel_size` | `1.0 m` | `kiss_icp_node` | Evita enganxar-se a la graella de rajos d'$1^\circ$ en girs (de −6,4° a ≤ 0,34°) |
| `max_range` / `min_range` | `30.0 / 0.5 m` | `kiss_icp_node` | Abast útil del model; amb `voxel_size=1.0`, el biaix dels arbres llunyans desapareix |
| `data.deskew` | `False` | `kiss_icp_node` | `gpu_lidar` captura l'escombrada instantània; activar *deskew* sense timestamps per punt perjudicaria |
| `pos_std` / `yaw_std_deg` / `z_std` | `0.1 m / 2.0° / 1.0 m` | `ev_publisher` | Reflecteix el soroll real i evita que PX4 confiï massa en la $z$ del LiDAR |
| `EKF2_EV_CTRL` | `9` (bits 0 + 3) | PX4 EKF2 | Fusiona posició XY + yaw de la visió; deixa $z$ al baròmetre i velocitat a la IMU |
| `EKF2_HGT_REF` | `0` | PX4 EKF2 | Alçada de referència del baròmetre |
| `EKF2_GND_EFF_DZ` | `0` | PX4 EKF2 | Sense zona morta d'efecte sòl en simulació (§4.2; a 5c torna a `4.0` amb rangefinder) |
| `SIM_GPS_USED` / `SENS_EN_MAGSIM` | `3` / `1` | PX4 SITL | Receptor sense fix sense apagar el *ground truth* per al magnetòmetre coherent |
| `limit_m` / `max_edat_s` | `1.0 m` / `1.0 s` | `vigilant` | Talla abans de col·lidir amb marge i impedeix volar amb el vigilant cec |

---

## 8. Trampes reals d'aquesta fita

1. **Rellotges incompatibles:** no passar mai el `stamp` de Gazebo com a `timestamp_sample` a PX4 (`ArrivalClock` ho resol; §1.6).
2. **Dades dolentes al mapa SLAM:** dos núvols sense estabilitzar entren al mapa de KISS-ICP girats 44° i hi queden per sempre (*Diari §12*); val més descartar que contaminar.
3. **Relleu d'`offboard_test` (RESOLT a la Fase 28):** encara amb relleu «sense buit» es van mesurar 1.036 ms sense setpoints (§24). Solució: un sol procés `waypoint_flyer` per a tota la ruta (101–152 ms mesurats).
4. **Processos nous amb el dron a l'aire (RESOLT):** cap `ros2 ...`, `px4-*` ni script nou entre 5 s abans d'armar i després de desarmar (§22, §25, §28).
5. **Nodes i ponts orfes:** un segon `parameter_bridge` duplica la freqüència a 20 Hz; un `trap EXIT` sense `HUP INT TERM` deixa `gz sim -s` viu (*Diari §4, §14, §18*).
6. **Client uXRCE de PX4 (§23, obert):** s'ha vist caure 2 cops als 11 s amb l'agent DDS de > 30 h; arrencar sempre agent i simulació nets abans de volar.
7. **QGC com a punt únic de fallada (§19, §21):** tancar Brave durant els vols; si QGC s'encalla > 0,5 s, PX4 aterra on sigui.

---

## 9. Experiments recomanats

1. **Treure el filtre de terra:** `ros2 launch drone_slam_nav fita5.launch.py ground_filter:=false` i mesurar l'error a les parades amb `odom_monitor` (predicció: salta de ~0,1 m a 0,5–1,4 m).
2. **Baixar la mida de vòxel en girs:** reproduir un rosbag amb `live:=false voxel_size:=0.3` i comprovar el salt de yaw per l'enganxament a la graella de rajos.
3. **Inspeccionar els intervals d'arribada d'un vol:** obrir `vols_fita5/ev_v2c.csv` amb NumPy i calcular `np.diff(arribada_us)/1000.0` dins del tram armat enfront del salt post-aterratge a `+5,6 s` (`~202 ms`).
4. **Calcular l'efecte del rumb inicial:** avaluar $d\cdot\sin(\theta)$ per a $\theta = 0{,}5^\circ,\ 1{,}0^\circ,\ 1{,}5^\circ$ a $d = 8{,}55\text{ m}$ (`v2`) i comparar-ho amb la descomposició Procrustes del §4.3.
