> **Idioma:** [English](../TECHNICAL_TEASER.md) | **Català**

# Teaser Tècnic per a Atlas — Dron Autònom en Entorns Degradats (SLAM, Navegació 3D i Resiliència Sense GPS)

> **Autor:** Jofre Lázaro · **Stack:** Ubuntu 24.04 · ROS 2 Jazzy · Gazebo Harmonic 8.15 · PX4 Autopilot `release/1.18` (C++) · Micro-XRCE-DDS v2.4.3 · KISS-ICP v1.3.0
> **Verificació:** 610 tests unitaris (0 fallades), 63 entrades al [`DIARI_ERRORS.md`](../../docs/ca/DIARI_ERRORS.md), separació estricta *Realitat / Cervell / Jutge* i vols validats amb mètriques mesurades contra *ground truth*.

---

## 0. Punt de partida: del prototip `codi_a_transformar.txt` a una pila de vol real

El projecte va néixer d'un únic script monolític de 516 línies en Python/NumPy/Matplotlib pensat per a Jupyter (`codi_a_transformar.txt`):
- Simulava un robot mòbil 2D amb rodes dins una graella de $10 \times 10\text{ m}$ ($0{,}1\text{ m/cel·la}$).
- Combinava un **EKF 2D** ($\mu = [x, y, \theta]^\top$) contra balises puntuals, un **mapa d'ocupació 2D** en *log-odds* i un **planificador A\*** 8-connectat executats síncronament en un sol bucle.
- En auditar-lo es van detectar i corregir 3 errors estructurals: un bucle infinit a A\* quan no hi havia ruta, tractar el desconegut ($p = 0{,}5$) com a mur, i *data leakage* als Jacobians de l'EKF (avaluats amb la orientació real en lloc de l'estimada $\mu_2$).

**Què canvia en passar a un dron 6-DoF en temps real?**
1. Dinàmica 3D real amb gravetat, inèrcia, *roll/pitch* i control de motors dins l'autopilot **PX4 SITL** sobre un quadrotor `x500` (~2 kg).
2. Execució distribuïda en **20–21 processos** (nodes ROS 2 asíncrons, múltiples rellotges, QoS `BEST_EFFORT`/`TRANSIENT_LOCAL`, latències reals).
3. **Arquitectura en 3 capes aïllades:** *Realitat* (Gazebo/sensors) $\rightarrow$ *Cervell* (mai no llegeix `/ground_truth`) $\rightarrow$ *Jutge* (mesura error real, distància a obstacles i coherència estadística).

---

## 1. Fita 1 — Control Offboard, Marcs ENU/NED i Nucli Algorísmic

- **Captura:** [`01_fita1_gazebo_baylands_x500.png`](../01_fita1_gazebo_baylands_x500.png) — Quadrotor `x500_depth_0` al món `baylands` dins Gazebo Harmonic connectat a PX4 i QGroundControl.
- **Matemàtiques:** Conversió explícita i aïllada entre el marc **ENU** (ROS 2/Gazebo: X=Est, Y=Nord, Z=Amunt) i **NED** (PX4: X=Nord, Y=Est, Z=Avall):
  $$(x, y, z)_{\text{NED}} = (y, x, -z)_{\text{ENU}}, \qquad \psi_{\text{NED}} = \operatorname{wrap}\!\left(\frac{\pi}{2} - \psi_{\text{ENU}}\right)$$
- **Com funcionen els programes:** `Gazebo` $\leftrightarrow$ `PX4 SITL` $\leftrightarrow$ `MicroXRCEAgent` (UDP 8888) $\leftrightarrow$ node ROS 2 Offboard que publica `OffboardControlMode` i `TrajectorySetpoint` a 10–20 Hz en NED.
- **Relació amb `codi_a_transformar.txt`:** El monòlit es descompon en mòduls purs testejats (`frames.py`, `ekf.py`, `grid_map.py`, `planner.py` amb `heapq` $O(N\log N)$) i es valida el control real del dron.
- **Xifres mesurades:** Vol validat a $(3{,}0,\ 2{,}0,\ 2{,}0)\text{ m}$ ENU; Jacobians verificats numèricament a $< 10^{-5}$; convergència EKF $< 0{,}10\text{ m}$ des de $\Sigma_0 = 500 I$.
- **Pas al món real:** El pont uXRCE-DDS, les conversions ENU$\leftrightarrow$NED i la màquina d'estats Offboard són **100 % idèntics** en una Pixhawk real (només canvia UDP localhost per UART/Ethernet).

---

## 2. Fita 2 — Localització EKF 2D, Separació Realitat/Cervell i Coherència NEES

- **Captures:**
  - [`02_fita2_gazebo_balises.png`](../02_fita2_gazebo_balises.png) — Dron `x500_depth_0` envoltat de 4 balises cilíndriques a $(\pm 6, \pm 6)\text{ m}$.
  - [`02_fita2_rviz_ekf.png`](../02_fita2_rviz_ekf.png) — RViz2 mostrant les 4 balises, la pose real (verda) i la pose estimada per l'EKF (blava) superposades.
- **Matemàtiques:**
  - Predicció EKF a 10 Hz amb soroll de procés *random walk* $R_t = \operatorname{diag}(q_{xy}^2, q_{xy}^2, q_\theta^2)\Delta t$:
    $$\bar{\Sigma}_t = G_t \Sigma_{t-1} G_t^\top + V_t M_t V_t^\top + R_t$$
  - Correcció *range-bearing* $(r, \varphi)$ a 5 Hz ($\sigma_r = 0{,}05\text{ m}$, $\sigma_\varphi = 1^\circ$). Adaptat a dinàmica de dron (inversió d'odometria si $|\delta_{\text{rot1}}| > 90^\circ$ i ús d'increments de *yaw* per evitar el biaix inicial del magnetòmetre).
  - **Coherència estadística (jutge):** $\text{NEES}_t = e_t^\top \Sigma_t^{-1} e_t \sim \chi^2_3$ (valor esperat $3{,}0$; 95 % sota $7{,}815$).
- **Com funcionen els programes:** `ground_truth` (50 Hz) $\rightarrow$ `beacon_sensor` (5 Hz, afegeix soroll) $\rightarrow$ `ekf_node` (llegeix PX4 + balises, mai *ground truth*, publica `/ekf/pose` a 15 Hz) $\rightarrow$ `ekf_monitor` (jutge).
- **Relació amb `codi_a_transformar.txt`:** Executa en temps real el `ekf.py` original (corregit i adaptat a quadrotor), ara sobre un dron físic en vol i sense *data leakage*.
- **Xifres mesurades:** Error **RMS xy 3,7 cm**, **RMS yaw 0,43°**, **NEES mitjà 2,87** (**95,4 %** dins l'interval de confiança del 95 %).

---

## 3. Fites 3 i 4 — Mapa d'Ocupació 2D amb Càmera de Profunditat i Navegació Autònoma A\*

- **Captura:** [`04_fita4_rviz_astar_2d.png`](../04_fita4_rviz_astar_2d.png) — Vol autònom real (objectiu `(8,5, 8,5)` darrere la columna `[0] beacon_0` en un mapa inicialment buit): es veu el mapa 2D blanc (lliure), l'arc negre de la columna detectat per la càmera de profunditat i les trajectòries real (verda) i EKF (blava) vorejant l'obstacle amb marge de seguretat.
- **Matemàtiques:**
  - **Projecció 2.5D anivellada (`depth_scan.py`):** s'aplica l'extrínseca càmera$\rightarrow$cos i es compensa *roll/pitch* de PX4 ($p_{\text{aniv}} = R_y(\theta) R_x(\phi) p_{\text{cos}}$) per evitar que el terra aparegui com un mur en inclinar-se. Es projecta la franja $z \in [-0{,}5, +0{,}5]\text{ m}$ en **140 rajos** de $0{,}5^\circ$ (abast 0,3–8,0 m).
  - **Mapa en log-odds (`grid_map.py`):** $l = \ln\frac{p}{1-p} \in [-10, +10]$ ($+1{,}73$ impacte, $-1{,}73$ lliure).
  - **Inflat + A\* + *pure-pursuit*:** dilatació morfològica de radi **$r = 0{,}90\text{ m}$** (radi del dron fins a punta d'hèlix = $0{,}386\text{ m}$ + marge d'obstacle mig vist), A\* 8-veïns amb cost $c = d(1 + 5p)$, simplificació *string-pulling* (Amanatides-Woo) i regla de seguretat **`clear_ahead = 2,0 m`** (no entra mai al desconegut, compensant fins a ~3 s de retard percepció$\rightarrow$planificador).
- **Com funcionen els programes:** `/depth_camera/points` (640×480 a 29 Hz $\approx$ 210 MB/s) $\rightarrow$ `mapper` (2 Hz, publica `/map` 300×300 a 1 Hz) $\rightarrow$ `planner_node` (1 Hz, `/map_inflated` + `/plan`) $\rightarrow$ `path_follower` (20 Hz Offboard) + `nav_monitor` (jutge).
- **Relació amb `codi_a_transformar.txt`:** Reutilitza directament `GridMap2D` i `A_star` del codi original, ara alimentats per una càmera 3D real i protegits amb inflat, *string-pulling* i *clear_ahead*.
- **Xifres mesurades:**
  - Mapeig Fita 3: **54 cel·les ocupades**, totes sobre les 4 columnes (radi mesurat 0,24–0,31 m vs 0,30 m real), **0 falsos positius**.
  - Navegació Fita 4 (vol de la captura): distància mínima a superfície **0,95 m** (marge sobre hèlix **+0,57 m**), arribada a **0,03 m** de l'objectiu, EKF **RMS 2,7 cm**, **NEES 2,08**.
- **Pas al món real:** Geometria equivalent a una Luxonis OAK-D Lite (`depthimage_to_laserscan`). **Diferència clau:** la càmera de Gazebo no té soroll; en estèreo real $\sigma_z = \frac{z^2}{fb}\sigma_d$ creix quadràticament (20–50 cm a 8 m) i pateix parets llises o contrallums, fent imprescindible l'acumulació *log-odds* i el filtrat temporal.

---

## 4. Fita 5a — Navegació 100 % Sense GPS (LiDAR 3D + KISS-ICP + PX4 EKF2 C++)

- **Captures:**
  - [`05_fita5a_gazebo_zona_combat.png`](../05_fita5a_gazebo_zona_combat.png) — Model propi `x500_lidar3d_0` (LiDAR 3D 16×360 a 10 Hz) dins una "zona de combat" de 15 obstacles asimètrics (98 caixes, incloent mur `hesco_w` i edifici `building_frame_e` amb llosa a 3,4 m).
  - [`05_fita5a_rviz_lidar_sense_gps.png`](../05_fita5a_rviz_lidar_sense_gps.png) — RViz2 mostrant el mapa 3D construït en directe amb el dron operant 100 % sense GPS (`cs_gnss_pos = False`, `cs_ev_pos = True`).
- **Matemàtiques:**
  - **Filtre de terra anivellat (`ground_filter`):** rota el núvol amb *roll/pitch* de PX4 i talla $z_{\text{aniv}} > -1{,}0\text{ m}$ (sense això, en inclinar-se el terra puja i l'ICP s'hi ancora: 0,5–1,4 m d'error).
  - **Pre-estabilització + KISS-ICP v1.3.0 (`voxel_size = 1,0 m`):** $p_S = R_{SL} p_L$; el vòxel d'1,0 m elimina l'enganxament a la graella angular d'$1^\circ$ en girs (de $+76^\circ$ amb 0,15 m i $-6{,}4^\circ$ amb 0,3 m a $\le 0{,}34^\circ$).
  - **Acoblament feble dins PX4 EKF2 (`EKF2_EV_CTRL=9`):** la pose LiDAR es transforma ENU$\rightarrow$NED, s'ancora a `map` ($T_{\text{map}\leftarrow\text{body}} = T_{\text{map}\leftarrow\text{odom}} T_{\text{kiss}} T_{\text{bl}}^{-1}$; sense corregir el biaix magnètic de $22^\circ$ es rebutjaven el 52 % de mesures EV, resolt a 0 %) i s'injecta com a *External Vision* a 10 Hz dins l'EKF2 industrial de PX4 (finestra màxima $< 400\text{ ms}$; un procés DDS nou per SHM pot encallar la visió 260–430 ms i un silenci de QGC $> 0{,}5\text{ s}$ força `Land`). L'ancoratge inicial depèn del magnetòmetre a terra ($0{,}52^\circ$ RMS, ~9 cm cada 10 m).
- **Com funcionen els programes:** `/lidar3d/points` (10 Hz, 1,8 MB/s) $\rightarrow$ `ground_filter` (1–2 ms) $\rightarrow$ `lidar_stabilizer` $\rightarrow$ `kiss_icp_node` (p50 5,3 ms / p95 6,8 ms) $\rightarrow$ `ev_publisher` $\rightarrow$ `/fmu/in/vehicle_visual_odometry` $\rightarrow$ **PX4 EKF2 C++** $\rightarrow$ `/px4/pose`. Jutges independents: `odom_monitor`, `ev_monitor`, `nav_monitor` i `vigilant` (aterra automàticament si error $> 1{,}0\text{ m}$).
- **Relació amb `codi_a_transformar.txt`:** Abandona definitivament les balises simulades i l'EKF 2D de joguina: l'estimació passa a l'EKF2 C++ de PX4 alimentat per un LiDAR 3D real.
- **Xifres mesurades:**
  - Vol complet Ruta E (`v2c`, 8/8 punts, 48,7 m reals sobre 43,4 m planificats, 0 % GPS): `vigilant` **0,083 m RMS** (màx **0,235 m**), error d'alçada **0,082 m**, visió màx **120–123 ms**, **0/1.556 mesures EV rebutjades** (`v2c`; el vol `epica` anterior va ser 0/1.629), 0 *failsafes*.
  - *Límit físic honest verificat:* en camp obert i pla sense obstacles, KISS-ICP deriva **3,7–4,8 m en 39 m** (només 7 % de rajos verticals); amb els 15 obstacles passa al 43,8 % i l'error baixa a centímetres.
- **Pas al món real:** L'arquitectura (Ouster/Livox + Jetson Orin + KISS-ICP + uXRCE-DDS + Pixhawk EKF2) és directament industrial. En un dron real cal afegir sincronització de rellotge per hardware (**PTP/PPS**), calibració extrínseca $T_{\text{bl}}$, *motion deskewing* intra-escombrada (Gazebo captura instantani) i amortiment de vibracions IMU.

---

## 5. Fita 5b — Atac al GPS en Directe, FDIR Estadístic i Commutació Sense Failsafe

- **Captura:** [`06_fita5b_grafica_fdir_atacs_gps.png`](../06_fita5b_grafica_fdir_atacs_gps.png) — Dades reals de 4 vols complets (Ruta E, 8/8 punts) sotmesos a atacs en directe al GPS (*jamming*, *spoofing* salt $+10\text{ m}$, *spoofing* sub-porta $+3{,}5\text{ m}$ i deriva lenta $0{,}40\text{ m/s}$ "rana bullida").
- **Matemàtiques (`fdir_core.py`):**
  - Residu sincronitzat GPS$-$LiDAR amb eliminació de tendència lenta (*detrend* en finestra $[t-6,\ t-1{,}5]\text{ s}$): $\tilde{\mathbf{r}}(t) = \mathbf{r}(t) - \overline{\mathbf{r}}$.
  - Estadístic **NIS** ($\chi^2_2$, $\sigma_r = 0{,}15\text{ m}$): $\text{NIS} = \frac{\tilde{r}_N^2 + \tilde{r}_E^2}{\sigma_r^2}$ (llindars: $5{,}99$ sospita, $8{,}0$ deriva, $18{,}42$ salt).
  - **4 regles basades en temps:** `R1_GAP` (silenci $\ge 0{,}30\text{ s}$), `R2_SALT` ($\text{NIS}>18{,}42$ durant $0{,}25\text{ s}$), `R3_DERIVA` (mitjana retallada en $1{,}0\text{ s} > 8{,}0$) i `R4_ABSOLUT` ($\|\mathbf{r}_{\text{cru}}\| > 0{,}75\text{ m}$ durant $1{,}0\text{ s}$).
  - **Aïllament sense contaminació de biaix:** ordre nativa PX4 `43006` (deshabilita GPS a l'EKF2) $\rightarrow$ ACK (4–5 ms) $\rightarrow$ +30 ms $\rightarrow$ obre `/fdir/ev_gate` (evita que l'EKF2 absorbeixi el biaix del *spoofer* abans de tallar el GPS).
- **Com funcionen els programes:** El dron vola amb GPS sa mentre el LiDAR corre en *hot-standby* (`/ev/shadow_odometry`). `gps_attacker` injecta l'atac a `/navsat_raw`; `fdir_node` (10 Hz) executa la màquina d'estats (`NOMINAL` $\rightarrow$ `SOSPITA` $\rightarrow$ `ALARMA_GPS` $\rightarrow$ `ISOLAT` $\rightarrow$ `RECUPERAT_SENSE_GPS`).
- **Relació amb `codi_a_transformar.txt`:** Capa d'integritat i resiliència aeroespacial (FDIR) inexistent al codi original: gestiona la redundància entre navegació global (GNSS) i local autònoma (LiDAR).
- **Xifres mesurades (tots 4 atacs completen 8/8 punts amb 0 *failsafes* i `xy_valid` 100 %):**
  - **Control sa:** **0 falses alarmes / 0 sospites**; error màx 0,135–0,158 m.
  - **Jamming:** alarma **+256 ms**, EKF2 en LiDAR **+565 ms**, error màx **0,227 m**.
  - **Salt +10 m:** alarma **+307 ms**, EKF2 en LiDAR **+638 ms**, error màx **0,363 m**.
  - **Salt sub-porta +3,5 m:** l'EKF2 sol **s'empassa 9/9 mostres** (porta $\approx 4{,}5\text{ m}$), però el FDIR l'aïlla en **+327 ms** (visió **+674 ms**), error màx **0,377 m**.
  - **Rana bullida (0,40 m/s):** alarma **+1.465 ms**, visió **+1.796 ms**, error màx **0,729 m** (baixa a 0,104 m als 2 s).
- **Pas al món real:** Els tests $\chi^2$, la seqüència treure-abans-d'obrir i la comanda PX4 `43006` són directament aplicables. **Limitació honesta:** Gazebo simula solució PVT, no senyal RF (*multipath*, C/N0, correladors); en un receptor real `gps_delay_s` passa de 0 a ~0,11 s i caldrien hores de vol per certificar la taxa de falsos positius.

---

## 6. Fita 5c — Navegació 3D Real Sense GPS i Altímetre Làser 1D

- **Captura:** [`07_fita5c_rviz_vol3d_hesco.png`](../07_fita5c_rviz_vol3d_hesco.png) — Vol real 3D sense GPS (`c2`) capturat en directe: el dron s'enlaira, construeix el mapa de vòxels 3D, **sobrevola el mur `hesco_w` (2,20 m d'alçada) fins a 3,24 m**, baixa a l'altra banda i aterra sol (trajectòria real verda i estimada taronja pràcticament superposades).
- **Matemàtiques:**
  - **Altímetre làser 1D cap avall (50 Hz, `EKF2_RNG_CTRL=1`):** permet recuperar l'efecte terra baromètric real de PX4 (`EKF2_GND_EFF_DZ=4`) sense perdre l'alçada a baixa cota.
  - **Mapa 3D (`VoxelMap3D`):** graella densa NumPy $144 \times 144 \times 32$ a **$0{,}25\text{ m}$** ($36 \times 36 \times 8\text{ m}$, 663.552 vòxels = 2,65 MB en `float32`, cap dins la memòria cau L3). Log-odds OctoMap ($+1{,}7$ / $-0{,}4$, saturació $[-2{,}0, +3{,}5]$).
  - **Inflat cilíndric separable:** $R_{xy} = 0{,}90\text{ m}$ (4 vòxels) $\times$ $R_z = 1{,}0\text{ m}$ (`maximum_filter1d` en Z + `cv2.dilate` en XY en **3,8 ms** vs 80,5 ms d'un camp de distàncies 3D).
  - **Planificador 3D (`planner_3d.py`):** Weighted A\* 26-veïns en 2 passades (límit 60 ms), cost $c = \sqrt{\Delta x^2 + \Delta y^2 + (w_z\Delta z)^2}(1 + 3p)$ ($w_z = 1{,}4$), **heurística octil 3D exacta**, *string-pulling* 3D Amanatides-Woo + **B-spline cúbica verificada** cada 6,25 cm (0,66 ms).
- **Com funcionen els programes:** Estimació 5a (+ làser 1D 50 Hz) $\rightarrow$ `mapper_3d` (2 Hz, optimitzat amb `raw=True` + `EventsExecutor` baixant CPU de 13,1 % a **4,47 %**) $\rightarrow$ `planner_3d_node` (`nice -n 5`, p95 57,9 ms) $\rightarrow$ `path_follower_3d` (20 Hz, inclou *clear_ahead* 3D de 2 m i `clear_column_below` amb el làser 1D: 0 activacions a `c2`/`c3`, 7 activacions en vol al `c4` incomplet).
- **Relació amb `codi_a_transformar.txt`:** Evolució 3D completa de `GridMap2D` i `A_star`, substituint la graella 2D i l'A\* pla per un volum de vòxels 3D, heurística octil 3D, inflat cilíndric i corbes B-spline suaus.
- **Xifres mesurades:**
  - **Vol `c2` (sobrevol `hesco_w`, executat per a aquesta captura):** error PX4 vs real **0,072 m RMS** (màx **0,176 m**), KISS-ICP **0,038 m RMS / 0,20° yaw**, alçada màx **3,24 m** z ENU sobre el mur de 2,20 m, mínim real a superfície **0,89 m** (marge hèlix **+0,51 m**), aterrat a **0,19 m** de l'objectiu efectiu (**0,92 m** xy del demanat), **0/1.026 mesures EV rebutjades**, 0 *failsafes*. *Límit obert (§63):* en 2/3 repeticions (`c2m` i `c2n`), tot i arribar a 0,19–0,20 m de l'efectiu, l'objectiu salta entre 8 cel·les en 85 s i el seguidor comprova `/plan` buit abans que `land_after`, aterrant per encallament.
  - **Vol `c3` oficial (pas per sota la llosa de 3,40 m de `building_frame_e` amb el mateix codi):** alçada màx **1,77 m**, vigilant **0,098 m RMS** (màx 0,208 m), mínim real **1,21 m**, aterrat a **0,20 m** de l'objectiu efectiu.
- **Pas al món real:** Làser 1D (Garmin LIDAR-Lite / Benewake TFmini), mapa *log-odds* acotat i Weighted A\* 3D són estàndard en robòtica aèria. **Limitacions honestes:** graella fixa de 36×36×8 m (en missions llargues cal *rolling grid*), con cec vertical del LiDAR $\pm 15^\circ$ (en interiors reals s'usen LiDARs de $\ge 90^\circ$ vertical o càmeres amples) i en computador embarcat convé migrar a C++ els nodes de 50–200 Hz.

---

## 7. Fita 5d (Tancada, commit `6b80377`) — Fum Volumètric + Radar mmWave 77 GHz + Doppler + Fusió 2 Capes

- **Captura:** [`08_fita5d_rviz_fum_radar_fusio.png`](../08_fita5d_rviz_fum_radar_fusio.png) — Escenari `sector_hesco` a RViz2: es veu el **núvol de fum volumètric translúcid**, el **con FOV del radar mmWave 77 GHz** en cian, els vòxels confirmats pel radar i el mapa 3D fusionat amb el pla 3D actiu.
- **Matemàtiques:**
  - **Fum volumètric (`smoke_core.py`):** extinció Beer-Lambert doble camí $T = e^{-2\int \beta\,\mathrm{d}t}$ (visibilitat Koschmieder $V \approx 3{,}912/\beta_0$), generant retrodispersió fantasma de baixa intensitat ($I \in [8, 28]$ vs sòlids $I_0 \in [180, 220]$) sobre el LiDAR de 905 nm.
  - **Radar mmWave 77 GHz ($\lambda = 3{,}9\text{ mm}$, cel·les $5^\circ\times 10^\circ$) + Ego-velocitat Doppler (`mmwave_core.py`, `doppler_ego.py`):** travessa el fum ($\lambda \gg 1\,\mu\text{m}$); estima la velocitat del dron en una sola escombrada resolent $-D\mathbf{v} = \mathbf{v}_r$ amb **RANSAC (40 trios) + mínims quadrats** (Kellner 2013 / Doer & Trommer 2020).
  - **Fusió bayesiana de 2 capes (`sensor_fusion_3d.py`):** dilema físic — filtrar el fum sense radar esborra la paret real (`131 → 31` vòxels d'`hesco_w`), mentre que el radar cru genera **385 vòxels** d'ecos falsos del terra ($> 8\text{ m}$) i tanca el pas estret de **2,6 m** de `building_frame_e`. La fusió manté $L_{\text{lidar}}$ i $L_{\text{radar}}$ separats, aplica **ray-clearing** dels ecos de radar sobre vòxels sospitosos i **veto del LiDAR net**.
- **Com funcionen els programes:** `/lidar3d/points` $\rightarrow$ `smoke_sim_node` (degrada el núvol) $\rightarrow$ KISS-ICP i `mapper_3d`; en paral·lel `/lidar3d/points` (cru) $\rightarrow$ `mmwave_radar_node` $\rightarrow$ `doppler_ego_node` i `mapper_3d` $\rightarrow$ el mateix `planner_3d_node` i `path_follower_3d` de la 5c sense tocar-los.
- **Relació amb `codi_a_transformar.txt`:** Culminació de la graella d'ocupació original: passa d'un mapa 2D amb sensor ideal a fusió multi-sensor 3D en entorns òpticament degradats.
- **Xifres mesurades (Fases 36–41 tancades, 610 tests, revisió §61):**
  - **Vol `d1` oficial (10/10 criteris, vorejant `hesco_w` pel sud):** vigilant **8,5 cm RMS** (`0,085 m`), mínim real **0,86 m**, retrodispersió fins al **6,9 %**, perduts **17,3 %**, radar **43–59** deteccions, Doppler $\sigma_{xy}$ = **0,013–0,018 m/s** (offline **0,03 m/s**), fum p50 **1,85–2,23 ms** (callback **2,65–3,11 ms**), CPU radar **1,85–2,01 %**.
  - **Experiment `d2` offline (fum 360° en 14,9 m):** KISS-ICP deriva **7,14 m** RMS; Doppler integrat amb rumb real manté **0,106–0,120 m** RMS (`EvCtrl::VEL` no connectat a l'EKF2).
  - **Comparativa A/B offline (`sector_hesco`, Fase 38a dron quiet):**
    - **A (LiDAR sol):** **509 vòxels de mur fantasma**, camí compromès a **0,55 m** d'`hesco_w` ($< 0{,}90\text{ m}$).
    - **B (Fusió LiDAR + radar 77 GHz):** **32 fantasmes** ($-94\,\%$), `hesco_w` **123/131 vòxels**, camí segur a **0,93 m**, A\* **31–49 ms**, CPU `mapper_3d` **5,74 %**. *Transitori en vol real (§62):* el `/plan` passa de **0,25 m** (`t* = 62 s`) → **0,33 m** → **0,93 m** → **1,05 m** (`t* = 72 s`) → **1,12 m**, amb mínim real del dron **1,08 m**.
- **Pas al món real:** Els algorismes (Beer-Lambert, Doppler RANSAC+LSQ, fusió 2 capes amb veto del sensor precís) són directament aplicables a un radar embarcat tipus **TI IWR6843AOP** (~30 g, $< 2\text{ W}$). **Honestedat tècnica:** el fum és programàtic i estàtic (no dinàmica de fluids ni *downwash*), el radar és emulació geomètrica $5^\circ\times 10^\circ$ (sense ones ni *multipath*), `d1` passa pel sud d'`hesco_w` i `d2` és offline.

---

## 8. Resum executiu de mètriques mesurades

| Fita | Capacitat demostrada | Error / Precisió mesurada | Seguretat / Temps real | Estat |
| :--- | :--- | :--- | :--- | :--- |
| **1** | Offboard PX4 + ENU/NED + nucli pur | Convergència $< 0{,}10\text{ m}$ | 10–20 Hz Offboard | Tancada |
| **2** | EKF 2D realitat/cervell + NEES | **3,7 cm RMS**, yaw **0,43°**, NEES **2,87** | 95,4 % dins IC 95 % | Tancada |
| **3–4** | Mapa 2D profunditat + A\* autònom | **0 falsos positius**, EKF **2,7 cm RMS** | Mínim **0,95 m** a obstacle (+0,57 m) | Tancada |
| **5a** | Vol 100 % sense GPS (LiDAR + EKF2) | **8,3 cm RMS** (màx 23,5 cm) en 48,7 m reals (43,4 m plan.) | 0/1.556 EV (`v2c`; 0/1.629 `epica`), 0 *failsafes* | Tancada |
| **5b** | FDIR contra 4 atacs GPS en vol | Màx **0,23–0,73 m**; **0 falses alarmes** | Commutació **0,57–1,80 s**, 0 *failsafes* | Tancada |
| **5c** | Navegació 3D sense GPS + làser 1D | **7,2 cm RMS** (`c2`), **9,8 cm RMS** (`c3`) | Sobrevola 2,2 m / passa sota 3,4 m | Tancada |
| **5d** | Fum + radar 77 GHz + Doppler + fusió | `d1` **8,5 cm RMS**; fantasmes **509 $\rightarrow$ 32** (38a) / **1.050 $\rightarrow$ 243** (G3); `d2` offline **7,14 $\rightarrow$ 0,11 m** | A\* **31–49 ms**, CPU **5,74 %**, Doppler **0,03 m/s** | Tancada (`6b80377`) |
