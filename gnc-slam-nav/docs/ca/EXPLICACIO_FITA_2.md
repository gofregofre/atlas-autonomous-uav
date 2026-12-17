> **Idioma:** [English](../MILESTONE_2.md) | **Català**

# Guia d'Enginyeria de la Fita 2: Localització 2D amb EKF (`drone_slam_nav`)

Aquesta guia explica **com funciona per dins la Fita 2** sense entrar en una lectura línia a línia del codi Python. Ens centrem en l'arquitectura del sistema, el paper de cada eina de l'entorn ROS 2 / Gazebo, les matemàtiques reals que governen l'estimació i les decisions d'enginyeria (i trampes reals!) que ens hem trobat durant la validació en vol.

> **Resultat validat en vol (endavant/enrere a ~3 m/s a `baylands`):**
> Error RMS de posició **3,7 cm**, error RMS de yaw **0,43°** (màxim 5,6°), **NEES mitjà = 2,87** i **95,4 %** de les mostres dins de l'el·lipse de confiança del 95 %.

---

## 1. Arquitectura i flux de dades

### 1.1 La regla d'or: separar «Realitat», «Cervell» i «Jutge»

En robòtica, el pecat més fàcil de cometre en simulació és deixar que l'algorisme de navegació consulti sense voler la posició real del simulador (*data leakage*, com passava amb `self.theta` al codi original de la Fita 1). Per impedir-ho per construcció, la Fita 2 divideix el sistema en **tres blocs completament aïllats** que només es parlen a través de tòpics ROS 2:

1. **La Realitat** (`Gazebo` → `ground_truth` → `beacon_sensor`): sap on és exactament el dron i fabrica lectures de sensors imperfectes (amb soroll).
2. **El Cervell** (`ekf_node`): **no se subscriu mai a `/ground_truth/pose`**. Només rep el que tindria un dron real: increments d'odometria de PX4 (amb soroll) i mesures sorolloses de balises.
3. **El Jutge** (`ekf_monitor`): és l'únic node que mira a la vegada la Realitat i el Cervell, estrictament per calcular mètriques d'error i coherència (NEES) i dibuixar les trajectòries.

### 1.2 Diagrama de flux complet (Fita 2)

Tot el sistema dins de ROS 2 treballa en coordenades **ENU** i en el marc de referència **`map`** (l'origen del món de Gazebo, que coincideix amb l'origen local de PX4).

```text
                       config/beacons.yaml  (ÚNICA FONT DE VERITAT: 4 columnes a (±6, ±6) ENU)
                      /                         |                         \
         (1a vegada: SDF)             (simular mesures)              (mapa conegut)
                    /                           |                           \
                   v                            |                            \
     +---------------------------+              |                             \
     |  ros_gz_sim (create)      |              |                              |
     |  via beacons.launch.py    |              |                              |
     +-------------+-------------+              |                              |
                   | crea 4 columnes            |                              |
                   v                            |                              |
  +===================================+         |                              |
  |  GAZEBO HARMONIC (món baylands)   |         |                              |
  |  Física, dron x500_depth_0 i      |         |                              |
  |  columnes estàtiques              |         |                              |
  +========+================+=========+         |                              |
           |                |                   |                              |
   física/ |        gz.transport13              |                              |
   sensors |      (GZ_IP=127.0.0.1)             |                              |
           |     /world/baylands/pose/info      |                              |
           v                v                   |                              |
  +----------------+  +---------------------+   |                              |
  |  PX4 SITL      |  |  ground_truth       |   |                              |
  |  (EKF2 intern  |  |  (REALITAT)         |   |                              |
  |   en NED)      |  |  Filtra x500_depth_0|   |                              |
  +--------+-------+  +----------+----------+   |                              |
           |                     |              |                              |
   Micro-XRCE-DDS                | /ground_truth/pose (50 Hz, PoseStamped)     |
   (NED, BEST_EFFORT)            +-----------------------------+---------------+
           |                     |                             |               |
           | /fmu/out/           v                             |               |
           | vehicle_local_   +---------------------+          |               |
           | position_v1      |  beacon_sensor      |          |               |
           |                  |  (SENSOR SIMULAT)   |          |               |
           |                  |  (r, φ) + soroll Q  |          |               |
           |                  +----+-----------+----+          |               |
           |                       |           |               |               |
           |    /beacons/markers   |           | /beacons/measurements         |
           |    (1 Hz, MarkerArray)|           | (5 Hz, Float64MultiArray)     |
           |                       |           | [id, r, φ, ...]               |
           |                       |           v               |               |
           +-----------------------|---> +---------------------+---------------+
                                   |     |  ekf_node (CERVELL)                 |
                                   |     |  - NED -> ENU + odometria + soroll  |
                                   |     |  - predict() a 10 Hz (+ soroll R)   |
                                   |     |  - correct() en arribar balises     |
                                   |     |  (NO llegeix mai /ground_truth!)    |
                                   |     +-----+-------------------------------+
                                   |           |
                                   |           | /ekf/pose (PoseWithCovarianceStamped)
                                   |           +---------------+
                                   |           |               |
                                   |           v               |
                                   |     +---------------------+---------------+
                                   |     |  ekf_monitor (JUTGE)                |
                                   |     |  Compara /ekf/pose vs /ground_truth |
                                   |     |  Calcula error xy/yaw, RMS i NEES   |
                                   |     +-----+--------------------+----------+
                                   |           |                    |
                                   |  /ekf/path (2 Hz)     /ground_truth/path (2 Hz)
                                   |           |                    |
                                   v           v                    v
                    +===========================================================+
                    |  VISUALITZACIÓ (RViz2 natiu  o  Foxglove via WebSocket    |
                    |  foxglove_bridge a ws://localhost:8765)                   |
                    |  Mostra: columnes, fletxa real (verd), fletxa EKF (blau), |
                    |          el·lipse de covariància 95% (groc) i trajectòries|
                    +===========================================================+
```

> **On és `ros_gz_bridge` en aquest diagrama?** A la Fita 2 **no hi és!** Tot i que el paquet `ros-jazzy-ros-gz` és instal·lat i el farem servir a la Fita 3 per al núvol de punts de la càmera (`/depth_camera/points`), per a la pose real de Gazebo no va servir (a la secció 2.1 i a la secció 4 expliquem exactament per què). En el seu lloc, interactuem amb Gazebo de dues maneres: `ros_gz_sim` (`create`) per injectar les columnes i `gz.transport13` directament per llegir la pose real.

---

## 2. Entorn de software: el *per què* de cada peça

En lloc de mirar la sintaxi de cada fitxer, entenguem quin problema resol cada eina d'enginyeria que hem introduït a la Fita 2.

### 2.1 `ros_gz_bridge`, `ros_gz_sim` i `gz.transport13`

Gazebo Harmonic i ROS 2 Jazzy són **dos ecosistemes separats** amb els seus propis protocols de xarxa: ROS 2 parla **DDS**, mentre que Gazebo parla **gz-transport** (missatges Protobuf). Per connectar-los existeixen tres mecanismes diferents:

- **`ros_gz_bridge` (el traductor genèric de tòpics):** escolta un tòpic de Gazebo i el republica automàticament com a tòpic de ROS 2 (o a l'inrevés). És ideal per a sensors estàndard com imatges o núvols de punts (Fita 3). **Per què NO el vam usar per la pose real?** Perquè Gazebo publica les poses de tots els objectes del món en un sol tòpic `gz.msgs.Pose_V` (vector de poses amb nom). Quan `ros_gz_bridge` el tradueix a `tf2_msgs/TFMessage`, **perd els noms dels models** (o no permet filtrar fàcilment només `x500_depth_0`).
- **`gz.transport13` directe (dins de `ground_truth`):** el nostre node Python obre un subscriptor natiu de Gazebo, rep el `Pose_V` original amb tots els noms intactes, pesca exactament `x500_depth_0` i publica només aquella pose en un `PoseStamped` net a ROS 2.
- **`ros_gz_sim` executable `create`:** és una eina puntual que envia una petició de servei a Gazebo en execució per fer aparèixer (*spawn*) un model nou dins del món sense haver de reiniciar el simulador ni tocar els fitxers de PX4.

### 2.2 YAML i SDF: separar les dades de la geometria

- **YAML (`config/beacons.yaml` — la «font única de veritat»):** un fitxer de configuració llegible per humans que defineix on són les 4 balises `(x, y)`, el seu color i les dimensions de les columnes. L'avantatge fonamental en enginyeria és el principi **SSOT (*Single Source of Truth*)**: tant el llançador que crea les columnes a Gazebo, com el sensor simulat (`beacon_sensor`), com l'EKF (`ekf_node`) llegeixen **el mateix fitxer**. Si demà mous una columna 2 metres, canvies una sola línia al YAML i tot el sistema queda sincronitzat.
- **SDF (*Simulation Description Format*):** és el format XML natiu de Gazebo per descriure objectes físics (geometria visual per a la càmera, geometria de col·lisió per a la física, inèrcia, materials). En lloc de mantenir 4 fitxers `.sdf` gairebé idèntics a mà, generem l'XML de cada columna dinàmicament a partir del YAML (cilindres `<static>true</static>` perquè no caiguin ni es moguin, amb la base a `z_base = -1.5 m` enterrada al terreny perquè no quedin «flotant» si el sòl de `baylands` té petits desnivells).

### 2.3 Fitxers *Launch* (`fita2.launch.py` i `beacons.launch.py`)

A la Fita 1 executàvem un sol node (`offboard_test`). A la Fita 2 ja tenim **4 nodes propis + RViz2/Foxglove + creació de balises**. Obrir 6 terminals i recordar tots els paràmetres a mà és lent i propens a errors. Un **fitxer launch** de ROS 2 resol quatre coses alhora:

1. **Orquestració:** arrenca tots els nodes amb una sola ordre i els atura tots nets quan prems `Ctrl+C`.
2. **Paràmetres compartits:** els arguments `sigma_r` i `sigma_phi_deg` es passen automàticament tant a `beacon_sensor` (el soroll real que s'injecta) com a `ekf_node` (la matriu $Q$ que el filtre creu que té el sensor), garantint coherència.
3. **Execució condicional:** amb `rviz:=true/false`, `foxglove:=true/false` i `spawn_beacons:=true/false` triem quines peces arrencar sense tocar codi.
4. **Entorn controlat:** fixa `GZ_IP=127.0.0.1` automàticament per a tots els processos fills, perquè `ground_truth` trobi Gazebo sense que l'usuari ho hagi de recordar.

### 2.4 Frames i TF (`frame_id: 'map'`)

En robòtica, un vector `(3.0, 2.0, 2.0)` **no significa res si no dius respecte a quin sistema de referència està mesurat**. A ROS 2, cada missatge geomètric porta un `header.frame_id` que indica el seu marc de coordenades:

- A la Fita 2, tots els nostres tòpics (`/ground_truth/pose`, `/ekf/pose`, `/ekf/path`, `/ground_truth/path`, `/beacons/markers`) declaren `frame_id = 'map'`.
- **Què és `map` aquí?** És el sistema de coordenades **ENU fix del món de Gazebo**, amb origen `(0, 0, 0)` al punt d'aparició del dron.
- **I l'arbre TF?** A la Fita 2 encara **no publiquem transformacions TF2** (`map → odom → base_link`) perquè totes les nostres dades ja estan expressades directament a `map`. Per això RViz2 només necessita tenir `Fixed Frame: map` (definit a `config/fita2.rviz`) per dibuixar-ho tot superposat al mateix lloc. Quan passem a sensors muntats sobre el dron (càmera de profunditat a la Fita 3, o navegació 3D realista a la Fita 5), sí que necessitarem l'arbre TF per transformar dades del marc de la càmera al marc del dron i del dron al món.

### 2.5 `PoseWithCovarianceStamped` (i el mapeig 3×3 → 6×6)

Per què `ekf_node` no publica un simple `PoseStamped` com `ground_truth`? Perquè un EKF no produeix només una estimació puntual $\mu$, sinó una **distribució de probabilitat** $(\mu, \Sigma)$. Sense la covariància $\Sigma$, ni RViz2 pot dibuixar l'el·lipse d'incertesa ni `ekf_monitor` pot calcular el NEES.

El missatge estàndard de ROS 2 per a això és `geometry_msgs/PoseWithCovarianceStamped`, que inclou:
1. **`header`**: marca temporal (`stamp`) i marc de referència (`frame_id = 'map'`).
2. **`pose.pose`**: posició 3D $(x, y, z)$ (on $z$ es pren de PX4 perquè fem navegació 2.5D) i orientació en **quaternió** $(q_x, q_y, q_z, q_w)$. Per a un gir pur de yaw $\theta$ al voltant de l'eix $Z$:
   $$q = \left(0,\; 0,\; \sin\frac{\theta}{2},\; \cos\frac{\theta}{2}\right)$$
3. **`pose.covariance`**: una llista plana de **36 nombres** (una matriu $6\times 6$ per files) en l'ordre fix de ROS:
   $$(x,\; y,\; z,\; \text{rot}_x,\; \text{rot}_y,\; \text{rot}_z)$$
   Com que el nostre EKF 2D estima l'estat $[x, y, \theta]^\top$, la seva matriu $\Sigma_{3\times 3}$ encaixa exactament als **índexs `[0, 1, 5]`** de la matriu $6\times 6$ ($\theta$ és $\text{rot}_z$, la rotació al voltant de $Z$). Els altres tres graus de llibertat ($z$, roll, pitch), que l'EKF no estima, reben una variància diagonal petita i fixa (`1e-4`) perquè la matriu sigui vàlida per als visualitzadors:

```text
           x      y      z    rot_x  rot_y  rot_z(θ)
   x    [ σ_xx   σ_xy    0      0      0     σ_xθ  ]
   y    [ σ_yx   σ_yy    0      0      0     σ_yθ  ]
   z    [  0      0    1e-4     0      0      0    ]
 rot_x  [  0      0      0    1e-4     0      0    ]
 rot_y  [  0      0      0      0    1e-4     0    ]
rot_z(θ)[ σ_θx   σ_θy    0      0      0     σ_θθ  ]
```

### 2.6 RViz2 i Foxglove

- **RViz2** (`config/fita2.rviz`): el visualitzador natiu 3D de ROS 2. El fitxer `.rviz` desa tota la configuració (vista zenital, graella d'1 m, fletxa verda per la pose real, fletxa blava per l'EKF, el·lipse groga escalada a `2.448`, trajectòries i balises) perquè no hagis d'afegir els 6 *displays* a mà cada vegada.
- **Foxglove (`foxglove_bridge`)**: alternativa moderna basada en navegador o aplicació d'escriptori. El node `foxglove_bridge` exposa tots els tòpics ROS 2 per WebSocket (`ws://localhost:8765`), molt útil per fer gràfiques temporals en directe (p. ex. error o NEES) o treballar sense finestra X11 dins de Docker.

---

## 3. Les matemàtiques reals de la Fita 2

### 3.1 Alineació de pose i el biaix de yaw Gazebo vs PX4

Quan vam posar `ground_truth` a comparar Gazebo amb PX4 (ja convertit de NED a ENU via `frames.py`), vam descobrir una realitat molt instructiva sobre els drons de debò:

- **Posició $(x, y)$:** l'origen local de PX4 coincideix amb l'origen del món de Gazebo, amb diferències de només uns pocs centímetres (soroll de GPS simulat).
- **Orientació (yaw $\theta$):** per extreure el yaw real de Gazebo a partir del seu quaternió $(q_x, q_y, q_z, q_w)$ usem la fórmula estàndard Z-Y-X:
  $$\theta_{\text{Gz}} = \operatorname{atan2}\!\Big(2(q_w q_z + q_x q_y),\; 1 - 2(q_y^2 + q_z^2)\Big)$$
  En comparar $\theta_{\text{PX4}}$ (convertit a ENU) amb $\theta_{\text{Gz}}$, vam trobar un **biaix fix**: aproximadament **$-31^\circ$ a terra** i **$-3^\circ$ a $-6^\circ$ en vol**.

**Per què passa això?** No és un error de signe ni de mirall, sinó física realista de PX4: el magnetòmetre simulat té declinació magnètica i soroll, i a terra l'EKF2 de PX4 no té acceleracions ni moviment GPS per refinar el rumb (en enlairar-se i moure's, l'EKF2 de PX4 corregeix gran part del biaix).

**Com ho hem resolt matemàticament a l'EKF?**
1. **No confiem en el yaw absolut de PX4:** inicialitzem l'EKF amb la primera pose de PX4, però li donem una **incertesa inicial enorme en yaw** ($\sigma_{0,\theta} = 45^\circ$, mentre que $\sigma_{0,xy} = 0.5\text{ m}$):
   $$\Sigma_0 = \operatorname{diag}\!\big(0.5^2,\; 0.5^2,\; (45^\circ)^2\big)$$
   Així, a la primera correcció de balises, el guany de Kalman $K$ confia plenament en la geometria de les balises i corregeix el biaix de $-31^\circ$ en dècimes de segon.
2. **Sí que confiem en els *increments* de yaw de PX4:** si el biaix és $\beta$ (quasi constant entre dos instants consecutius separats per $0.1\text{ s}$), en fer la diferència per calcular l'odometria **el biaix es cancel·la**:
   $$\Delta\theta = (\theta_t + \beta) - (\theta_{t-1} + \beta) = \theta_t - \theta_{t-1}$$

---

### 3.2 De dues poses de PX4 a `(rot1, trans, rot2)`, soroll `alphas` i soroll de procés `R`

L'EKF que portàvem de la Fita 1 utilitza el **model d'odometria de Thrun** (*Probabilistic Robotics*, cap. 5): qualsevol desplaçament d'una pose anterior $(x_{t-1}, y_{t-1}, \theta_{t-1})$ a una de nova $(x_t, y_t, \theta_t)$ es descompon en tres passos elementals: girar un angle $\delta_{\text{rot1}}$ cap al punt destí, avançar en línia recta $\delta_{\text{trans}}$, i girar $\delta_{\text{rot2}}$ fins al rumb final.

#### Pas 1: Extracció de l'odometria (`odometry_from_poses`)

Donats $\Delta x = x_t - x_{t-1}$, $\Delta y = y_t - y_{t-1}$ i $\Delta\theta = \operatorname{wrap}(\theta_t - \theta_{t-1})$:

$$\delta_{\text{trans}} = \sqrt{\Delta x^2 + \Delta y^2}$$

- **Cas A — Dron quiet ($\delta_{\text{trans}} < 0.005\text{ m}$):** quan el dron no es mou, $\Delta x$ i $\Delta y$ són només mil·límetres de soroll aleatori del GPS, de manera que $\operatorname{atan2}(\Delta y, \Delta x)$ apunta a una direcció completament aleatòria! Per evitar girar a l'atzar, fixem $\delta_{\text{rot1}} = 0$ i posem tot el canvi de rumb a $\delta_{\text{rot2}} = \Delta\theta$.
- **Cas B — Dron en moviment ($\delta_{\text{trans}} \ge 0.005\text{ m}$):**
  $$\delta_{\text{rot1}} = \operatorname{wrap}\!\big(\operatorname{atan2}(\Delta y, \Delta x) - \theta_{t-1}\big)$$
  **Adaptació crítica per a drons (moviment enrere):** un robot amb rodes gira $180^\circ$ per recular, però un dron recula *sense girar*. Si $|\delta_{\text{rot1}}| > 90^\circ$, el reescrivim com un moviment cap enrere amb gir petit:
  $$\delta_{\text{rot1}} \leftarrow \operatorname{wrap}(\delta_{\text{rot1}} - \pi), \qquad \delta_{\text{trans}} \leftarrow -\delta_{\text{trans}}$$
  Així garantim sempre $|\delta_{\text{rot1}}| \le 90^\circ$. Finalment:
  $$\delta_{\text{rot2}} = \operatorname{wrap}(\Delta\theta - \delta_{\text{rot1}})$$
  Es compleix exactament que aplicar el model de moviment $g(\mu_{t-1}, u_t)$ amb aquests tres valors recupera $\mu_t$.

#### Pas 2: Soroll d'odometria (`alphas` i matriu $M_t$)

Com que la pose de PX4 ja està filtrada amb GPS, per fer la Fita 2 didàctica i realment provar l'EKF hi injectem soroll gaussià proporcional al moviment, seguint exactament la mateixa llei $M_t$ que l'EKF utilitza a la predicció:

$$M_t = \begin{pmatrix}
\alpha_1 \delta_{\text{rot1}}^2 + \alpha_2 \delta_{\text{trans}}^2 & 0 & 0 \\
0 & \alpha_3 \delta_{\text{trans}}^2 + \alpha_4 (\delta_{\text{rot1}}^2 + \delta_{\text{rot2}}^2) & 0 \\
0 & 0 & \alpha_1 \delta_{\text{rot2}}^2 + \alpha_2 \delta_{\text{trans}}^2
\end{pmatrix}$$

On cada $\alpha$ té un significat físic concret:
- $\alpha_1$: soroll de rotació causat per rotar (*rot ← rot*).
- $\alpha_2$: soroll de rotació causat per avançar (*rot ← trans*).
- $\alpha_3$: soroll de translació causat per avançar (*trans ← trans*).
- $\alpha_4$: soroll de translació causat per rotar (*trans ← rot*).

En un **dron** (a diferència d'un robot amb rodes), avançar de costat o enrere no fa lliscar cap roda ni corromp el giroscopi; per això les `alphas` de dron són `[1e-5, 5e-4, 0.01, 1e-5]` (molt més petites en rotació que les originals `[0.05, 0.06, 0.02, 0.01]`).

#### Pas 3: Predicció de l'EKF i el soroll de procés $R$

A cada pas de predicció (a 10 Hz, i també just abans de cada correcció de balises):

$$\bar{\mu}_t = g(\mu_{t-1}, \hat{u}_t)$$
$$\bar{\Sigma}_t = G_t \Sigma_{t-1} G_t^\top + V_t M_t V_t^\top + R_t$$

Què és aquest terme nou **$R_t$** que hem afegit a la Fita 2?
$$R_t = \operatorname{diag}\!\big(q_{xy}^2,\; q_{xy}^2,\; q_\theta^2\big) \cdot \Delta t$$
amb $q_{xy} = 0.03\text{ m}/\sqrt{\text{s}}$ i $q_\theta = 1.0^\circ/\sqrt{\text{s}}$.

**Intuïció física (passeig aleatori):** encara que el dron estigui completament quiet ($\delta_{\text{trans}} = 0 \Rightarrow M_t = 0$), la posició de PX4/GPS i el giroscopi deriven lentament amb el pas del temps. En un passeig aleatori (*random walk*), la **variància** creix linealment amb el temps ($\sigma^2 = q^2 \Delta t$), i per tant la desviació estàndard creix com $\sqrt{\Delta t}$ (d'aquí les unitats $\text{m}/\sqrt{\text{s}}$). El terme $R_t$ impedeix que $\Sigma$ es col·lapsi a zero quan el dron fa *hover* o està aturat.

---

### 3.3 Mesures de balises `(r, φ)`, soroll `Q` i correcció EKF

#### Com es generen les mesures a `beacon_sensor`

A partir de la pose **real** del dron $(x, y, \theta)$ (en ENU) i la posició coneguda de cada balisa $m_i = (m_{ix}, m_{iy})$ del YAML, el sensor calcula la geometria exacta (*range-bearing*):

$$\Delta x_i = m_{ix} - x, \qquad \Delta y_i = m_{iy} - y$$
$$r_i^{\text{real}} = \sqrt{\Delta x_i^2 + \Delta y_i^2}, \qquad \varphi_i^{\text{real}} = \operatorname{wrap}\!\big(\operatorname{atan2}(\Delta y_i, \Delta x_i) - \theta\big)$$

Observa el detall clau de $\varphi_i$: es resta $\theta$ perquè el sensor està **muntat sobre el dron** (mesura l'angle **relatiu al morro** del dron: $0^\circ$ = just al davant, $+90^\circ$ = a l'esquerra, $-90^\circ$ = a la dreta). Això és precisament el que permet a l'EKF corregir també l'orientació $\theta$!

A continuació, el sensor hi suma soroll gaussià independent amb matriu de covariància $Q$:
$$z_i = \begin{pmatrix} r_i^{\text{real}} \\ \varphi_i^{\text{real}} \end{pmatrix} + \mathcal{N}(0, Q), \qquad Q = \begin{pmatrix} \sigma_r^2 & 0 \\ 0 & \sigma_\varphi^2 \end{pmatrix}$$
(per defecte $\sigma_r = 0.05\text{ m}$ i $\sigma_\varphi = 1.0^\circ$), i torna a embolicar $\varphi_i$ dins $[-\pi, \pi)$. Les mesures es publiquen empaquetades com `[id_0, r_0, φ_0, id_1, r_1, φ_1, ...]` perquè el format ja suporti veure només un subconjunt de balises (camp de visió limitat en futures fites).

#### Com les fusiona `ekf_node`

Quan arriba un paquet de mesures:
1. Primer executa `_predict()` fins a l'instant actual (perquè la mesura correspon a *ara*, no a l'últim tick de 10 Hz).
2. Per a cada balisa vista $i$, calcula la mesura esperada $h(\bar{\mu}_t, m_i)$ i el jacobià $H_t = \frac{\partial h}{\partial \mu}$.
3. Calcula la **innovació** (sorpresa): $y_i = z_i - h(\bar{\mu}_t, m_i)$, aplicant **`angle_wrap`** a la component angular $y_{i,\varphi}$.
4. Calcula la covariància de la innovació $S_t = H_t \bar{\Sigma}_t H_t^\top + Q$ i el **guany de Kalman** $K_t = \bar{\Sigma}_t H_t^\top S_t^{-1}$.
5. Actualitza estat i covariància:
   $$\mu_t = \bar{\mu}_t + K_t y_i, \qquad \Sigma_t = (I - K_t H_t)\bar{\Sigma}_t$$
   (mantenint $\theta \in [-\pi, \pi)$ i simetritzant $\Sigma_t \leftarrow \frac{1}{2}(\Sigma_t + \Sigma_t^\top)$ contra errors d'arrodoniment numèric).

---

### 3.4 Com surt l'el·lipse de covariància i què mesura el NEES

#### L'el·lipse d'incertesa 2D (el cercle groc de RViz2)

Prenem el bloc de posició $2\times 2$ de la matriu de covariància:
$$\Sigma_{xy} = \begin{pmatrix} \sigma_x^2 & \sigma_{xy} \\ \sigma_{xy} & \sigma_y^2 \end{pmatrix}$$

Com que $\Sigma_{xy}$ és simètrica i semidefinida positiva, els seus **autovalors** $\lambda_1, \lambda_2 \ge 0$ i **autovectors ortogonals** $v_1, v_2$ (calculats amb `np.linalg.eigh`) tenen una interpretació geomètrica directa:
- Els **autovectors** $(v_1, v_2)$ donen la **direcció dels dos eixos** de l'el·lipse (si $\sigma_{xy} \neq 0$, l'el·lipse apareix inclinada).
- Les arrels dels **autovalors** $(\sqrt{\lambda_1}, \sqrt{\lambda_2})$ són les desviacions estàndard ($1\sigma$) al llarg de cada eix.

Per dibuixar el contorn que conté el **95 %** de la probabilitat d'una gaussiana **2D**, no s'escala per $2$ (això només val en 1D!), sinó pel quantil de la distribució $\chi^2$ amb **2 graus de llibertat**:
$$s = \sqrt{\chi^2_{2,\; 0.95}} = \sqrt{5.9915} \approx \mathbf{2.448}$$

Per tant, els semieixos de l'el·lipse del 95 % mesuren $2.448\sqrt{\lambda_1}$ i $2.448\sqrt{\lambda_2}$. Aquest `2.448` és exactament el factor d'escala que apareix tant a `covariance_ellipse()` (`ekf.py`) com a `Scale: 2.448` dins de `config/fita2.rviz`.

#### El NEES: com sabem si l'EKF «diu la veritat» sobre la seva incertesa?

Un error molt comú és mirar només l'error en metres. Però un EKF pot tenir un error petit (p. ex. 5 cm) i alhora declarar una incertesa ridícula ($\sigma = 3\text{ mm}$): en aquest cas el filtre és **incoherent (massa confiat)** i en una situació real ignoraria mesures bones de sensors i acabaria divergint.

Per jutjar la coherència global en les 3 dimensions $(x, y, \theta)$, `ekf_monitor` calcula el **NEES** (*Normalized Estimation Error Squared*):

$$e_t = \begin{pmatrix} \hat{x}_t - x_t^{\text{real}} \\ \hat{y}_t - y_t^{\text{real}} \\ \operatorname{wrap}(\hat{\theta}_t - \theta_t^{\text{real}}) \end{pmatrix}, \qquad \text{NEES}_t = e_t^\top \Sigma_t^{-1} e_t$$

Intuïtivament, el NEES és el **quadrat de l'error mesurat en «unitats de la pròpia incertesa $\Sigma$»** (distància de Mahalanobis al quadrat). Si el filtre és estadísticament coherent, el NEES segueix una distribució $\chi^2$ de **3 graus de llibertat**:
- **Mitjana esperada $\approx 3.0$** (el nostre vol: **2,87**).
- **95 % de les mostres per sota de $\chi^2_{3,\;0.95} = 7.815$** (el nostre vol: **95,4 %**).
- Si $\text{NEES} \gg 3$: el filtre és **massa confiat** ($\Sigma$ massa petita → falta soroll $R$, o la $Q$ de l'EKF és més petita que el soroll real del sensor).
- Si $\text{NEES} \ll 3$: el filtre és **massa pessimista** ($\Sigma$ inflada innecessàriament).

---

## 4. Decisions d'enginyeria i trampes reals (què hauria fallat d'una altra manera)

Aquesta taula resumeix els problemes reals que van sorgir (o haurien sorgit) construint la Fita 2 i per què vam prendre cada decisió de disseny:

| Decisió presa a la Fita 2 | Què hauria fallat si ho haguéssim fet d'una altra manera |
| :--- | :--- |
| **Llegir Gazebo amb `gz.transport13` en lloc de `ros_gz_bridge`** | `ros_gz_bridge` tradueix `Pose_V` a `TFMessage` perdent els noms dels objectes; i el tòpic `/model/x500_depth_0/odometry_with_covariance` no té cap publicador actiu al món `baylands`. Ens hauríem quedat sense pose real. |
| **Fixar `GZ_IP=127.0.0.1` abans d'importar `gz.transport13` (i al launch)** | Com que `start_sim.sh` arrenca Gazebo lligat a `127.0.0.1`, qualsevol node `gz` sense aquesta variable queda escoltant en silenci absolut sense donar cap error. |
| **Timeout de `0.5 s` a `ground_truth`** | Si Gazebo es penja o el tanques, el timer de 50 Hz continuaria publicant l'última pose congelada com si fos actual, enganyant el sensor i el monitor. |
| **Inicialitzar l'EKF amb $\sigma_{0,\theta} = 45^\circ$ (i no $1^\circ$)** | PX4 arrenca a terra amb un biaix de yaw de $-31^\circ$ pel magnetòmetre. Amb una $\sigma_{0,\theta}$ petita, l'EKF s'aferraria al yaw equivocat de PX4 i trigaria molt a corregir-se o divergiria. |
| **Permetre moviment enrere (`\|rot1\| ≤ 90°`, `trans < 0`) i usar `alphas` de dron** | Amb el model de robot amb rodes i les `alphas` originals (`[0.05, 0.06, 0.02, 0.01]`), quan el dron es movia enrere o de costat sense girar, `rot1` saltava a $\pm 180^\circ$ i $M_t$ injectava **pics de $20^\circ$ de soroll de yaw** inexistents. |
| **Llindar `min_trans = 0.005 m` quan el dron està quiet** | Sense aquest llindar, el soroll mil·limètric de posició feia que $\operatorname{atan2}(\Delta y, \Delta x)$ oscil·lés aleatòriament entre $-\pi$ i $+\pi$, generant rotacions `rot1` i `rot2` fictícies a cada pas. |
| **Afegir soroll de procés $R = \operatorname{diag}(q_{xy}^2, q_{xy}^2, q_\theta^2)\Delta t$** | Amb el dron quiet, $M_t = 0$. Sense $R$, cada correcció de balises encongia $\Sigma$ fins a $\sigma \approx 5\text{ mm}$ mentre la posició real tenia 7 cm d'error de deriva: el filtre es tornava **massa confiat** i el NEES es disparava. |
| **Cridar `_predict()` just abans de `ekf.correct()`** | Si només prediguéssim al timer de 10 Hz, una mesura de balises podria arribar fins a 100 ms després de l'última predicció. A 3 m/s això són **30 cm de desfasament** entre la pose predita i la mesura real! |
| **Aplicar `angle_wrap` a totes les diferències d'angle i a la innovació** | Sense envoltar l'angle a $[-\pi, \pi)$, si el dron o una balisa creua la frontera $\pm 180^\circ$, un error real de $2^\circ$ (p. ex. $+179^\circ - (-179^\circ)$) es veu com $358^\circ$ i fa explotar la correcció de l'EKF. |
| **Separar `ekf_monitor` en un node propi (i `beacons.yaml` com a única font)** | Posar la comparació dins de `ekf_node` trencaria l'aïllament Cervell/Realitat. I duplicar les coordenades de les balises en dos fitxers provocaria errors silenciosos en moure una columna. |
| **Passar `spawn_beacons:=true` només la 1a vegada per sessió de Gazebo** | Les columnes es queden dins del món de Gazebo fins que reinicies el simulador. Llançar `spawn_beacons:=true` un segon cop intentaria crear models duplicats amb el mateix nom (`beacon_0`...). |

---

## 5. Experiment recomanat per consolidar la teoria

Per veure amb els teus ulls la diferència entre **error** i **coherència (NEES)** sense tocar cap línia de codi:

1. **Experiment A (més soroll real, però l'EKF ho sap):** llança la Fita 2 amb `sigma_r:=0.3` (`fita2.launch.py` passa el mateix valor al sensor i a l'EKF). Veuràs a RViz2 que **l'el·lipse groga creix**, l'error RMS puja una mica, però el **NEES mitjà es manté al voltant de 3** perquè l'EKF és honest sobre la seva pitjor precisió.
2. **Experiment B (l'EKF menteix sobre el sensor):** deixa `beacon_sensor` amb el soroll normal (`sigma_r=0.05`), però executa `ekf_node` amb `-p sigma_r:=0.01` (li fas creure que el sensor és 5 vegades millor del que és). Veuràs com el **NEES es dispara** i el `% dins 95 %` s'enfonsa: has creat deliberadament un filtre massa confiat!
