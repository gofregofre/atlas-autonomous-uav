> **Idioma:** [English](../MILESTONE_1.md) | **Català**

# Guia completa de la Fita 1: `drone_slam_nav` (ROS 2 + PX4)

Aquest document és una guia d'estudi pensada per a algú que domina Python bàsic (NumPy/Matplotlib) i comença des de zero amb **Linux, Docker, ROS 2 Jazzy i PX4**. Explica tot el que s'ha construït durant la **Fita 1** del projecte: convertir el teu codi original d'EKF, mapa d'ocupació i A* en un paquet real de ROS 2 i fer volar el dron simulat (`x500_depth`) en mode **Offboard** fins a `(3.0, 2.0, 2.0)` ENU.

---

## 1. Visió global i mapa de fitxers

### 1.1 Per què un «paquet ROS 2» i no un sol script `.py`?

Al principi tenies un sol fitxer (`codi_a_transformar.txt`) on convivien l'EKF, el mapa, l'A*, el simulador de robot i les gràfiques de Matplotlib. Això va molt bé en un quadern de Jupyter, però en robòtica real necessites:
- **Separar responsabilitats**: la matemàtica pura (sense ROS 2) es pot provar en mil·lisegons amb `pytest`, sense haver d'arrencar Gazebo ni PX4.
- **Executar processos independents** (*nodes*) que parlen entre ells per xarxa (un node llegeix sensors, un altre fa SLAM, un altre envia ordres al dron).
- **Instal·lar i declarar dependències** perquè ROS 2 sàpiga trobar els teus programes quan escrius `ros2 run drone_slam_nav offboard_test`.

### 1.2 Mapa de tots els fitxers del paquet `ros2_ws/src/drone_slam_nav/`

```text
ros2_ws/src/drone_slam_nav/
├── package.xml                 # DNI del paquet per a ROS 2 (nom, versió, dependències)
├── setup.py                    # Com s'instal·la el codi Python i quins executables crea
├── setup.cfg                   # On ha de col·locar els scripts instal·lats (lib/drone_slam_nav)
├── .gitignore                  # Evita pujar fitxers temporals (__pycache__) a Git
├── resource/
│   └── drone_slam_nav          # Fitxer buit obligatori ("marcador") perquè ROS 2 trobi el paquet
├── drone_slam_nav/             # Codi font del paquet (mòdul Python importable)
│   ├── __init__.py             # Marca la carpeta com a paquet Python
│   ├── ekf.py                  # Filtre de Kalman Estès (EKF) 2D pur (només NumPy)
│   ├── grid_map.py             # Mapa d'ocupació 2D en log-odds pur (només NumPy)
│   ├── planner.py              # Planificador de rutes A* 8-connectat pur
│   ├── frames.py               # Conversions de coordenades ENU <-> NED (posició i yaw)
│   └── offboard_test.py        # Node ROS 2 que enlaira el dron i el porta a un punt (Fita 1)
└── test/                       # Tests automàtics (pytest)
    ├── test_core.py            # Verifica EKF (jacobians i convergència), GridMap2D i A*
    └── test_frames.py          # Verifica les conversions ENU <-> NED i l'equivalència física
```

> **Nota sobre la Fita 2 (en curs):** Si mires ara la carpeta, veuràs també `drone_slam_nav/beacons.py`, `config/beacons.yaml`, `launch/beacons.launch.py` i `test/test_beacons.py`. Pertanyen a la Fita 2 (columnes/balises a Gazebo per a la localització), ja estan confirmats a Git (commit `cdd759f`, vegeu 1.4) i no s'expliquen en aquesta guia. Les decisions de disseny de la Fita 2 es detallen a `EXPLICACIO_FITA_2.md`.

### 1.3 Què fa cada fitxer i com es connecten entre ells

| Fitxer | Paper principal | Amb qui es connecta |
| :--- | :--- | :--- |
| **`package.xml`** | Fitxer XML que llegeix `colcon` i ROS 2. Declara el nom (`drone_slam_nav`), que el sistema de compilació és `ament_python`, i quins paquets necessita (`rclpy`, `px4_msgs`, `python3-numpy`, `python3-pytest`...). | Llegit per `colcon build` i `colcon test`. |
| **`setup.py`** | Script estàndard d'instal·lació de Python (`setuptools`). Indica quines carpetes instal·lar, declara `pytest` a `extras_require={'test': ['pytest']}` (imprescindible perquè `colcon test` trobi els tests) i registra els punts d'entrada (`console_scripts`): `'offboard_test = drone_slam_nav.offboard_test:main'`. | Gràcies a `entry_points`, pots executar `ros2 run drone_slam_nav offboard_test` des de qualsevol lloc. |
| **`setup.cfg`** | Fitxer de 4 línies que diu a `setuptools` que posi els executables generats dins `lib/drone_slam_nav` en lloc de `bin/`. És el lloc exacte on `ros2 run` els busca. | Treballa conjuntament amb `setup.py`. |
| **`resource/drone_slam_nav`** | Fitxer completament buit. `setup.py` el copia a `share/ament_index/resource_index/packages/`. És la «targeta d'identitat» que fa que ROS 2 reconegui el paquet a l'índex global (`ament_index`). | Llegit internament per `ros2 pkg list` i `ros2 run`. |
| **`drone_slam_nav/__init__.py`** | Fitxer buit que diu a Python que `drone_slam_nav/` és un paquet importable (`from drone_slam_nav.frames import enu_to_ned`). | Necessari per a tots els imports interns i dels tests. |
| **`drone_slam_nav/ekf.py`** | Implementa la localització 2D amb EKF (`angle_wrap`, `motion_model`, `measurement_model`, `motion_jacobians`, `measurement_jacobian`, classe `EKF` i `covariance_ellipse`). Zero dependències de ROS 2. | `frames.py` importa `angle_wrap` d'aquí. Provat per `test_core.py`. |
| **`drone_slam_nav/grid_map.py`** | Implementa `GridMap2D`, `prob_to_logodds` i `logodds_to_prob` per construir el mapa d'ocupació 2D a partir de mesures *range-bearing*. | `planner.py` importa `logodds_to_prob` d'aquí. Provat per `test_core.py`. |
| **`drone_slam_nav/planner.py`** | Implementa l'algoritme `a_star` 8-connectat sobre la graella en log-odds, amb `heuristic` i `transition_cost`. | Usa `logodds_to_prob` de `grid_map.py`. Provat per `test_core.py`. |
| **`drone_slam_nav/frames.py`** | Aïlla totes les conversions entre **ENU** (món ROS 2/Gazebo) i **NED** (món PX4): `enu_to_ned`, `ned_to_enu`, `yaw_enu_to_ned`, `yaw_ned_to_enu`. | Importat per `offboard_test.py` (i per qualsevol futur node que parli amb PX4). Provat per `test_frames.py`. |
| **`drone_slam_nav/offboard_test.py`** | Primer **node ROS 2** real del projecte. S'enllaça amb PX4, valida l'objectiu ENU, el converteix a NED via `frames.py`, i executa la màquina d'estats a 10 Hz per enlairar el dron i portar-lo al destí. | Importa `frames.py`, `rclpy` i `px4_msgs`. Registrat a `setup.py`. |
| **`test/test_core.py`** i **`test/test_frames.py`** | Proves unitàries automatitzades. Comproven matemàtiques, convergència de l'EKF, actualització del mapa, casos límit d'A* (inclòs un `Timeout(5)` contra bucles infinits) i conversions ENU ↔ NED. | Executats amb `colcon test --packages-select drone_slam_nav`. |

### 1.4 Evolució històrica del paquet (commits de Git)

L'historial de Git reflecteix la filosofia de construir per capes petites i verificables:
1. **`Fase 1: EKF, GridMap2D i A* verificats`** (`b08e1ee`): s'extreu la lògica matemàtica pura del codi original, es corregeixen els 3 bugs crítics i es blinda amb `test/test_core.py`.
2. **`Fase 2: esquelet del paquet ROS 2 (ament_python)`** (`3b601e4`): s'afegeixen `package.xml`, `setup.py`, `setup.cfg`, `resource/drone_slam_nav` i `.gitignore` perquè `colcon build` i `colcon test` reconeguin el paquet.
3. **`Fase 3: conversions ENU <-> NED (frames.py) amb tests`** (`05cf1af`): s'aïlla la conversió de coordenades en funcions pures i es verifica amb `test/test_frames.py` abans de tocar el dron.
4. **`Fase 4: node offboard_test (Fita 1 validada a Gazebo)`** (`80ca130`): es crea el node ROS 2 `offboard_test.py`, es registra a `setup.py` i es valida el vol real a Gazebo.
5. **`Fase 5: balises (columnes) a Gazebo des de config/beacons.yaml`** (`cdd759f`): **primer pas de la Fita 2** (fora de l'abast d'aquesta guia).

> **Nota sobre el commit 1:** aquell commit va incloure per error les carpetes `__pycache__/` (fitxers `.pyc` que Python regenera sol). Al commit 2 es van treure del repositori i es va afegir el `.gitignore` perquè no hi tornin a entrar.

### 1.5 Diagrama de flux de dades: PX4 ↔ DDS ↔ Node `offboard_test`

Com arriben les ordres des del nostre script de Python fins als motors del dron simulat a Gazebo? Hi intervenen quatre peces principals (totes dins del contenidor Docker `px4_ros2_sim` amb `network_mode: host`, excepte QGroundControl que corre al host):

```text
  [ HOST: Ubuntu 24.04 ]
  +-----------------------------------+
  |  QGroundControl (GCS)             |  <-- Obligatori per passar el "Preflight Check"
  |  (MAVLink per UDP 14550)          |      de PX4 i poder aterrar manualment si cal
  +-----------------+-----------------+
                    | MAVLink (telemetria / seguretat)
                    v
  ==================+===========================================================
  [ CONTENIDOR DOCKER: px4_ros2_sim (ROS 2 Jazzy + Gazebo Harmonic + PX4 1.18) ]
                    |
  +-----------------+-----------------+         +------------------------------+
  |  PX4 Autopilot SITL               | <=====> |  Gazebo Harmonic (món        |
  |  (Cervell de vol: controladors    |  motors |  baylands, model x500_depth) |
  |   PID, estimador EKF2, failsafes) |  i IMU  |  Simula física, gravetat,    |
  |                                   |         |  sensors i càmera            |
  |  [Client intern: uxrce_dds_client]|         +------------------------------+
  +--------+-----------------+--------+
           |                 ^
           | UDP (port 8888) |  Protocol lleuger XRCE-DDS
           v                 |  (tradueix missatges interns uORB de PX4)
  +--------+-----------------+--------+
  |  Micro-XRCE-DDS-Agent (v2.4.3)    |  <-- Pont (bridge) entre PX4 i ROS 2
  +--------+-----------------+--------+
           |                 ^
           | Xarxa DDS ROS 2 |  (Publica i subscriu tòpics amb QoS compatible)
           |                 |
     TÒPICS DE SORTIDA       |   TÒPICS D'ENTRADA (en NED!)
     (PX4 -> ROS 2)          |   (ROS 2 -> PX4)
     - /fmu/out/vehicle_     |   - /fmu/in/offboard_control_mode  (batec 10 Hz)
       local_position_v1     |   - /fmu/in/trajectory_setpoint    (posició NED 10 Hz)
     - /fmu/out/vehicle_     |   - /fmu/in/vehicle_command        (armar / mode Offboard)
       status_v4             |
           v                 |
  +--------+-----------------+--------+
  |  Node ROS 2: offboard_test        |
  |  (drone_slam_nav/offboard_test.py)|
  |   - Callbacks guarden pos/status  |
  |   - frames.py: ENU <-> NED        |
  |   - Timer 10 Hz: màquina d'estats |
  +-----------------------------------+
```

**Idea clau:** el nostre node **no controla els 4 motors directament**. Li diu a PX4: *«Vull anar a aquesta posició (x, y, z) en NED»*. Qui calcula les velocitats, inclinacions (*roll/pitch*) i potència de cada hèlix a centenars de Hz és **PX4**.

---

## 2. Anatomia pas a pas de `offboard_test.py`

Aquest fitxer té només 210 línies, però conté tots els patrons fonamentals d'un node ROS 2 professional. Anem a disseccionar-lo bloc per bloc.

### 2.1 Imports i constants (línies 7–31)

```python
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

from px4_msgs.msg import (OffboardControlMode, TrajectorySetpoint, VehicleCommand,
                          VehicleLocalPosition, VehicleStatus)

from .frames import enu_to_ned, ned_to_enu
```

- **`rclpy`**: és la llibreria oficial de Python per a ROS 2 (*ROS Client Library for Python*).
- **`Node`**: classe base de la qual hereta el nostre node (`class OffboardTest(Node)`). Ens dona accés a publishers, subscribers, timers, paràmetres i logger.
- **`px4_msgs.msg`**: classes de missatges generades a partir de les definicions de PX4 `release/1.18`. Cada missatge és com un formulari amb camps tipats (`float`, `bool`, `uint64`, arrays...).
- **`from .frames import ...`**: import relatiu dins del nostre paquet per aïllar la conversió ENU ↔ NED.

Després venen les constants:

```python
TOPIC_LOCAL_POSITION = '/fmu/out/vehicle_local_position_v1'
TOPIC_STATUS = '/fmu/out/vehicle_status_v4'
TOPIC_OFFBOARD_MODE = '/fmu/in/offboard_control_mode'
TOPIC_SETPOINT = '/fmu/in/trajectory_setpoint'
TOPIC_COMMAND = '/fmu/in/vehicle_command'
```

- **Per què `_v1` i `_v4`?** A PX4 1.18, alguns tòpics de sortida porten un sufix de versió quan el format del missatge ha canviat respecte a versions anteriors. Si escrivissis `/fmu/out/vehicle_status` sense `_v4`, el node s'executaria sense cap error de Python, però **no rebria mai cap missatge**. Per això sempre es comproven amb `ros2 topic list | grep /fmu/`.

```python
PERIODE = 0.1            # s -> 10 Hz
CICLES_ESCALFAMENT = 10  # ~1 s de setpoints abans de demanar Offboard
CICLES_REINTENT = 10     # reenvia mode+armat cada ~1 s
TOL_XY = 0.2             # m
TOL_Z = 0.15             # m

NAN3 = [math.nan] * 3
```

- **`PERIODE = 0.1`**: 10 vegades per segon (10 Hz). PX4 exigeix rebre `OffboardControlMode` i `TrajectorySetpoint` a **≥ 2 Hz**. Si deixa de rebre'ls durant més de `COM_OF_LOSS_T` segons (paràmetre de PX4, **1.0 s** per defecte a la 1.18), activa l'acció de pèrdua d'Offboard (*failsafe*) definida a `COM_OBL_RC_ACT`. Per defecte és *Position mode*, que necessita un comandament de ràdio; com que no en tenim, PX4 passa a una acció automàtica de seguretat (es pot veure quina a QGroundControl). A 10 Hz anem amb marge de sobres.
- **`NAN3 = [math.nan] * 3`**: a PX4, posar `NaN` (*Not a Number*) en un camp de `TrajectorySetpoint` (com velocitat o acceleració) significa **«ignora aquest camp, controla només la posició»**. Si hi posessis `[0.0, 0.0, 0.0]`, PX4 ho prendria com una velocitat de suport (*feedforward*) igual a zero: no seria un error greu, però afegiria una consigna que no volem donar. Amb `NaN` deixem clar que només manem la posició.

### 2.2 El constructor `__init__`: paràmetres, seguretat i comunicacions (línies 36–75)

1. **Declaració i lectura de paràmetres (línies 39–47):**
   ```python
   self.declare_parameter('target_x', 3.0)
   self.declare_parameter('target_y', 2.0)
   self.declare_parameter('altitude', 2.0)
   self.declare_parameter('max_distance', 20.0)
   ```
   Això permet canviar l'objectiu des de la terminal sense tocar el codi:
   `ros2 run drone_slam_nav offboard_test --ros-args -p target_x:=3.0 -p target_y:=2.0`
   Si no passes cap `-p`, agafa els valors per defecte (`3.0`, `2.0`, `2.0`, `20.0`).

2. **Validació de seguretat (línies 49–53):**
   ```python
   if math.hypot(tx, ty) > max_dist or not 0.5 <= self.altitude <= 10.0:
       raise ValueError(...)
   self.target_ned = enu_to_ned(tx, ty, self.altitude)
   ```
   Abans de connectar res, rebutja objectius absurds (més lluny de 20 m o fora de `[0.5, 10.0]` m d'altitud) i converteix l'objectiu d'ENU a NED una sola vegada.

3. **El QoS obligatori (línies 55–58):**
   ```python
   qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                    durability=DurabilityPolicy.TRANSIENT_LOCAL,
                    history=HistoryPolicy.KEEP_LAST,
                    depth=1)
   ```
   **Per què sense `BEST_EFFORT` + `TRANSIENT_LOCAL` no rebríem RES?**
   ROS 2 utilitza un protocol de xarxa anomenat **DDS**. Quan un *publisher* i un *subscriber* volen parlar pel mateix tòpic, DDS comprova que les seves polítiques de qualitat de servei (**QoS**) siguin **compatibles** (regla *Request vs Offered*):
   - **Reliability (`BEST_EFFORT` vs `RELIABLE`)**:
     - `RELIABLE` (per defecte a ROS 2) exigeix confirmació i retransmissió de cada paquet perdut (com TCP).
     - `BEST_EFFORT` envia les dades tan ràpid com pot i, si un paquet es perd, passa al següent (com UDP). En telemetria de vol a 50–100 Hz no té sentit retransmetre una posició vella de fa 200 ms: volem sempre la més recent!
     - **La trampa**: PX4 publica tots els `/fmu/out/*` amb **`BEST_EFFORT`**. A DDS, un subscriptor `RELIABLE` **es nega a connectar-se** a un publicador `BEST_EFFORT` (perquè demana una garantia que el publicador no ofereix). Resultat: el teu node no dona cap error, però el callback no s'executa mai!
   - **Durability (`TRANSIENT_LOCAL` vs `VOLATILE`)**:
     - `TRANSIENT_LOCAL` fa que el publicador guardi l'últim missatge publicat i l'entregui immediatament a qualsevol subscriptor que es connecti tard. PX4 publica els seus tòpics d'estat com `TRANSIENT_LOCAL`, de manera que quan el nostre node arrenca rep al moment l'estat actual sense esperar un canvi.
   - **History (`KEEP_LAST`) i `depth=1`**:
     - Només ens interessa la dada més nova a la cua (mida 1). No volem processar una cua acumulada de posicions antigues.

4. **Publishers, Subscribers, estat intern i Timer (línies 60–75):**
   - Crea 3 *publishers* (`pub_mode`, `pub_setpoint`, `pub_command`) per enviar ordres a PX4.
   - Crea 2 *subscriptions* (`_on_position` i `_on_status`) per escoltar PX4.
   - Inicialitza l'estat: `self.position = None`, `self.status = None`, `self.estat = 'ESPERA_POSICIO'`, `self.cicles = 0`, `self.inici_ned = None`, `self.yaw_ned = 0.0`.
   - Crea el temporitzador: `self.create_timer(PERIODE, self._tick)`. A partir d'aquí, cada `0.1` segons ROS 2 cridarà automàticament `self._tick()`.

### 2.3 Callbacks i funcions de publicació (línies 79–118)

```python
def _on_position(self, msg):
    self.position = msg

def _on_status(self, msg):
    self.status = msg
```

Els **callbacks** són extremadament curts i ràpids: cada vegada que arriba un missatge nou de PX4, simplement el desen a `self.position` o `self.status`. Mai no s'ha de posar un `time.sleep()` ni càlculs pesats dins d'un callback, perquè bloquejarien l'executor de ROS 2 i frenarien el bucle de 10 Hz.

Les funcions de publicació omplen cada missatge i l'envien:
- **`_now_us()`**: converteix el rellotge de ROS 2 de nanosegons a microsegons (`// 1000`), que és la unitat que espera el camp `msg.timestamp` de PX4.
- **`_publish_heartbeat()`**: publica `OffboardControlMode` amb `msg.position = True`. És el «batec del cor» que diu a PX4: *«Estic viu i vull controlar-te per posició»*.
- **`_publish_setpoint(x, y, z)`**: publica `TrajectorySetpoint` amb `position = [x, y, z]` (en NED), `velocity/acceleration/jerk = NAN3`, `yaw = self.yaw_ned` (mantenim l'orientació inicial del dron) i `yawspeed = math.nan`.
- **`_publish_command(command, param1, param2)`**: envia una ordre discreta `VehicleCommand` (format estàndard MAVLink) dirigida al sistema 1, component 1 (el dron) amb `from_external = True`.

### 2.4 Helpers de la màquina d'estats (línies 122–135)

- **`_canvia_estat(nou)`**: fa un registre al log (`ESPERA_POSICIO -> ESCALFAMENT`), actualitza `self.estat` i reinicia el comptador `self.cicles = 0`.
- **`_armat_i_offboard()`**: comprova dues coses a la vegada a `self.status`:
  1. `arming_state == VehicleStatus.ARMING_STATE_ARMED` (els motors estan armats).
  2. `nav_state == VehicleStatus.NAVIGATION_STATE_OFFBOARD` (PX4 accepta els nostres setpoints externs).
- **`_error_fins(x, y, z)`**: retorna una tupla `(error_horitzontal, error_vertical)` en metres usant `math.hypot(p.x - x, p.y - y)` i `abs(p.z - z)`.

### 2.5 El cor del node: `_tick()` i la màquina d'estats (línies 136–190)

Una **màquina d'estats finita (FSM)** és una manera molt neta d'evitar un embolic d'`if/else` impossibles de seguir. En cada instant (cada 0,1 s), el node està en **un sol estat** i sap exactament què ha de publicar i quina condició el fa avançar al següent:

```text
  [ ESPERA_POSICIO ]
         |  (arriba posició vàlida xy_valid & z_valid + status)
         v
  [  ESCALFAMENT   ]  <-- 10 cicles (~1 s) enviant heartbeat + setpoint inicial
         |  (cicles >= 10)
         v
  [    ACTIVAR     ]  <-- reenvia ordre Offboard + Arm cada ~1 s fins que PX4 confirma
         |  (_armat_i_offboard() == True)
         v
  [    ENLAIRAR    ]  <-- puja en vertical a (x0, y0, zt)          \
         |  (error vertical < 0.15 m)                               |
         v                                                          | Si l'usuari canvia
  [   ANAR_A_PUNT  ]  <-- vola en horitzontal a (xt, yt, zt)        +--> de mode o salta
         |  (error XY < 0.20 m i error Z < 0.15 m)                  |    un failsafe:
         v                                                          |    [ INTERROMPUT ]
  [    MANTENIR    ]  <-- manté (xt, yt, zt) fins a Ctrl+C / QGC   /
```

Vegem cada estat en detall:

1. **`INTERROMPUT`** (línies 137–138):
   - Fa `return` immediatament. No publica ni heartbeat ni setpoints ni ordres. El node queda mut per seguretat.
2. **`ESPERA_POSICIO`** (línies 140–148):
   - Espera fins que hagi arribat almenys un missatge de posició amb `xy_valid == True` i `z_valid == True` (senyal que l'estimador EKF2 de PX4 ha convergit) i almenys un `VehicleStatus`.
   - Quan arriba, desa la posició d'enlairament `self.inici_ned = (p.x, p.y, p.z)` i el rumb inicial `self.yaw_ned = p.heading`.
   - Passa a `ESCALFAMENT` i fa `return` (encara no publica setpoints en aquest tick).
3. **Vigilància de seguretat en vol** (línies 150–154):
   - Abans de publicar res, si estem en un estat de vol (`ENLAIRAR`, `ANAR_A_PUNT` o `MANTENIR`) i el dron **ja no està armat en Offboard** (per exemple, has premut *Land* o *Hold* a QGroundControl, o ha saltat un failsafe de bateria/GPS), passa immediatament a **`INTERROMPUT`** i deixa d'enviar ordres. Això evita «barallar-se» amb el pilot humà!
4. **Publicació del heartbeat** (línies 156–159):
   - En tots els estats actius (`ESCALFAMENT` fins a `MANTENIR`), es crida `self._publish_heartbeat()` i s'incrementa `self.cicles += 1`.
5. **`ESCALFAMENT`** (línies 161–164):
   - **Per què existeix?** PX4 **rebutja** entrar en mode Offboard si no ha estat rebent ja un flux estable de setpoints abans de la petició.
   - Durant `CICLES_ESCALFAMENT = 10` ticks (~1 segon), envia el setpoint de la posició inicial `(x0, y0, z0)`. Quan arriba a 10 cicles, passa a `ACTIVAR`.
6. **`ACTIVAR`** (línies 166–173):
   - Continua enviant el setpoint `(x0, y0, z0)` a 10 Hz.
   - Si `_armat_i_offboard()` ja és cert, passa a `ENLAIRAR`.
   - Si encara no, cada 10 cicles (`self.cicles % 10 == 1`, és a dir, als cicles 1, 11, 21... -> cada ~1 s) envia dues ordres:
     - `VEHICLE_CMD_DO_SET_MODE` amb `param1=1.0` (mode personalitzat activat) i `param2=6.0` (codi intern de PX4 per al mode **Offboard**).
     - `VEHICLE_CMD_COMPONENT_ARM_DISARM` amb `param1=1.0` (1 = armar, 0 = desarmar).
   - *Truc de l'operador `%`*: usar `== 1` en lloc de `== 0` fa que el primer intent s'enviï immediatament al cicle 1 (sense esperar 1 segon) i els reintents cada segon.
7. **`ENLAIRAR`** (línies 175–179):
   - Publica `(x0, y0, zt)`: mateixa X i Y d'enlairament, però altitud objectiu `zt` (p. ex. `-2.0` m en NED = 2 m amunt).
   - Això garanteix un enlairament **vertical segur** abans de desplaçar-se horitzontalment (així no arrossega el dron per terra).
   - Quan l'error vertical `ez < 0.15` m, passa a `ANAR_A_PUNT`.
8. **`ANAR_A_PUNT` i `MANTENIR`** (línies 181–189):
   - Publica l'objectiu final `(xt, yt, zt)` a 10 Hz.
   - Quan és a `ANAR_A_PUNT` i tant l'error horitzontal (`exy < 0.20` m) com el vertical (`ez < 0.15` m) són dins tolerància, converteix la posició actual de NED a ENU per imprimir-la de forma humana al log i passa a `MANTENIR`.
   - A `MANTENIR`, segueix enviant el heartbeat i el setpoint `(xt, yt, zt)` contínuament perquè el dron quedi suspès estable al punt fins que l'usuari premi `Ctrl+C` o aterri amb QGroundControl.

### 2.6 El punt d'entrada `main()` (línies 192–207)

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

- `rclpy.init()`: inicialitza les comunicacions DDS de ROS 2.
- `rclpy.spin(node)`: entra en un bucle infinit gestionat per ROS 2 que **espera esdeveniments** (missatges entrants -> callbacks; expiració del timer -> `_tick()`) i els executa un darrere l'altre.
- `except (KeyboardInterrupt, ExternalShutdownException)`: captura `Ctrl+C` de manera neta sense omplir la pantalla d'un *traceback* vermell.
- `finally`: garanteix que el node es destrueix i ROS 2 es tanca correctament passi el que passi (fins i tot si salta un `ValueError` per paràmetres invàlids).
- **Limitació coneguda:** quan l'objectiu es rebutja (p. ex. `target_x:=30.0`), el node imprimeix `[offboard_test] ERROR: Objectiu rebutjat...` però surt amb **codi 0**, com si tot hagués anat bé. Per a un humà a la terminal no importa (el missatge es veu), però un script o un *launch* que comprovés el codi de sortida no detectaria l'error.

---

## 3. Matemàtiques i coordenades (`frames.py`)

Un dels errors més clàssics (i perillosos!) en robòtica aèria és barrejar sistemes de coordenades. Si envies una altitud positiva de `+2.0 m` a PX4 pensant que és «amunt», PX4 intentarà clavar el dron **2 metres sota terra**!

### 3.1 ENU vs NED: dues maneres de mirar el mateix món

| Característica | **ENU** (ROS 2, Gazebo, RViz, el teu EKF/A*) | **NED** (PX4, aviació, navegació) |
| :--- | :--- | :--- |
| **Eix X** | **E**st (*East*) | **N**ord (*North*) |
| **Eix Y** | **N**ord (*North*) | **E**st (*East*) |
| **Eix Z** | Amunt (**U**p) -> altitud **positiva** | Avall (**D**own) -> altitud **negativa** |
| **Origen del yaw (0 rad)** | Apuntant cap a l'**Est** (+X ENU) | Apuntant cap al **Nord** (+X NED) |
| **Sentit positiu del yaw** | **Antihorari** (regla de la mà dreta amb Z amunt) | **Horari** (com una brúixola: Nord=0°, Est=90°, Sud=180°) |

```text
          ENU (vist des de dalt)                 NED (vist des de dalt)
              +Y (Nord)                              +X (Nord, yaw=0)
                  ^                                         ^
                  |  +yaw (antihorari)                      |  +yaw (horari)
                  |    \                                    |    /
                  +-----> +X (Est, yaw=0)                   +-----> +Y (Est)
                (Z surt cap a tu)                      (Z entra cap al terra)
```

### 3.2 Conversió de posició amb l'exemple real `(3.0, 2.0, 2.0)`

A `frames.py`:

```python
def enu_to_ned(x_enu, y_enu, z_enu):
    """(Est, Nord, Amunt) -> (Nord, Est, Avall)."""
    return y_enu, x_enu, -z_enu

def ned_to_enu(x_ned, y_ned, z_ned):
    """(Nord, Est, Avall) -> (Est, Nord, Amunt)."""
    return y_ned, x_ned, -z_ned
```

Com veus, és una operació completament simètrica (involució): intercanvia X i Y, i canvia el signe de Z.

**Exemple numèric real del nostre vol de la Fita 1:**
Quan executem:
```bash
ros2 run drone_slam_nav offboard_test --ros-args -p target_x:=3.0 -p target_y:=2.0
```
amb `altitude = 2.0` (per defecte):

1. **Objectiu en ENU** (el que entenem humans, Gazebo i RViz):
   - $x_{\text{ENU}} = 3.0\text{ m}$ (3 metres cap a l'**Est**)
   - $y_{\text{ENU}} = 2.0\text{ m}$ (2 metres cap al **Nord**)
   - $z_{\text{ENU}} = 2.0\text{ m}$ (2 metres **amunt** del terra)
2. **Conversió a NED** (`enu_to_ned(3.0, 2.0, 2.0)`):
   - $x_{\text{NED}} = y_{\text{ENU}} = 2.0\text{ m}$ (2 metres cap al **Nord**)
   - $y_{\text{NED}} = x_{\text{ENU}} = 3.0\text{ m}$ (3 metres cap a l'**Est**)
   - $z_{\text{NED}} = -z_{\text{ENU}} = -2.0\text{ m}$ (2 metres **per sobre** del terra, ja que +Z és avall)
   - Resultat enviat a PX4: `(2.0, 3.0, -2.0)`.
3. **Seqüència real de setpoints enviats a PX4** (suposant inici a `(0, 0, 0)`):
   - Estat `ENLAIRAR`: envia `(0.0, 0.0, -2.0)` → el dron puja 2 m en vertical.
   - Estat `ANAR_A_PUNT`: envia `(2.0, 3.0, -2.0)` → el dron vola 2 m al Nord i 3 m a l'Est.
4. **Tornada a ENU per imprimir el log** (`ned_to_enu(2.0, 3.0, -2.0)`):
   - Retorna `(3.0, 2.0, 2.0)` — exactament el punt que havíem demanat!

### 3.3 Per què el *yaw* canvia d'origen i de signe?

A `frames.py`:

```python
def yaw_enu_to_ned(yaw_enu):
    return float(angle_wrap(math.pi / 2.0 - yaw_enu))

def yaw_ned_to_enu(yaw_ned):
    return float(angle_wrap(math.pi / 2.0 - yaw_ned))
```

Per què la fórmula és $\psi_{\text{NED}} = \frac{\pi}{2} - \psi_{\text{ENU}}$ (embolicat dins $[-\pi, \pi)$)?
1. **Canvi d'origen ($\frac{\pi}{2} = 90^\circ$)**: en ENU el $0$ és l'**Est**, però en NED l'Est està a $+90^\circ$ ($+\frac{\pi}{2}$ rad) del Nord. Per tant, quan $\psi_{\text{ENU}} = 0$, ha de ser $\psi_{\text{NED}} = \frac{\pi}{2}$.
2. **Canvi de signe ($-\psi_{\text{ENU}}$)**: en ENU, girar **cap a l'esquerra (antihorari)** augmenta l'angle (de l'Est $0^\circ$ cap al Nord $+90^\circ$). En NED, girar cap a l'esquerra **disminueix** l'angle (de l'Est $+90^\circ$ cap al Nord $0^\circ$).

Comprovem-ho amb els 4 punts cardinals (exactament el que verifica `test_yaw_known_cases` a `test/test_frames.py`):

| Direcció física | $\psi_{\text{ENU}}$ (des d'Est, antihorari) | $\frac{\pi}{2} - \psi_{\text{ENU}}$ | $\psi_{\text{NED}}$ (des de Nord, horari, a $[-\pi, \pi)$) |
| :--- | :---: | :---: | :---: |
| **Est** | $0^\circ$ ($0$) | $+90^\circ$ | $+90^\circ$ ($+\pi/2$) |
| **Nord** | $+90^\circ$ ($+\pi/2$) | $0^\circ$ | $0^\circ$ ($0$) |
| **Oest** | $+180^\circ$ ($\pi$) | $-90^\circ$ | $-90^\circ$ ($-\pi/2$) |
| **Sud** | $-90^\circ$ ($-\pi/2$) | $+180^\circ$ | $-180^\circ$ ($-\pi$, equivalent a $+\pi$) |

**Prova definitiva d'equivalència física (`test_forward_step_is_same_physical_motion`):**
Si el dron mira cap a un angle $\psi_{\text{ENU}}$ i fa un pas d'1 metre endavant:
- En ENU es mou: $(\Delta x_{\text{ENU}}, \Delta y_{\text{ENU}}) = (\cos \psi_{\text{ENU}}, \sin \psi_{\text{ENU}})$.
- En NED es mou: $(\Delta x_{\text{NED}}, \Delta y_{\text{NED}}) = (\cos \psi_{\text{NED}}, \sin \psi_{\text{NED}})$.
Com que $\cos(\frac{\pi}{2} - \alpha) = \sin(\alpha)$ i $\sin(\frac{\pi}{2} - \alpha) = \cos(\alpha)$, obtenim:
$$\Delta x_{\text{NED}} = \sin \psi_{\text{ENU}} = \Delta y_{\text{ENU}}, \qquad \Delta y_{\text{NED}} = \cos \psi_{\text{ENU}} = \Delta x_{\text{ENU}}$$
És a dir, `enu_to_ned(pas_enu) == pas_ned` per a **qualsevol angle**!

---

## 4. Els 3 bugs del codi original i les millores extra

Abans de portar els teus algorismes de `codi_a_transformar.txt` a ROS 2, els vam auditar i provar amb `test/test_core.py`. Es van corregir els **3 bugs coneguts** que havies demanat arreglar:

| Bug | Mòdul | Resum |
| :--- | :--- | :--- |
| **(a)** | `planner.py` | Bucle infinit a `A_star` quan no hi ha ruta. |
| **(b)** | `planner.py` | Les cel·les desconegudes (`p = 0.5`) quedaven bloquejades per `>= 0.5` i s'inserien nodes amb cost `inf`. |
| **(c)** | `ekf.py` | Jacobians calculats amb `self.theta` (la realitat) en lloc de `mu[2, 0]`, i `rot1`/`rot2` barrejats a $M_t$. |

`grid_map.py` **no tenia cap dels bugs demanats**. Les millores que s'hi van fer (saturació dels log-odds i centre de cel·la) s'expliquen a part a la secció 4.3, juntament amb altres canvis que no eren bugs.

### 4.1 Bug (c) a `ekf.py`: Jacobians amb la `theta` real ("trampa") i matriu de soroll $M_t$ creuada

**Què feia el codi original (`codi_a_transformar.txt`, línies 41–55):**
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

**Per què fallava conceptualment:**
1. **Fuga de la veritat real (*data leakage*)**: la funció rebia `mu` (l'estat estimat de l'EKF), però **no el feia servir**! En el seu lloc usava `self.theta` de l'objecte `robotet` (la posició *real* del món). A més, al bucle principal s'havia cridat `robotet.actualitzar_posicio(...)` *abans* de `predict(...)`, així que `self.theta` era fins i tot l'angle real *futur*. En un dron real, el cervell (EKF) mai coneix la seva orientació real exacta; només coneix la seva estimació $\mu_{t-1}$. Si li dones la real, el filtre sembla funcionar bé al simulador per «trampa», però divergeix quan hi ha error d'orientació real.
2. **Error als termes de soroll de $M_t$** (model d'odometria de Thrun, *Probabilistic Robotics*):
   - A `M_t[0, 0]` (variància de `rot1`) hi havia `a2 * rotacio_2**2` en lloc de `a2 * transicio**2`.
   - A `M_t[2, 2]` (variància de `rot2`) hi havia `a1 * rotacio_1**2` en lloc de `a1 * rotacio_2**2`.
   - Conseqüència: si el robot avançava en línia recta (`rot1 = rot2 = 0`, `trans > 0`), la variància de `rot1` sortia **zero** en lloc de `a2 * trans**2`, fent que l'EKF es tornés excessivament confiat en la seva orientació.

**Què fa la correcció actual (`drone_slam_nav/ekf.py`, línies 30–51 i 74–97):**
- `motion_jacobians(mu, trans, rot1, rot2, alphas)` és una funció pura que avalua `s = np.sin(mu[2, 0] + rot1)` i `c = np.cos(mu[2, 0] + rot1)` estrictament a la **`theta` estimada `mu[2, 0]`**, i dins `EKF.predict()` es calcula **abans** d'actualitzar `self.mu`.
- `M` queda correctament definida com:
  ```python
  M = np.diag([a1 * rot1**2 + a2 * trans**2,
               a3 * trans**2 + a4 * (rot1**2 + rot2**2),
               a1 * rot2**2 + a2 * trans**2])
  ```
- A més, a `EKF.correct()` s'afegeix protecció contra divisió per zero si un landmark és a distància `< 1e-6`, es reforça la simetria `self.sigma = 0.5 * (self.sigma + self.sigma.T)` per evitar deriva numèrica, i a `covariance_ellipse()` s'usa `np.linalg.eigh` (específic per a matrius simètriques).
- **Verificació:** `test_jacobians_match_numerical` compara $G$, $V$ i $H$ contra derivades numèriques amb tolerància $10^{-5}$, i `test_ekf_converges` demostra que l'EKF convergeix a `< 0.10 m` i `< 3°` des d'una incertesa inicial enorme ($\Sigma_0 = 500 I$).

---

### 4.2 Bugs (a) i (b) a `planner.py`: bucle infinit sense ruta i cel·les desconegudes bloquejades

**Què feia el codi original (`codi_a_transformar.txt`, línies 191 i 357–367):**
```python
# 1) Dins calcular_cost_transicio:
if probabilitat_desti >= 0.5:
    return float('inf')

# 2) Al final de A_star, fora del while principal:
goal_aux = goal
while goal_aux != origen:
    for comp in c:
        if comp[0] == goal_aux:
            pos = comp[0]
            goal_aux = comp[2]
            trajectoria.append(pos)
            break
```

**Per què fallava conceptualment:**
1. **Bug (b), primera part — impossibilitat d'explorar mapa desconegut**: a l'inici, totes les cel·les no vistes tenen `probabilitat = 0.5` (`log_odds = 0.0`). Com que la condició era `>= 0.5`, el planificador tractava **tot el món desconegut com un mur impenetrable**! Un dron que fa SLAM necessita poder planificar rutes travessant zones desconegudes (penalitzant-les perquè prefereixi zones ja conegudes i lliures, però sense prohibir-les).
2. **Bug (a) — bucle infinit quan no hi ha ruta**: si un mur tanca completament el camí, la llista d'oberts `o` es queda buida (`es_possible = False`) i el bucle de cerca acaba sense haver arribat mai a `goal`. Però el codi entrava igualment al `while goal_aux != origen:`! Com que `goal` no era dins la llista de tancats `c`, el `for` no el trobava mai, `goal_aux` no canviava mai, i el programa es **penjava per sempre** al 100% de CPU.
3. **Bug (b), segona part — nodes de cost infinit**: el codi original afegia igualment els veïns amb cost `inf` a la llista `o`, on ocupaven memòria i temps sense poder formar mai part d'una ruta vàlida.
4. *(No era un bug demanat, però es va millorar alhora)*: feia cerques lineals dins llistes Python a cada iteració (lentitud $O(N^2)$) i retornava la ruta al revés (`goal -> start`).

**Què fa la correcció actual (`drone_slam_nav/planner.py`):**
- Puja el llindar d'obstacle a `llindar_ocupat = 0.65`: així les cel·les desconegudes (`p = 0.5`) són transitables amb un factor de penalització `1.0 + 5.0 * 0.5 = 3.5x`, mentre que les lliures (`p ≈ 0.1`) costen `1.5x` i les ocupades (`p >= 0.65`) retornen `math.inf` i **es descarten immediatament** (`if math.isinf(pas): continue`).
- Només reconstrueix el camí **quan efectivament s'ha arribat a `actual == goal`**, retornant-lo en l'ordre natural `start -> goal` (`cami[::-1]`). Si la cua s'esgota sense trobar el destí, surt del `while oberts:` i retorna `[]` a l'instant.
- Substitueix les llistes lentes per una cua de prioritat binària (`heapq`) per als nodes oberts i un `set`/`dict` per als tancats i costos $g$, passant de $O(N^2)$ a $O(N \log N)$.
- **Verificació:** `test/test_core.py` té 4 tests dedicats (`test_astar_unknown_map_finds_path`, `test_astar_avoids_wall_through_gap`, `test_astar_no_path_returns_quickly` amb `Timeout(5)`, i `test_astar_start_equals_goal`).

---

### 4.3 Millores extra (no eren bugs demanats)

Durant la separació en mòduls es van fer altres canvis que **no corresponen als bugs (a), (b) o (c)**, però que fan el codi més robust per a ROS 2.

#### 4.3.1 `grid_map.py`: saturació dels log-odds i centre de cel·la

**Què feia el codi original (`codi_a_transformar.txt`, línies 273–281 i 449–450):**
```python
for (cx, cy) in celes_lliures_globals:
    if 0 <= cx < self.columnes and 0 <= cy < self.files:
        l_cel[cy, cx] += prob_to_logodds(0.15) - prob_to_logodds(0.5)

for (cx, cy) in celes_ocupades_globals:
    if 0 <= cx < self.columnes and 0 <= cy < self.files:
        l_cel[cy, cx] += prob_to_logodds(0.85) - prob_to_logodds(0.5)
```
I en convertir cel·les a metres al bucle principal:
```python
x_nova = (seguent_node[0] - 50) * 0.1
```

**Per què convenia millorar-ho:**
1. **Sense saturació (*clamping*) dels log-odds**: cada vegada que el sensor veu la mateixa paret o espai buit (en ROS 2, això passa desenes de vegades per segon!), el valor `grid_logodds[cy, cx]` suma `+1.73` o `-1.73` **sense límit**.
   - **Problema numèric**: quan un log-odds supera $\approx 709$, `np.exp(l)` a `logodds_to_prob(l)` fa *overflow* (`inf`), i el càlcul de probabilitats es pot trencar amb avisos o `NaN`.
   - **Problema robòtic**: si una cel·la ha arribat a `l = +500` (per una lectura falsa o un obstacle que després es mou), necessitaria gairebé 300 lectures netes consecutives per tornar a marcar-se lliure. El mapa queda «congelat».
2. **Cantonada en lloc de centre i paràmetres rígids**: `res = 0.1` i `O = 50` estaven escrits a foc dins el mètode, i `(cx - 50) * 0.1` retornava la cantonada de la cel·la en lloc del seu centre (biaix de 5 cm). A més, la cantonada és just a la frontera entre dues cel·les, i els errors d'arrodoniment dels decimals fan que `floor` caigui de vegades a la cel·la **veïna** (en Python, `0.7 / 0.1 = 6.999…` → `floor` dona `6`, no `7`). Comprovat: en una graella de 100 cel·les, **7** no tornen a ser la mateixa cel·la després de fer cel·la → metres → cel·la. Amb el centre, el punt queda a mitja cel·la i aquest problema desapareix.

**Què fa el codi actual (`drone_slam_nav/grid_map.py`):**
- Afegeix límits `l_min = -10.0` i `l_max = 10.0` i aplica al final de cada `update()`:
  ```python
  np.clip(self.grid_logodds, self.l_min, self.l_max, out=self.grid_logodds)
  ```
  Un log-odds de $\pm 10$ equival a probabilitats entre $0.000045$ i $0.999955$: altíssima certesa, zero risc d'*overflow*, i el mapa continua podent corregir-se en pocs segons si el món canvia.
- Encapsula `world_to_cell(x, y)` i `cell_to_world(cx, cy)` (retornant el **centre** `(cx - origen + 0.5) * res`), precalcula `self.l_lliure` i `self.l_ocupada` una sola vegada al constructor, i modifica la matriu *in-place* sense copiar-la tota a cada iteració.
- **Verificació:** `test_grid_update_marks_free_and_occupied` comprova que l'obstacle puja a `p > 0.5`, el punt intermedi baixa a `p < 0.5`, i que `world_to_cell(*cell_to_world(57, 43)) == (57, 43)`.

#### 4.3.2 Canvis en com es fa servir el codi (important si compares amb l'original)

| Abans (`codi_a_transformar.txt`) | Ara (`drone_slam_nav/`) | Per què |
| :--- | :--- | :--- |
| `predict()` i `correct()` cridaven la variable global `robotet` per obtenir les matrius. | Tot és dins la classe `EKF` (`ekf.predict(trans, rot1, rot2)`, `ekf.correct(z, landmarks)`), que no sap res del robot real. | El «cervell» (EKF) queda separat de la «realitat»; és el que permet substituir `robotet` per Gazebo a la Fita 2. |
| `A_star` retornava el camí **al revés** i el pas següent era `trajectoria[-2]`. | `a_star` retorna `[start, ..., goal]`; el pas següent és **`cami[1]`**, i `cami == [start]` vol dir que ja hi som. | Ordre natural; menys errors en enviar waypoints a la Fita 4. |
| Si no hi havia ruta, el programa es penjava. | `a_star` retorna `[]`. | Qui el crida ha de comprovar `if not cami:` abans d'usar-lo. |
| `mu` s'inicialitzava amb enters (`np.array([[0],[0],[0]])`). | `EKF(mu0=...)` sempre converteix a `float`. | Evita divisions i assignacions enteres silencioses. |

---

## 5. Lliçons pràctiques de l'entorn (el que no surt al codi)

### 5.1 Com vam trobar els noms reals dels tòpics de PX4 1.18

L'exemple oficial `px4_ros_com/src/examples/offboard_py/offboard_control.py` fa servir `/fmu/out/vehicle_local_position` i `/fmu/out/vehicle_status` **sense sufix**. Amb PX4 1.18 aquest exemple **no rebria mai res**. Per això no el vam copiar tal com estava.

El sufix surt del camp `MESSAGE_VERSION` de cada fitxer `.msg` de `px4_msgs`:

| Missatge | `MESSAGE_VERSION` | Tòpic real |
| :--- | :---: | :--- |
| `VehicleLocalPosition` | 1 | `/fmu/out/vehicle_local_position_v1` |
| `VehicleStatus` | 4 | `/fmu/out/vehicle_status_v4` |
| `VehicleCommand`, `TrajectorySetpoint` | 0 | sense sufix (`/fmu/in/...`) |
| `OffboardControlMode` | (no en té) | sense sufix |

Regla: **versió 0 o sense versió → sense sufix; versió N ≥ 1 → `_vN`**. Sempre es confirma en directe amb `ros2 topic list | grep /fmu/` amb PX4 i el pont DDS en marxa.

### 5.2 Com escoltar un tòpic de PX4 des de la terminal

Per escoltar un tòpic de PX4 des de la terminal, a la Fita 1 sempre vam indicar el QoS explícitament, amb els mateixos valors que el node (`best_effort` + `transient_local`). Així no depens que `ros2 topic echo` endevini el QoS correcte, i fas servir exactament el mateix contracte que el teu codi:

```bash
ros2 topic echo --qos-reliability best_effort --qos-durability transient_local \
    --field-filter z /fmu/out/vehicle_local_position_v1
```

(`--field-filter z` mostra només el camp `z`; sense aquesta opció surt el missatge sencer.)

### 5.3 PX4 no arma sense estació de terra (GCS)

En la primera prova, `vehicle_status_v4` mostrava `pre_flight_checks_pass: false`. Per saber el motiu:
- El registre de PX4 deia: `WARN [health_and_arming_checks] Preflight Fail: No connection to the GCS`.
- El tòpic `/fmu/out/failsafe_flags` (amb el QoS de 5.2) tenia `gcs_connection_lost: true`.

**Solució:** obrir QGroundControl al host abans de llançar el node. Gràcies a `network_mode: host`, es connecta sol a PX4. **Vam decidir no canviar cap paràmetre de PX4** per saltar-nos aquest control: és una protecció de seguretat.

Altres avisos que surten a `failsafe_flags` i que són **normals** abans de volar:
- `offboard_control_signal_lost`: encara no hi ha cap node publicant.
- `manual_control_signal_lost`: no hi ha comandament de ràdio (en Offboard no cal).

### 5.4 On és l'origen `(0, 0)`

- L'origen de la posició local de PX4 és el **punt on s'ha inicialitzat l'estimador**, és a dir, el punt d'enlairament. `target_x:=3.0, target_y:=2.0` vol dir «3 m a l'Est i 2 m al Nord **des d'on ha enlairat**».
- En la nostra simulació, PX4 no fixa cap posició d'aparició (`PX4_GZ_MODEL_POSE` és buida), així que el dron apareix a l'**origen del món de Gazebo**. Per això, aquí, el món de Gazebo (ENU) i la posició local de PX4 convertida a ENU coincideixen.
- **Pendent de verificar (Fita 2):** PX4 va donar `heading = 2.11 rad` (121°) amb el dron aparentment mirant a l'Est (s'esperaven 90°). No afecta la Fita 1, perquè el node només manté l'orientació inicial, però s'ha d'aclarir abans d'usar el yaw a l'EKF.

### 5.5 Procediment de prova i d'aterratge

1. Al host: `~/drone_sim_ws/start_sim.sh`.
2. **Terminal 1**: pont DDS (`MicroXRCEAgent udp4 -p 8888`).
3. **Terminal 2**: PX4 + Gazebo (`PX4_GZ_WORLD=baylands make px4_sitl gz_x500_depth`). Esperar `Ready for takeoff`.
4. **Obrir QGroundControl** i esperar que connecti (vegeu 5.3).
5. **Terminal 3**: `ros2 run drone_slam_nav offboard_test --ros-args -p target_x:=3.0 -p target_y:=2.0`.
6. *(Opcional)* **Terminal 4**: `ros2 topic echo` de la posició (vegeu 5.2). Al final s'ha de veure aproximadament `x≈2, y≈3, z≈−2` (NED).

Què s'ha de veure al terminal 3: `ESPERA_POSICIO -> ESCALFAMENT -> ACTIVAR -> ENLAIRAR -> ANAR_A_PUNT -> MANTENIR` i el missatge `Objectiu assolit. Posició ENU (≈3.0, ≈2.0, ≈2.0)`.

**Per aterrar:** primer prémer **Land** a QGroundControl (el node detecta el canvi de mode, passa a `INTERROMPUT` i deixa d'enviar ordres) i després `Ctrl+C`. Si es fa `Ctrl+C` primer, PX4 deixa de rebre el senyal Offboard i, passat `COM_OF_LOSS_T` (1 s), activa la seva acció de seguretat (vegeu 2.1).

Diagnòstic ràpid:
- Es queda a `ACTIVAR` repetint «Demanant...» → PX4 no deixa armar; mirar el missatge de QGroundControl (sovint és el de 5.3).
- No passa mai de `ESPERA_POSICIO` → el pont DDS no està connectat a PX4.

### 5.6 Particularitats del contenidor Docker

- **Fitxers de `root`:** dins del contenidor s'executa tot com a `root`, i els fitxers que crea (p. ex. `__pycache__/` en compilar o passar tests) queden com a propietat de `root` a la carpeta compartida. Després de compilar o testejar convé esborrar-los des del contenidor:
  `docker exec px4_ros2_sim rm -rf /workspace/ros2_ws/src/drone_slam_nav/drone_slam_nav/__pycache__ /workspace/ros2_ws/src/drone_slam_nav/test/__pycache__`
- **`colcon test` deia «NO TESTS RAN»:** `colcon` només usa `pytest` si `setup.py` el declara com a dependència de test. Si no el troba, usa `unittest`, que no reconeix les funcions `test_*`. Per això `setup.py` té `extras_require={'test': ['pytest']}`.
- **PX4 en segon pla i `HEADLESS=1`:** `HEADLESS=1` arrenca Gazebo **sense finestra** (útil per a comprovacions ràpides, com llistar tòpics). Independentment d'això, si PX4 corre en segon pla sense una terminal interactiva (`docker exec` sense `-it`), la seva consola escriu `pxh>` sense parar i omple el registre; per això, en aquestes proves, PX4 s'atura tan bon punt s'ha acabat. Per veure el vol, s'arrenca normal amb `start_sim.sh` i `docker exec -it`.

---

## 6. Glossari per a principiants (amb exemples del nostre codi)

| Terme | Definició clara | Exemple concret del nostre projecte |
| :--- | :--- | :--- |
| **Node** | Un programa independent que fa una tasca concreta dins de ROS 2 (com un treballador especialitzat en una fàbrica). Un robot complet sol tenir diversos nodes corrent a la vegada. | La classe `OffboardTest(Node)` a `offboard_test.py`, que es registra amb el nom `'offboard_test'`. |
| **Tòpic** (*Topic*) | Un canal de comunicació amb nom (com un canal de ràdio o un grup de Telegram) pel qual viatgen dades contínuament en un sol sentit. Qualsevol node hi pot escriure o escoltar. | `/fmu/out/vehicle_local_position_v1` (posició del dron) o `/fmu/in/trajectory_setpoint` (on volem que vagi). |
| **Missatge** (*Message*) | L'estructura de dades exacta (els «camps» del formulari) que viatja per un tòpic. Cada tòpic només accepta un tipus de missatge. | `TrajectorySetpoint` (té `position`, `velocity`, `yaw`, `timestamp`), `VehicleStatus` (té `arming_state`, `nav_state`). |
| **Publisher** | L'objecte dins d'un node encarregat d'**enviar** missatges a un tòpic. No sap (ni li importa) quants nodes l'estan escoltant. | `self.pub_setpoint = self.create_publisher(TrajectorySetpoint, TOPIC_SETPOINT, qos)` i `self.pub_setpoint.publish(msg)`. |
| **Subscriber** | L'objecte dins d'un node encarregat d'**escoltar** un tòpic. Cada vegada que hi arriba un missatge, avisa el nostre codi executant un *callback*. | `self.create_subscription(VehicleLocalPosition, TOPIC_LOCAL_POSITION, self._on_position, qos)`. |
| **Callback** | Una funció que **no crides tu directament**, sinó que dones a ROS 2 perquè la cridi automàticament quan passa un esdeveniment (arriba un missatge o sona un temporitzador). | `_on_position(self, msg)`, `_on_status(self, msg)` i `_tick(self)` a `offboard_test.py`. |
| **Timer** | Un rellotge despertador dins del node que dispara una funció (*callback*) periòdicament a una freqüència fixa. | `self.create_timer(0.1, self._tick)` crida `_tick` cada `0.1` s (10 Hz) per mantenir viu el mode Offboard. |
| **QoS** (*Quality of Service*) | Les «regles del contracte» de xarxa d'un tòpic (fiabilitat, persistència de l'últim missatge, mida de cua). Publisher i subscriber han de ser compatibles perquè DDS els connecti. | `QoSProfile(reliability=BEST_EFFORT, durability=TRANSIENT_LOCAL, history=KEEP_LAST, depth=1)` obligatori per parlar amb PX4. |
| **`ament_python`** | El tipus de paquet ROS 2 per a projectes escrits purament en Python (sense C++). Indica a `colcon` que ha d'instal·lar el paquet fent servir `setup.py`. | Declarat a `package.xml` dins `<export><build_type>ament_python</build_type></export>`. |
| **`colcon`** | L'eina de línia d'ordres de ROS 2 que compila, instal·la i passa els tests als paquets del teu workspace (`ros2_ws`), generant les carpetes `build/`, `install/` i `log/`. | `colcon build --packages-select drone_slam_nav --symlink-install` i `colcon test --packages-select drone_slam_nav`. |
| **`--symlink-install`** | Una opció de `colcon build` que, en lloc de *copiar* els teus fitxers `.py` dins `install/`, hi crea **enllaços simbòlics** (accessos directes) cap als fitxers reals de `src/`. Així, quan edites un `.py`, els canvis tenen efecte a l'instant sense haver de recompilar (només cal recompilar si afegeixes fitxers nous o canvies `setup.py`/`package.xml`). | Usat a l'ordre de compilació del nostre paquet dins `px4_ros2_sim`. |
