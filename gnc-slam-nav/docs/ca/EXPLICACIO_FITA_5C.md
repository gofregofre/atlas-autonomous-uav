> **Idioma:** [English](../MILESTONE_5C.md) | **Català**

# Guia d'Enginyeria de la Fita 5 (part 5c): sensor de distància al terra i navegació 3D sense GPS

Aquesta guia no explica el Python línia a línia. Explica **quins programes hi ha en marxa, com es passen les dades (per on, a quina freqüència, amb quin QoS i quin rellotge)** i **quines fórmules i decisions** hi ha darrere de cada peça. Cada xifra porta l'etiqueta de què és: **mesurada** (en una prova a terra o un vol del 8 de desembre de 2026), **calculada** (aquí mateix o pels tests) o **no mesurada**. Les investigacions completes, amb les hipòtesis falses, són a `DIARI_ERRORS.md` §40–§45; el pla, a `PLA_FITA_5C.md`.

**Estat de la guia:** Part A = Fase 32 (sensor de distància al terra, vol `c1`), Part B = Fase 33 (mapa d'ocupació 3D), Part C = Fase 34 (planificador 3D) i Part D = Fase 35 (seguidor 3D, vols `c2` i `c3`), escrites. Fita 5c completa (codi del P35 al commit `033b9bf`). Investigacions del P35: DIARI §46–§52.

> **Resultats de la Fase 32 (vol `c1`, sense GPS, 8/12/2026 16:27):**
> - Un làser d'1 raig cap avall permet tornar a la zona morta d'efecte terra **real** (`EKF2_GND_EFF_DZ = 4`), sense el pegat de simulació (`= 0`) de la 5a.
> - Vol `c1`: **10/10 criteris**. Error d'alçada PX4 − realitat màx **0,247 m** (límit 0,25 m; abans, amb `DZ = 4` i sense làser, **−1,65 m**), error horitzontal màx 0,117 m, 0 failsafes.
> - L'efecte terra s'apaga en enlairar-se (entre 0,31 i 0,84 m), i el làser se suma a l'EKF2 amb 1.907 mostres fusionades i 0 rebutjades.

> **Resultats de la Fase 33 (prova a terra 5a, dron desarmat, sense GPS, 8/12/2026):**
> - Mapa de **144 × 144 × 32 vòxels de 0,25 m** (36 × 36 × 8 m) construït amb el LiDAR 3D i la pose de l'EKF2, **2 cops per segon**.
> - Una escombrada (2.380 rajos) s'integra en **8,4–10,5 ms** de mitjana (mesurat al node). Al test, 2.500 rajos en **5,7 ms** i l'inflat de seguretat en **3,8 ms** (mesurat).
> - El node gasta **4,47 % d'un nucli** (mesurat en 160 s; criteri < 5 %). La 1a versió en gastava 13,1 % per culpa de ROS 2, no del mapa (§3).
> - La visió continua arribant a PX4 sense forats: interval màx **115,2 ms** en 180 s (criteri < 150 ms).
> - **Els 15 obstacles reals hi surten.** La llosa de `building_frame_e` (3,4 m) no, i és per geometria (§5).

> **Resultats de la Fase 34 (tests + prova a terra 7a, dron desarmat, sense GPS, 8/12/2026):**
> - Camí 3D sobre el mapa: Weighted A* de 26 veïns en **2 passades** + línia de visió 3D + B-spline verificada, cada ~0,4 m.
> - Sobrevola `hesco_w` a **z 3,12–3,14 m** (cim real 2,20 m) i passa sota la llosa de `building_frame_e` a **z 1,9–2,1 m**, entre els pilars (mesurat a la 7a; la llosa, només amb el mapa sintètic dels tests).
> - Temps de planificació amb tota la pila: **p95 57,9 ms** (criteri < 60 ms; mediana 20,2 ms, però la mostra és bimodal: ~6 ms amb el mapa conegut i ~51 ms dins del desconegut).
> - CPU del node **3,48 %** replanificant cada 2 s; la visió a PX4 continua sense forats (interval màx **118 ms**).
> - **Lliçó principal:** el planificador només evita el que el mapa sap. Des de terra el mapa és desconegut al **~95 %**, i un camí pot acabar a **0,30 m** d'una paret que encara no s'ha vist (§C.6).

> **Resultats de la Fase 35 (vols `c2` i `c3`, sense GPS, nit del 8 al 9/12/2026):**
> - Seguidor 3D (`path_follower_3d`) + launch `fita5c_nav3d`: la pila 5c sencera vola sola d'una punta a l'altra, sense GPS.
> - `c2` (3r intent) **10/10**: sobrevola `hesco_w` (2,20 m) a **3,17–3,19 m** reals; `c3` (1r intent) **10/10**: passa **per sota** de la llosa de 3,40 m a **1,77 m** com a màxim. Alçades absolutes ENU de Gazebo; respecte del punt d'armat són 0,10 m més (D.8).
> - Criteri 1 mesurat contra l'**objectiu efectiu** (l'últim `/plan`): **0,19 m** (`c2`) i **0,20 m** (`c3`). Contra l'objectiu **demanat**: 0,92 m xy (`c2`) i 1,33 m 3D (`c3`) (D.7).
> - 4 decisions preses de nit, sense l'usuari (D.14). Una d'elles, la columna lliure del làser (`clear_column_below`), no es va activar en aquests vols; **sí que s'ha activat en un vol extra (`c4`, 9/12 tarda: 7 cops)**, però aquell vol no va arribar a l'objectiu (D.6, D.15).

---

# Part A — Fase 32: sensor de distància al terra i efecte terra real

## A.0 Respostes ràpides

- **"Quin problema resol?"** A la 5a, sense GPS, l'alçada depenia del baròmetre. Quan les hèlices bufen contra el terra, la pressió sota el dron canvia i el baròmetre "menteix" (**efecte terra**). PX4 ho sap i, prop del terra, ignora el baròmetre dins d'una zona morta de **4 m** (`EKF2_GND_EFF_DZ`). Sense res més, al vol `b7c` l'EKF2 va creure **1,98 m** amb el dron a **0,47 m**: error **−1,65 m** durant 10 s (mesurat, DIARI §26). La 5a ho va tapar posant la zona morta a 0, cosa que en un dron real no es pot fer.
- **"Què s'hi ha afegit?"** Un telèmetre làser d'**1 raig que mira cap avall** (*rangefinder*), com els que porten els drons reals per aterrar. Mesura la distància al terra 50 cops per segon amb un soroll de σ = 0,01 m (configurat al model).
- **"I llavors?"** Amb la distància al terra vàlida, PX4 sap quan és a prop del terra de debò: l'efecte terra només s'activa per sota de **0,5 m** (`EKF2_GND_MAX_HGT`), i no 10 s seguits a cegues.
- **"El làser mana l'alçada?"** No. La referència continua sent el baròmetre (`EKF2_HGT_REF = 0`). El làser ancora l'alçada només a prop del terra i lent, i en creuer només corregeix l'**estat del terreny** (§A.3). Així, sobrevolar un mur de 2,2 m no fa "saltar" el dron 2,2 m.

## A.1 Processos i camí de les dades

No hi ha cap node ROS 2 nou: tot passa dins de Gazebo i PX4. El que canvia és el **model** (`x500_lidar3d_rng`, que és el `x500_lidar3d` de la 5a amb el làser afegit) i el **perfil de paràmetres** (`PX4_PARAMS=sense_gps_rng`).

```
Gazebo: sensor "lidar" (gpu_lidar 1×1, 50 Hz) al link "lidar_sensor_link"
   │  gz.msgs.LaserScan a /world/baylands/model/x500_lidar3d_0/link/lidar_sensor_link/sensor/lidar/scan
   ▼
PX4 GZBridge (SIM_GZ_EN_LIDAR = 1) ── llegeix ranges[0] i l'orientació ──► uORB distance_sensor
   ▼
EKF2 (només si orientation = 25 = "cap avall") ──► alçada, estat del terreny, efecte terra
   ▼
ROS 2: /fmu/out/vehicle_local_position_v1 (dist_bottom, dist_bottom_valid)
       /fmu/out/estimator_status_flags     (cs_rng_hgt, cs_rng_terrain, cs_gnd_effect, cs_rng_fault)
```

- **`/fmu/out/distance_sensor` no existeix** al pont DDS de PX4 1.18 (només hi ha l'entrada `/fmu/in/distance_sensor`). Des de ROS 2, el làser es veu indirectament: `dist_bottom` (alçada sobre el terra que estima l'EKF2) i els flags `cs_rng_*`.
- **Freqüències:** làser 50 Hz (configurat; **no mesurat** a ROS 2 perquè no hi arriba); `vehicle_local_position` ~50 Hz i `estimator_status_flags` ~5 Hz (segons el pla, **no mesurat** en aquesta fita).
- **Noms obligatoris:** el `GZBridge` busca exactament un link `lidar_sensor_link` amb un sensor `lidar`. No xoca amb el LiDAR 3D, que es diu `lidar3d_link` / `lidar3d`.

## A.2 La trampa de l'orientació (DIARI §40)

L'EKF2 **només** fa servir el sensor si `distance_sensor.orientation == 25` (*cap avall*). Qualsevol altre valor, i l'ignora en silenci. El `GZBridge` posa el 25 només si l'orientació que rep de Gazebo és $q_{down} = (w\,0;\ x\,1;\ y\,0;\ z\,0)$ amb tolerància **0,03**.

- **Com s'aconsegueix al model:** el link gira **pitch +90°** (`0 0 -0.05 0 1.570796 0`: l'eix X del sensor, que és la direcció del raig, apunta avall) i el sensor gira **roll 3,14**. Ha de ser 3,14 i **no 3,141593**: aquest últim és més gran que π, Gazebo el normalitza a −π i dona $q_x = -1$ (comprovat amb `gz sdf -p`, pla §1.1).
- **La falsa alarma:** compondre les dues rotacions dona (0; 0,707; 0; −0,707) (calculat), que **no** quadra amb `q_down`. Abans de tocar res es va **mesurar** el missatge real: Gazebo envia l'orientació del sensor **respecte del seu link**, només el roll 3,14 → **(w 0,0008; x 1,0)** (mesurat). PX4 hi va posar `orientation 25`. Lliçó: mesurar el missatge abans de "corregir" un càlcul.
- **En un dron real** l'orientació es configura amb un paràmetre (`SENS_*_ROT`), no es dedueix.

## A.3 Com fa servir el làser l'EKF2 (pla §1.2, llegit al codi de PX4)

Tres modes possibles de `EKF2_RNG_CTRL` i de la referència d'alçada:

| Configuració | Què passa en sobrevolar `hesco_w` (2,2 m) | Veredicte |
|---|---|---|
| Alçada 100 % làser (`EKF2_HGT_REF = 2`) | el terra "puja" 2,2 m de cop → el dron creu que ha baixat i **puja 2,2 m** | descartat |
| Baròmetre + làser sempre (`RNG_CTRL = 2`) | cops transitoris de *z* quan l'esglaó passa la porta de l'EKF2 | no òptim |
| **Baròmetre + làser condicional (`RNG_CTRL = 1`)** | en creuer el làser només mou l'**estat del terreny**; la *z* del dron no es toca | **triat** |

Amb `RNG_CTRL = 1` hi ha dues maneres de fusionar el làser:
- **`rng_hgt` (ancorar l'alçada al làser):** només si l'alçada és < **`A_HMAX` = 1,8 m** i la velocitat < **`A_VMAX` = 0,5 m/s**. És el cas de l'enlairament i l'aterratge. També calibra el biaix del baròmetre.
- **`rng_terrain` (estimar on és el terra):** sempre que hi hagi lectura vàlida. L'EKF2 porta un estat "alçada del terreny" i la distància al terra és $\text{dist\_bottom} = z_{dron} - z_{terreny}$. Un mur a sota fa pujar $z_{terreny}$, no baixar $z_{dron}$.

**Efecte terra amb i sense làser:**

$$\text{sense làser: } gnd\_effect \text{ actiu fins a } 10\text{ s després d'enlairar (amaga errors de fins a 4 m)}$$
$$\text{amb làser vàlid: } gnd\_effect = (\text{dist\_bottom} < 0{,}5\text{ m})$$

**Altres detalls del codi:** la comprovació cinemàtica del làser (`EKF2_RNG_K_GATE`) s'apaga quan el dron es mou a més de 0,32 m/s en horitzontal, i `EKF2_RNG_FOG` (3 m) només rebutja salts de més de 6 m. Per això un esglaó de 2,2 m es tracta com a terreny i no com a error.

**Paràmetres del perfil `sense_gps_rng`** (`scripts/px4_sense_gps_rng.env` = `px4_sense_gps.env` + aquests canvis):

| Paràmetre | Valor | Per què |
|---|---|---|
| `EKF2_GND_EFF_DZ` | **4** | valor real de PX4 (la 5a el tenia a 0) |
| `EKF2_HGT_REF` | 0 | el baròmetre és la referència d'alçada |
| `EKF2_RNG_CTRL` | 1 | làser condicional |
| `EKF2_RNG_A_HMAX` | 1,8 m | `rng_hgt` només per sota |
| `EKF2_RNG_A_VMAX` | 0,5 m/s | `rng_hgt` només lent |
| `EKF2_RNG_POS_Z` | 0,05 m | el làser és 5 cm per sota de `base_link` |

Com a la 5a, el `rcS` de PX4 aplica `PX4_PARAM_NOM=valor` en arrencar i **ho desa** a `parameters.bson`. Es desfà amb `px4_tornar_gps.sh`, que també torna els `EKF2_RNG_*` als valors per defecte (`A_HMAX` 5, `A_VMAX` 1, `POS_Z` 0).

## A.4 Prova a terra 2a (dron desarmat, mesurat)

| Què es mira | Mesurat | Significat |
|---|---|---|
| `gz sdf -p` del model | vàlid | el SDF és correcte |
| orientació del `LaserScan` | (w 0,0008; x 1,0) = `q_down` | PX4 el marcarà cap avall |
| `distance_sensor` a PX4 | orientation **25**, 0,1865 m | l'EKF2 l'acceptarà |
| `dist_bottom_valid` / `dist_bottom` | True / **0,228 m** | l'EKF2 sap l'alçada sobre el terra |
| `dist_bottom_sensor_bitfield` | 1 | la font és el làser |
| `cs_rng_terrain` / `cs_rng_hgt` / `cs_rng_fault` | True / True / False | fusiona, a terra ancora l'alçada, cap fallada |

## A.5 Vol `c1` (ruta `2,0 2,2,90 0,0`, 0,7 m/s, ulog `2026-12-08/16_25_42.ulg`)

| # | Criteri | Límit | Mesurat | |
|---|---|---|---|---|
| 1 | Punts i aterratge autònom | `ATERRAT` | 3/3 punts, aterra sol (últim punt a 0,20 m) | passa |
| 2 | Failsafes | 0 | **0** | passa |
| 3 | Setpoints a PX4 | màx < 300 ms | **148 ms** | passa |
| 4 | Visió, arribada | màx < 200 ms | **112 ms** (armat) | passa |
| 5 | Visió rebutjada | 0 | **0** (ràtio de posició màx 0,009; yaw 434/434) | passa |
| 6 | Error horitzontal (vigilant) | ≤ 0,35 / RMS ≤ 0,12 m | **0,117 / 0,050 m** | passa |
| 7 | **Error d'alçada (vigilant)** | ≤ 0,25 m | **0,247 m**, RMS 0,149 m | passa per **3 mm** |
| 8 | Làser i efecte terra (ulog) | `rng_terrain`; `gnd_effect` False per sobre de 0,6 m; 0 salts de *z* > 0,3 m | `rng_terrain` **100 %**; `gnd_effect` **0/34** mostres per sobre de 0,6 m; salt màx **0,006 m**; **1.907** fusionades, **0** rebutjades | passa |
| 9 | Distància real mínima a una superfície | ≥ 0,70 m | **3,85 m** | passa |
| 10 | Processos nous en vol | 0 | 0 (per construcció) | passa |

**Comparació de l'error d'alçada sense GPS (mesurat):**

| Vol | Configuració | Error d'alçada |
|---|---|---|
| `b7c` (5a) | `DZ = 4`, sense làser | **−1,65 m** durant 10 s |
| `b7d`, `b7e` (5a) | `DZ = 0` (pegat de simulació) | 0,14–0,31 m |
| **`c1` (5c)** | **`DZ = 4` + làser (configuració real)** | **0,247 m** |

## A.6 El biaix de +0,24 m que neix a terra (DIARI §41, obert)

- **Què passa (mesurat):** l'error d'alçada passa de **+0,01 a +0,24 m entre 2 i 3 s després d'armar, amb el dron encara a terra**, just quan `gnd_effect` s'activa (motors accelerant). Després baixa a poc a poc: +0,20 m (9 s), +0,10 m (22 s), +0,12–0,15 m fins al final.
- **Per què el làser no ho arregla, tot i fusionar-se:** `dist_bottom` segueix el làser al centímetre (1,38 vs 1,39 m a t+6 s), però la correcció se l'emporta l'**estat del terreny**: dins de l'EKF2, el terra "puja" 0,24 m i la *z* del dron no es corregeix. Amb `EKF2_HGT_REF = 0`, el làser és un ajut, no la referència.
- **Hipòtesi (no verificada):** el transitori d'enlairar (empenta creixent amb el dron recolzat a terra) fa pujar la velocitat vertical que s'integra de la IMU, i amb la zona morta activa el baròmetre no pot tirar-la avall.
- **Lliçó:** que un sensor es fusioni amb 0 rebuigs no vol dir que corregeixi l'estat que esperes; cal mirar **quin estat** s'emporta la innovació (la diferència entre el que el sensor mesura i el que l'EKF2 esperava).

## A.7 Eines i trampes del P32

- `scripts/ulog_rng.py <ulog> [segons]` (pila aturada): orientació, `rng_terrain` %, `gnd_effect` per alçada, salts de *z*, mostres fusionades i rebutjades.
- `scripts/px4_params_estat.sh`: ara també mostra `EKF2_RNG_*`, `SIM_GZ_EN_LIDAR` i els flags `cs_rng_*` / `cs_gnd_effect`.
- **Trampes:** `3.14` i no `3.141593` a la pose del sensor; noms `lidar_sensor_link` / `lidar` exactes; `PX4_PARAMS` queda desat a `parameters.bson` (cal `px4_tornar_gps.sh` en acabar).

---

# Part B — Fase 33: mapa d'ocupació 3D

## 0. Respostes ràpides

- **"Per què un mapa 3D, si ja en teníem un de 2D?"** El mapa 2D de la Fita 4 era una llesca a l'alçada del dron: no sap si un mur fa 1 m o 5 m. Per decidir "el sobrevolo o el voreja" o "passo per sota de la llosa" cal saber què hi ha a cada alçada.
- **"Què és un vòxel?"** Un píxel en 3D: un cub de 0,25 × 0,25 × 0,25 m. El mapa és una taula de 663.552 cubs, i de cadascun es guarda quanta evidència hi ha que estigui ple.
- **"Per què no OctoMap, que és l'estàndard?"** No està instal·lat al contenidor, obliga a fer servir TF2 (que la nostra pila no té) i el planificador en Python hauria de tornar a convertir-lo a NumPy. La zona de combat és petita: una taula densa hi cap sencera en 2,65 MB (calculat) i es fa servir directament amb NumPy.
- **"El mapa fa trampa?"** No. Es construeix amb la pose que **estima** l'EKF2 (`/px4/pose`) i l'actitud de PX4, mai amb `/ground_truth`. Si l'EKF2 s'equivoca, el mapa surt desplaçat, com en un dron real.
- **"Per què el núvol SENCER i no el filtrat de KISS-ICP?"** `ground_filter` treu els punts a més d'1 m per sota del LiDAR. Volant a 2 m tallaria a 1,33 m del terra i esborraria els sacs de sorra (1,2 m) i la runa baixa. El mapa necessita veure fins al terra.
- **"Cada quant s'actualitza?"** El LiDAR envia 10 núvols per segon. El mapa n'integra 2 per segon i publica 1 cop per segon. N'hi ha prou: a 0,7 m/s el dron avança 0,35 m entre integracions, poc més d'un vòxel (calculat).

---

## 1. Quins programes hi ha en marxa i com es parlen

### 1.1 Processos (prova a terra del P33)

Respecte de la 5a només n'hi ha un de nou: `mapper_3d`. A la prova s'engegava amb un launch temporal. Al P35 anirà dins de `fita5c_nav3d.launch.py`; mentrestant, a mà (`COM_ENGEGAR.md`, secció 5c).

| On | Procés | Què fa |
|---|---|---|
| Contenidor | `gz sim -s` + `px4` | Simulador i autopilot (model `x500_lidar3d_rng`, perfil `sense_gps_rng`) |
| Contenidor | cadena LiDAR de la 5a (`fita5.launch.py ev:=true`) | KISS-ICP → `ev_publisher` → EKF2; jutges `odom_monitor`, `ev_monitor`, `nav_monitor`, `vigilant` |
| Contenidor | `px4_pose` | `/fmu/out/vehicle_odometry` (NED) → `/px4/pose` (ENU, 20 Hz) |
| Contenidor | **`mapper_3d`** | LiDAR + pose + actitud → mapa 3D |
| Contenidor | `rviz2` | Mostra `/map3d/occupied` sobre els obstacles reals (`/obstacles/markers`) |

### 1.2 Tòpics de `mapper_3d`

| Tòpic | Sentit | Tipus | Freqüència | QoS | Mida per missatge |
|---|---|---|---|---|---|
| `/lidar3d/points` | entra | `PointCloud2`, marc `lidar3d_link` | **10 Hz** (mesurat 9,99) | `sensor_data` (BEST_EFFORT) | 16 × 360 = 5.760 punts; ~184 KB si cada punt ocupa 32 B (**no mesurat**) |
| `/px4/pose` | entra | `PoseWithCovarianceStamped`, ENU | **20 Hz** (mesurat 19,9) | RELIABLE, depth 10 | ~0,4 KB |
| `/fmu/out/vehicle_attitude` | entra | quaternió de PX4 (FRD→NED) | **~50 Hz** (mesurat 49,3–49,8) | BEST_EFFORT + TRANSIENT_LOCAL (regla de PX4) | < 0,1 KB |
| `/map3d/grid_bytes` | surt | `UInt8MultiArray` | **1 Hz** | RELIABLE + TRANSIENT_LOCAL, depth 1 | **663.552 B** (1 byte per vòxel) → 0,66 MB/s (calculat) |
| `/map3d/occupied` | surt | `PointCloud2` xyz, marc `map` | **1 Hz** | RELIABLE + TRANSIENT_LOCAL, depth 1 | 12 B per vòxel ocupat: 2.650 × 12 = 31,8 KB (calculat amb la xifra mesurada) |

**Per què TRANSIENT_LOCAL a la sortida:** qui se subscrigui tard (RViz, o el planificador del P34) rep l'últim mapa a l'instant, sense esperar el següent segon.

**Per què `UInt8MultiArray` i no un missatge propi:** el nostre paquet és 100 % Python i un tipus de missatge propi obligaria a crear un paquet C++. La forma, l'origen i la resolució viatgen dins del text de les etiquetes de `layout.dim`, per exemple `x|origin=-18.0|res=0.25`. Fa falta perquè `size` i `stride` només admeten enters positius, i l'origen és −18 m.

**Codis del byte:** 0 = desconegut (no s'hi ha passat mai cap raig), 1 = lliure, 2 = ocupat.

### 1.3 Rellotges

- Cada núvol que arriba es guarda amb **la pose i l'actitud d'aquell moment**, no amb les de quan s'integra (fins a 0,5 s després). Si no, a 30°/s de gir el mapa s'integraria amb un rumb equivocat de fins a 15° (calculat).
- La "frescor" es mesura amb el **rellotge del procés** (`time.monotonic`): si la pose o l'actitud tenen més de **0,5 s** quan arriba el núvol, aquell núvol no s'integra. És el mateix límit que fa servir `ground_filter`.
- No s'integra tampoc si `|roll|` o `|pitch|` > **25°**. Sí que s'integra a terra, perquè el mapa vegi els obstacles abans d'enlairar-se.

---

## 2. Les matemàtiques de cada pas

### 2.1 De metres a vòxel

$$i_x = \left\lfloor \frac{x - x_0}{0{,}25} \right\rfloor,\quad i_y = \left\lfloor \frac{y - y_0}{0{,}25} \right\rfloor,\quad i_z = \left\lfloor \frac{z - z_0}{0{,}25} \right\rfloor,\qquad (x_0, y_0, z_0) = (-18;\ -18;\ -0{,}5)\ \text{m}$$

- X, Y ∈ [−18, 18) m → 144 vòxels; Z ∈ [−0,5, 7,5) m → 32 vòxels. El mig metre per sota de 0 és per al terreny de `baylands`, que no és pla.
- Exemple (test): el punt (0,3; −0,1; 2,0) m cau al vòxel (73, 71, 10).
- Memòria: 663.552 vòxels × 4 B (`float32`) = **2,65 MB** (calculat i comprovat al test). A més hi ha una taula de "observat sí/no" (0,66 MB). Tot cap a la memòria cau L3 del Ryzen (16 MB).

### 2.2 Log-odds: sumar evidència en lloc de multiplicar probabilitats

Cada vòxel guarda $L = \ln\frac{p}{1-p}$, on *p* és la probabilitat que estigui ple. Comença a 0 (p = 0,5: no ho sé). Les mesures se **sumen**:

| Esdeveniment | Suma | Equival a | D'on surt |
|---|---|---|---|
| un raig hi acaba (impacte) | **+1,7** | p 0,85 | blueprint de la 5c |
| un raig hi passa | **−0,4** | p 0,40 | blueprint de la 5c |
| límit superior | **+3,5** | p 0,97 | valor per defecte d'OctoMap |
| límit inferior | **−2,0** | p 0,12 | valor per defecte d'OctoMap |
| llindar d'ocupat (`occ_th` 0,65) | **0,62** | p 0,65 | pla |

Conseqüències (calculades i comprovades als tests):
- **1 sol impacte ja és ocupat** (1,7 > 0,62). Un obstacle apareix a la primera escombrada.
- Un vòxel ple del tot (3,5) torna a lliure després de $\lceil (3{,}5-0{,}62)/0{,}4 \rceil = $ **8 rajos** que hi passin: **4 s** a 2 Hz. Per això calen els límits: sense límit superior, un obstacle vist durant 1 minut necessitaria minuts per esborrar-se.
- Un vòxel vist ocupat un sol cop (1,7) es buida amb 3 rajos.

### 2.3 Raycasting: què és lliure i què és ple

Per a cada punt del LiDAR, el raig va des del LiDAR fins al punt:
- **Vòxel on acaba:** +1,7 (si és a ≤ 20 m).
- **Vòxels travessats:** −0,4. Es calculen amb mostres cada **0,125 m** (mig vòxel) al llarg del raig: un raig de 20 m són 160 mostres.
- **Si el punt és a més de 20 m:** el raig es talla a 20 m i només allibera (més lluny, l'error angular fa la posició massa incerta; vegeu §2.4).
- **Regla d'un cop per escombrada:** encara que 10 rajos travessin el mateix vòxel, rep −0,4 un sol cop. Si un raig hi acaba i un altre hi passa, **guanya l'impacte**. Si no, el terra vist de biaix s'esborraria a si mateix.
- **Rajos sense retorn** (el LiDAR mira el cel amb els anells de dalt): el núvol els dona com a infinit i s'ignoren. Per això, de 2.880 rajos (16 anells × 180 direccions, `azimuth_stride=2`) n'arriben **2.380 útils** (mesurat).

**Cost:** 2.500 rajos de 2–20 m són ~223.000 mostres (mesurat al perfil). La 1a versió del codi feia **29,6 ms**; treballant en unitats de vòxel i `float32`, un eix cada vegada, en fa **5,7 ms** (mesurat; el resultat és idèntic, ho comproven els mateixos tests). Pitjor cas, tots els rajos a 20 m: **8,6 ms**.

**Limitació honesta:** amb mostres cada 0,125 m, un raig que només talla una cantonada d'un vòxel en menys de 0,125 m pot no marcar-lo. No fa mal: aquell vòxel simplement es queda com estava.

### 2.4 Del LiDAR al mapa

$$\mathbf{p}_{map} = R\,(\mathbf{p}_{LiDAR} + [0;\ 0;\ 0{,}33]) + \mathbf{p}_{dron},\qquad \text{origen del raig} = R\,[0;\ 0;\ 0{,}33] + \mathbf{p}_{dron}$$

- 0,33 m: el LiDAR va muntat 0,33 m per sobre de `base_link`, sense gir.
- $R$ = rotació del cos (FLU) al món (ENU) a partir del quaternió de PX4: $R = R_{ENU\leftarrow NED}\cdot R(q)\cdot R_{FRD\leftarrow FLU}$ (la mateixa funció que fa servir `lidar_stabilizer`). Test de control: amb el quaternió identitat (morro al nord), un punt 5 m endavant ha de quedar a (0; 5; 2,33) m en ENU.
- **Per què importa l'actitud:** un error de rumb d'**1°** desplaça un punt a 20 m **0,35 m** ($20 \cdot \sin 1°$, calculat), més d'un vòxel. És la limitació de rumb de la 5a (±1°, DIARI §26), i és una de les raons de l'inflat de seguretat.

### 2.5 Inflat cilíndric: el dron no és un punt

El planificador del P34 tractarà el dron com un punt i, per compensar-ho, "engreixarà" els obstacles. Com que l'x500 és més ample que alt, l'engreix és un **cilindre**:

- **Radi horitzontal** 0,90 m → $\lceil 0{,}90/0{,}25 \rceil$ = **4 vòxels = 1,00 m** efectius. Radi de les hèlices 0,386 m + marge per error de l'EKF2 i de rumb.
- **Semialçada** 0,70 m → **3 vòxels = 0,75 m** efectius.
- S'arrodoneix sempre **cap amunt**: el marge real mai és més petit que el demanat.
- **Truc de càlcul (separable):** cilindre = segment en Z × disc en XY. Primer s'estira cada columna 3 vòxels amunt i avall (`maximum_filter1d`), i després cada capa s'engreixa amb un disc ($d_x^2 + d_y^2 \le 4^2$ → **49** vòxels, `cv2.dilate`). Un sol vòxel ocupat es converteix en **49 × 7 = 343** (comprovat al test). Cost: **3,8 ms** (mesurat), contra 80,5 ms d'un camp de distàncies 3D complet (mesura del blueprint).
- **Comprovació amb `building_frame_e`** (calculat al blueprint): entre els pilars queda 3,4 − 2 × 0,90 = **1,60 m** lliures; sota la llosa, 3,4 − 0,75 − 0,75 = **1,90 m**. Hi cap.

---

## 3. Per què el primer `mapper_3d` gastava 13,1 % (DIARI §42)

| Peça | CPU (perfil de 40 s) | Etiqueta |
|---|---|---|
| Integrar el núvol (2 Hz × ~9 ms) | 1,9 % | mesurat |
| Publicar el mapa (1 Hz × ~5 ms) | 0,8 % | mesurat |
| Callback d'actitud (50 Hz) | 0,6 % | mesurat |
| Agafar i descodificar missatges | 1,9 % | mesurat |
| **Maquinària de l'executor de `rclpy`** | **~8 %** | resta fins al 13,1 % mesurat |

- **Experiment clau (mesurat):** una subscripció **buida** a l'actitud de PX4 (49,3 Hz) gasta **5,3 % d'un nucli = 1,08 ms per missatge**. A cada missatge, l'executor per defecte de `rclpy` torna a preparar tota l'espera. `mapper_3d` en rebia ~80/s i només en feia servir 2 de cada tipus per segon.
- **Solució**, sense canviar el disseny:
  1. Subscripcions **`raw=True`**: el callback només guarda els bytes i l'hora d'arribada. Es descodifica a 2 Hz, i només el que s'integra.
  2. **`EventsExecutor`** (`rclpy.experimental`, inclòs al Jazzy): **0,40 ms per missatge** (mesurat, 2,7× menys).
  - Resultat: **4,47 %** d'un nucli (mesurat, 160 s, amb RViz subscrit).
- **Per què importa per a la resta de la fita:** qualsevol node Python que escolti tòpics de PX4 de 50–200 Hz paga un 5–20 % d'un nucli abans de fer res. `px4_pose`, que rep `vehicle_odometry` a ~190 Hz, gasta **11 %** (mesurat). En un dron real, amb un ordinador de bord més petit, aquest cost encara pesa més.

---

## 4. Prova a terra 5a (8/12/2026, dron desarmat)

Configuració: `x500_lidar3d_rng` + `sense_gps_rng`, `HEADLESS=1`, un sol `ros2 launch` amb `fita5.launch.py ev:=true` + `px4_pose` + `mapper_3d` + RViz2. Es fa així perquè cap procés ROS 2 nou no encalli la visió (DIARI §25).

| Criteri del pla | Límit | Mesurat | |
|---|---|---|---|
| CPU de `mapper_3d` | < 5 % | **4,47 %** (1a versió 13,1 %) | passa |
| Visió a PX4, interval d'arribada màx | < 150 ms | **115,2 ms** en 180 s (p99 111,9 ms, 0 > 150 ms) | passa |
| Obstacles 3D visibles a RViz2 | `building_frame_e`, `hesco_w`, `sandbags_s` | els 15 obstacles; la llosa no (§5) | passa, amb la nota del §5 |

**Comparació mapa ↔ realitat** (vòxels ocupats a ≤ 0,25 m de les caixes de `config/obstacles.yaml`, mesurat):

| Obstacle | Vòxels | Alçada vista (centres de vòxel) | Cim real |
|---|---|---|---|
| `hesco_w` (gabions) | 157 | 0,38–2,38 m | 2,20 m |
| `sandbags_s` (sacs) | 127 | fins a 1,38 m | 1,20 m |
| `building_frame_e` (pilars + llosa) | 107 | fins a 2,62 m | 4,60 m (llosa a 3,4) |
| `apc_burnt_n` (blindat) | 314 | fins a 2,62 m | 2,55 m |
| `containers_e` | 278 | 0,38–3,38 m | 5,18 m |

- Total: **2.650 vòxels ocupats**, ~31.100 lliures. Desconeguts: 663.552 − 2.650 − 31.100 ≈ **629.800 (95 %)** (calculat). Des de terra, el dron només ha "vist" un 5 % de la caixa de 36 × 36 × 8 m.
- Fora dels obstacles hi ha 941 vòxels de terra (z < 0,5 m) i 88 entre 0,5 i 0,75 m, lluny (fins a 19,9 m). Són compatibles amb el terreny no pla de `baylands` (no verificat un per un).
- **Per què l'alçada vista supera el cim real en ~0,1–0,2 m:** el centre d'un vòxel pot ser fins a 0,125 m per sobre del punt real (quantització), i la *z* de PX4 a terra porta el seu propi error (DIARI §41). Per a l'inflat de 0,75 m, és petit.

---

## 5. La llosa que no es veu des de terra (DIARI §43)

El LiDAR té **16 anells entre −15° i +15°**. A terra és a ~0,55 m del terra. Per tocar una superfície a 3,4 m d'alçada, el raig més alt (+15°) ha de recórrer en horitzontal:

$$d \ge \frac{3{,}4 - 0{,}55}{\tan 15°} = \frac{2{,}85}{0{,}268} \approx \mathbf{10{,}6\ m}\quad\text{(calculat)}$$

La llosa és a 6,4–10 m del punt d'enlairament: **no hi arriba cap raig**. Volant a 2,0 m (LiDAR a 2,33 m) n'hi ha prou amb $d \ge (3{,}4-2{,}33)/0{,}268 \approx$ **4,0 m**.

- **Conseqüència per al P34:** en un mapa fet des de terra, la zona de sota la llosa és **desconeguda**, no ocupada. El pas sota la llosa s'ha de provar amb un mapa sintètic (test) o amb el mapa fet durant un vol.
- **En un dron real** passa el mateix. Per això els LiDAR per a drons que volen entre estructures tenen camps verticals de 90° o més.

---

## 6. Què és realista i què no

| Peça | Realista | Simplificació |
|---|---|---|
| Mapa amb la pose estimada (EKF2), no la real | Sí | — |
| Log-odds amb límits (com OctoMap) | Sí, és l'algorisme estàndard | — |
| Graella densa de 36 × 36 × 8 m | Per a una zona acotada, sí | Per a quilòmetres caldria una finestra que es mogui amb el dron (*rolling grid*) |
| LiDAR de Gazebo | Geometria i soroll gaussià de 0,02 m | Sense reflexos, pols ni pluja; fum a la 5d |
| Món estàtic | — | No hi ha obstacles que es moguin; el mapa els esborraria en ~4 s (§2.2), però no s'ha provat |

---

## 7. Paràmetres clau del P33

| Paràmetre | Valor | On | Per què |
|---|---|---|---|
| resolució | 0,25 m | `VoxelMap3D` | compromís precisió / memòria / temps del planificador (pla [DECISIÓ] 3) |
| límits | X, Y ±18 m; Z −0,5..7,5 m | `VoxelMap3D` | zona de combat sencera |
| `l_hit` / `l_miss` | +1,7 / −0,4 | `VoxelMap3D` | 1 impacte = ocupat; esborrar costa 8 passades |
| `l_min` / `l_max` | −2,0 / +3,5 | `VoxelMap3D` | valors per defecte d'OctoMap (el pla no els fixava) |
| `occ_th` | 0,65 | `mapper_3d` | llindar d'ocupat del pla |
| `rate` / `publish_rate` | 2 Hz / 1 Hz | `mapper_3d` | prou per a 0,7 m/s; CPU baixa |
| `azimuth_stride` | 2 | `mapper_3d` | 16 × 180 rajos per escombrada |
| `max_range` | 20 m | `mapper_3d` | més lluny, 1° de rumb ja són > 0,35 m |
| `max_tilt_deg` / `max_age` | 25° / 0,5 s | `mapper_3d` | no integrar amb actitud dolenta o vella |
| inflat R_xy / R_z | 0,90 / 0,70 m → 4 / 3 vòxels (R_z **1,0 m → 4 vòxels** des del P35, D.6) | `inflate_cylinder` | dron + marge d'estimació |

---

## 8. Trampes reals d'aquesta part (DIARI)

- **§42 — El cost amagat de ROS 2 en Python:** 1,08 ms per missatge rebut. Mesurar la CPU real (`/proc/<pid>/stat`) i no només el temps del càlcul.
- **§43 — El mapa només conté el que el sensor pot veure:** des de terra, tot el que és per sobre de ~3 m a menys de 10 m és desconegut.
- **Pla vs. realitat de `/lidar3d/points_filtered`:** el mapa 3D ha de llegir el núvol **sencer** (PLA_FITA_5C §5.4).

---

## 9. Experiments recomanats (a terra, dron desarmat)

1. **`azimuth_stride:=1`** (`ros2 run drone_slam_nav mapper_3d --ros-args -p azimuth_stride:=1`): el doble de rajos. Mira al log com creix `integrar ms` i compara amb els ~9 ms actuals.
2. **`occ_th:=0.9`**: un sol impacte ja no és ocupat (1,7 < 2,2). Compta quants vòxels queden ocupats i com s'aprima el terra a RViz.
3. **Moure un obstacle a Gazebo** amb la pila engegada (a terra): mesura amb un cronòmetre quant triga a esborrar-se el vòxel vell. Ha de ser ~4 s si el veu 2 cops per segon (calculat al §2.2).

---

# Part C — Fase 34: planificador 3D

## C.0 Respostes ràpides

- **"Què fa el planificador?"** Rep el mapa 3D (1 cop per segon) i la posició estimada del dron, i calcula una línia 3D fins a l'objectiu que no passa per cap vòxel "engreixat" (§2.5 de la Part B). No mou el dron: això serà el seguidor del P35.
- **"Per què A* i no RRT*?"** L'A* dona sempre el mateix camí amb el mateix mapa; RRT* és aleatori, i a 1 Hz el dron canviaria de ruta cada segon. Al benchmark del blueprint, el camí de RRT* era un **33 % més llarg** (mesura del blueprint).
- **"Què vol dir *Weighted*?"** L'A* normal garanteix el camí més curt, però mira massa nodes. Multiplicant l'estimació del que falta per **w = 1,3**, va més de pressa cap a l'objectiu, i el camí que troba mai costa més d'**1,3×** el millor possible (amb la 1a passada).
- **"Per què 2 passades?"** Perquè un vòxel desconegut costa gairebé el doble que un de lliure i, dins del desconegut, la 1a passada es torna lentíssima (DIARI §44). Si s'esgota, una 2a passada més directa troba el camí dins del mateix límit de 60 ms. És la decisió que vas triar.
- **"El camí pot xocar?"** Contra el que el mapa ha vist, no: es comprova cada 6,25 cm. Contra el que **no** ha vist (la part de darrere d'un mur), sí que hi pot passar a prop (§C.6). Per això el P35 haurà d'aturar el dron davant del desconegut.

---

## C.1 Processos i tòpics

A la prova 7a el node nou anava en el mateix `ros2 launch` que la resta (launch temporal), amb `nice -n 5`: si cal, la CPU és primer per a la cadena de visió.

| Tòpic | Sentit | Tipus | Freqüència | QoS | Mida |
|---|---|---|---|---|---|
| `/map3d/grid_bytes` | entra | `UInt8MultiArray` | **1 Hz** | RELIABLE + TRANSIENT_LOCAL, depth 1 | 663.552 B |
| `/px4/pose` | entra | `PoseWithCovarianceStamped`, ENU | **20 Hz** | RELIABLE, depth 10 | ~0,4 KB |
| `/goal_pose` | entra | `PoseStamped` | quan n'hi ha un | per defecte | — |
| `/plan` | surt | `nav_msgs/Path`, `map` | 1 Hz + 1 cop per objectiu nou | RELIABLE + TRANSIENT_LOCAL | ~25–35 punts × ~0,1 KB |
| `/plan_markers` | surt | `Marker` LINE_STRIP | igual | igual | verd = 1a passada, taronja = 2a |

**Lliçó del DIARI §42 aplicada:** les dues subscripcions grans van amb `raw=True` i l'executor és `EventsExecutor`. Els callbacks només guarden bytes; el mapa i la pose es descodifiquen 1 cop per segon com a molt.

**Què fa cada segon:**
1. Si els bytes del mapa han canviat → torna a inflar. Va ser cada segon (el mapa canvia sempre una mica): **9,5–15 ms** (mesurat) → ~1 % d'un nucli.
2. Si l'objectiu és nou, o si el tros pendent del camí toca la zona prohibida del mapa nou → replanifica. Si no, manté el camí (estabilitat, com el `planner_node` 2D). El tros pendent va **des del dron** (per si s'ha desviat) **fins a l'objectiu, inclòs** encara que només en quedi 1 punt (`pending_path_clear_3d`, retoc de l'auditoria). Si el dron és dins d'un vòxel prohibit (a terra), el seu tram de sortida no compta: si no, a terra replanificaria cada segon.

---

## C.2 El cost d'un camí

Cada pas va a un dels **26 veïns** (6 per cara, 12 per aresta, 8 per vèrtex):

$$c = \sqrt{\Delta x^2 + \Delta y^2 + (w_z\,\Delta z)^2}\cdot\bigl(1 + K_{unk}\,p\bigr),\qquad w_z = 1{,}4,\ K_{unk} = 3$$

| Vòxel destí | $p$ | Multiplicador | D'on surt |
|---|---|---|---|
| lliure | 0,119 | **1,36** | L = −2,0 (el que posa `from_grid_bytes`) → $p = 1/(1+e^{2})$ |
| desconegut | 0,5 | **2,5** | no s'hi ha passat mai cap raig |
| ocupat o inflat | — | prohibit | — |
| capes fora de z ∈ [1,0, 5,5] m | — | prohibit | capes 6..23 (centres 1,125..5,375 m) |

- **Què fa $w_z$:** pujar 1 vòxel en diagonal costa $\sqrt{1+1{,}96} = 1{,}72$ en lloc d'1. Per pujar 1 m (4 vòxels) es paga +2,9 vòxels = **+0,72 m** de camí equivalent (calculat). Test: mur de 3,0 m d'alt i 4 m de llarg → amb $w_z = 1{,}0$ el sobrevola (z 4,14 m), amb 1,4 el voreja (|y| 3,11 m).
- **Què fa $K_{unk}$:** prefereix el que ja s'ha vist. Test: passadís conegut de 16 m (cost 21,7) contra 10 m rectes pel desconegut (cost 25,0) → tria el passadís.
- **Cantonades:** un pas en diagonal només val si els vòxels que toca per l'aresta o el vèrtex (2 o 6) també són permesos. La línia de visió fa servir el mateix criteri: el camí simplificat mai és pitjor que el de l'A*.

---

## C.3 L'heurística: l'"octil" en 3D

L'A* ordena els nodes per $f = g + w \cdot m \cdot h$: $g$ = cost fet; $h$ = estimació del que falta; $m$ = multiplicador de la passada (1,36 o 2,5).

En lloc de la distància en línia recta, $h$ és la **distància exacta de la graella de 26 veïns sense obstacles**. Amb $a \ge b$ les components horitzontals i $c$ la vertical (en vòxels), primer es fan els passos que avancen més eixos alhora:

$$h = \begin{cases} c\sqrt{2+w_z^2} + (b-c)\sqrt{2} + (a-b) & c \le b\\ b\sqrt{2+w_z^2} + (c-b)\sqrt{1+w_z^2} + (a-c) & b < c \le a\\ b\sqrt{2+w_z^2} + (a-b)\sqrt{1+w_z^2} + (c-a)\,w_z & c > a\end{cases}$$

- Comparada amb un Dijkstra sobre una graella buida de 13³: error màx **1,8·10⁻¹⁵** (calculat al test).
- Com que és exacta en espai lliure i mai sobreestima, és **més ajustada** que l'euclidiana: per sobrevolar `hesco_w`, **1.879 → 704 expansions** (mesurat); des de terra, **2.817 → 834**.

---

## C.4 Les 2 passades (DIARI §44)

| | 1a passada | 2a passada (només si la 1a s'esgota) |
|---|---|---|
| Heurística | $1{,}3 \times 1{,}36 \times h$ | $1{,}3 \times 2{,}5 \times h$ |
| Garantia | camí ≤ 1,3 × l'òptim | ≤ 1,3 × (2,5 / 1,36) ≈ **2,39 ×** l'òptim (≤ 1,30 × si tot l'espai és desconegut); a la pràctica, mateixos camins ±0,7 % |
| Prefereix el conegut | sí | poc |
| Límit | 2.500 expansions | 2.500 expansions més |
| Temps | **compartit: 60 ms en total** | |

**Per què la 1a passada es perd dins del desconegut:** cada vòxel desconegut costa 2,5, però l'heurística en compta 1,3 × 1,36 = **1,77**. El pes efectiu és 1,77 / 2,5 = **0,71 < 1**, i l'A* es comporta gairebé com un Dijkstra: obre una bombolla 3D al voltant del dron. Sense límit en calien **7.029–17.585 expansions (67–169 ms)** (mesurat).

**D'on surt la cota de la 2a passada (calculat):** el pas més barat costa 1,36 per unitat de llargada (vòxel lliure); per tant, $1{,}36 \cdot h$ és una heurística correcta (mai sobreestima i és consistent). La 2a passada fa servir $1{,}3 \cdot 2{,}5 \cdot h = 1{,}3 \cdot (2{,}5/1{,}36) \cdot (1{,}36\,h)$: és un Weighted A* de pes **2,39**. Sense reobrir nodes, el camí costa com a màxim pes × l'òptim. Si tot l'espai és desconegut, el pas més barat ja costa 2,5 i el pes torna a ser **1,3**.

**Mesures (tests, ordinador sense càrrega, mapa sintètic amb tots els obstacles):**

| Cas | Passada | Expansions | Temps |
|---|---|---|---|
| Sobrevol de `hesco_w`, mapa conegut | 1 | 704 | **9,4 ms** |
| Des de terra, tot desconegut (7a sintètica) | 2 | 2.500 + 834 | **24,4 ms** |
| Laberint tancat (objectiu inabastable) | — | 2.500 + 2.500 | **38,6 ms**, retorna `[]` (criteri < 70 ms) |

**Velocitat:** en Python, cada expansió costa ~6,6 µs sense càrrega i **~15 µs amb tota la pila** (2,3× més, mesurat a la 7a). Dues optimitzacions sense canviar cap camí: (1) els nodes amb els 26 veïns lliures no comproven cantonades; (2) una sola consulta per saber "prohibit o ja tancat". Resultat: −35 % de temps dins del desconegut (mesurat).

---

## C.5 De la llista de vòxels al camí que seguirà el dron

1. **Línia de visió 3D (Amanatides-Woo amb enters):** el segment de centre a centre travessa l'eix $a$ per $k$-èsima vegada a $t = (2k+1)/(2\,n_a)$. Es comparen fraccions amb productes d'enters, sense coma flotant: si dos eixos es creuen alhora (aresta o vèrtex), es veu exactament. Si toca un vòxel prohibit, ni que sigui per la punta, no hi ha visió.
2. **Estirar la corda:** des de cada vèrtex, salta al punt més llunyà del camí que es veu recte. Sobrevol de `hesco_w`: **42 vòxels → 4 vèrtexs** (mesurat).
3. **B-spline cúbica verificada:** la polilínia es densifica cada 0,4 m i s'hi ajusta una corba suau. Es comprova cada **6,25 cm** (res/4) contra la zona prohibida. Ordre d'intents: suavitzat $s = n \cdot (0{,}125\ \text{m})^2$ → interpolant ($s = 0$) → polilínia (col·lisió zero per construcció).
   - **A la pràctica (mesurat):** prop dels obstacles sempre guanya $s = 0$. Els vèrtexs toquen just la vora de la zona inflada, i qualsevol corba que talli la cantonada hi entra.
   - Cost: **0,66 ms**. La 1a versió en costava 5,1 perquè densificava amb un bucle de Python (DIARI §45).
4. **Extrems reals:** el camí surt de la posició real del dron i acaba a l'objectiu demanat. Si el dron és a terra (z 0,2 m, fora de les capes permeses), el 1r tram és un **pas de sortida** vertical fins a 1,125 m. Si l'objectiu cau dins de la zona inflada, es mou al vòxel lliure més proper (fins a 2,0 m).

---

## C.6 Prova a terra 7a (8/12/2026, dron desarmat)

**Configuració:**
- `x500_lidar3d_rng` + `sense_gps_rng`, Gazebo **amb finestra** + RViz2.
- Un sol `ros2 launch` (temporal) amb `fita5.launch.py ev:=true` + `px4_pose` + `mapper_3d` + `planner_3d_node` (`nice -n 5`).
- Un jutge temporal envia **60 objectius** alternats cada 2 s: A = (−10, −1,5, 2,0) i B = (10, −1,5, 2,0). Mesura cada `/plan` contra les caixes **reals** d'`obstacles.yaml`.

| Criteri del pla | Límit | 1a tanda | 2a tanda (amb el suavitzat ràpid) | |
|---|---|---|---|---|
| Sobre `hesco_w` | z ≈ 3,2–3,5 m | 3,125–3,14 (i 1 pla que el voreja) | **3,120–3,140 m** (30/30 per sobre) | passa (marge real sobre el cim: **0,92 m**) |
| Sota la llosa | z ≈ 1,8–2,1 m | 1,908–2,125 | **1,908–2,125 m**, y −1,27..−1,18 a x 8,2 | passa, però la llosa no és al mapa (Part B §5); verificat amb el test sintètic |
| Temps p95 | < 60 ms | 60,3 ms (mediana 25,1) | **57,9 ms** (mediana 20,2; màx 59,4) | passa, amb poc marge |
| Plans trobats | — | 60/60 | **60/60** | |
| CPU del node | — | 3,61 % | **3,48 %** (replanificant cada 2 s) | |
| Visió a PX4 | < 150 ms | 116 ms | **118 ms** | passa |

- **Per què 3,12 m i no 3,2–3,5:** al mapa, el cim de `hesco_w` cau a la capa de 2,0–2,25 m a la majoria de columnes. Engreixat 3 capes, la primera capa lliure és la de 3,0–3,25 m (centre 3,125). La previsió del pla suposava el cim a la capa de 2,25–2,5 m.
- **Bimodal:** B ~6 ms (1a passada, ~103 expansions); A ~51 ms (2a passada, 2.500 + ~650 expansions). El mapa fet des de terra és desconegut al **94,9 %** entre 1 i 5,5 m (mesurat al mapa desat).
- **El jutge (DIARI §45):** distància 3D real mínima **0,300 m** cap a A, i **1,155 m** cap a B.
  - L'objectiu A és a 0,30 m de la paret de `ruin_w`, que a aquella alçada queda **amagada darrere de `hesco_w`**. Al mapa, aquella columna és desconeguda menys 2 vòxels a 3,4–3,6 m.
  - A la 1a tanda, un pla va vorejar `hesco_w` i va passar a **0,293 m** de la seva cara de darrere: del gabió d'1,07 m de gruix només s'havia vist la cara del davant.
  - Sobre el seu propi mapa, tots dos camins són lliures: **no és un error del planificador, és el que el mapa encara no sap**.

---

## C.7 Paràmetres clau del P34

| Paràmetre | Valor | Per què |
|---|---|---|
| `weight` | 1,3 | pla: 8,4× menys expansions que l'A* exacte al blueprint |
| `w_z` | 1,4 | pla: preferir mantenir la cota |
| `k_unknown` | 3,0 | pla: preferir el conegut (×2,5 contra ×1,36) |
| `max_expansions` | 2.500 per passada | pla |
| `time_budget_ms` | 60 (total) | pla: el pitjor cas mai bloqueja el node |
| `r_xy` / `r_z` | 0,90 / 0,70 m (**R_z 1,0 m** des del P35, D.6 / DIARI §50) | pla (mateix inflat que el P33) |
| `z_min` / `z_max` | 1,0 / 5,5 m | pla |
| `ds` | 0,4 m | pla: un punt cada 0,4 m |
| tolerància del suavitzat | 0,125 m (mig vòxel) | **no fixat al pla**: proposta d'aquesta sessió |
| radi del lliure més proper | 8 vòxels = 2,0 m | **no fixat al pla**: ~2 × R_xy |
| `goal_z` | 2,0 m | alçada per al "2D Goal Pose" de RViz2 |

---

## C.8 Trampes reals d'aquesta part (DIARI)

- **§44 — Pressupost de temps contra cost del desconegut:** com més desconegut, més car és demostrar quin és el millor camí. Solució: 2 passades + heurística octil.
- **§45 — Sota càrrega, Python va 2,3× més lent:** el que trigava 24 ms al test en triga ~51 al node amb tota la pila. Cal mesurar sempre al node real.
- **§45 — El mapa no té darrere:** l'inflat protegeix de les cares vistes. Per a la part de darrere d'un mur gruixut, només serveix el seguidor (P35: aturar-se davant del desconegut) i replanificar.
- **Extrems reals:** substituir el centre del vòxel per la posició real (fins a 0,18 m) pot fer fregar el primer tram. Es comprova i, si cal, es conserva el centre com a vèrtex extra.

---

## C.9 Experiments recomanats (a terra, dron desarmat)

1. **`w_z:=1.0`** (`ros2 run drone_slam_nav planner_3d_node --ros-args -p w_z:=1.0`): envia l'objectiu A i mira si el camí puja més d'hora o més amunt.
2. **`k_unknown:=0.0`**: el desconegut costa com el lliure. Hi haurà una sola passada; compara el temps (~6–10 ms?) amb els ~51 ms de la 2a passada.
3. **"2D Goal Pose" de RViz2** darrere de `containers_e` (x ≈ 14, y ≈ 0): amb 5,18 m + inflat > 5,5 m no el pot sobrevolar. Mira per quin extrem el voreja.

---

# Part D — Fase 35: seguidor 3D i vols `c2` / `c3` (8–9/12/2026, nit autònoma)

## D.0 Respostes ràpides

- **"Què fa el seguidor 3D?"** És l'últim eslabó: llegeix el `/plan` 3D del P34 i envia a PX4, 20 cops per segon, un punt on anar (la **pastanaga**) i un rumb. PX4 fa la resta (motors, estabilitat). No calcula camins: si el camí deixa de valer, el que replanifica és el `planner_3d_node`.
- **"Què ha canviat respecte del seguidor 2D?"** (1) l'alçada surt del camí (puja i baixa); (2) abans d'avançar, mira els 2,0 m de camí següents **al mapa 3D**, també a la z on anirà; (3) en enlairar-se demana un pla nou des de l'aire (§46); (4) el gir quiet és pas a pas (§48); (5) fa servir el làser 1D per "veure" sota seu (§50).
- **"Ha volat?"** Sí, 2 vols de validació sense GPS, tots dos **10/10**: `c2` salta per sobre de `hesco_w` (2,2 m) pujant a **3,19 m** reals; `c3` passa **per sota** de la llosa de `building_frame_e` (3,40 m) a **1,77 m** reals com a màxim. Mateix codi i mateixos paràmetres: el planificador decideix pujar o passar per sota només pel que veu al mapa. *(Alçades absolutes ENU de Gazebo, com `ulog_seg.py` i `nav_monitor`; sobre el punt d'armat són **3,29** i **1,87 m**, D.8.)*
- **"On ha aterrat?"** A **0,19 m** (`c2`) i **0,20 m** (`c3`) de l'**objectiu efectiu** (l'últim punt del `/plan`), que el planificador havia mogut fora de l'inflat dels obstacles. De l'objectiu **demanat** queda a **0,92 m** en xy (`c2`) i **1,33 m** en 3D (`c3`). El criteri 1 es compta contra l'efectiu (decisió de disseny) i sempre es donen les dues xifres (D.7).
- **"Ha fallat res?"** Sí, `c2` va fallar 2 cops abans de passar (§49: la pantalla del host apagada va alentir QGC i PX4 va aterrar; §50: es va encallar sobre l'objectiu i va aterrar sobre una runa). Les dues causes es van trobar amb xifres i arreglar abans del 3r intent. `c3` va passar al 1r.
- **"Què NO està demostrat?"** Vols amb vent, amb obstacles que es mouen o en un altre lloc del món. Només hi ha 1 vol bo de cada ruta: és una demostració, no una estadística. I la columna lliure del làser (`clear_column_below`, D.6): als vols bons no es va disparar; al vol extra `c4` **sí (7 activacions)**, però `c4` no va arribar a l'objectiu (D.15). Funciona en vol; la prova completa queda pendent.

---

## D.1 Processos i tòpics (pila 5c sencera, `fita5c_nav3d.launch.py follower:=true`)

Un sol `ros2 launch` engega tots els nodes de cop (regla §24/§28: **cap procés nou** des de 5 s abans d'armar fins a desarmar). El seguidor neix amb la pila, espera 45 s (`start_delay`) i no fa res fins que el vigilant diu `PREPARAT`.

| Tòpic | Sentit (seguidor) | Freqüència | QoS | Per a què |
|---|---|---|---|---|
| `/plan` | entra | ~1 Hz + 1 per objectiu nou | RELIABLE + TRANSIENT_LOCAL | camí 3D (ENU, un punt cada ~0,4 m) |
| `/map3d/grid_bytes` | entra | 1 Hz, 663.552 B | RELIABLE + TRANSIENT_LOCAL, `raw=True` | mirar el camí abans d'avançar |
| `/px4/pose` | entra | 20 Hz | RELIABLE | on creu PX4 que és el dron (ENU) |
| `/fmu/out/vehicle_local_position_v1` | entra | **49,3 Hz** (mesurat) | BEST_EFFORT + TRANSIENT_LOCAL | z, `dist_bottom` del làser, validesa |
| `/fmu/out/vehicle_status_v4` | entra | **1,96 Hz** (mesurat) | igual | armat?, mode?, failsafe? |
| `/vigilant/estat` | entra | ~1 Hz | — | `PREPARAT` per poder armar |
| `/fmu/in/offboard_control_mode` + `trajectory_setpoint` | surt | **20 Hz** a tots els estats actius | BEST_EFFORT | consigna de posició i rumb (NED) |
| `/fmu/in/vehicle_command` | surt | només en canviar d'estat | — | Offboard, armar, LAND |
| `/goal_pose` | surt | **1 cop** en acabar l'enlairament | — | demanar el pla des de l'aire (§46) |

- **CPU (mesurat a la prova 9c, 160 s quiet a ESPERA):** seguidor **13,36 %** d'un nucli; `mapper_3d` 4,63 %; `planner_3d_node` 1,79 %. El "cervell 3D" sencer fa **19,8 %**. El seguidor es desperta ~92 cops/s (49,3 + 20 + 20 + ~3) i rclpy cobra ~1,08 ms per despertada (§42) → ~10 % només d'"escoltar" (calculat). No va afectar la visió en cap vol (§47, decisió: deixar-ho així).
- **Marcs:** el `/plan`, el mapa i `/px4/pose` són ENU al marc de l'EKF2; just abans d'enviar a PX4 es passa a NED amb les funcions provades de `frames.py` (x↔y, z → −z, rumb $\psi_{NED} = \pi/2 - \psi_{ENU}$).

---

## D.2 La màquina d'estats i el rellotge d'un vol real

`ESPERA → ESCALFAMENT → ACTIVAR → ENLAIRAR → REPLANIFICAR → SEGUIR → ATERRAR → ATERRANT → ATERRAT` (o `INTERROMPUT` si algú canvia el mode o salta un failsafe).

| Estat | Què fa | `c2` (s des del control, mesurat al log) | `c3` |
|---|---|---|---|
| ESPERA | 45 s de vida + vigilant `PREPARAT` | — | — |
| ESCALFAMENT | 20 cicles (1 s) de setpoints abans de demanar Offboard (PX4 ho exigeix, regla 5) | 0,0 → 1,0 | 0,0 → 1,0 |
| ACTIVAR | ordre Offboard + armar, reintent cada 1 s | 1,0 → 1,1 | 1,0 → 1,1 |
| ENLAIRAR | puja en vertical **2,0 m sobre el terra d'enlairament** (consigna relativa, §37) fins a ±0,15 m | 1,1 → **10,0** (8,9 s) | 1,1 → **10,0** (8,9 s) |
| REPLANIFICAR | publica 1 cop `/goal_pose` i espera el 2n `/plan` (el 1r podria ser el vell) | 10,0 → 10,1 (**97 ms**) | 10,0 → 10,9 (**947 ms**) |
| SEGUIR | pastanaga 3D + gir quiet + "mirar abans d'avançar" | 10,1 → 38,1 (objectiu) → 46,1 | 10,9 → 24,1 (objectiu) → 32,1 |
| ATERRAR / ATERRANT | 8 s quiet a l'objectiu (`land_after`) → ordre LAND → espera desarmat | 46,1 → **53,6** | 32,1 → **40,2** |

- **Per què REPLANIFICAR triga 97 ms o 947 ms:** el planificador respon de seguida a un objectiu nou, però el seguidor vol el **2n** `/plan` després de la petició (`PLANS_NOUS = 2`). A `c2` els dos van arribar gairebé junts; a `c3` el 2n va ser el del temporitzador d'1 Hz. Mentrestant el dron es queda quiet a 2 m: és segur.
- **"Z a terra":** en prendre el control, el log escriu la z que PX4 creu tenir a terra: **0,22 m** (`c2`) i **0,21 m** (`c3`) quan el dron és a terra de debò (biaix inicial del §41). Com que la consigna és relativa (2,22 i 2,21 m NED), el dron puja 2,0 m de debò.

---

## D.3 La pastanaga 3D (`carrot_point_3d`)

Cada 50 ms:
1. Es projecta el dron sobre el tram del camí més proper (3D).
2. La pastanaga avança **0,75 m pel camí** (`lookahead`), saltant de punt en punt. PX4 hi va amb una velocitat ≈ $K_p \cdot d$; amb $K_p \approx 0{,}95$ → **v ≈ 0,71 m/s** (calculat). Mesurat (`nav_monitor`): v màx **0,84 m/s** (`c2`) i **0,88 m/s** (`c3`).
3. S'atura abans si trenca una regla (mostres cada 6,25 cm = res/4):
   - **Pujada/baixada:** $|z_{pastanaga} - z_{dron}| \le 0{,}6$ m (`max_dz_step`). PX4 fa $v_z \approx$ `MPC_Z_P` $\cdot\, \Delta z$ = 1,0 · 0,6 = **0,6 m/s** com a màxim (calculat). Si només es retallés la z, el dron avançaria en horitzontal per sota del camí... cap a l'obstacle que el fa pujar; per això la pastanaga **es queda enrere** en el camí, no només en alçada.
   - **Cantonades:** el tros de camí entre el dron i la pastanaga ha de ser gairebé recte (cap punt a més de **0,125 m** = mig vòxel de la recta). Si no, la pastanaga espera a la cantonada.
4. La z es limita a les capes on planifica el P34: **[1,0, 5,5] m**.
5. **Objectiu assolit:** a ≤ **0,20 m** (3D) de l'últim punt del `/plan` (`tol_goal`), al marc de PX4. El criteri 1 del pla demana ≤ 0,30 m.

**Rumb:** el del tram on cau la pastanaga (mira cap on anirà). Si cal girar més de **30°** (`turn_in_place_deg`), primer gira quiet.

---

## D.4 El gir quiet pas a pas (DIARI §48)

- **Velocitat:** **30 °/s** (`yaw_rate_deg`). A 95 °/s KISS-ICP va patir (§27: la visió va arribar al 0,86 del llindar de rebuig). A 20 Hz, cada cicle avança **1,5°** (calculat).
- **Regla nova:** la consigna avança **des de l'última consigna** (no des de l'angle d'inici del gir) com a molt $30°/\text{s} \cdot \min(dt, 0{,}1\,\text{s})$.
- **Per què:** abans era una rampa des d'un $(\psi_0, t_0)$ fix i girava pel camí més curt **des de $\psi_0$**. Si un pla nou movia l'objectiu de +170° a −170° (només 20°), el camí curt des de 0° canviava de sentit i la consigna saltava de **+90° a −91,5°** en 50 ms (calculat al test). Amb el pas a pas, el pitjor canvi per cicle és 1,5°.
- **Memòria de sentit:** si l'error és a menys de **20°** de ±180°, no s'inverteix el sentit triat (gir llarg màx **200°**). Sense això, un objectiu que tremola ±2° al voltant de l'oposat deixaria el dron girant endavant i enrere (test: es quedava a < 3° de l'inici; amb la memòria arriba a 180°).
- **En vol (mesurat):** `c2` (intent 2) va fer 2 girs de 179–180° sense cap salt; `c2` (intent 3), 2 girs de **162°** (5,4 s calculats a 30 °/s) i **78°**; `c3`, cap (el camí ja surt mirant a l'est).

---

## D.5 Mai volar a cegues: mirar 2 m de camí al mapa 3D

Cada cicle, `unseen_ahead_3d` recorre **2,0 m** de camí (`clear_ahead`) des del dron, cada 6,25 cm, **a la z de cada punt del camí** (en una pujada mira on serà, no on és), i retorna el primer vòxel que no és LLIURE:

| Què troba | Què fa el seguidor | Per què |
|---|---|---|
| res (tot vist i lliure) | `lookahead` 0,75 m | el camí és segur |
| **ocupat** a qualsevol distància | **parada** (pastanaga = on és) | el mapa nou toca el camí: el planificador ja replanifica |
| **desconegut** a $d$ | lookahead $= \min(0{,}75,\ \max(0,\ d - 1{,}0))$ | frenada suau fins a **1,0 m** de la frontera (`STOP_UNSEEN` ≥ R_xy 0,90 m) |

- **Rellotge d'encallament:** qualsevol parada a SEGUIR engega un rellotge. Als **8 s**, avís al log; als **25 s**, LAND net on sigui (`stuck_land`), en lloc de quedar-se penjat fins que s'acabi la bateria. Entre 1,00 i 1,25 m de la frontera (histèresi d'1 vòxel), el dron avança a ≤ 0,24 m/s (calculat) i compta com a encallat: així el soroll no reinicia el rellotge.
- **Mesurat als vols bons:** 0 parades i 0 encallaments a `c2` (intent 3) i a `c3`. A l'intent 2 de `c2`: **7 parades** i LAND per encallament als 25 s (§50, vegeu D.6).

---

## D.6 La columna cega sota el dron i el làser (DIARI §50)

**El problema (intent 2 de `c2`, mesurat):** el dron va arribar en horitzontal a **0,04 m** de l'objectiu però a z ~2,7–3,0 m (venia de sobrevolar `hesco_w`). Per baixar a 2,12 m havia de passar per vòxels que **el LiDAR no havia vist mai**: les seves files van de −15° a +15°, i per veure un punt 0,6 m més avall cal ser a **≥ 0,6 / tan 15° = 2,2 m** en horitzontal (calculat). Resultat: 7 parades, 25 s, LAND sense objectiu → criteri 1 **NO**.

**La solució:** el dron ja porta un sensor que mira just a sota: el **làser 1D del P32** (`dist_bottom`, 49 Hz, σ 0,01 m). Si el camí troba un desconegut, `clear_column_below` dona per **vista i lliure** la columna de vòxels del dron des de la seva z fins a **`dist_bottom` − 0,30 m** per sobre del terra:
- només si `dist_bottom_valid` i el bit "sensor de distància" de PX4 són certs;
- només converteix **desconegut → lliure** (un ocupat del mapa no es toca mai);
- només la columna on és el dron (el raig és una línia, no un con);
- treballa sobre una **còpia** de la graella del seguidor: el mapa compartit (`mapper_3d`) no canvia.

**Exemple (calculat):** dron a 3,0 m, làser 3,0 m → columna lliure de 0,30 a 3,0 m → baixar a 2,12 m ja no és "a cegues".

**Què està demostrat i què no (honestedat, auditoria del matí):**
- **Validat només en 3 tests** (`test_path_utils_3d.py`: allibera fins a 0,30 m del terra; no toca ocupats ni casos invàlids; la baixada vertical de l'intent 2 es desencalla amb el làser). Calculat, no volat.
- **En vol NO es va disparar mai:** **0 activacions** a `c2` intent 3 i a `c3` intent 1 (0 línies `Làser cap avall` al log del seguidor; el missatge surt la 1a vegada que la columna fa avançar el dron). En tots dos vols el seguidor no va trobar cap desconegut al camí (0 parades): l'objectiu nou de `c2` ja no obligava a baixar en vertical. **Els vols 10/10 no proven aquesta peça.**
- **Vol extra `c4` (9/12 tarda, D.15):** **7 activacions mesurades** (`dist_bottom` 2,83 → 1,99 m, 3 vòxels cada cop), cadascuna seguida d'un esglaó de baixada real a la vertical de l'objectiu (z 3,1 → 1,87 m a `vig_c4.csv`). Ara sí: **funciona en vol**. Però el vol va acabar amb `ENCALLAT` → LAND per un altre motiu (el planificador va perdre el camí al passadís), així que no és un vol 10/10.
- **Límit físic 1:** el làser és **un raig 1D** al centre del dron, i la funció només allibera **1 columna de vòxels** (0,25 × 0,25 m). El dron fa **0,386 m de radi** fins a la punta d'hèlix (SDF): un obstacle prim sota una hèlix, fora del raig, no el veu. Per això només converteix desconegut → lliure i mai toca el que el mapa sap que és ocupat.
- **Límit físic 2:** `dist_bottom` no és la lectura crua del làser: és l'estimació de l'**EKF2** (estat de terreny filtrat amb el làser). Sobre una vora (sortir d'un sostre a terra) va amb retard respecte del salt real. El marge de 0,30 m (`RNG_MARGIN`) és el que absorbeix aquest error (no mesurat en un cas d'activació real).

**Error d'alçada vs inflat vertical (el 2n problema del mateix vol):** sobre `hesco_w` el dron va passar a **0,65 m** (mesurat, criteri 9 ≥ 0,70 → NO). Amb `r_z` 0,70 m l'inflat són $\lceil 0{,}70 / 0{,}25 \rceil$ = 3 vòxels, i en el pitjor cas (superfície a la vora d'un vòxel, error d'alçada de 0,35 m que el criteri 7 accepta):

$$\text{marge} = (n_{vòxels} + 0{,}5)\cdot 0{,}25 - 0{,}35 \quad\Rightarrow\quad (3+0{,}5)\cdot 0{,}25 - 0{,}35 = 0{,}525\ \text{m} < 0{,}70$$

Amb **`r_z` = 1,0 m** (4 vòxels): $(4+0{,}5)\cdot 0{,}25 - 0{,}35 =$ **0,775 m ≥ 0,70** (calculat). Al mapa perfecte (caixes reals), el sobrevol passa de 3,12 a **3,37 m** (calculat). L'inflat ha de cobrir **l'error de l'estimador** que acceptem, no només la mida del dron.

**3r problema (mateix vol):** l'objectiu demanat (−10, −1,5, 2,0) és a 0,30 m de la runa de `ruin_w`: l'aterratge va caure **sobre la runa** (sostre 0,45 m) i la distància mínima de baixada era **0,55 m** per geometria (calculat), fes el que fes el codi. Decisió nocturna: objectiu de `c2` → **(−9,125, −2,75, 2,0)**, el mateix sobrevol però aterrant a ≥ 0,94 m de qualsevol superfície (calculat).

---

## D.7 L'objectiu efectiu: on aterra de debò

Si l'objectiu demanat cau dins d'un vòxel inflat (prohibit), el planificador el mou **al vòxel lliure més proper** (fins a 2,0 m, P34). I com que el mapa creix en vol, el punt pot moure's més d'un cop. El seguidor sempre va a l'**últim punt del `/plan`**.

| Vol | Demanat | Efectiu final (últim `/plan`) | A l'efectiu (criteri 1) | Al demanat |
|---|---|---|---|---|
| `c2` | (−9,125, −2,75, 2,0) | (−8,88, −2,62, 2,12) → **(−9,12, −3,62, 2,12)** | **0,19 m** (log del seguidor) | **0,92 m** xy (calculat) |
| `c3` | (10,0, −1,5, 2,0) | (9,12, −1,62, 2,12) → **(8,88, −1,38, 2,12)** | **0,20 m** (log del seguidor) | **1,33 m** (calculat; real xy mitjana 1,12 m) |

- **Decisió de l'usuari:** el criteri 1 es mesura **contra l'objectiu efectiu**, i sempre es donen les dues xifres.
- **Per què `c3` acaba un vòxel més a prop del previst (§52, hipòtesi calculada no verificada):** la cara oest dels contenidors és a x **10,28 m**, només **3 cm** per sobre del límit de vòxel 10,25 m (origen −18, vòxel 0,25). Un sol impacte del LiDAR amb x < 10,25 marca el vòxel [10,00, 10,25) i l'inflat avança un vòxel sencer (0,25 m). Va a favor de la seguretat (1,21 m mesurats a la paret).
- **Per què z 2,12 i no 2,0:** les capes del mapa tenen centre a ..., 1,875, **2,125**, ... m: el punt de destí és el centre d'un vòxel.

---

## D.8 Els 10 criteris: taula final (sense GPS, `x500_lidar3d_rng` + `sense_gps_rng`)

Vols: `c2` intent 3 (9/12/2026 00:01–00:03, ulog `2026-12-08/23_01_11.ulg`) i `c3` intent 1 (00:09–00:11, ulog `23_08_55.ulg`). Logs a `vols_fita5/*_c2.*`, `*_c3.*` i còpies a `.nit_p35/`. Tot **mesurat** excepte on diu calculat.

| # | Criteri (límit) | `c2` — sobrevol de `hesco_w` | `c3` — sota la llosa |
|---|---|---|---|
| 1 | `ATERRAT` a ≤ 0,30 m de l'objectiu efectiu, sense `aterra.py` | **0,19 m** ✓ | **0,20 m** ✓ |
| 2 | failsafes = 0 | **0** ✓ | **0** ✓ |
| 3 | setpoints fins al LAND < 300 ms | **148 ms** ✓ | **148 ms** ✓ |
| 4 | visió arribada < 200 ms (ideal < 150) | **114,0 ms** csv (584 mesures) / 112 ms ulog ✓ | **112,6 ms** csv (451) / 112 ms ulog ✓ |
| 5 | visió rebutjada = 0 | **0** (523/523 fusions) ✓ | **0** (389/389) ✓ |
| 6 | vigilant xy màx ≤ 0,35, RMS ≤ 0,12 m | **0,100 / 0,056 m** ✓ | **0,208 / 0,098 m** ✓ |
| 7 | vigilant z màx ≤ 0,35 m | **0,251 m** ✓ | **0,255 m** ✓ |
| 8 | `DZ` 4; `rng_terrain`; `gnd_effect` off > 0,6 m; 0 salts > 0,3 m | DZ 4, `rng_terrain` 100 %, `gnd_effect` 0/43, salts 0 (màx 0,006), làser 2.311/2.311 ✓ | DZ 4, 100 %, 0/30, salts 0 (màx 0,006), làser 1.731/1.731 ✓ |
| 9 | distància real mínima ≥ 0,70 m | **0,79 m** (`hesco_w`) ✓ | **1,21 m** (`containers_e`); `building_frame_e` 1,26 m (calculat) ✓ |
| 10 | 0 processos nous en vol | **0** (per construcció + `ps`) ✓ | **0** ✓ |

**Altres xifres (mesurat):**

| | `c2` | `c3` |
|---|---|---|
| Plans durant el vol | 9 (A* 17,6–45,5 ms, total màx 47,9) | 4 (A* 4,5–7,7 ms, total màx 8,4) |
| Pla des de l'aire | 29 punts, z 2,00–3,63 m (1a passada, 1.802 expansions) | 25 punts, recte, z 2,06–2,12 m (36 expansions) |
| Alçada real màx, **absoluta ENU** (`ulog_seg.py`, `nav_monitor`, `vig_*.csv`) | **3,19 m** (cim de `hesco_w` 2,20 m) | **1,77 m** (llosa a 3,40 m: 1,63 m de marge) |
| Alçada real màx, **relativa a l'armat** (`ulog_rng.py`) | **3,29 m** | **1,87 m** |
| Odometria LiDAR vs realitat (`odom_monitor`) | RMS xy 0,047 m, rumb 0,33° | RMS xy 0,049 m, rumb 0,13° |
| QGC (comandament manual) | forat màx 276 ms, `manual_lost` 0 | 240 ms, 0 |
| Control → `ATERRAT` | 53,6 s | 40,2 s |

- **Dues alçades "màximes" diferents, i les dues són bones:** Gazebo posa el dron a terra a z **−0,10 m** (−0,099, mesurat amb `gz model -p` i a la 1a fila de `vig_*.csv`). `ulog_seg.py` i `nav_monitor` donen la z **absoluta** del món (ENU): 3,19 / 1,77 m. `ulog_rng.py` resta la z del moment d'armar ($z_0 = -0{,}10$ m) per tenir l'alçada **sobre el terra d'enlairament**: 3,19 + 0,10 = **3,29 m** i 1,77 + 0,10 = **1,87 m** (mesurat: 3,286 i 1,871). Diferència **0,10 m** = $-z_0$. Les distàncies a obstacles (`nav_monitor`, criteri 9) es fan amb l'absoluta, que és el marc de les caixes.
- **Per on passa sobre `hesco_w` a `c2` (mesurat, `vig_c2.csv`):** **31 mostres** dins la franja de la barrera (x −7,94..−6,87), amb y −1,93..−1,81 (la barrera va de y −3,64 a +0,64 i té el centre a −1,5): **sobrevola la part central**, no la vora. Alçada real en aquestes mostres **3,17–3,19 m** → **+0,97 m** per sobre del sostre de 2,20 m (calculat). El mínim de 0,79 m del criteri 9 no és aquí: és en 3D, a (−8,58, −2,02, 2,66), baixant per la cara oest.
- **Per què `c3` té l'error xy del vigilant el doble que `c2` (§52, calculat):** l'error és gairebé tot **tangencial** (−0,06 a −0,10 m), que a 8–10 m de l'origen equival a un error de rumb de **−0,5°**: la limitació de rumb inicial del §26 (RMS 0,52°). Com que `c3` va 9 m en línia recta, $9 \cdot \tan 0{,}5° \approx 0{,}08$ m. Regla de butxaca: **0,5° ≈ 9 cm per cada 10 m**.
- **Per què el 199–206 ms del `RESUM TOTAL` de l'`ev_monitor` no compta:** és a +5,6 s de l'aterratge, quan l'script crida `gz model -p` (un procés nou, §22). El criteri 4 es mesura de `control − 5 s` a `ATERRAT`.

---

## D.9 El jutge del criteri 8 també es va equivocar (DIARI §51)

`ulog_rng.py` deia `gnd_effect True amb z > 0,6 m: 1/45` a `c2`. La mostra: z real **0,64 m** sobre el terra **d'enlairament**, però el làser marcava **0,40 m** (a terra 0,16–0,18) → **0,22–0,24 m sobre el terra local**: el terreny de baylands on aterra és ~0,4 m més alt que a l'origen. L'efecte terra era de debò. Ara el jutge calcula l'alçada local amb el làser (lectura − mediana dels 2 s abans d'armar) i dona totes dues xifres: `c2` **0/43**, `c3` **0/30**. Lliçó: **"alçada" sempre és alçada sobre alguna cosa**.

---

## D.10 L'estació de terra també forma part del dron (DIARI §49)

1r intent de `c2` (nit, ningú davant la pantalla): failsafe Land **1,5 s** després d'armar. El dron no es va arribar a enlairar.
- **Xifres (mesurat):** QGC va callar **2.968 ms** (límit de PX4 `COM_RC_LOSS_T` 0,5 s). Al registre de QGC (`/tmp/FlightData*.mavlink`), després passa a enviar **1 missatge per segon** (abans, p50 40 ms).
- **Causa:** el salvapantalles de GNOME havia apagat el monitor als **300 s** d'inactivitat; amb el monitor apagat, el bucle de dibuix de QGC (lligat a la sincronia vertical) baixa a ~1 Hz i s'emporta el joystick virtual. En encendre'l: **≈ 24 Hz**, forat màx 98 ms.
- **Regla:** abans de cada vol sense persona davant, `xset q` → `Monitor is On` + inhibidor d'inactivitat, i comprovar al tlog de QGC el joystick (msgid 69) amb forats < 150 ms.

---

## D.11 Paràmetres clau del P35

| Paràmetre | Valor | Per què |
|---|---|---|
| `altitude` | 2,0 m (relativa al terra d'enlairament) | §37 / §41 |
| `lookahead` | 0,75 m | v ≈ 0,71 m/s (calculat) |
| `max_dz_step` | 0,6 m | v_z ≤ ~0,6 m/s amb `MPC_Z_P` 1,0 |
| `z_min` / `z_max` | 1,0 / 5,5 m | les capes del P34 |
| `tol_goal` | 0,20 m (3D) | per sota del 0,30 del criteri 1 |
| `turn_in_place_deg` / `yaw_rate_deg` | 30° / 30 °/s | §27 |
| `TURN_KEEP_DIR` / `TURN_DT_MAX` | 20° / 0,1 s | §48 |
| `clear_ahead` / `STOP_UNSEEN` | 2,0 m / 1,0 m | mirar abans d'avançar; ≥ R_xy 0,90 |
| `unseen_timeout` / `stuck_land` | 8 s / 25 s | avís / LAND per encallament |
| `RNG_MARGIN` | 0,30 m | columna lliure fins a 0,30 m sobre el terra que veu el làser (§50) |
| `start_delay` / `land_after` | 45 s / 8 s | temps per a la pila i hold a l'objectiu |
| `r_z` del planificador | **1,0 m** (era 0,70) | marge 0,775 m amb l'error d'alçada del criteri 7 (§50) |

---

## D.12 Trampes reals d'aquesta part (DIARI)

- **§46 — Un pla val des d'on el vas calcular:** fet a terra, comença a z 1,12 m; després d'enlairar el dron hauria baixat 0,6 m. Solució: REPLANIFICAR des de l'aire.
- **§47 — Un node "quiet" ja gasta 13,4 %:** escoltar PX4 a 49 Hz en Python costa. I el cel obert arriba com a ±inf i el mapa no el marca mai lliure (no va encallar cap vol).
- **§48 — Rampes amb origen fix:** un canvi petit de l'objectiu pot fer un salt gran de la consigna.
- **§49 — La pantalla del host apagada pot fer aterrar el dron.**
- **§50 — Cada sensor té un con cec;** un inflat ha de cobrir l'error de l'estimador; i un objectiu s'ha de triar mirant on aterrarà.
- **§51 — Jutge amb la referència d'alçada equivocada.**
- **§52 — Mapa quantitzat:** les fronteres es mouen fins a 1 vòxel; i l'error de rumb creix amb la distància.

---

## D.13 Experiments recomanats

1. **A terra, `yaw_rate_deg:=60`** amb `follower:=true` i objectiu darrere del dron: mira a l'`ev_monitor` si la ràtio de la visió s'acosta al llindar (a 30 °/s, `c2` va fer 162° sense problemes).
2. **Sense volar:** a `test_path_utils_3d.py`, canvia `TURN_KEEP_DIR` a 0 i mira quin test falla i per què.
3. **Càlcul de paper:** amb `r_z` 1,25 m, quin seria el marge del pitjor cas? (5 + 0,5) · 0,25 − 0,35 = ? I a quina alçada sobrevolaria `hesco_w`? (Pista: el sostre de 2,20 m cau al vòxel [2,00, 2,25).)
4. **Vol (amb permís):** `c3` amb `HOLD=20`: mira si l'error xy del vigilant creix quiet a 9 m de l'origen (hipòtesi del rumb del §26).

---

## D.14 Les 4 decisions de la nit (sense l'usuari) i com es van validar

La nit del 8 al 9/12 el P35 es va executar sol (sense `git commit`; el commit `033b9bf` es va fer el 9/12 a les 14:13, després de l'auditoria). Quatre decisions de disseny es van prendre **sense consultar l'usuari**. Totes estan documentades al DIARI i cap afluixa cap criteri del pla §4:

| # | Decisió | Per què (xifra) | Validació | Què NO demostra |
|---|---|---|---|---|
| 1 | **`turn_yaw_step`**: el gir quiet avança des de l'última consigna, ≤ 30 °/s · min(dt, 0,1 s), amb memòria de sentit a ±20° de 180° (§48) | la rampa vella saltava de +90° a −91,5° en 50 ms si un pla nou creuava 180° (calculat al test) | 5 tests; en vol: 2 girs de 179–180° (`c2` intent 2), 162° i 78° (`c2` intent 3), sense cap salt | cap replanificació a mig gir que creués 180° en vol (el cas del salt no s'ha donat de debò) |
| 2 | **`r_z` 0,70 → 1,0 m** (`planner_3d_node` i valor per defecte de `plan_path_3d`) (§50) | intent 2: 0,65 m reals sobre `hesco_w` (< 0,70); marge pitjor cas 0,525 → **0,775 m** (calculat) | 2 tests nous (sobrevol i llosa amb `r_z` 1,0) i els 2 vols: 0,79 m (`c2`), 1,21 m (`c3`) | el marge de 0,775 m és de pitjor cas calculat; el vol real va tenir el biaix típic (+0,25 m), no el límit de 0,35 |
| 3 | **`clear_column_below`**: la columna sota el dron fins a `dist_bottom` − 0,30 m compta com a vista i lliure (§50) | intent 2: 7 parades i LAND per encallament sobre l'objectiu (vòxels de sota mai vistos) | 3 tests; **vol `c4` (9/12 tarda): 7 activacions** (D.15) | 0 activacions als vols 10/10; `c4` no va arribar a l'objectiu; raig 1D vs radi de 0,386 m; `dist_bottom` filtrat per l'EKF2 (D.6) |
| 4 | **Objectiu de `c2` → (−9,125, −2,75, 2,0)** i **`ulog_rng.py` amb l'alçada sobre el terra LOCAL** (§50, §51) | (−10, −1,5) aterrava sobre la runa: 0,55 m de baixada per geometria (calculat); el jutge comptava 1/45 `gnd_effect` a 0,24 m reals del terra local | `c2` intent 3 10/10; jutge: 0/43 (`c2`), 0/30 (`c3`), amb el recompte antic també a la vista | la ruta de `c2` ja no és la del pla original; el criteri 8 "z > 0,6 m" es llegeix com a alçada sobre el terra (interpretació, explicada al §51) |

**Regla que se'n treu:** una decisió presa sense l'usuari s'ha d'apuntar amb la xifra que la motiva, el test que la prova i el que **no** ha quedat provat. L'auditor ho va fer notar precisament per la 3: estar al codi i als tests no vol dir haver volat.

## D.15 Vol extra `c4`: el làser cap avall en acció (9/12 tarda, DIARI §53)

**Per què:** l'auditoria va remarcar que `clear_column_below` mai s'havia activat en vol. L'usuari va demanar un vol que ho forcés: objectiu **(−9,125, −2,75, 1,5)**, baix i darrere de `hesco_w`, al passadís fins a `ruin_w`. Criteris fixats **abans** de volar (PLA §4.4): els 10 + el **11** (≥ 1 `Làser cap avall`, ≥ 1 `Aproximació final`, 0 `ENCALLAT ... LAND`).

**2 peces noves per al vol (provades i després DESCARTADES manualment, no són al repo):**
- **Aproximació final** (`final_approach_3d`): un emulador va calcular que el camí baixava en **diagonal** i el làser (que només mira la columna del dron) no veia mai la de l'objectiu, a 0,18 m. Si el seguidor queda aturat a ≤ 1,5 m en horitzontal i ≥ 0,25 m per sobre de l'objectiu, fa un camí en **L**: primer horitzontal fins a la vertical (només per vòxels vistos lliures i fora de l'inflat), i després baixa en vertical (on el làser sí que veu). 7 tests.
- **Rumb dels trams gairebé verticals** (després de l'intent 1): `horizontal_segments_3d` (> 0,02 m en xy i ≤ 63° de pendent). 2 tests. Total **496 tests**.

| | Intent 1 (16:09) | Intent 2 (16:17) |
|---|---|---|
| `Làser cap avall` | **7** (`dist_bottom` 2,83 → 1,99 m) | 0 |
| `Aproximació final` | **1** (horitzontal 0,13 m, làser 1,94 m) | 0 |
| Final | `ENCALLAT` 25 s → LAND a (−9,05, −2,96) | `ATERRAT` a 0,19 m de l'objectiu **mogut** (−9,12, −3,88, 1,62) |
| Distància a l'objectiu demanat (xy, calculat) | 0,22 m (però sense `Objectiu assolit`) | 1,17 m |
| Girs quiets de 175–180° | 7 (~45 s perduts) | 0 |
| Failsafes / visió màx / vigilant xy / mínim a obstacles | 0 / 116 ms / 0,176 m / 0,92 m | 0 / 112 ms / 0,146 m / 1,10 m |

**Per què falla (números):** el passadís fa 2,36 m entre el mur (x −10,30) i `hesco_w` (x −7,94). L'inflat treu 0,90 m de cada banda → **queden 0,56 m**: 1–2 columnes de vòxels de 0,25 m. A cada núvol nou la frontera de l'inflat es mou 1 vòxel i el planificador mou l'objectiu al vòxel lliure més proper, que salta d'un lloc a l'altre: **8 i 9 moviments** mesurats. A l'intent 1 es va quedar sense camí (`max_expansions`); a l'intent 2 l'objectiu va anar a parar a fora del passadís. *Hipòtesi*: el mapa no es desa i no s'ha pogut veure vòxel a vòxel.

**Què està demostrat i què no:**
- **Demostrat en vol:** `clear_column_below` i l'aproximació final s'activen i fan baixar el dron a la vertical de l'objectiu (esglaons de z reals 3,1 → 2,9 → 2,5 → 2,14 → 1,87 m).
- **NO demostrat:** un vol `c4` complet (criteri 1 i 11: **NO**). La correcció del rumb només s'ha provat en tests (a l'intent 2 no hi va haver cap baixada vertical).
- **Regla:** no es fa un 3r intent canviant l'objectiu o el criteri després de veure el resultat. Una prova bona necessitaria un forat ≥ 2 × 0,90 + 0,75 = **2,55 m** (≥ 3 columnes lliures) o un límit al desplaçament de l'objectiu.

### Limitacions conegudes del seguidor 3D (codi de `033b9bf`, trobades al vol `c4`)

1. **Objectiu inestable en passadissos estrets:** si l'objectiu cau dins de l'inflat, el planificador el mou al vòxel lliure més proper **sense límit de distància ni avís a l'operador**. Amb 0,56 m lliures després d'inflar (passadís de 2,36 m), el va moure 8 i 9 cops i un cop el va deixar a 1,17 m, fora del passadís. Una prova bona necessita un forat ≥ 2 × 0,90 + 0,75 = **2,55 m**.
2. **Girs de ~179° a les baixades verticals:** el B-spline fa una ziga-zaga de mil·límetres a 0,13 m en xy, i `path_yaws_3d` agafa el rumb de qualsevol tram amb > 1e-6 m en xy. El rumb salta de +64° a −101° i el dron fa un gir quiet a cada tros (7 girs i ~45 s perduts al `c4` intent 1).
3. **Baixada en diagonal cap a un objectiu baix darrere d'un obstacle:** el làser 1D només veu la columna del dron, no la de l'objectiu (calculat amb l'emulador: 0 activacions i encallament). El dron pot quedar-se a prop de l'objectiu sense arribar-hi.
4. **Planificador sense camí prop de l'objectiu:** al `c4` intent 1, l'A* va esgotar `max_expansions` (2.500 + 2.500) durant 25 s → LAND net.
5. **Ja coneguda (D.6):** el làser és un raig 1D (radi d'hèlix 0,386 m) i `dist_bottom` el filtra l'EKF2.

**Correccions provades i DESCARTADES manualment (9/12 ~16:40):** aproximació final en L (`final_approach_3d`, 7 tests) i `horizontal_segments_3d` (rumb només de trams amb > 0,02 m en xy i ≤ 63° de pendent, 2 tests). Total amb elles: 496 tests en verd. No són al repo; el diff de 391 línies és a `vols_fita5/c4_eines/c4_codi_descartat.patch` per si es volen reprendre.
