> **Idioma:** [English](../MILESTONE_5D.md) | **Català**

# Guia d'Enginyeria de la Fita 5 (part 5d): fum volumètric, radar mmWave de 77 GHz, Doppler i fusió en 2 capes

Aquesta guia no explica el Python línia a línia. Explica **quins programes hi ha en marxa, com es passen les dades (per on, a quina freqüència, quants bytes, amb quin rellotge)** i **quines fórmules i decisions** hi ha darrere de cada peça. Cada xifra porta l'etiqueta de què és: **mesurada** (en un experiment offline amb els nodes reals, a la prova de 160 s a terra o al vol `d1`, 9–10 de desembre de 2026), **calculada** (aquí mateix, pels tests o per fórmula) o **no mesurada**. Les investigacions completes, amb les hipòtesis falses, són a `DIARI_ERRORS.md` §3–§5.

**Estat de la guia:** Fase 36 (fum), 37 (radar + Doppler), 38 (fusió, A/B i prova de 160 s a terra) i 39 (vol `d1` + experiment `d2`) fets en execució autònoma (nit del 9 al 10/12/2026), revisats l'11/12 (DIARI §61) i **tancats amb el commit `6b80377`**. Codi nou dins `ros2_ws/src/drone_slam_nav/`; cap canvi a `PX4-Autopilot/`, `px4_msgs/`, `px4_ros_com/` ni `kiss-icp/`.

> **Resultats en 6 línies:**
> - **Vol `d1` (sense GPS, cortina de fum davant `hesco_w`, LiDAR AMB fum a l'odometria, radar a dins del mapa): 10/10 criteris** al 2n intent. Aterra a **0,19 m** de l'objectiu efectiu; error horitzontal PX4 − realitat **RMS 0,085 m** (màx 0,270); visió màx **111,4 ms**; distància mínima a un obstacle **0,86 m**; 0 failsafes (mesurat).
> - El 1r intent (9/10) va trobar **un bug nostre** (girs de 180° per trams quasi verticals del camí, §7.2): corregit amb 3 tests nous abans de repetir.
> - **A/B a terra (offline, nodes reals):** LiDAR sol → **509 vòxels de mur fantasma** i camí a **0,55 m** d'`hesco_w` (< 0,90 de seguretat); LiDAR + radar → 32 fantasmes dins la cortina i camí a **0,93 m** (mesurat).
> - **Experiment `d2` (offline, fum 360°):** KISS-ICP es perd (**7,14 m RMS** en 14,9 m); la velocitat Doppler del radar integrada només s'equivoca **0,106–0,120 m RMS** (0,8–0,9 % de la distància) (mesurat).
> - El fum i el radar són **per programa** (no a Gazebo) i el radar és **geomètric** (sense ones electromagnètiques). El "cervell" (mapa, planificador, seguidor) **no sap mai on és el fum** (§9).
> - **No fet:** enviar la velocitat Doppler a l'EKF2 de PX4 (`EvCtrl::VEL`, era opcional). FAST-LIO2 i la càmera tèrmica, descartats a l'auditoria.

---

## 0. Respostes ràpides

**"Fum volumètric"**: el fum no és un objecte de Gazebo; és un **núvol matemàtic** (un el·lipsoide amb una densitat que és màxima al centre i zero a la vora) que un node nostre, `smoke_sim_node`, aplica a cada escombrada del LiDAR abans que la vegi ningú més. Fa el que faria el fum real a un làser de 905 nm: **apaga** els retorns que el travessen (atenuació), en **inventa** de falsos a dins (retrodispersió) i en **perd** alguns del tot.

**"β" (coeficient d'extinció, en 1/m)**: quanta llum es perd per metre de fum. Regla de Koschmieder: visibilitat $V \approx 3{,}912 / \beta$. El nostre fum té $\beta_0 = 1{,}0$/m al centre → **V ≈ 3,9 m** (calculat): fum dens.

**"Retrodispersió" (*backscatter*)**: les partícules de fum (~1 µm, de la mida de la longitud d'ona del làser, 0,905 µm) tornen part de la llum cap al sensor. El LiDAR creu que hi ha "alguna cosa" a 1–3 m dins el fum: un **retorn fals, feble i dispers**.

**"Radar mmWave de 77 GHz"**: un radar d'ona mil·limètrica com els dels cotxes (i alguns drones). Longitud d'ona $\lambda = c/f = 3\cdot10^8 / 77\cdot10^9 = $ **3,9 mm** (calculat), ~3.900 vegades més gran que una partícula de fum: el fum no el veu (dispersió de Rayleigh menyspreable). A canvi, **veu borrós**: cel·les de 5° × 10° contra 1° × 2° del LiDAR, i 50–60 punts per escombrada contra 5.760.

**"Doppler"**: el radar mesura, a més de la distància, la **velocitat amb què cada eco s'acosta o s'allunya** ($v_r$). Si el món és quiet, totes aquestes velocitats venen del moviment del propi dron: amb ≥ 3 ecos en direccions diferents es pot calcular la **velocitat del dron** ("ego-velocitat"), sense GPS i sense veure res amb el làser.

**"Fusió en 2 capes"**: el mapa 3D de la 5c (vòxels de 0,25 m amb log-odds) ara té **dues capes**: una del LiDAR (precisa però cega al fum) i una del radar (borrosa però que travessa el fum). Una regla decideix quina mana a cada vòxel (§5).

1). Totes aplicades; taula de "on es comprova cadascuna" a la §9.

---

## 1. Quins programes hi ha en marxa i com es parlen

### 1.1 Processos nous de la 5d (a sobre de tota la pila 5a + 5c)

El launch `fita5d_smoke.launch.py` inclou el de la 5c (`fita5c_nav3d.launch.py`, que al seu torn inclou el de la 5a) i hi afegeix 3 nodes i RViz2. A la prova de 160 s a terra (§6, `follower:=false`) el launch va engegar **17 processos de llarga vida** (els que després acaben «finished cleanly», §57) i, comptant també `gz sim`, `px4` i `MicroXRCEAgent` (engegats fora del launch), hi havia **20 processos** en marxa (mesurat). Al vol `d1` (`follower:=true`) se n'hi afegeix un més, `path_follower_3d` (18 + 3 = 21); els 15 `create` del log són ordres d'un sol ús que fan aparèixer els obstacles i acaben de seguida.

| Procés nou | Paper | Llegeix | Publica | Freq. |
|---|---|---|---|---|
| `smoke_sim_node` | **món** (com Gazebo): aplica el fum | `/lidar3d/points` (net), `/ground_truth/pose`, `config/smoke_zones.yaml` | `/lidar3d/points_degraded`, `/smoke/markers` | 10 Hz (núvol), 0,5 Hz (marcadors) |
| `mmwave_radar_node` | **món**: fabrica les deteccions del radar | `/lidar3d/points` (**net**: el fum no afecta el radar), `/ground_truth/pose` (per al Doppler) | `/radar/points`, `/radar/fov_marker` | 10 Hz |
| `doppler_ego` | **cervell**: ego-velocitat a partir del Doppler | `/radar/points` | `/radar/ego_velocity` | 10 Hz |
| `rviz2` (amb `config/fita5d.rviz`) | visualització | tot | — | 31 fps (mesurat a la 38b) |

I dos nodes de la 5c **canvien de cable** (correcció D2, §2.6): `ground_filter` (→ KISS-ICP → EKF2) i `mapper_3d` llegeixen **`/lidar3d/points_degraded`** (el núvol AMB fum), no el net.

> **Distinció clau:** `smoke_sim_node` i `mmwave_radar_node` fan de **simulador** (poden mirar la realitat: on és el fum, on és el dron). Tot el que hi ha a partir de `/lidar3d/points_degraded` i `/radar/points` és **cervell** i no llegeix mai `smoke_zones.yaml` ni `/ground_truth`. En un dron real els dos primers nodes no existirien: el fum i el radar serien físics.

### 1.2 Diagrama de dades de la 5d

```text
 Gazebo ──gz──► lidar3d_bridge ──/lidar3d/points (net, 10 Hz, 184 KB)──┬──► smoke_sim_node ──/lidar3d/points_degraded (10 Hz, 184 KB)──┬──► ground_filter ► lidar_stabilizer ► KISS-ICP ► ev_publisher ► PX4 EKF2
                                                                        │        ▲  (llegeix smoke_zones.yaml i /ground_truth/pose)    └──► mapper_3d (2 Hz)
                                                                        │                                                                     ▲   │
                                                                        └──► mmwave_radar_node ──/radar/points (10 Hz, ~1,1 KB)───────────────┘   ├─/map3d/grid_bytes (1 Hz, 663 KB)► planner_3d_node ► /plan ► path_follower_3d ► PX4
                                                                                   ▲ (/ground_truth/pose, només per fabricar el Doppler)  │       └─/map3d/radar_occupied (cian), /map3d/occupied ► RViz2
                                                                                   └──────────────────────────────────────────────────────┴──► doppler_ego ──/radar/ego_velocity (10 Hz)  [es mesura; NO va a PX4]
```

### 1.3 Pressupost de dades (calculat sobre mides mesurades)

| Tòpic | Mida per missatge | Freq. | Cabal | Subscriptors (mesurat a la 38b) |
|---|---|---|---|---|
| `/lidar3d/points` | 5.760 punts × 32 B = 184 KB | 10 Hz | 1,84 MB/s | `smoke_sim_node`, `mmwave_radar_node` |
| `/lidar3d/points_degraded` | 184 KB (mateixos 5.760 punts, mateix format) | 10 Hz | 1,84 MB/s | **2**: `ground_filter` + `mapper_3d` (D2 en viu) |
| `/radar/points` | ~55 punts × 20 B (x, y, z, rcs, doppler en float32) ≈ 1,1 KB | 10 Hz | ~11 KB/s | `mapper_3d`, `doppler_ego` (RViz2 **no**: no hi ha TF `map → base_link`) |
| `/radar/points_map`, `/radar/fov_map` | deteccions de l'últim radar i con del FOV, ja passats a `map` per `mapper_3d` | a cada integració (~2 Hz) | < 2 KB/s | RViz2 (`config/fita5d.rviz`) |
| `/radar/ego_velocity` | `TwistWithCovarianceStamped` (~0,3 KB) | 10 Hz | ~3 KB/s | (registre) |
| `/smoke/markers` | ≤ 25 esferes (D8) | 0,5 Hz | < 10 KB/s | RViz2 |

El fum **no afegeix cap tòpic gran nou al camí de l'EKF2**: el núvol degradat substitueix el net a l'entrada de `ground_filter`. El que sí afegeix és **un salt més** (un procés) al camí crític: §2.7.

### 1.4 QoS i rellotges

- Núvols i radar: `sensor_data` (BEST_EFFORT, KEEP_LAST): si un es perd, el següent arriba 100 ms després.
- `/smoke/markers`, `/radar/fov_marker`, `/map3d/*`: RELIABLE + TRANSIENT_LOCAL (RViz2 els rep encara que s'obri tard).
- **Rellotges (D8):** `/lidar3d/points` porta el rellotge de **simulació** de Gazebo; `/ground_truth/pose`, el de **paret** de ROS. `smoke_sim_node` copia el `header.stamp` del núvol original **exacte**, i el radar i `doppler_ego` fan servir el mateix segell. Comprovat: **406/406** odometries de KISS-ICP aparellades pel segell a través de fum → `ground_filter` → KISS-ICP, i **594/594** velocitats Doppler aparellades amb el seu núvol (mesurat, §54–§55). Si el segell canviés, `ev_publisher` (que aparella per segell) enviaria a PX4 posicions amb l'hora equivocada.

---

## 2. El fum: les matemàtiques de cada raig

### 2.1 La zona de fum (`config/smoke_zones.yaml`)

Cada zona és un el·lipsoide en ENU amb centre $(x_c, y_c, z_c)$, semieixos $(r_x, r_y, r_z)$ i gir $\psi$. Densitat:

$$\beta(\mathbf{p}) = \beta_0 \cdot \max\!\left(0,\; 1 - u^2(\mathbf{p})\right)^{\gamma}, \qquad u^2 = \left(\tfrac{\Delta x'}{r_x}\right)^2 + \left(\tfrac{\Delta y'}{r_y}\right)^2 + \left(\tfrac{\Delta z'}{r_z}\right)^2$$

| Escenari | Centre (m) | Semieixos (m) | β₀ (1/m) | γ | Ús |
|---|---|---|---|---|---|
| `cap` | — | — | — | — | control (només intensitat sintètica, D1) |
| `sector_hesco` | (−5,7, −1,5, 1,6) | 0,9 × 4,0 × 2,0 | 1,0 | 1 | **vol `d1`**: cortina de 1,8 m de gruix a 0,27 m del mur `hesco_w` (x −7,4); des de l'origen tapa **68 de les 360 columnes** del LiDAR (calculat, test) |
| `sector_building` | (6,3, −1,5, 1,6) | 0,9 × 4,0 × 2,0 | 1,0 | 1 | alternativa davant `building_frame_e` (63 columnes); **descartada per a `d1`** (§5.5) |
| `immersio_360` | (0, 0, 2,0) | 14 × 14 × 6 | 1,0 | 1 | **només offline** (`d2`): el dron dins del fum en totes direccions |

### 2.2 Pas 1: on entra i on surt cada raig (intersecció raig–el·lipsoide)

Per a cada un dels 5.760 rajos (origen del sensor $\mathbf{o}$, direcció $\hat{\mathbf{d}}$, distància mesurada $R$) es passa el raig a l'espai on l'el·lipsoide és una esfera de radi 1 (una sola **matriu 3 × 3** que gira −ψ i divideix pels semieixos) i es resol una equació de 2n grau: $a t^2 + b t + c = 0$. Les dues arrels són $t_{\text{in}}$ i $t_{\text{out}}$; el tram útil és $[t_{\text{in}}, t_{\text{out}}] \cap [0, R]$. Tot vectoritzat: **0 bucles per raig** en Python.

### 2.3 Pas 2: quanta llum es perd (profunditat òptica $\tau$)

$$\tau = \int_{t_{\text{in}}}^{t_{\text{out}}} \beta(\mathbf{o} + t\hat{\mathbf{d}})\,dt$$

Dins el fum, $1 - u^2(t)$ és un polinomi de grau 2 en $t$. Centrant-lo al punt mig del tram ($s = t - t_{\text{mig}}$, mig-amplada $h$) els termes senars s'anul·len i la integral surt **en forma tancada** (calculat; DIARI §54):

- γ = 1: $\tau = \beta_0\,(2h\,w_0 + \tfrac{2}{3}h^3 w_2)$
- γ = 2: $\tau = \beta_0\,(2h\,w_0^2 + \tfrac{2}{3}h^3(w_1^2 + 2w_0 w_2) + \tfrac{2}{5}h^5 w_2^2)$

És **el mateix valor** que la quadratura de Gauss-Legendre de 5 punts del disseny (exacta fins a grau 9): un test compara les dues vies en 400 rajos obliqus amb tolerància relativa 1e-10. Per a altres γ es continua usant Gauss-Legendre.

**Exemple (calculat):** un raig que travessa la cortina `sector_hesco` pel mig, en la direcció del gruix ($r_x$ = 0,9 m, γ = 1): $\tau = \beta_0 \cdot \tfrac{4}{3} r_x = 1{,}0 \cdot 1{,}2 = $ **1,2**.

### 2.4 Pas 3: Beer-Lambert en doble camí i pèrdua de retorn

La llum fa el camí **dues vegades** (anada a l'obstacle i tornada):

$$T = e^{-2\tau}$$

- **D1 (intensitat sintètica):** el LiDAR de Gazebo no simula reflectivitat (intensitat 0 a tot arreu). Sense corregir-ho, tot el món tindria "intensitat baixa" i el detector de fum ho marcaria tot com a fum. Per això cada impacte sòlid rep $I_0 \in [180, 220]$ aleatori **abans** d'aplicar el fum, i després $I = I_0 \cdot T$.
- **Probabilitat de conservar el retorn real:** $P_{\text{ret}} = \text{clip}\big(T\,(1 - \alpha\,(R/R_{\max})^2),\,0,\,1\big)$ amb $\alpha = 0{,}30$, $R_{\max} = 30$ m; si $T < T_{\min} = 0{,}08$ el retorn real es perd.

**Exemple (calculat), el raig del pas 2 contra `hesco_w` a 7,4 m:** $T = e^{-2{,}4} = 0{,}091$ → la paret torna amb $I \approx 200 \cdot 0{,}091 = $ **18** (per sota del llindar de "feble", 45) i només un **~9 %** de les vegades ($P_{\text{ret}} \approx 0{,}091 \cdot (1 - 0{,}3 \cdot 0{,}061) = 0{,}089$). Dit d'una altra manera: darrere la cortina, el mur gairebé desapareix per al LiDAR.

### 2.5 Pas 4: la retrodispersió (retorns falsos)

Si el raig entra en fum prou dens ($\tau > 0{,}15$):

$$P_{\text{bs}} = p_{\text{bs,max}} \cdot (1 - e^{-2\tau}), \qquad p_{\text{bs,max}} = 0{,}45$$

i el punt real se substitueix per un **retorn fals** a $r_{\text{bs}} = \text{clip}\big(t_{\text{in}} + \text{Exp}(2\bar\beta) + \mathcal{N}(0,\,0{,}20\text{ m}),\ t_{\text{in}},\ \min(t_{\text{out}}, R)\big)$ amb **intensitat 8–28**.

**Exemple (calculat):** el raig del centre ($\tau$ = 1,2) té $P_{\text{bs}} = 0{,}45 \cdot (1 - 0{,}091) = $ **0,41**: 4 de cada 10 escombrades, aquell raig veu "una paret" dins el fum, a una distància diferent cada cop.

**D5 (rajos sense impacte):** el ~50 % dels rajos que van al cel arriben com a `±inf` (DIARI §47). Un raig real que apunta al cel **a través del fum** també rep retrodispersió. Per no perdre-ho (ni fer càlculs amb infinit), es tracten com si haguessin arribat a $R_{\text{eff}} = 30$ m, amb la direcció de la graella 16 × 360 de Gazebo.

### 2.6 D2: l'odometria també veu el fum

Al disseny original, KISS-ICP rebia el núvol **net** i només el mapa rebia el núvol amb fum: un vol "en fum" on l'odometria no veia el fum seria enganyós. Ara `ground_filter` llegeix `/lidar3d/points_degraded` (argument `smoke_odom:=true`, per defecte). Resultats (mesurats):

| On | Fum | KISS-ICP error xy RMS |
|---|---|---|
| Offline, ruta tipus `c2` (§54) | cap / `sector_hesco` | 0,033 / **0,027 m** (criteri < 0,15) |
| Offline, quadrat 4 × 4 m (§54) | `immersio_360` | **4,885 m** (màx 8,48), rumb fins a 179,9° |
| Prova a terra 160 s (§58) | `sector_hesco` | 0,005 m (dron quiet) |
| **Vol `d1`** (§59) | `sector_hesco` | **0,073 m** (màx 0,18) en 22,1 m, rumb 0,29° |

**Per què aguanta en fum sectorial:** la cortina tapa ~68 de 360 columnes (~19 %); els altres ~300° veuen parets netes. **Per què es perd en fum 360°:** no queda cap retorn real; els ecos de retrodispersió són sempre a 1–3 m **del dron**, viatgen amb ell, i l'ICP "veu" un núvol que no es mou.

### 2.7 Cost (D8: el fum és ara al camí crític de l'EKF2)

| Mesura (node a 10 Hz) | Abans de l'optimització | Després |
|---|---|---|
| Funció del fum, sectorial, p50 | 1,8–2,3 ms | **1,46–1,96 ms** (màx 2,56) |
| Funció del fum, 360°, p50 | 3,42 ms | 2,70 ms (només offline, mai en vol) |
| Sense fum, p50 | — | 0,62 ms |
| A la pila sencera (38b) | — | p50 1,95 ms (callback sencer 2,86 ms), **4,3 % d'un nucli** |
| En vol `d1` | — | p50 1,85–2,23 ms (màx 4,14); callback sencer p50 2,65–3,11 ms (màx 5,33) |

L'optimització (DIARI §54) va ser la forma tancada de $\tau$ i la matriu única 3 × 3. **Lliçó de números:** la mateixa funció trigava **1,46 ms** en un bucle de prova i **3,02 ms** cridada cada 100 ms: la CPU "freda" entre núvols fa el codi ~2× més lent. Cal mesurar a la cadència real.

---

## 3. El radar mmWave de 77 GHz emulat

### 3.1 Com es fabrica una escombrada de radar

`mmwave_radar_node` agafa el núvol **net** del LiDAR (el fum no afecta el radar) i hi fa el que faria un radar de dron tipus TI IWR6843 (fitxa a `mmwave_core.DEFAULT_RADAR`):

| Pas | Valor |
|---|---|
| 1. Retallar al FOV | azimut **±60°**, elevació **±15°** (D4), distància 0,5–15 m |
| 2. Agrupar en cel·les | **5° × 10°** → 24 × 3 = **72 cel·les** (D4: 3 franges verticals, no 4) |
| 3. Primer eco per cel·la | el retorn més proper (el feix del radar "veu" el primer que troba) |
| 4. Probabilitat de detecció | $P_D$ sortejada entre 0,75 i 0,92 a cada escombrada |
| 5. Soroll | $\sigma_r$ = 0,08 m, $\sigma_{az}$ = 2,5°, $\sigma_{el}$ = 4,5° |
| 6. Ecos falsos (*clutter*) | 1–3 per escombrada, Doppler aleatori ±3 m/s, RCS −15..−5 dBsm |
| 7. Doppler | $v_r = -\hat{\mathbf{d}}\cdot\mathbf{v}_{\text{radar}} + \mathcal{N}(0,\,0{,}05\text{ m/s})$ |
| 8. RCS | sintètic 0–15 dBsm (**no físic**: declarat) |

Resultat: **43–59 deteccions per escombrada** (~2 falses) (mesurat: 47,8 offline, 58,6 a terra, 43,1–58,7 en vol).

**Què vol dir "borrós" en metres (calculat):** a 10 m, el soroll d'angle és $10 \cdot \tan 2{,}5° = $ **0,44 m** de costat i $10 \cdot \tan 4{,}5° = $ **0,79 m** d'alçada (~3 vòxels de 0,25 m). Per això el radar sol no pot passar entre els pilars de `building_frame_e` (§5.5).

### 3.2 D3: on és el radar (el desfasament de 33 cm)

El radar s'emula al mateix punt que el LiDAR, que és **0,33 m per sobre** del centre del dron (`base_link`). Les deteccions es publiquen a `base_link` **sumant** $(0, 0, 0{,}33)$ (`RADAR_ORIGIN`), i `doppler_ego` calcula les direccions des del mateix origen. Sense aquesta suma, tots els obstacles del radar sortirien 0,33 m (1,3 vòxels) més avall que els del LiDAR. Test: el punt (5, 0, 0) del LiDAR surt a (5, 0, 0,33) a `base_link`.

### 3.3 D6: d'on surt la velocitat per fabricar el Doppler

El simulador necessita la velocitat real del dron per fabricar $v_r$. `/ground_truth/pose` arriba d'un temporitzador de **50 Hz que repeteix l'última pose** de Gazebo; derivar-la mostra a mostra dona pics enormes. Solució (`PoseVelocity`): descartar repeticions (pose idèntica a < 40 ms) i **ajustar una recta** a les poses dels últims 0,2 s (reserva 0,4 s si n'hi ha menys de 3).

| Mètode (Gazebo a 40 Hz, test) | Error RMS | Màx |
|---|---|---|
| Derivada crua a 50 Hz | 0,59 m/s | 1,14 m/s |
| Recta sobre ≥ 0,1 s | **0,041 m/s** | 0,091 m/s |

(calculat, test). En un dron real no cal res d'això: el radar **mesura** el Doppler directament.

### 3.4 Cost (DIARI §55, §58)

| | Offline sol | Pila sencera (38b) |
|---|---|---|
| `mmwave_radar_node` | 1,85–2,01 % d'un nucli (callback p50 1,18–1,21 ms) | **3,6 %** (callback p50 1,74 ms) |
| `doppler_ego` | 1,26–1,52 % | 1,9 % |

Honest: el criteri de la Fase 37 (< 2 %) es complia **just** offline (~1,2 % de feina pròpia + **1,05 %** que gasta un node buit amb les mateixes subscripcions); amb 20 processos, cada node gasta més (causa probable: competència per la memòria cau, no demostrada). No afecta la visió (§6).

---

## 4. Ego-velocitat Doppler (`doppler_ego`)

### 4.1 L'equació

Si el món és quiet, cada detecció $i$ compleix:

$$v_{r,i} = -\hat{\mathbf{d}}_i^\top \mathbf{v} + \varepsilon_i$$

$M$ deteccions → $M$ equacions amb 3 incògnites ($v_x, v_y, v_z$). Amb ~50 deteccions és un sistema molt sobredeterminat.

**Exemple (calculat):** dron a 0,7 m/s endavant; un eco a 30° d'azimut i 0° d'elevació té $v_r = -0{,}7 \cos 30° = -0{,}61$ m/s (s'acosta). Un eco a 90° (de costat) tindria $v_r = 0$.

### 4.2 RANSAC + mínims quadrats

1. **RANSAC:** 40 trios de deteccions a l'atzar; cada trio dona una $\mathbf{v}$ candidata (sistema 3 × 3; es descarten trios quasi coplanars, |det| < 1e-3). Es compta quantes deteccions la compleixen amb |residu| < **0,15 m/s** (3σ). Guanya la candidata amb més acord.
2. **Mínims quadrats** amb totes les deteccions d'acord, 2 cops.
3. **Covariància:** $\text{Cov}(\mathbf{v}) = s^2 (A^\top A)^{-1}$, $s^2 = \sum r^2 / (n-3)$. Només es dona per bona si hi ha ≥ 6 deteccions d'acord, ≥ 50 % del total i **σ_xy ≤ 0,10 m/s**. Si totes vénen d'una sola paret de cara, la component lateral no es pot saber i es diu (no s'inventa).

### 4.3 Rebuig d'objectes mòbils en 1 escombrada

Una detecció amb |residu| ≥ 0,15 m/s no és del món quiet: és una persona, un vehicle o un eco fals. Es descarta **sense memòria**, a la mateixa escombrada. Amb el soroll real del radar (σ_v = 0,05 m/s, el llindar és 3σ) el rebuig **no és total prop del llindar** (calculat, Monte Carlo de 2.000 escombrades, 5 ecos d'un blanc entre 40):

| Velocitat radial del blanc | Ecos rebutjats (cadena pura) | Escombrades amb els 5 fora | Punta a punta amb `simulate_radar` (soroll d'angle, P_D, *clutter*) |
|---|---|---|---|
| 0,20 m/s | 72,2 % | 23,9 % | 75,0 % / 26,6 % |
| 0,26 m/s | 96,4 % | 84,3 % | 95,7 % / 80,8 % |
| 0,30 m/s | 99,5 % | 97,8 % | 99,1 % / 95,7 % |
| ≥ 0,40 m/s | **100 %** | **100 %** | **100 % / 100 %** |

Tests (`test_doppler_ego.py`, 11/12): rebuig net a 0,40 / 0,5 / 1,0 / −2,0 m/s amb σ = 0,05; taxa ≥ 90 % a 0,26 i ≥ 97 % a 0,30 (300 escombrades); i punta a punta ≥ 95 % a 0,30 i 100 % a 0,50 (200 escombrades). La velocitat del dron no es mou (err_xy p99 < 0,07 m/s). *(La primera versió del test baixava el soroll a 0,03 m/s perquè 0,26 sortís sempre net: corregit.)* **Límit honest:** un blanc a 0,05 m/s no es distingeix del soroll i s'accepta com a quiet (test). Al nostre món no hi ha cap objecte mòbil: això només està provat als tests.

**Límit honest (dir-ho si ho pregunten):** aquest rebuig per Doppler viu **només dins `doppler_ego`**, que fa servir les deteccions quietes per calcular la velocitat del dron. **`mapper_3d` no llegeix el camp `doppler` de `/radar/points`**: desempaqueta x, y, z i llença `rcs` i `doppler` (`mapper_3d.py`, `xyz, _, _ = unpack_radar_points(...)`). Al mapa, el *clutter* i els ecos falsos del radar es filtren per **persistència** (capa log-odds `L_radar`, §5.2: calen ≥ 2 deteccions coherents), no en 1 escombrada per Doppler. Al vol `d1`, `doppler_ego` només **mesura i registra** (`/radar/ego_velocity`): ni va a l'EKF2 ni filtra el mapa.

### 4.4 Precisió (criteri RMS v_xy ≤ 0,08 m/s)

| On | RMS v_xy | Altres |
|---|---|---|
| Cadena pura (500 escombrades, test) | 0,017 m/s | calculat |
| Offline, ruta `hesco` (594 escombrades) | **0,031 m/s** (p95 0,056, màx 0,089) | mesurat |
| Offline, quadrat amb girs a 30°/s | **0,028 m/s** (màx 0,091) | mesurat |
| A terra (38b) i en vol (`d1`) | — (fiable 100 %, σ_xy p50 0,013–0,018 m/s) | mesurat: σ declarada, no error contra la veritat |

1).

---

## 5. La fusió en 2 capes (`sensor_fusion_3d` dins `mapper_3d`)

### 5.1 Com sap el mapa que un punt és fum (sense mirar el YAML)

Amb el núvol ordenat 16 × 360 es construeix una "imatge de distàncies" i, per a cada punt, la **dispersió local** = mediana de |r − r_veí| amb els 4 veïns.

| Classe | Regla | Pes de l'impacte |
|---|---|---|
| `CLEAN` | intensitat ≥ 45 | 1 (impacte complet, +1,7) |
| `LOW` | intensitat < 45 però dispersió ≤ 0,30 m | 1 (pot ser una paret de debò vista a través del fum: $I = I_0 T$) |
| `SMOKE` | intensitat < 45 **i** dispersió > 0,30 m | **0,05** (+0,085: no fa mai un mur sol) |

Un comptador per vòxel (`S`) puja amb cada impacte **feble** (classe `LOW` **o** `SMOKE`, és a dir, tot el que no és `CLEAN`) i torna a 0 amb un impacte net: **sospitós** = S ≥ 1. Per tant, una paret de debò vista a través del fum (`LOW`, pes 1) també queda marcada com a sospitosa i pot rebre ray-clearing D7 (§5.3) si el radar hi veu espai lliure fins a 1 m abans. Xarxa de seguretat: si > 90 % dels punts són febles (sensor sense intensitat, com el núvol cru de Gazebo), no es classifica res (millor no detectar fum que esborrar parets).

### 5.2 Les dues capes

| Capa | l_hit / l_miss | Límits | Per què |
|---|---|---|---|
| `L_lidar` (la de la 5c) | +1,7 / −0,4 | [−2, 3,5] | sensor precís |
| `L_radar` (nova) | **+0,65 / −0,25** | [−3, +4] | prudent: confirmat a **L > 0,85** (p ≈ 0,70) → calen ≥ 2 deteccions coherents; un eco fals sol mai bloqueja. **Histèresi:** es deixa anar per sota de 0,0 (DIARI §56) |

### 5.3 Ray-clearing segur (D7)

Si el radar veu un eco a $r_{\text{radar}}$, l'espai d'abans és lliure. Els vòxels del raig fins a $r_{\text{radar}} - 1{,}0$ m que siguin **sospitosos** reben $L_{\text{lidar}} \mathrel{-}= 1{,}2$. **Mai** es toca un vòxel amb un impacte net recent (S = 0). Per què el marge d'1 m (calculat): el feix del radar té ±0,44 m × ±0,79 m de soroll a 10 m; sense marge i sense la condició "sospitós", podria esborrar un pilar prim de 0,6 m. Test: pilar de 0,6 m intacte, 0 netejats.

Mesurat: a terra (38b), **0 neteges** (el dron no mira a través del fum des de prou a prop); **en vol `d1`, 9.928 neteges**.

### 5.4 La regla final per al planificador

$$L_{\text{fused}} = \begin{cases} \max(L_{\text{lidar}}, L_{\text{radar}}) & \text{si el radar l'ha confirmat i el LiDAR no el veta} \\ L_{\text{lidar}} + 0{,}35\cdot\min(0, L_{\text{radar}}) & \text{si és sospitós de fum} \\ L_{\text{lidar}} & \text{altrament} \end{cases}$$

Tres filtres nous per al radar (DIARI §56), tots amb dades que tindria el dron real (fitxa del sensor i pròpia alçada):

1. **Veto del LiDAR net:** si el LiDAR ha vist el vòxel lliure clarament ($L_{\text{lidar}} \le -1{,}0$, ≥ 3 rajos nets) i no és sospitós, el radar no el pot ocupar. Allà on el LiDAR és cec ($L \approx 0$) mana el radar.
2. **Eco compatible amb el terra:** amb el radar a alçada $h$, un raig de longitud $r$ toca terra a l'elevació $el_g = -\arcsin(h/r)$. Es descarta l'eco si $el < el_g + 2\sigma_{el}$ (= +9°). **Exemple (calculat):** a $h$ = 2,3 m i $r$ = 10 m, $el_g = -13{,}3°$: es descarten els ecos per sota de −4,3°.
3. **Fora del FOV** (|az| > 60°, |el| > 15°) o per sota de z 0,3 m.

Preu honest (mesurat): amb el dron a terra (h = 0,33 m) gairebé tots els ecos semblen terra; i a més de ~8 m el radar **no distingeix el terra d'un obstacle baix**.

**Suposició de terra pla (declarar-la):** els filtres 2 i 3 fan servir `ground_z = 0,0` **fix** a `map` (`sensor_fusion_3d.py`), no l'alçada real del terra. Baylands no és pla: a la zona d'aterratge de `d1` el dron reposa a **z = +0,31 m** de Gazebo (mesurat, `vol_d1.txt`, (−9,03, −3,81, 0,313)). Conseqüències: (a) un eco del terra a z ≥ 0,31 m ja supera `radar_z_min = 0,30 m` i passa el filtre 3; (b) el filtre 2 creu el radar 0,31 m més alt del que és i el marge de 2σ (9°) es redueix (calculat, a 2,3 m d'alçada): **5,1° a 5 m, 7,2° a 10 m, 7,8° a 15 m**. És a dir, al pendent oest hi poden entrar al mapa ecos de terra com a obstacles baixos (contribueix al punt anterior). La cura seria estimar el terra local (p. ex. amb el làser cap avall o amb `ground_filter`), no fet.

### 5.5 La comparativa A/B (Fase 38a, offline, nodes reals, dron quiet a (0, 0, 2,0) mirant la cortina, 25 s)

"Falsos" = vòxels ocupats a > 0,40 m de tot obstacle real. Distància = mínima del camí (cada 0,1 m) a les caixes **reals** d'`obstacles.yaml`. Inflat de seguretat del planificador: 0,90 m. Tot **mesurat**.

| Configuració | Falsos (dins la cortina) | `hesco_w` ocupats | Camí A* (pressupost 60 ms) | Distància real mínima |
|---|---|---|---|---|
| Referència sense fum | 0 (0) | 131 | 10,46 m per sobre (z 3,38), 22,4 ms | 0,95 m |
| **A — LiDAR sol** (`use_radar:=false`) | **509 (509): mur fantasma** | 122 | 13,78 m de volta pel sud, 34,0 ms | **0,55 m** ✗ |
| C — detector de fum sol (sense radar) | 43 (43) | **31: perd el mur real** | 10,67 m, 29,3 ms | 0,74 m |
| **B — LiDAR + radar** (`use_radar:=true`) | 164 (**32**) | **123** | 10,9–13,7 m, **31–49 ms** (< 60 ✓) | **0,93 m** ✓ |

Com llegir-ho:
- **A:** el fum fa un mur fantasma i, alhora, **amaga la cantonada de darrere d'`hesco_w`**: el camí hi passa a 0,55 m, per dins de la zona de seguretat.
- **C:** netejar el fum sense un segon sensor és perillós: s'emporta també la paret real (131 → 31 vòxels).
- **B:** el radar torna a posar el mur real (123) i el camí queda a 0,93 m. Els 133 falsos de fora de la cortina són a z 2,5–5 m a < 1 m d'obstacles reals (el feix "taca" per sobre: fa els obstacles més alts, costat segur).
- **`building_frame_e`:** A i B, **sense camí**. Amb B és el radar el que tanca el pas: cel·les de 5° × 10° omplen el forat de 2,6 m entre pilars i sota la llosa de 3,4 m. Per això el vol `d1` es fa amb la cortina davant d'`hesco_w` (decisió pre-aprovada: la comparativa més clara).

---

## 6. Prova de 160 s a terra amb tota la pila (Fase 38b, 10/12/2026 01:14–01:29)

Simulació i agent DDS **nous**, `PX4_PARAMS=sense_gps_rng`, `x500_lidar3d_rng`, dron **desarmat**, `follower:=false`, RViz2 obert. Tot **mesurat**. Processos: **17 del launch** (els 17/17 «finished cleanly» de §57) + `gz sim`, `px4` i `MicroXRCEAgent` = **20** (la xifra de §1.1).

| Mesura (finestra de 160 s) | `r2` (pressupost A* 60 ms) | `r3` (100 ms) | Criteri |
|---|---|---|---|
| Visió `ev_monitor`: interval màx (p50 / p99) | 114,0 ms (100,1 / 110,4) | **113,4 ms** (100,2 / 110,7) | < 150 ✓ |
| Forats > 150 ms | 0 | 0 | 0 ✓ |
| EKF2 `cs_ev_pos` / `cs_gnss_pos` | True / mai | True / mai | sense GPS ✓ |
| CPU total (16 fils = 1.600 %) | 372,1 % | **372,7 %** | saludable ✓ |
| `gz sim` / `px4` / `rviz2` | 157,6 / 31,2 / 31,0 % | 157,9 / 31,3 / 30,9 % | — |
| `mapper_3d` / fum / radar / Doppler / planificador | 7,47 / 4,33 / 3,61 / 1,86 / 2,71 % | 7,46 / 4,29 / 3,60 / 1,87 / 2,37 % | — |
| Plans "sense camí" | **19 (temps)**, ratxes de 7 s | **0** | — |

Dues coses van sortir abans/durant aquesta prova:

- **§57 — un procés que no es mor:** en aturar una pila anterior, `mmwave_radar_node` va quedar penjat **1 h 48 min** (0 % CPU, ja sense gestor de SIGINT). Causa més probable: cursa dins l'`EventsExecutor` de rclpy en tancar-se (no es pot tocar). Solució: `spin_util.spin_events` (tancament explícit de l'executor + **alarma del nucli de 3 s**: si el tancament es penja, Linux mata el procés). Validat: **17/17 processos "finished cleanly"**, 0 vius als 13 s. 6 tests.
- **§58 — el planificador es queda sense temps:** amb la capa del radar, `hesco_w` es fa "més alt" i l'A* necessita 2.500 + 1.400–2.500 expansions (a la 5c, 2.500 + 55). Amb 60 ms, 19 exhauriments. **Solució:** argument `plan_budget_ms`: **5c 60 ms (igual), 5d 100 ms**. No és el camí crític de l'EKF2 (procés propi, 1 Hz, `nice 5`): en el pitjor cas, 0,1 s de càlcul per segon. Després: 0 sense camí, A* 40–67 ms, **20 de 22 plans per sobre d'`hesco_w`** des de terra.

**Observació important (mesurada):** després de la finestra oficial vaig llançar ordres `ros2 topic info/echo` per comprovar tòpics: **forat de visió de 294,2 ms**. Mateix efecte que DIARI §24/§25/§28 (participant DDS nou = bloqueig). Regla: cap ordre `ros2` amb la pila en marxa i el dron armat, i `ros2 daemon stop` en acabar.

---

## 7. Vol `d1`: fum sectorial + radar, sense GPS (Fase 39, 10/12/2026)

### 7.1 Configuració

`SPAWN=1 RVIZ=1 vol_fita5d_smoke.sh d1 -9.125 -2.75 2.0` (fum `sector_hesco`, `use_radar:=true`, `smoke_odom:=true`, pressupost A* 100 ms). Mateix objectiu que el vol `c2` de la 5c (terra llisa, DIARI §50). Simulació i agent DDS nous a cada intent; `Monitor is On`; joystick de QGC 240–241 missatges en 10 s amb forat màx 85–86 ms (DIARI §49). L'script no llança **cap procés** de ROS 2 / PX4 / gz des de 5 s abans d'armar fins a desarmar; per aturar envia SIGINT **només** al `ros2 launch` (§57).

### 7.2 Intent 1 (01:34, 9/10): el bug dels girs de 180°

- **Símptoma (mesurat):** sobre l'objectiu, a z real ~3,05 m, **4 girs quiets de 180°, 178°, 173° i 177°** en ~46 s abans de poder baixar; vigilant xy **RMS 0,143 m** (> 0,12 ✗), màx 0,277 m.
- **Causa del gir (reproduïda offline):** el camí suavitzat (B-spline) es passava **9 mm** en y a la cantonada horitzontal → vertical i tornava enrere. El càlcul de rumb tractava com a horitzontal **qualsevol tram de més d'1e-6 m**: aquests trams de 9–11 mm donaven rumb **−90°** enmig de trams de **+90°**. Cada cop que la pastanaga queia a la baixada, el rumb saltava 180° → gir quiet de 6 s a 30°/s.
- **Solució:** funció pura `horizontal_mask_3d`: un tram dona rumb només si fa **> 0,05 m en xy i > 0,5·|dz|** (pendent < ~63°); la resta hereten el rumb del tram horitzontal següent. Usada pel planificador i pel seguidor. **3 tests** amb el pla real del vol → **607 tests, 0 fallades**.
- **Causa de l'RMS (calculat, `rot_fit.py`):** ajustant una rotació a l'error PX4 − realitat surt **−0,75°**, i el residu baixa a 0,094 m. És el límit conegut del **rumb inicial** (DIARI §26: canvia a cada arrencada de la simulació, RMS 0,52°). A 9,4 m de l'origen: $9{,}4 \cdot \tan 0{,}75° = $ **0,12 m**; i el dron hi va estar ~70 dels 101 s armat (planant amb els girs), cosa que pesa molt a l'RMS. **No es toca cap paràmetre ni cap criteri.**

### 7.3 Intent 2 (01:42) = OFICIAL: 10/10

Ulog `2026-12-10/00_42_03.ulg`; logs a `vols_fita5/*_d1.*` i `vol_d1.txt`. Tot **mesurat** (amb `ulog_seg.py`, `ulog_rng.py`, `ev_monitor`, `vigilant`, `nav_monitor`).

| # | Criteri (límit, `PLA_FITA_5C.md` §4) | `d1` (fum + radar) | Referència `c2` (5c, sense fum) |
|---|---|---|---|
| 1 | `ATERRAT` a ≤ 0,30 m de l'objectiu efectiu | **0,19 m** de (−9,12, −3,62, 2,12) ✓ | 0,19 m |
| 2 | failsafes = 0 | **0** ✓ | 0 |
| 3 | setpoints fins al LAND < 300 ms | **148 ms** ✓ | 148 ms |
| 4 | visió arribada < 200 ms (ideal < 150) | **111,4 ms** (716 mesures, 0 > 150) / 112 ms ulog ✓ | 114,0 ms |
| 5 | visió rebutjada = 0 | **0** (654/654, ràtio màx 0,056) ✓ | 0 |
| 6 | vigilant xy màx ≤ 0,35, RMS ≤ 0,12 m | **0,270 / 0,085 m** ✓ | 0,100 / 0,056 |
| 7 | vigilant z màx ≤ 0,35 m | **0,254 m** ✓ | 0,251 m |
| 8 | DZ 4; `rng_terrain`; `gnd_effect` off; 0 salts > 0,3 m | DZ 4, `rng_terrain` 100 %, `gnd_effect` 0/57, salts 0 (màx 0,006), làser 2.889/2.889 ✓ | ✓ |
| 9 | distància real mínima ≥ 0,70 m | **0,86 m** (`hesco_w`) ✓ | 0,79 m |
| 10 | 0 processos nous en vol | **0** ✓ | 0 |

**Altres xifres del vol (mesurat):** 14 plans en vol (A* 2,8–46,2 ms, **0 sense camí**); 3 girs quiets (131°, 35° i 160°, aquest últim legítim: el planificador mou l'objectiu al sud), **cap gir de 180° a la baixada**; rotació de rumb ajustada **−0,36°** (residu 0,070 m, calculat); QGC màx 244 ms, `manual_lost` 0.

**Objectiu demanat vs efectiu:** el planificador va moure l'objectiu a (−9,12, −3,62) (vòxel lliure més proper on aterrar). Al demanat (−9,125, −2,75): **0,71 m** en xy segons el seguidor; amb la posició real final de Gazebo (−9,03, −3,81), **1,06 m**. Es diu sempre les dues coses (com a la 5c, D.7).

### 7.4 Què van fer el fum i el radar durant el vol (mesurat, `launch_d1.log`)

| Peça | Xifra |
|---|---|
| KISS-ICP amb el núvol AMB fum (D2) | RMS xy **0,073 m** (màx 0,18) en 22,1 m; rumb 0,29° |
| Fum (`smoke_sim_node`) | fum p50 1,85–2,23 ms (màx 4,14 ms), callback sencer p50 2,65–3,11 ms (màx 5,33 ms); retrodispersió fins al **6,9 %** dels rajos (atenuats fins al **12,3 %**), perduts fins al **17,3 %** (12 finestres de 10 s del vol sencer) |
| Dron dins del fum | **33 mostres** dins l'el·lipsoide (u² mín 0,84, a (−5,42, −4,93, 1,48)): passa per la **vora sud** de la cortina |
| `mapper_3d` | fins a **11 %** dels punts classificats com a fum; **9.928 neteges D7**; 1.619 vòxels confirmats pel radar |
| Radar | 43–59 deteccions/escombrada (43,1–58,7; ~2 falses) |
| `doppler_ego` | fiable 100 %, σ_xy p50 0,013–0,018 m/s |

### 7.5 La ruta: pel sud, no per sobre (dir-ho a la presentació)

A la prova a terra (38b), 20 de 22 plans passaven **per sobre** d'`hesco_w` (com a `c2`). Des de l'aire, al vol `d1`, el planificador va triar **el sud**: franja d'`hesco_w` (x −7,94..−6,87) travessada a y −5,57..−4,90 i z 1,77–2,13 m; després, pujada final a **3,12 m** reals per arribar a l'objectiu des del sud. **No és el "salt" de `c2`.** El que sí demostra `d1` és que el dron vola amb el LiDAR parcialment cec, l'odometria alimentada amb el núvol amb fum, el radar dins del mapa i el mapa netejant el fum sol, i arriba a 0,86 m del mur real.

---

## 8. Experiment `d2`: fum 360° (offline, sense simulació ni PX4)

**Muntatge:** nodes **reals** (`smoke_sim_node` → `ground_filter` → `kiss_icp_node`, i `mmwave_radar_node` → `doppler_ego`) alimentats per un runner que fa de Gazebo: ruta tipus `d1` de **14,9 m** en 55 s (0,7 m/s, girant a 30°/s, pujada a 3 m i baixada), escombrades sintètiques 16 × 360 d'`obstacles.yaml`. La velocitat Doppler s'integra **amb el rumb real** (en un dron el donaria l'EKF2 amb el giroscopi; **no es modela la deriva del rumb**). Domini DDS 77 (aïllat).

| Escenari | KISS-ICP (núvol AMB fum) RMS / màx / final | Doppler integrat RMS / màx / final (% de 14,9 m) | Fum: retrodispersió / perduts |
|---|---|---|---|
| `cap` (control) | **0,023** / 0,078 / 0,028 m | 0,109 / 0,145 / 0,120 m (0,80 %) | — |
| `sector_hesco` | **0,024** / 0,092 / 0,017 m | 0,135 / 0,174 / 0,152 m (1,02 %) | (cortina) |
| `immersio_360` (a) | **7,142** / 12,304 / 12,304 m | **0,106** / 0,145 / 0,116 m (0,78 %) | 42 % / 54 % |
| `immersio_360` (b) | 7,142 / 12,304 / 12,304 m (idèntic: llavors fixes) | 0,120 / 0,159 / 0,138 m (0,93 %) | 42 % / 55 % |

(Tot mesurat.) Lectura de números:
- **En fum 360° KISS-ICP es queda quiet:** l'error creix gairebé igual que la distància recorreguda (9,9 m d'error als 35 s). Els ecos falsos viatgen amb el dron.
- **El Doppler no veu el fum:** ~41–50 ecos estàtics per escombrada, σ_xy 0,014–0,016 m/s; la posició integrada només deriva **0,8–0,9 %** de la distància.
- **En aire net KISS-ICP és 5× millor** (0,023 vs 0,109 m): el radar **no substitueix** el LiDAR, el **complementa**.
- **Una mesura falsa del meu runner (§60):** la 1a execució del control sense fum va donar **5,69 m** (impossible). El runner publicava núvols durant els 3 s de descobriment DDS i després "saltava" 45° de rumb en un sol frame. Corregit (cap núvol abans de començar la ruta): **0,023 m**. Error de l'eina, no del paquet. Lliçó: repetir sempre el control.

**Què NO s'ha fet:** enviar aquesta velocitat a l'EKF2 (`EKF2_EV_CTRL` bit 2, `EvCtrl::VEL`) i volar dins fum 360°. Calculat a l'auditoria: deriva de 0,2–0,5 m en 10 s; **no mesurat**.

---

## 9. Les 8 correccions de l'auditoria: on es comproven

| # | Què | Com s'ha aplicat | Comprovació |
|---|---|---|---|
| D1 | Intensitat de Gazebo = 0 | $I_0 \in [180, 220]$ als impactes sòlids abans de Beer-Lambert | test + 38b (3,3 % de punts com a fum a terra, no el 100 %) |
| D2 | KISS-ICP no veia el fum | `ground_filter` llegeix `/lidar3d/points_degraded` | 38b: 2 subscriptors del tòpic; `d1`: KISS-ICP 0,073 m amb fum |
| D3 | Radar 0,33 m desplaçat | `RADAR_ORIGIN` = (0, 0, 0,33) a la publicació i a `doppler_ego` | test |
| D4 | FOV vertical ±20° impossible | ±15°, 3 franges de 10° (72 cel·les) | test |
| D5 | Rajos `±inf` dins el fum | $R_{\text{eff}}$ = 30 m | test |
| D6 | Doppler sense ús + derivada sorollosa | `doppler_ego` el consumeix; recta sobre ≥ 0,1 s | test (0,59 → 0,041 m/s) + offline |
| D7 | Ray-clearing massa agressiu | només sospitosos, marge 1,0 m | test (pilar de 0,6 m intacte); `d1`: 9.928 neteges |
| D8 | Rellotges, RViz2, processos en vol | segell exacte, ≤ 25 esferes, 0 processos nous | 406/406 i 594/594 aparellats; 25 esferes; criteri 10 del vol |

---

## 10. Què és realista i què no (matriu d'honestedat)

| Peça | Real / defensable | Simplificació (dir-ho en públic) |
|---|---|---|
| Fum | Beer-Lambert en doble camí, gradient de densitat, retrodispersió feble i dispersa, pèrdua de retorns | Fum **per programa**, estàtic, sense vent ni rentat d'hèlixs; intensitat del LiDAR sintètica (D1) |
| Radar | λ = 3,9 mm ≫ fum; FOV ±60° × ±15°; cel·les 5° × 10°; 50–60 punts; soroll i *clutter*; Doppler | **Geomètric**, derivat del núvol net de Gazebo: sense ones, sense rebots, sense RCS físic; FOV vertical limitat pel LiDAR pare |
| Doppler | Equació i RANSAC de la literatura (Kellner 2013; Doer & Trommer 2020) | Doppler **fabricat** a partir de la pose real (en un radar real es mesura) |
| Cervell | No llegeix mai `smoke_zones.yaml`; dedueix el fum per intensitat + dispersió + radar | — |
| `d1` | Vol real a Gazebo + PX4, 10/10 | **1 sol vol bo** (demostració, no estadística); ruta pel sud; cortina sectorial perquè el LiDAR conservi referències |
| `d2` | Nodes reals | **Offline**, escombrades sintètiques, rumb real per integrar; Doppler **no** a l'EKF2 |
| `building_frame_e` amb fum | — | **El radar tanca el pas** (resolució): no s'hi ha volat |
| Doppler al mapa | `doppler_ego` rebutja blancs mòbils en 1 escombrada (tests) | **`mapper_3d` no fa servir el Doppler**: el *clutter* es filtra per persistència log-odds (`L_radar`); al vol `d1` el Doppler només es mesura i es registra (§4.3) |
| Terra per al radar | Filtres d'alçada i d'eco de terra amb dades del dron (alçada i FOV) | **Terra pla suposat** (`ground_z = 0,0` fix): al pendent oest de baylands (z ≈ +0,31 m a la zona de `d1`) poden passar ecos de terra per sobre de `radar_z_min = 0,30 m` (§5.4) |

---

## 11. Paràmetres clau de la 5d

| Paràmetre | Valor | Motiu |
|---|---|---|
| `smoke_scenario` | `sector_hesco` | comparativa A/B més clara (§5.5) |
| `use_radar` | `true` | `false` = LiDAR sol (A/B) |
| `smoke_filter` | = `use_radar` | detector de fum del mapa |
| `smoke_odom` | `true` | D2: KISS-ICP amb el núvol amb fum |
| `doppler` | `true` | `doppler_ego` (només es mesura) |
| `follower` | **`false`** | regla 5 del mètode: el que fa volar només amb argument explícit |
| `plan_budget_ms` | **100** (5c: 60) | DIARI §58 |
| Fum: β₀, γ, $p_{\text{bs,max}}$, $\sigma_{\text{bs}}$, $I_{\text{bs}}$ | 1,0 /m, 1, 0,45, 0,20 m, 8–28 | V ≈ 3,9 m; retorns falsos febles |
| Radar: FOV, cel·la, abast, σ | ±60° × ±15°, 5° × 10°, 0,5–15 m, 0,08 m / 2,5° / 4,5° / 0,05 m/s | fitxa tipus IWR6843, D4 |
| Fusió: `i_smoke_th`, `disp_th`, `w_smoke` | 45, 0,30 m, 0,05 | §5.1 |
| Fusió: `l_radar_confirm` / `release` | 0,85 / 0,0 | histèresi, §56 |
| D7: `clear_step`, `clear_margin` | 1,2, 1,0 m | §5.3 |
| `doppler_ego`: `inlier_th`, `iterations`, `max_sigma_xy` | 0,15 m/s, 40, 0,10 m/s | §4.2 |

---

## 12. Trampes reals d'aquesta part (DIARI)

- **§54:** la CPU freda a 10 Hz fa el codi 2× més lent que un bucle de prova; la "altura" del món sintètic no és observable (error z 0,74 m **també sense fum**: limitació de l'escombrada sintètica, no del fum).
- **§55:** un filtre que descarta mostres repetides ha de pensar en el cas "res no es mou" (14 de 594 escombrades sense Doppler amb el dron quiet); rclpy costa ~0,5 % per cada tòpic de 50 Hz.
- **§56:** fusionar un sensor borrós amb "qui diu ocupat guanya" converteix el soroll en obstacles; el detector de fum sol esborra parets reals; mesurar contra les caixes reals, no comptant vòxels.
- **§57:** un procés pot quedar viu després que el launch digui que tot ha acabat: comprovar sempre amb `ps`; enviar SIGINT només al launch.
- **§58:** afegir un sensor canvia la forma del mapa i es menja el marge d'un pressupost de temps; ordres `ros2` amb la pila en marxa → forat de visió de 294 ms.
- **§59:** un llindar "> 0" en coma flotant (1e-6 m) no distingeix un tram real d'un soroll del suavitzat; un error de rumb de 0,75° fa 12 cm a 9,4 m.
- **§60:** repetir el control abans de creure un resultat sorprenent; en temps simulat, no publicar res abans que el rellotge de l'experiment comenci.

---

## 13. Experiments recomanats (a terra, dron desarmat, `follower:=false`)

1. **A/B en directe a RViz2:** engegar `fita5d_smoke.launch.py use_radar:=false` i, en una sessió nova, `use_radar:=true`. Mirar el mur groc de fum vs els vòxels cian del radar i el camí verd. (Mai canviar `use_radar` amb la pila en marxa: D8.)
2. **Fum sense radar ni detector:** `use_radar:=false smoke_filter:=false` → quants vòxels falsos fa la cortina.
3. **Cortina davant `building_frame_e`:** `smoke_scenario:=sector_building` → comprovar que amb el radar el pas entre pilars queda tancat (límit de resolució, §5.5).
4. **Odometria neta vs amb fum:** `smoke_odom:=false` vs `true` i comparar l'RMS de l'`odom_monitor`.
5. **Pressupost de l'A*:** `plan_budget_ms:=60` vs 100 i comptar "sense camí (temps)" al log.

Com engegar-ho: `COM_ENGEGAR.md` (secció 5d).
