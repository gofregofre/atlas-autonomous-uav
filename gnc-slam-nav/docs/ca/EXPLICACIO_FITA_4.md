> **Idioma:** [English](../MILESTONE_4.md) | **Català**

# Guia d'Enginyeria de la Fita 4: planificar amb A* i volar el camí

Com la guia de la Fita 3, aquesta no explica el Python línia a línia. Explica **quins programes hi ha en marxa, com es passen les dades** i **quines matemàtiques fa cada pas**. Les xifres són mesurades a la simulació del 2026-12-04/05, o calculades aquí mateix (i es diu).

> **Resultat validat (2026-12-05):** el dron va de A a B a 2 m d'alçada esquivant columnes que **no ha vist mai abans** (mapa buit en engegar). Pitjor cas provat: començar a 1,12 m del centre de la columna groga, d'esquena a ella, amb l'objectiu a l'altra banda → distància mínima real a la superfície **0,65 m** (punta d'hèlix a +0,26 m), objectiu assolit a 0,01 m. Per arribar-hi hi va haver un **quasi xoc** i un **xoc de veritat** (secció 4): són la part més important d'aquesta guia.

---

## 0. Respostes ràpides

**"Planificar"**: buscar sobre el mapa (`/map`) una seqüència de cel·les que vagi del dron a l'objectiu sense trepitjar obstacles, i la més curta possible. Ho fa l'**A\*** (pronunciat "A estrella"), que ja tenies a `planner.py` des de la Fase 1.

**"Seguir"**: convertir aquest camí en ordres de posició per a PX4, 20 vegades per segon, en mode Offboard (com `offboard_test`, però amb un objectiu que es va movent).

**"Inflar"**: engreixar cada obstacle del mapa amb el radi del dron. Així el dron es pot tractar com un **punt**, i l'A\* no ha de pensar en la seva mida.

**"Desconegut"**: cel·la que la càmera no ha vist mai (−1 a `/map`, gris a RViz). L'A\* hi pot passar (penalitzat), però el seguidor **no hi entra fins que l'ha vista lliure** (secció 3.7).

---

## 1. Quins programes hi ha en marxa i com es parlen

### 1.1 Processos nous

Tot el de la Fita 3 continua igual (PX4, Gazebo, agent DDS, QGC, `ground_truth`, `beacon_sensor`, `ekf_node`, `ekf_monitor`, pont del núvol, `mapper`). La Fita 4 hi afegeix tres processos:

| Procés | Paper | Llegeix | Publica |
|---|---|---|---|
| `planner_node` | **cervell** | `/map`, `/ekf/pose`, `/goal_pose` | `/plan`, `/map_inflated` |
| `path_follower` | **cervell → PX4** | `/plan`, `/map`, `/ekf/pose`, PX4 (`vehicle_local_position_v1`, `vehicle_status_v4`) | `/fmu/in/offboard_control_mode`, `/fmu/in/trajectory_setpoint`, `/fmu/in/vehicle_command` |
| `nav_monitor` | **jutge** | `/ground_truth/pose`, `/plan`, `config/beacons.yaml` | només el log (distància real a les columnes) |

`ros2 launch drone_slam_nav fita4.launch.py` engega tot això menys el `path_follower`. El seguidor és **l'únic que fa volar el dron** i només s'engega si es demana (`follower:=true`). Sense ell, el sistema planifica i pinta el camí a RViz2, però el dron no es mou.

### 1.2 Diagrama de la Fita 4

```text
 REALITAT                    CERVELL                                                  JUTGE / VISTA
 ground_truth ──/ground_truth/pose 50 Hz────────────────────────────────────────────► nav_monitor
                                                                                       ekf_monitor
 RViz2 "2D Goal Pose" ──/goal_pose (en clicar)──┐
 mapper ──/map 1 Hz (90 KB)──────────────────┬──►  planner_node ──/plan 1 Hz (~340 B)──┬──► RViz2
 ekf_node ──/ekf/pose 15 Hz─────────────────┬┼──►      │      ──/map_inflated 1 Hz────┼──► RViz2
                                            ││         │                              │
                                            │└───────────────────────┐                ▼
                                            └──────────────────────► path_follower ◄──┘
 PX4 ──/fmu/out/vehicle_local_position_v1 50 Hz──────────────────────►   │
 PX4 ◄──/fmu/in/trajectory_setpoint 20 Hz + offboard_control_mode 20 Hz──┘
```

**Regla de sempre:** el `planner_node` i el `path_follower` **no llegeixen mai** `/ground_truth`. Només el `nav_monitor` ho fa, i només per escriure al log si el dron ha passat a prop d'una columna.

### 1.3 Pressupost de dades i CPU (mesurat)

| Tòpic | Freqüència | Mida | Com s'ha obtingut |
|---|---|---|---|
| `/plan` | 1,00 Hz | ≈ 340 B (pla de 4 punts) | `ros2 topic hz` / `bw` |
| `/map_inflated` | 1 Hz | ≈ 90 KB | calculat: igual que `/map` (300 × 300 × 1 B) |
| `/fmu/in/trajectory_setpoint` | 20,0 Hz | ≈ 64 B | freqüència mesurada; mida calculada (8 B de temps + 14 `float32`) |
| `/goal_pose` | quan cliques | ≈ 60 B | — |

`/plan` és minúscul: un camí són només 2–5 punts. Per això el pla es pot republicar cada segon sense cap cost.

| Procés | CPU (d'un nucli, amb el dron quiet) |
|---|---|
| `mapper` | 36 % |
| pont del núvol | 35 % |
| `path_follower` | 14 % (sobretot rebre els 90 KB de `/map` cada segon i el bucle de 20 Hz) |
| `nav_monitor` | 6 % |
| `planner_node` | 5 % entre plans; cada pla nou costa 4–816 ms de càlcul (secció 3.3) |

### 1.4 QoS

| Tòpic | Fiabilitat | Durabilitat | Per què |
|---|---|---|---|
| `/plan`, `/map_inflated` | RELIABLE | TRANSIENT_LOCAL | Són "estat", com `/map`. Un seguidor o un RViz2 que s'engeguin tard reben l'últim pla a l'instant |
| `/goal_pose` | RELIABLE | VOLATILE | És el que fa servir RViz2 per defecte |
| `/fmu/in/*` | BEST_EFFORT | TRANSIENT_LOCAL | Regla de PX4 (requisit de PX4) |

### 1.5 La cadena de retard (la clau del xoc, secció 4.3)

Des que un obstacle entra al camp de visió fins que el seguidor té un pla que l'esquiva, cada pas espera el seu temporitzador:

$$
\underbrace{\le 0{,}5\text{ s}}_{\text{mapper integra a 2 Hz}}
+ \underbrace{\le 1\text{ s}}_{\text{/map es publica a 1 Hz}}
+ \underbrace{\le 1\text{ s}}_{\text{planner a 1 Hz}}
+ \underbrace{0{,}04\text{–}0{,}8\text{ s}}_{\text{A*}}
\;\approx\; \text{fins a } 3 \text{ s}
$$

Mesurat al vol de la columna blava: el dron acaba de girar i mira la columna, i el pla que l'esquiva arriba **0,7 s** després de començar a esperar (2,0 s després de començar el gir). En el pitjor cas, a 1 m/s, en 3 s es recorren **3 m**.

---

## 2. La Fita 4 en una línia

$$
\underbrace{/map}_{0..100,\,-1}
\xrightarrow{\text{log-odds}}
\xrightarrow{\text{inflar } 0{,}9\text{ m}}
\underbrace{\text{A*}}_{\sim 100\text{ cel·les}}
\xrightarrow{\text{línia de visió}}
\underbrace{/plan}_{2\text{–}5\text{ punts}}
\xrightarrow{\text{pastanaga + mirar abans}}
\underbrace{\text{setpoints NED}}_{20\text{ Hz}}
\xrightarrow{\text{PX4}}
\text{motors}
$$

---

## 3. Les matemàtiques de cada pas

### 3.1 De `/map` a log-odds

L'A\* treballa en log-odds (com `grid_map.py`), però `/map` porta percentatges. Per a cada cel·la:

$$
p = \operatorname{clip}\!\left(\tfrac{\text{valor}}{100},\ 0{,}01,\ 0{,}99\right)\ (\text{o } 0{,}5 \text{ si valor} = -1),\qquad
l = \ln\frac{p}{1-p}
$$

El retall a [0,01, 0,99] evita $\ln(1/0) = \infty$ per a les cel·les de 0 % i 100 %. Una cel·la és **obstacle** si $p \ge 0{,}65$ (el llindar de `a_star`).

### 3.2 Inflat: el dron passa a ser un punt

**Quant fa el dron?** Del model SDF de PX4 (`x500_base/model.sdf`): els rotors són a $(\pm 0{,}174,\ \pm 0{,}174)$ m del centre, és a dir, a $0{,}174\sqrt2 = 0{,}246$ m, i cada pala fa 0,279 m. La punta d'hèlix més allunyada és a

$$r_{\text{dron}} = 0{,}246 + 0{,}279/2 = 0{,}386 \text{ m}$$

**La idea (espai de configuracions):** "el centre d'un disc de radi $r$ no pot entrar a menys de $r$ d'un obstacle" és el mateix que "un punt no pot entrar a l'obstacle engreixat $r$". Engreixar és una **dilatació** amb un disc de $r/0{,}1$ cel·les:

$$\text{inflada}[c_y, c_x] = \bigvee_{d_x^2 + d_y^2 \le (r/\Delta)^2} \text{obstacle}[c_y - d_y,\ c_x - d_x]$$

Amb $r = 0{,}9$ m són 9 cel·les de radi: el disc té **253 cel·les** (amb 0,7 m n'eren 149). Es calcula amb 253 desplaçaments de tota la matriu en NumPy, sense cap bucle per cel·la.

**Per què 0,9 m i no 0,7 m: la columna mig vista.** La càmera només veu la cara de la columna que té davant: un arc de cel·les a $\approx 0{,}27$ m del centre. Si només n'ha vist un trosset (la primera ullada mentre gira), l'inflat engreixa aquest trosset i no la part amagada. Un camí que el voreja passa a

$$d_{\text{centre}} \approx \sqrt{0{,}27^2 + r^2}$$

| Inflat $r$ | $d_{\text{centre}}$ teòric | Mesurat (test, arc vist de ±20°) | Distància a la superfície | Marge sobre l'hèlix (0,386 m) |
|---|---|---|---|---|
| 0,7 m | 0,75 m | **0,74 m** | 0,44 m | +0,05 m (abans d'errors de seguiment) |
| 0,9 m | 0,94 m | **0,98 m** | 0,68 m | +0,29 m |

El cas de 0,7 m és exactament el que va passar en vol (pla amb un vèrtex a 0,76 m del centre, secció 4.2). El test `test_partially_seen_column_needs_bigger_inflation` ho comprova.

### 3.3 A\*: el camí de cost mínim

Cada pas a una cel·la veïna (8 veïnes) costa

$$c = \underbrace{d}_{1 \text{ o } \sqrt2} \cdot (1 + K\,p),\qquad K = 5$$

| Tipus de cel·la | $p$ | Multiplicador $1 + 5p$ |
|---|---|---|
| vista lliure (saturada) | 0,01 | 1,05 |
| vista lliure 1 vegada | 0,15 | 1,75 |
| **desconeguda** | 0,5 | **3,5** |
| obstacle o inflada | ≥ 0,65 | ∞ (prohibida) |

Les desconegudes no estan prohibides: si ho estiguessin, amb el mapa buit el dron no podria anar enlloc. Però costen 3,5 vegades més, i l'A\* prefereix el terreny ja vist si no és gaire més llarg.

L'heurística és la distància euclidiana: $h = \sqrt{\Delta c_x^2 + \Delta c_y^2}$. És **admissible**, perquè cap pas costa menys que la seva longitud ($1 + Kp \ge 1$), i per això l'A\* troba el camí òptim.

**Temps mesurats:** de 4 ms (camí curt per zona vista) a **816 ms** (17 m per zona desconeguda). Amb molt desconegut, el cost real és ~3,5 vegades l'heurística, l'heurística "guia" poc i l'A\* explora moltes més cel·les.

### 3.4 Simplificar: de 100 cel·les a 4 punts

L'A\* retorna una escala de cel·les: 105 cel·les de (0, 0) a (9, 9). Seguir-les una a una faria anar el dron a batzegades. Per evitar-ho, **s'estira la corda**: des de cada punt se salta al punt més llunyà del camí que encara es veu en línia recta sense travessar cap cel·la inflada.

La línia de visió recorre les cel·les per on passa el segment (algorisme d'Amanatides–Woo, una variant de Bresenham). En passar el segment d'una cel·la a la següent, la frontera que creua primer és la més propera:

$$t_x = \frac{0{,}5 + i}{\Delta x},\quad t_y = \frac{0{,}5 + j}{\Delta y}\quad\Rightarrow\quad \text{signe de } (1+2j)\,\Delta x - (1+2i)\,\Delta y$$

Si les dues fronteres empaten, el segment passa **exactament per un vèrtex**. Llavors només queda tallat si les **dues** cel·les que toca per la punta són obstacle (dos obstacles que es toquen per la cantonada fan paret). Si només n'hi ha una, el segment la frega en un sol punt, igual que fa un pas diagonal de l'A\*. Sense aquesta regla, la simplificació no podia saltar els passos diagonals que l'A\* fa vorejant un obstacle inflat, i deixava 8 punts en lloc de 4.

| Cas (mapa sintètic, inflat 0,7) | Cel·les A\* | Punts | Longitud | Recta |
|---|---|---|---|---|
| (0, 0) → (9, 9) amb la columna (6, 6) al mig | 105 | 4 | 12,91 m | 12,73 m |

### 3.5 Replanificar sense fer ziga-zagues

El `planner_node` treballa a 1 Hz. Cada segon:

1. Busca el tram del pla vigent més proper al dron (projecció sobre segments; en cas d'empat, el més avançat).
2. Comprova la línia de visió de [dron → vèrtexs pendents] sobre el mapa **nou**.
3. Si tot és lliure, **es queda el pla vigent** (només en treu els vèrtexs ja passats). Si no, torna a fer l'A\*.

Per què no s'aplica l'A\* cada segon: amb l'objectiu just darrere d'una columna, els dos costats costen gairebé igual i el pla podria canviar de costat cada segon. Així només canvia quan **cal**.

**Pas de sortida.** Si el dron ja és dins de la zona inflada (perquè ha arribat a prop d'un obstacle abans de saber que hi era), l'A\* surt de la cel·la lliure més propera i el pla comença amb un tram curt **dron → cel·la lliure** (cap enfora). Sense aquest tram, el primer segment anava directament al vèrtex següent i podia fregar l'obstacle.

### 3.6 El seguidor: una pastanaga

El *setpoint* no és el vèrtex següent: és un punt del tram actual **1 m (`lookahead`) per davant** de la projecció del dron.

**Per què això limita la velocitat:** en mode Offboard de posició, el controlador de PX4 fa, en aproximació, $v = K_p \cdot \text{error}$ amb $K_p = $ `MPC_XY_P` $= 0{,}95$ (valor per defecte). Si l'error és sempre ~1 m:

$$v \approx 0{,}95 \cdot 1 = 0{,}95 \text{ m/s}$$

Mesurat: **màxim 1,06–1,13 m/s, mitjana en moviment 0,86–0,88 m/s**. Sense tocar cap paràmetre de PX4. (`offboard_test` enviava directament el punt final i el dron anava a ~3 m/s.)

**Cantonades:** la pastanaga **no passa del final del tram** fins que el dron és a menys de 0,3 m del vèrtex. Una pastanaga que "tallés la cantonada" escurçaria el camí precisament cap a l'obstacle que ha creat aquell vèrtex.

**Yaw:** el dron mira en la direcció del tram (la càmera ha de veure per on va). Dues regles:
- Si cal girar més de **30°**, primer gira quiet (manté la posició) i no avança fins que l'error és < 10°. El camp de visió és de 73° (±36,5°), així que amb < 30° d'error el camí ja surt a la imatge.
- A menys de 0,5 m del final d'un tram, el yaw es congela: la direcció "dron → punt" és sorollosa quan el punt és a prop. Amb un error lateral $e$ a distància $d$, l'angle és $\arctan(e/d)$: 10 cm a 30 cm són **18°**.

**Marcs:** el pla és ENU `map`, PX4 vol NED. Com que l'origen de `map` és l'origen local de PX4, n'hi ha prou amb $(x, y, z)_{\text{NED}} = (y, x, -z)_{\text{ENU}}$ i $\psi_{\text{NED}} = 90° - \psi_{\text{ENU}}$ (`frames.py` de la Fita 1).

### 3.7 Mirar abans d'avançar

Abans de moure la pastanaga, el seguidor recorre **els 2 m següents del camí** sobre `/map` en passos de 5 cm (mitja cel·la). Si hi troba una cel·la **desconeguda** (−1) o **ocupada** (≥ 65 %), no avança: es queda quiet, mirant cap al camí, fins que el mapper hi veu lliure o el planificador fa un pla nou.

**Per què 2 m:** amb la cadena de retard de la secció 1.5, un dron que avança sense mirar pot recórrer fins a 3 m abans que arribi el pla que esquiva l'obstacle nou. En canvi, si no surt mai de terreny vist lliure, el retard deixa de ser perillós: només el fa esperar. Mesurat: **1,3 s** d'espera a la columna blava; dues esperes (≈ 1,5 s, amb un gir de 80° pel mig, i 0,35 s) a la groga.

**Per què és realista:** és la regla bàsica de l'exploració amb robots ("no et moguis cap a on no has mirat"). L'A\* pot planificar per terreny desconegut (és optimista); qui frena és el que executa.

---

## 4. Els vols: resultats i dos errors

El `nav_monitor` (jutge) mesura sempre amb la posició **real**: $d = |p - c| - 0{,}30$ fins a la superfície de la columna, i el marge $d - 0{,}386$ fins a la punta d'hèlix.

| Vol | Inflat | Mirar abans | Cas | Mínim a la superfície | Marge | Resultat |
|---|---|---|---|---|---|---|
| 1. Validació inicial | 0,7 | no | (0, 0) → (9, 9), columna (6, 6) al mig, vista amb temps | 0,76 m | +0,37 m | OK |
| 2. Vols lliures (usuari) | 0,7 | no | objectius darrere de columnes | **0,38 m** | **−0,01 m** | **quasi xoc** |
| 3. Repetició | 0,9 | no | sortida a 1,65 m de la groga, d'esquena | **0,34 m** | **−0,05 m** | **xoc** |
| 4. Columna blava | 0,9 | sí | sortida a 3,2 m, d'esquena, objectiu darrere | 1,00 m | +0,61 m | OK |
| 5. Columna groga | 0,9 | sí | sortida a **1,12 m**, dins la zona inflada | 0,65 m | +0,26 m | OK |

### 4.1 Vol 1: el que s'esperava

De (0, 0) a (9, 9). La columna (6, 6) era a 8,5 m, més enllà de l'abast de 8 m: desconeguda. El primer pla va ser la recta. Quan el dron era a (0,61, 0,89), la columna va entrar al mapa i es va replanificar (pla #3), amb un altre ajust al pla #4. Recorregut real: 12,90 m en 15,9 s (1,6 s d'aquests de gir quiet de 91°). Objectiu a 0,02 m.

### 4.2 Vol 2: el quasi xoc (columna mig vista)

L'objectiu era a l'altra banda de la columna vermella, i el dron la tenia **4,3 m darrere**. Mentre girava 136°, la càmera en va veure només uns quants píxels i el pla #3 va passar per un vèrtex a **0,76 m** del centre (secció 3.2). Els plans #3–#6 van anar canviant de costat a mesura que apareixien cel·les, i el dron (a 1 m/s) va arribar a 0,675 m del centre. **Lliçó: l'inflat ha de cobrir també el que no s'ha vist** → 0,9 m.

### 4.3 Vol 3: el xoc (avançar sense haver mirat)

Amb inflat 0,9 m. El dron començava a (5,49, −7,57), a **1,65 m** de la columna groga i d'esquena; mapa nou. Primer pla: recta a través de la columna. El dron va girar 154° i **va començar a avançar tot just acabar el gir**. Però el pla que esquivava la columna va arribar després (secció 1.5), quan el dron ja hi era a sobre.

Proves que hi va haver contacte:
- distància mínima real **0,34 m** (< 0,386 m de la punta d'hèlix);
- en 1 s la posició va saltar de (5,24, −6,68) a (5,19, −8,91): 2,2 m. El jutge va marcar **3,10 m/s**, quan el seguidor no demana mai més d'~1,1 m/s. Era el rebot;
- l'error de yaw de l'EKF va pujar fins a 11,9° (en vols normals, 2–3,5°).

El dron es va refer i va arribar als dos objectius. **Lliçó: cap marge geomètric no salva un dron que avança per on encara no ha mirat. Cal comparar el retard de la percepció amb la distància que es recorre** → secció 3.7.

### 4.4 Vols 4 i 5: la validació

Cronologia del vol 4 (columna blava), en segons des del clic:

| t | Esdeveniment |
|---|---|
| 0,0 | objectiu (−4,23, −4,37); pla #1 recte (44 cel·les desconegudes) |
| 1,3 | gira 167° quiet |
| 2,6 | **Aturat: cel·la desconeguda a menys de 2 m** |
| 3,3 | la columna al mapa → pla #2 la voreja |
| 3,9 | **Camí vist i lliure: reprenc** |
| 14,1 | objectiu assolit (0,01 m real) |

Al vol 5 el dron va començar *dins* la zona inflada (1,12 m del centre < 0,3 + 0,9 m). El pla va començar amb el **pas de sortida** i el seguidor es va aturar dues vegades a mirar abans de vorejar la columna.

EKF als vols 4–5: RMS xy 2,4–2,7 cm, yaw màxim 2,4–3,5°, NEES mitjà 2,4–2,5 (coherent, com a la Fita 2).

---

## 5. Paràmetres i el seu motiu

| Node | Paràmetre | Valor | Motiu |
|---|---|---|---|
| `planner_node` | `inflation_radius` | 0,9 m | Hèlix (0,386 m) + columna mig vista (secció 3.2) |
| | `occupied_threshold` | 0,65 | El de `a_star` (Fase 1) |
| | `unknown_penalty` (K) | 5 | Desconegut ×3,5: transitable però evitat |
| | `rate` | 1 Hz | El mapa canvia a 1 Hz; l'A\* pot trigar 0,8 s |
| `path_follower` | `altitude` | 2,0 m | Navegació 2.5D (Fita 3) |
| | `lookahead` | 1,0 m | ≈ 1 m/s (secció 3.6) |
| | `tol_vertex` / `tol_goal` | 0,3 / 0,2 m | Precisió de PX4 + biaix PX4–Gazebo (~0,1 m) |
| | `turn_in_place_deg` | 30° | < semiamplada del FOV (36,5°) |
| | `clear_ahead` | 2,0 m | Distància recorreguda durant el retard de percepció (secció 1.5) |
| | `plan_timeout` / `ekf_timeout` | 3 / 1 s | Si el cervell calla, el dron s'atura |
| | `max_sigma_xy` / `max_sigma_theta_deg` | 0,5 m / 10° | Si l'EKF dubta, el dron s'atura |
| `nav_monitor` | `drone_radius` | 0,386 m | Model SDF (secció 3.2) |

---

## 6. Trampes reals d'aquesta fita

- **Els arguments d'un launch inclòs "s'escapen".** `fita4.launch.py` passava `rviz:=false` a la Fita 3 que inclou, i això també apagava el RViz2 de la Fita 4: RViz2 no s'obria i no hi havia cap error. Solució: posar l'`IncludeLaunchDescription` dins d'un `GroupAction` (àmbit tancat). `fita3.launch.py` tenia el mateix error amb la Fita 2.
- **`ros2 launch ... --print` no avalua les condicions**: mostra tots els nodes, encara que després no s'engeguin. Per comprovar una condició cal executar-la.
- **`pkill` no diu res quan funciona.** A Linux, el silenci vol dir "fet".
- **El mapa viu a la memòria del `mapper`.** Si s'atura el launch, el mapa desapareix. Al contrari, per veure com el dron descobreix un obstacle cal un mapa buit: es relança.
- **PX4 i Gazebo difereixen ~0,1–0,2 m.** El seguidor dona l'objectiu per assolit amb la posició de PX4 (a 0,18 m) mentre el jutge mesura 0,01–0,10 m reals.
- **Els logs dels nodes** amb `output='screen'` no surten a `launch.log`. Cada node `rclpy` escriu el seu fitxer a `~/.ros/log/python3_<pid>_*.log` (dins del contenidor, `/root/.ros/log`).

---

## 7. Fins a quin punt és realista

**Realista:**
- La cadena sencera **mapa estimat → planificador → seguidor → autopilot** és la d'un dron real. El planificador només veu el que ha vist la càmera, posat al lloc on l'EKF creu que és.
- La interfície amb PX4 (Offboard, setpoints de posició a 20 Hz) és la mateixa que en un ordinador de bord real.
- Els dos errors de la secció 4 (inflat que no cobreix el que no s'ha vist, i retard de percepció més gran que la distància a l'obstacle) són errors clàssics de robots reals.

**No realista o simplificat:**
- La càmera no té soroll (Fita 3, secció 4). Amb soroll apareixerien obstacles falsos i el planificador faria desviaments inútils.
- Navegació 2.5D: només la franja d'alçada de ±0,5 m. Un cable o una branca per sobre o per sota no existeixen.
- A 1 m/s i amb columnes separades 12 m, tot és fàcil. Més ràpid caldria planificar velocitats i acceleracions (trajectòries suaus), no només punts.
- L'A\* sobre la graella sencera (90 000 cel·les) a 1 Hz funciona aquí; en mapes grans es replanifica només localment o es fan servir algorismes incrementals (D\* Lite).

---

## 8. Experiments recomanats

1. **Veure l'espai de configuracions:** a RViz2 activa la capa "Mapa inflat de l'A\*". Compta els cercles grisos al voltant de cada columna (radi ≈ 0,3 + 0,9 = 1,2 m, 12 cel·les).
2. **Tornar a l'inflat de 0,7 m** (`inflation_radius:=0.7`) i repetir el vol 2. Prediu-ho abans: el pla passarà a ~0,75 m del centre.
3. **Desactivar "mirar abans d'avançar"**: `fita4.launch.py` sense `follower:=true` i, en una altra terminal, `ros2 run drone_slam_nav path_follower --ros-args -p clear_ahead:=0.0`, amb un mapa nou i el dron a prop d'una columna, d'esquena. **Compte: és el vol 3, el dron hi xocarà.** Fes-ho només si vols veure-ho.
4. **Velocitat:** `lookahead:=2.0` → prediu ~1,9 m/s. Comprova la `v màx` del `nav_monitor` i fixa't si les esperes de "mirar abans" s'allarguen.
5. **El preu del desconegut, en NumPy (sense volar):** amb el mapa sintètic de `test/test_path_utils.py` (`_column_prob`), posa la meitat del mapa a $p = 0{,}5$ i crida `planner.a_star(..., K=5)` i `K=50`. Compara la longitud del camí i el temps: amb $K = 50$ el camí s'arrapa a la zona coneguda i l'A\* explora moltes més cel·les (secció 3.3).
