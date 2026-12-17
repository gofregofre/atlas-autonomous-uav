> **Idioma:** [English](../MILESTONE_3.md) | **Català**

# Guia d'Enginyeria de la Fita 3: Mapa d'ocupació 2D amb càmera de profunditat

Aquesta guia no explica el Python línia a línia. Explica **quins programes hi ha en marxa, com es passen les dades (per on, a quina freqüència, quants bytes)** i **quines transformacions matemàtiques fa cada pas**. Totes les xifres són mesurades a la simulació del 2026-12-04 o calculades aquí mateix.

> **Resultat validat en vol (2026-12-04):** dron a 2 m, 4 punts (±2, ±2) mirant cada columna.
> **54 cel·les ocupades, totes sobre les 4 columnes** de `config/beacons.yaml`; distància mitjana de les cel·les al centre de la columna 0,24–0,31 m (radi real 0,30 m, cel·la de 0,10 m); **0 obstacles falsos**. 63,5 % del mapa encara desconegut (no s'ha mirat mai).

---

## 0. Respostes ràpides a les preguntes que van sortir

**"P12 sense codi"**: la Fase 12 era de *mesura*, no de programació. Es va engegar el pont `ros_gz_bridge` a mà i un script d'inspecció temporal (fora del paquet) per llegir un missatge i treure'n els números: freqüència, mida, `frame_id`, eixos. Cap fitxer del paquet va canviar. Aquests números són les dades d'entrada de tot el disseny (secció 3.1).

**"El núvol"**: la càmera de profunditat no dona colors, dona **una distància per píxel**. Gazebo converteix cada píxel en un punt 3D $(x, y, z)$: 640 × 480 = 307 200 punts per imatge, 29 imatges per segon. Aquest conjunt de punts és el **núvol de punts** (*point cloud*), tòpic `/depth_camera/points`.

**"FLU"**: *Forward-Left-Up*, eixos enganxats al dron (x endavant, y esquerra, z amunt). Taula completa a la secció 3.2.

**"El mapa"** = l'**occupancy grid**: una matriu de 300 × 300 cel·les de 10 cm (30 × 30 m), cada cel·la amb la probabilitat d'estar ocupada. Tòpic `/map`, tipus `nav_msgs/OccupancyGrid`. És l'entrada de l'A* de la Fita 4.

---

## 1. Quins programes hi ha en marxa i com es parlen

### 1.1 Processos i terminals

Cada "programa" és un **procés** del sistema operatiu (té un PID; es veu amb `ps`). Un node de ROS 2 és un procés. Un fitxer *launch* només és un programa que n'engega uns quants de cop.

| On | Procés | Qui l'engega | Què fa |
|---|---|---|---|
| Host | QGroundControl | tu (terminal pts/1) | Estació de terra: mapa, modes, armar/aterrar |
| Contenidor | `MicroXRCEAgent udp4 -p 8888` | tu (pts/0) | Traductor PX4 ↔ ROS 2 |
| Contenidor | `px4` (+ `make px4_sitl`) | tu (pts/2) | L'autopilot (el mateix programa que en un dron real, compilat per a PC) |
| Contenidor | `gz sim -s` (servidor) | PX4 en arrencar | La física i els sensors simulats |
| Contenidor | `gz sim -g` (finestra) | PX4 en arrencar | Només dibuixa; tancar-la no atura la simulació |
| Contenidor | nodes ROS 2 (`ekf_node`, `mapper`, …) | `ros2 launch …` | El nostre codi |

`docker exec` = "executa aquest procés dins del contenidor". Amb `-it` queda lligat a la teva terminal (Ctrl+C l'atura); amb `-d` corre en segon pla sense terminal (així vaig engegar jo el launch i RViz2 durant la validació).

El contenidor té `network_mode: host`: **comparteix la xarxa del host**. Per això `localhost:8888` o el port de QGC són el mateix port a dins i a fora, i QGC (al host) parla directament amb PX4 (al contenidor).

### 1.2 Quatre "idiomes" de comunicació

Hi ha quatre sistemes de missatgeria diferents. Saber quin fa servir cada enllaç explica la majoria d'errors ("no arriba res").

| Sistema | Qui el parla | Transport | Particularitat |
|---|---|---|---|
| **gz-transport** | Gazebo, el mòdul `gz_bridge` de PX4, `ros_gz_bridge`, el node `ground_truth` | TCP/UDP local | Necessita la mateixa `GZ_IP` (=127.0.0.1) a tots dos costats |
| **uXRCE-DDS** | PX4 ↔ `MicroXRCEAgent` | UDP port 8888 | Protocol lleuger pensat per a microcontroladors |
| **DDS (ROS 2)** | tots els nodes ROS 2, l'agent, el pont | memòria compartida / UDP local | Publicar/subscriure per tòpics, amb QoS |
| **MAVLink** | PX4 ↔ QGroundControl | UDP (port estàndard de QGC, 14550) | Protocol clàssic de drons |

### 1.3 Diagrama complet de la Fita 3

```text
 HOST                         CONTENIDOR px4_ros2_sim
 ┌─────────┐  MAVLink   ┌────────────────────────────────────────────────────────────────────┐
 │   QGC   │◄──────────►│  PX4 (autopilot) ◄──gz-transport──► Gazebo (física + sensors)       │
 └─────────┘   UDP      │     │  IMU, GPS, baròmetre, magnetòmetre ►                  │         │
                        │     │  ◄ velocitat dels 4 motors                           │         │
                        │     │ uXRCE-DDS (UDP 8888)                                 │         │
                        │     ▼                                                      │         │
                        │  MicroXRCEAgent                          gz-transport      │         │
                        │     │ DDS                       ┌──────────────────────────┤         │
                        │     ▼                           ▼                          ▼         │
                        │  /fmu/out/*  /fmu/in/*     ground_truth          ros_gz_bridge      │
                        │                            (Realitat)            (/depth_camera/    │
                        │                                                   points)           │
                        └────────────────────────────────────────────────────────────────────┘
```

I dins de ROS 2 (tots són processos separats que només es comuniquen per tòpics):

```text
 REALITAT                              CERVELL                                   JUTGE / VISTA
 ground_truth ──/ground_truth/pose 50 Hz──┬────────────────────────────────────► ekf_monitor
       │                                  │                                          ▲
       └──► beacon_sensor ──/beacons/measurements 5 Hz (156 B)──► ekf_node ──/ekf/pose 15 Hz──┤
                                                                     ▲      (360 B)          │
 PX4 ──/fmu/out/vehicle_local_position_v1 50 Hz (220 B)──────────────┘          │           │
 PX4 ──/fmu/out/vehicle_attitude 50 Hz (60 B)────────────────┐                  ▼           │
 ros_gz_bridge ──/depth_camera/points 29 Hz (7,4 MB!)───────►  mapper ──/map 1 Hz (90 KB)──► RViz2
                                                                  └──/depth_scan/points 2 Hz──► RViz2
```

**Regla de la Fita 2 que es manté:** el `mapper` és "cervell", així que fa servir `/ekf/pose` (estimada) i **mai** `/ground_truth/pose`. Si l'EKF s'equivoca 10 cm, el mapa surt desplaçat 10 cm, com passaria en un dron de veritat.

### 1.4 Pressupost de dades (mesurat)

| Tòpic | Freqüència | Mida | Ample de banda |
|---|---|---|---|
| `/depth_camera/points` | 29 Hz | 7,37 MB | **≈ 210 MB/s** |
| `/map` | 1 Hz | 90,1 KB | 90 KB/s |
| `/fmu/out/vehicle_local_position_v1` | 50 Hz | 220 B | 11 KB/s |
| `/fmu/out/vehicle_attitude` | 50 Hz | 60 B | 3 KB/s |
| `/ground_truth/pose` | 50 Hz | 80 B | 4 KB/s |
| `/ekf/pose` | 15 Hz (10 de predicció + 5 de correcció) | 360 B | 5 KB/s |
| `/beacons/measurements` | 5 Hz | 156 B | 0,8 KB/s |

El núvol pesa **~20 000 vegades** més que tota la resta junta. D'aquí surten diverses decisions:
- 7 372 800 B = 307 200 punts × 24 B (x, y, z i rgb en `float32` de 4 B cadascun, més 8 B de farciment).
- El `mapper` només en **processa 2 per segon** (dels 29 que rep) i d'aquests agafa 1 de cada 2 files i 1 de cada 2 columnes (`stride = 2`): 320 × 240 = **76 800 punts** per actualització.
- Consum mesurat: pont ≈ 34 % d'un nucli i `mapper` ≈ 32 %. Bona part del 32 % és només *rebre* els 29 núvols/s que després descarta. Es podria reduir, però de moment no cal.

### 1.5 QoS: quan es pot perdre un missatge i quan no

| Tòpic | Fiabilitat | Durabilitat | Per què |
|---|---|---|---|
| `/fmu/out/*` | BEST_EFFORT | TRANSIENT_LOCAL | Ho exigeix PX4 (requisit de PX4) |
| `/depth_camera/points` | BEST_EFFORT (perfil *sensor data*) | VOLATILE | Si es perd un núvol de 7 MB, d'aquí a 34 ms n'arriba un altre: no val la pena reenviar-lo |
| `/map` | RELIABLE | **TRANSIENT_LOCAL** | El mapa és "estat". TRANSIENT_LOCAL vol dir "guarda l'últim missatge i dona'l a qui se subscrigui tard": si obres RViz2 ara, veu el mapa a l'instant sense esperar |

### 1.6 Dos rellotges diferents

- Gazebo segella els seus missatges amb **temps de simulació**: el núvol duia `stamp.sec = 13754`, els segons des que vas obrir Gazebo.
- Els nodes ROS 2 fan servir el **rellotge de la paret**: segons des de 1970, ~1,8·10⁹.

No es poden comparar directament. Per això el `mapper` no aparella dades per *timestamp*, sinó amb un **snapshot**: quan arriba un núvol, s'hi enganxen la pose de l'EKF i l'actitud de PX4 **d'aquell instant**. El núvol es processa fins a 0,5 s després, però amb la pose del moment en què es va fer la foto. Sense això, a 1 m/s el mapa sortiria desplaçat fins a 50 cm.

---

## 2. La Fita 3 en una línia

$$
\underbrace{307\,200 \text{ punts 3D}}_{\text{càmera}}
\xrightarrow{\text{extrínseca}}
\xrightarrow{\text{anivellar}}
\xrightarrow{\text{franja d'alçada}}
\underbrace{140 \text{ mesures } (r, \varphi)}_{\text{"LiDAR 2D"}}
\xrightarrow{\text{pose EKF}}
\underbrace{90\,000 \text{ cel·les en log-odds}}_{\text{mapa}}
$$

Convertim la càmera 3D en un **LiDAR 2D virtual** perquè el teu `grid_map.py` ja sap integrar mesures $(r, \varphi)$: són del mateix tipus que les de les balises de la Fita 2.

---

## 3. Les matemàtiques de cada pas

### 3.1 El sensor (dades del model SDF + mesures de la Fase 12)

| Magnitud | Valor |
|---|---|
| Resolució | 640 × 480 px, núvol *organitzat* (es pot tractar com una imatge) |
| Camp de visió horitzontal | 1,274 rad = 73,0° |
| Camp de visió vertical | $2\arctan\!\left(\tan(36{,}5°)\cdot\tfrac{480}{640}\right) = 58{,}1°$ |
| Abast | 0,2 – 19,1 m; sense retorn = $\pm\infty$ |
| Freqüència | 30 Hz nominal, 29 Hz mesurada |
| Posició respecte del centre del dron | $t = (0{,}132,\ 0{,}000,\ 0{,}261)$ m, sense rotació |
| `frame_id` / eixos | `camera_link` / **FLU** |

Comprovació de la geometria amb dades reals: amb el dron a ~1,1 m del terra, el píxel central de la fila de baix tenia $(x, z) = (2{,}44,\ -1{,}30)$. Angle: $\arctan(1{,}30/2{,}44) = 28°$ ≈ meitat del FOV vertical (29°). ✔

### 3.2 Els cinc sistemes d'eixos del projecte

| Nom | x | y | z | Fix a… | Qui el fa servir |
|---|---|---|---|---|---|
| **ENU** | Est | Nord | Amunt | món | ROS 2, Gazebo, RViz, `/map`, `/ekf/pose` |
| **NED** | Nord | Est | Avall | món | PX4 (posicions) |
| **FLU** | Endavant | Esquerra | Amunt | dron | ROS 2 (`base_link`), **el núvol de Gazebo** |
| **FRD** | Endavant | Dreta | Avall | dron | PX4 (actitud) |
| Òptic | Dreta | Avall | Endavant | càmera | Conveni habitual de càmeres (aquí NO) |

FLU és "l'ENU del dron" i FRD és "el NED del dron". A la Fase 12 calia descobrir si el núvol venia en FLU o en òptic. La prova:
- A les files de baix de la imatge, $z < 0$: el terra queda a sota, i això és FLU. En òptic, "avall" seria $+y$.
- El píxel de l'esquerra té $y > 0$: l'esquerra és $+y$, i això també és FLU.

Si ens haguéssim equivocat, el terra hauria aparegut com una paret al davant del dron.

### 3.3 Pas 1: càmera → cos del dron (extrínseca)

Com que la càmera no està girada respecte del dron, n'hi ha prou amb una translació:

$$p_{\text{cos}} = p_{\text{càmera}} + t,\qquad t = (0{,}132;\ 0;\ 0{,}261)$$

### 3.4 Pas 2: anivellar (treure el roll i el pitch)

L'orientació del dron respecte del món és

$$R_{\text{món}\leftarrow\text{cos}} = R_z(\psi)\, R_y(\theta)\, R_x(\phi)$$

amb $\psi$ = yaw, $\theta$ = pitch i $\phi$ = roll. Si apliquem només la part de pitch i roll, obtenim un marc "anivellat": mateix yaw que el dron, però amb $z$ vertical de veritat.

$$p_{\text{anivellat}} = R_y(\theta)\, R_x(\phi)\; p_{\text{cos}}$$

**D'on surten $\phi$ i $\theta$:** de `/fmu/out/vehicle_attitude`, un quaternió que PX4 dona en FRD→NED. El canvi a FLU/ENU és

$$R_{\text{ENU}\leftarrow\text{FLU}} = T\; R_{\text{NED}\leftarrow\text{FRD}}\; D,\qquad
T=\begin{pmatrix}0&1&0\\1&0&0\\0&0&-1\end{pmatrix},\quad D=\mathrm{diag}(1,-1,-1)$$

Desenvolupant-ho surt $R_z(90°-\psi_{\text{NED}})\,R_y(-\theta_{\text{FRD}})\,R_x(\phi_{\text{FRD}})$, és a dir:

$$\phi_{\text{FLU}} = \phi_{\text{FRD}},\qquad \theta_{\text{FLU}} = -\theta_{\text{FRD}},\qquad \psi_{\text{ENU}} = 90° - \psi_{\text{NED}}$$

La tercera igualtat és la mateixa que ja feies servir a la Fita 1. Un test compara aquesta fórmula amb la matriu completa per a 50 orientacions aleatòries.

**Per què es fa servir el roll/pitch de PX4 i no el yaw:** roll i pitch surten de l'acceleròmetre i el giroscopi (la gravetat marca on és "avall"), i són precisos. El yaw depèn del magnetòmetre i ja vam veure que té biaix (de −3° a −31°). Per això el yaw el posa l'EKF.

**Quan cal anivellar.** Un punt de terra a distància horitzontal $d$, amb la càmera a $h = 2{,}26$ m d'alçada i el morro avall un angle $\theta$, apareix en el marc del cos a l'alçada

$$z_{\text{cos}} = d\sin\theta - h\cos\theta$$

Entra a la franja ($z \ge -0{,}5$) a partir de $d^\ast = (h\cos\theta - 0{,}5)/\sin\theta$:

| Inclinació $\theta$ | $d^\ast$ (terra fals a partir de…) | Dins de l'abast de 8 m? |
|---|---|---|
| 5° | 20,1 m | no |
| 10° | 9,9 m | no |
| 12° | 8,2 m | just al límit |
| 15° | **6,5 m** | **sí: obstacles falsos entre 6,5 i 8 m** |

En una frenada forta el dron passa dels 15° sense problema. Sense anivellar, el mapa s'hauria omplert de "parets" fantasmes (ho comprova el test `test_tilted_drone_needs_levelling`).

### 3.5 Pas 3: franja d'alçada i escàner polar

1. Es queden només els punts amb $-0{,}5 \le z_{\text{anivellat}} \le +0{,}5$ m, la **franja d'alçada relativa al dron**. Volant a 2 m, cobreix de 1,5 a 2,5 m sobre el terra. És la idea de navegació **2.5D**: només importa el que hi ha a l'alçada on volem volar.
2. Cada punt passa a coordenades polars horitzontals: $r = \sqrt{x^2+y^2}$, $\varphi = \operatorname{atan2}(y, x)$.
3. El camp de visió útil (70°, una mica menys que els 73° del sensor per no fer servir les vores) es divideix en **140 sectors de 0,5°**.
4. De cada sector es guarda el **mínim** de $r$, el punt més proper: és el que tapa tota la resta.
5. Si un sector no té cap punt dins la franja a menys de 8 m, rep $r = \infty$, que vol dir "no hi ha res fins a 8 m".

Exemple amb dades reals: des de (2, 2), la columna de (6, 6) és a $d = 5{,}66$ m. La seva amplada angular és

$$2\arcsin(0{,}3/5{,}66) = 6{,}1° \;\Rightarrow\; \approx 12 \text{ sectors}$$

I l'arc de columna que es veu des d'allà és

$$2\arccos(0{,}3/5{,}66) = 174° \approx \text{mig cercle} = \pi\cdot 0{,}3 = 0{,}94 \text{ m} \approx 10\text{–}18 \text{ cel·les}$$

Es van mesurar 11–18 cel·les per columna. ✔

### 3.6 Pas 4: de l'escàner al mapa (log-odds)

Cada mesura $(r_i, \varphi_i)$, amb la pose de l'EKF $(x, y, \psi)$:

$$\text{impacte} = \big(x + r_i\cos(\psi+\varphi_i),\; y + r_i\sin(\psi+\varphi_i)\big),\qquad
\text{cel·la} = \left\lfloor \tfrac{\text{coordenada}}{0{,}1} \right\rfloor + 150$$

- Les cel·les **entre** el dron i l'impacte queden lliures: el raig hi ha passat. Es recorren en passos de 10 cm, fins a 80 cel·les per raig, i fins a ~11 200 cel·les per actualització.
- La cel·la de l'**impacte** queda ocupada.
- Si $r = \infty$: només lliures fins a 8 m, cap d'ocupada (és el paràmetre `max_range` afegit a `grid_map.update`).

Cada cel·la guarda $l = \ln\frac{p}{1-p}$ (log-odds), que fa que actualitzar sigui **sumar**:

$$l_{\text{ocupada}} = \ln\tfrac{0{,}85}{0{,}15} = +1{,}73,\qquad l_{\text{lliure}} = \ln\tfrac{0{,}15}{0{,}85} = -1{,}73,\qquad l \in [-10,\ +10]$$

| Observacions "ocupada" seguides | $l$ | $p$ |
|---|---|---|
| 0 | 0 | 0,50 (desconeguda → −1 a l'OccupancyGrid) |
| 1 | 1,73 | 0,85 |
| 2 | 3,47 | 0,97 |
| 6 | 10 (saturat) | 0,99995 |

Conseqüències numèriques:
- **Una sola observació** ja passa el llindar de 0,65 de l'A*. Amb un sensor sorollós caldria pujar el llindar o baixar el 0,85.
- La **saturació a ±10** és la memòria del mapa. Una cel·la saturada a +10 necessita 6 observacions "lliure" per tornar a 0,5. Això evita que un error puntual esborri una paret, però també fa que un obstacle que es mogui trigui a desaparèixer.
- A 2 Hz, mirant una columna durant 5 s fan 10 observacions: la columna queda saturada.

### 3.7 Pas 5: de la matriu a `nav_msgs/OccupancyGrid`

- `data` és una llista plana de 300 · 300 = 90 000 enters: $\text{data}[c_y\cdot 300 + c_x] = \operatorname{round}(100\,p)$, o −1 si la cel·la mai s'ha observat. Són 90 000 B ≈ 90 KB, com s'ha mesurat.
- `origin` és la posició al món de la **cantonada** de la cel·la (0, 0): $(-150\cdot 0{,}1,\ -150\cdot 0{,}1) = (-15, -15)$ m. No és el centre de la cel·la: si es confonen, el mapa queda desplaçat mitja cel·la (5 cm). Hi ha un test que ho comprova.

### 3.8 Quan el mapper NO integra un núvol

| Condició | Llindar | Per què |
|---|---|---|
| Altitud (de PX4, a `/ekf/pose`) | < 1,0 m | Prop del terra, la franja de ±0,5 m inclou el terra |
| Inclinació | > 20° | L'anivellat depèn de l'actitud; a inclinacions extremes, qualsevol error d'actitud o de sincronització es multiplica |
| σ del yaw de l'EKF | > 5° | Amb el yaw dolent, el mateix obstacle a 8 m es dibuixaria desplaçat $8\cdot\tan 5° = 0{,}7$ m |

L'error angular és el més car: un error de yaw $\delta\psi$ desplaça un obstacle a distància $r$ una quantitat $r\,\delta\psi$. Amb l'RMS de yaw de la Fita 2 (0,43° = 0,0075 rad), a 8 m surten 6 cm, menys d'una cel·la.

---

## 4. Fins a quin punt és realista la càmera

**Realista:** la geometria. Resolució, FOV, freqüència i posició imiten una Luxonis OAK-D Lite real. Les oclusions també: només es veu la cara de la columna que mira el dron. El procés (núvol → escàner 2D → mapa amb la pose estimada) és el que es fa amb drons reals; a ROS existeix un paquet per a aquesta idea, `depthimage_to_laserscan`.

**No realista:** la mesura. El sensor del model SDF **no té bloc `<noise>`**, així que Gazebo dona la distància exacta.

Una OAK-D Lite real mesura per **estèreo**: dues càmeres separades una distància $b = 7{,}5$ cm. La profunditat surt de la disparitat $d$ (en píxels):

$$z = \frac{f\,b}{d} \quad\Rightarrow\quad \sigma_z = \frac{z^2}{f\,b}\,\sigma_d$$

amb $f = 320/\tan(36{,}5°) \approx 432$ px. Suposant un error de disparitat típic $\sigma_d = 0{,}1$–$0{,}25$ px (és una estimació, no una dada del fabricant):

| Distància | $\sigma_z$ estimada | A Gazebo |
|---|---|---|
| 2 m | 1–3 cm | 0 |
| 4 m | 5–12 cm | 0 |
| 8 m | 20–50 cm | 0 |

L'error creix amb el **quadrat** de la distància. Altres efectes reals que Gazebo no simula:
- **Forats** a superfícies sense textura (paret llisa, cel, aigua): l'estèreo necessita detalls per comparar, i la Lite no té projector d'infrarojos.
- **Píxels voladors** a les vores dels objectes.
- Problemes amb vidres, reflexos i contrallum.
- Soroll que canvia d'una imatge a la següent.

**Conseqüència:** el resultat perfecte de la P15 és mèrit del codi i, en part, de la càmera perfecta. Amb una càmera real, el mapa surt més borrós i amb taques falses, i és on l'acumulació de log-odds es fa imprescindible. Una millora possible, seguint el patró de la Fita 2 (realitat → sensor amb soroll → cervell), és un node que degradi el núvol abans del `mapper` (soroll ∝ $z^2$, forats, abast de 8 m).

---

## 5. Paràmetres del `mapper` i el seu motiu

| Paràmetre | Valor | Motiu |
|---|---|---|
| `rate` | 2 Hz | Pressupost de CPU (secció 1.4) |
| `resolution` / `size_m` | 0,1 m / 30 m | Cel·la de 10 cm (decisió de la Fita 3); ±15 m cobreix les balises (±6) amb marge |
| `z_min`, `z_max` | −0,5 / +0,5 m | Franja 2.5D al voltant de l'alçada de vol |
| `fov_deg` / `n_bins` | 70° / 140 | Sectors de 0,5°: a 8 m, 0,5° = 7 cm, menys d'una cel·la |
| `max_range` | 8 m | Abast útil d'una OAK-D Lite real; les columnes són a 8,5 m del centre, per això el vol de validació es va fer a (±2, ±2) |
| `min_range` | 0,3 m | Per sota, l'abast mínim del sensor |
| `stride` | 2 | 76 800 punts per núvol en lloc de 307 200 |
| `min_altitude` | 1 m | Secció 3.8 |
| `max_tilt_deg` | 20° | Secció 3.8 |
| `max_sigma_theta_deg` | 5° | Secció 3.8 |

---

## 6. Trampes reals d'aquesta fita

- **El yaw de `offboard_test`:** mantenia sempre el yaw inicial, i la càmera només veu 73°. Se li va afegir `yaw_deg` (ENU: 0 = Est, 90 = Nord) per poder apuntar la càmera.
- **Aturar `offboard_test` amb Ctrl+C:** PX4 perd els *setpoints* Offboard i passa a mode Position: el dron queda quiet a l'aire. Es pot llançar el següent punt directament.
- **Processos engegats amb `docker exec -d`:** no tenen terminal i no s'aturen amb Ctrl+C. Es maten amb `docker exec px4_ros2_sim pkill -INT -f <nom>`.
- **`GZ_IP=127.0.0.1`:** sense aquesta variable, el pont no troba Gazebo i no publica res (sense cap error visible).
- **Comparar timestamps de Gazebo amb els de ROS:** són rellotges diferents (secció 1.6).

---

## 7. Experiments recomanats

Per als experiments 1 i 2, amb `fita3.launch.py` en marxa, engega un **segon** mapper que publiqui en un altre tòpic (`-r` = *remap*, canviar el nom d'un tòpic sense tocar el codi). Després, a RViz2, canvia el tòpic de la capa "Mapa d'ocupació" a `/map_prova`:
```
ros2 run drone_slam_nav mapper --ros-args -r __node:=mapper_prova -r /map:=/map_prova -r /depth_scan/points:=/depth_scan/prova -p z_min:=-2.5
```
1. **Treure la franja** (`-p z_min:=-2.5`, l'ordre de dalt). Prediu-ho abans: el terra a 2,26 m sota la càmera entra a la franja i omple el mapa.
2. **Treure la protecció d'inclinació** (la mateixa ordre amb `-p max_tilt_deg:=90.0` en lloc de `z_min`) i fer canvis de punt bruscos. Busca obstacles falsos a 6,5–8 m i compara amb la taula de la secció 3.4.
3. **Empitjorar l'EKF:** `ros2 launch drone_slam_nav fita3.launch.py sigma_r:=0.5`. El mapa es torna més borrós: és la secció 3.8 en directe.
4. **Comptar a mà:** en una vista zenital de RViz2, compta les cel·les negres d'una columna i compara-ho amb el mig cercle de la secció 3.5.
