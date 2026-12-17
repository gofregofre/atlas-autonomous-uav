> **Idioma:** [English](../MILESTONE_5B.md) | **Català**

# Guia d'Enginyeria de la Fita 5 (part 5b): atacar el GPS en vol, detectar-ho i passar a navegació pròpia

Aquesta guia no explica el Python línia a línia. Explica **quins programes hi ha en marxa, com es passen les dades (per on, a quina freqüència, amb quin QoS i quin rellotge)** i **quines fórmules i decisions** fan que el dron detecti que li estan mentint pel GPS i continuï volant amb el LiDAR. Cada xifra porta l'etiqueta de què és: **mesurada** (en un vol o una prova a terra del 7 de desembre de 2026), **calculada** (aquí mateix o pels tests) o **no mesurada**. Les investigacions completes, amb les hipòtesis falses, són a `DIARI_ERRORS.md` §29–§38; el detall de commits i vols, a `HISTORIAL_FITES.md` (secció Fita 5b).

> **Resultats validats en vol (Ruta E, 8 punts, 0,7 m/s, GPS sa fins a l'atac, simulació nova a cada vol):**
> - **Jamming** (el GPS calla): `ALARMA_GPS` **+256 ms** després de començar l'atac, EKF2 fent servir la visió **565 ms** després de l'atac, error PX4−realitat màx **0,227 m**.
> - **Salt de +10 m** (*spoofing*): `ALARMA_GPS` **+307 ms**, error màx **0,363 m**. **Salt de +3,5 m** (per sota de la porta de l'EKF2): **+327 ms**, error màx **0,377 m**.
> - **Deriva de 0,40 m/s** ("rana bullida"): `ALARMA_GPS` **+1.465 ms**, error màx **0,729 m** (el que el GPS havia arrossegat l'EKF2 abans de l'alarma), **0,104 m** 2 s després.
> - **Vols de control** (GPS sa tot el vol): **0 falses alarmes** amb el detector final. En tots els vols vàlids: 8/8 punts, aterra sol, `xy_valid` 100 %, **0 failsafes**.

---

## 0. Respostes ràpides a les preguntes que van sortir

- **"Com ataquem el GPS sense tocar PX4?"** El model `x500_lidar3d_fdir` és el mateix dron de la 5a, però el seu sensor GPS (navsat) publica a `/navsat_raw` en lloc del tòpic que escolta PX4. Entremig hi ha el nostre node `gps_attacker`, que és **l'únic camí** del GPS cap a PX4: el reenvia tal qual (`none`), no el reenvia (`jamming`), o el reenvia amb la posició moguda (`step`, `drift`). És el mateix lloc on actua un atacant real: entre el senyal i el receptor.
- **"Com sap el dron que el GPS menteix, si no coneix la realitat?"** Compara **dos sensors independents**: el GPS i l'odometria LiDAR (KISS-ICP de la 5a). Si el GPS diu una cosa i el LiDAR una altra, un dels dos falla. Com que el LiDAR no depèn de cap senyal de ràdio, en aquesta demo el sospitós és el GPS.
- **"Què és FDIR?"** *Fault Detection, Isolation and Recovery*: detectar la fallada, aïllar el sensor dolent i recuperar la navegació amb els altres. És el terme que es fa servir en aviació i espai.
- **"Per què no es fa servir el LiDAR sempre, i prou?"** El LiDAR deriva amb la distància (fins a 0,47 m a la Ruta E, mesurat) i en camp obert no funciona (5a). El GPS no deriva. Es vola amb GPS i el LiDAR es té **calent a la reserva** (*hot-standby*): calculant contínuament però sense entrar a l'EKF2 fins que cal.
- **"Quant triga tot?"** Mesurat al jamming: el GPS calla → el FDIR dona l'alarma als **0,26 s** → l'ordre de treure el GPS i el seu ACK, **4 ms** → la porta de la visió s'obre **38 ms** després de l'alarma → l'EKF2 diu que fusiona la visió **0,30 s** després de l'ordre. Total de l'atac a "l'EKF2 navega amb el LiDAR": **0,57 s**.
- **"Per què no 0,1 s?"** El silenci del GPS no es pot distingir d'un retard normal fins a uns 0,3 s (regla R1), i l'EKF2 treballa ~160 ms "en el passat" (horitzó retardat, §35). Durant aquest mig segon el dron vola amb la IMU sola, que aguanta 5 s.
- **"I si l'atacant mou el GPS poc a poc?"** És l'atac més difícil: per sota de ~0,11 m/s el detector de deriva no el veu, i el para la regla R4 quan la diferència supera 0,75 m durant 1 s (calculat). A 0,40 m/s es va detectar en 1,47 s (mesurat).

---

## 1. Quins programes hi ha en marxa i com es parlen

### 1.1 Processos

Tot corre dins del contenidor `px4_ros2_sim`, excepte QGroundControl (al host). Respecte de la 5a hi ha **4 processos nous** (en negreta).

| On | Procés | Qui l'engega | Què fa |
|---|---|---|---|
| Host | `QGroundControl` | usuari | Estació de terra. Sense QGC, PX4 no arma; si calla > 0,5 s en vol sense GPS, PX4 aterra (§21, §38) |
| Contenidor | `MicroXRCEAgent udp4 -p 8888` | usuari / script | Pont uXRCE-DDS ↔ DDS |
| Contenidor | `gz sim -s` | `start_px4_lidar3d.sh` | Simulador (física, LiDAR, navsat a `/navsat_raw`) |
| Contenidor | **`gps_attacker`** | `start_px4_lidar3d.sh`, **abans de PX4** | Proxy del GPS (none / jamming / step / drift). Neix amb el simulador perquè mai sigui un procés nou amb el dron a l'aire (§25, §28) |
| Contenidor | `px4` | `start_px4_lidar3d.sh` | Autopilot (EKF2, controladors, failsafes) |
| Contenidor | cadena LiDAR de la 5a | `fita5.launch.py` (inclòs) | `ground_filter` → `lidar_stabilizer` → `kiss_icp_node` → `ev_publisher` |
| Contenidor | `ev_publisher` amb **porta** | `fita5.launch.py ev_gate_open:=false` | Publica sempre `/ev/shadow_odometry`; a PX4 **només** amb la porta oberta |
| Contenidor | **`fdir_node`** | `fita5b.launch.py` | El detector: GPS vs LiDAR, estats, ordre 43006, porta |
| Contenidor | **`fdir_monitor`** | `fita5b.launch.py` | El jutge de l'atac (no publica res; csv a 20 Hz i `VEREDICTE FDIR`) |
| Contenidor | `vigilant` en **mode FDIR** | `fita5.launch.py fdir_mode:=true` | Supervisor: PX4 vs realitat; amb GPS sa no exigeix la visió |
| Contenidor | `waypoint_flyer` | `fita5.launch.py route:=...` | Vola la ruta a 20 Hz i aterra (alçada relativa, §37) |
| Contenidor | **`ros2 topic pub --once /gps_attack/cmd`** | `fita5b.launch.py attack:=...` | Programa l'atac a terra (`after_arm S <atac>`) i s'acaba |
| Contenidor | jutges de la 5a | `fita5.launch.py` | `odom_monitor`, `ev_monitor`, `nav_monitor`, `ground_truth` |

### 1.2 Diagrama

```
                         ┌──────────────── gz sim ────────────────┐
                         │ navsat ─► /navsat_raw   LiDAR 16×360 10 Hz │
                         └─────┬──────────────────────────┬─────────┘
                               │ gz-transport ~30 Hz      │ /lidar3d/points
                        ┌──────▼───────┐                  ▼
     /gps_attack/cmd ──►│ gps_attacker │      ground_filter → lidar_stabilizer → kiss_icp_node
     (after_arm S atac) │ none/jam/    │                  │
                        │ step/drift   │                  ▼
                        └──────┬───────┘            ev_publisher ──► /ev/shadow_odometry (10 Hz, SEMPRE)
                               │ navsat "de PX4"          │  porta ◄── /fdir/ev_gate (latched)
                               ▼                          │ (només amb la porta oberta)
                        ┌─────────────────────────────────▼──────────┐
                        │ PX4: EKF2 (IMU + GPS  ─o─ visió + baròmetre) │
                        └──┬──────────────┬───────────────▲───────────┘
   /fmu/out/vehicle_gps_position ~31 Hz   │ estimator_status_flags 5 Hz
                           │              │               │ /fmu/in/vehicle_command (43006)
                           ▼              ▼               │
                        ┌───────────────────────────────┐ │   /fmu/out/vehicle_command_ack_v1
                        │ fdir_node: residu GPS−LiDAR,  ├─┘◄──────────────────────────────
                        │ NIS, R1–R4, estats, seqüència │──► /fdir/state (latched), /fdir/info 10 Hz
                        └───────────────────────────────┘
       fdir_monitor (jutge): escolta-ho TOT + /ground_truth/pose + /gps_attack/status → csv 20 Hz
```

### 1.3 Freqüències i QoS per enllaç

| Enllaç | Freqüència | QoS | D'on surt la xifra |
|---|---|---|---|
| navsat → `gps_attacker` → PX4 | **29,97 Hz** a la sortida del proxy | gz-transport (no és DDS) | mesurat a terra |
| `/fmu/out/vehicle_gps_position` | ~31 Hz (31,25 Hz nominal a SITL; ~10 Hz en un receptor real) | BEST_EFFORT, TRANSIENT_LOCAL, KEEP_LAST | PRE_AUDITORIA C3; interval màx abans de l'atac 37–53 ms (mesurat als vols) |
| `/ev/shadow_odometry` | 10 Hz | el de PX4 | interval màx 108–147 ms (mesurat) |
| `/fmu/out/estimator_status_flags` | **5 Hz** (`rate_limit` del pont) | el de PX4 | PRE_AUDITORIA C8: llegir-ne un canvi pot trigar fins a 200 ms |
| `/fdir/state`, `/fdir/ev_gate` | a cada canvi + cada 0,5 s | RELIABLE + **TRANSIENT_LOCAL** (latched) | un node que arriba tard rep l'últim valor (la porta no es pot "perdre") |
| `/fdir/info` | 10 Hz | JSON | per als logs i el jutge |
| `/fmu/in/vehicle_command` (43006) | cada **50 ms** fins a l'ACK | el de PX4 | mesurat a `atac_jamming_v2` i `atac_step35` (ulog): 1 sola ordre, ACK en 4–5 ms |
| `waypoint_flyer` → PX4 | 20 Hz | el de PX4 | setpoints màx 101–148 ms (mesurat) |
| Mida dels missatges en bytes | — | — | **no mesurat** en aquesta fita |

### 1.4 Rellotges (on s'equivoca la gent)

Hi ha tres rellotges i cal saber de quin és cada xifra:
- **Rellotge de ROS** de `fdir_node` i `fdir_monitor` (segons des que neix el node). El silenci del GPS es mesura amb l'hora d'**arribada** dels missatges.
- **Rellotge de PX4** (ulog): les xifres "`cs_ev_pos` +295 ms" són d'aquí, des de l'ordre 43006.
- **Segell de la mesura** (`timestamp_sample`). Trampa mesurada (§33): PX4 data el GPS **110 ms** enrere (suposa un receptor real lent), però a Gazebo la posició és de l'instant `timestamp`. Si el FDIR fes servir `timestamp_sample`, a 0,7 m/s veuria $0{,}7 \times 0{,}11 = 0{,}08$ m de residu fals (calculat). `fdir_node` data el GPS amb `timestamp − gps_delay_s` (0 a SITL; 0,11 en un dron real).

---

## 2. La Fita 5b en una línia

> **GPS i LiDAR haurien de dir el mateix; quan no ho diuen d'una manera estadísticament impossible durant prou temps, es treu el GPS a l'EKF2, s'espera que ho confirmi i s'obre la porta del LiDAR.**

```
atac → residu GPS−LiDAR → NIS → regla R1/R2/R3/R4 → ALARMA_GPS → 43006 → ACK → +30 ms → porta EV → EKF2 en visió
          (10 Hz)        (χ²)    (per temps)        (0,26–1,47 s)  (4 ms)        (+38 ms)   (+0,30–0,35 s)
```

---

## 3. Les matemàtiques de cada pas

### 3.1 L'atac: moure una posició en graus (`gps_attack_core.py`)

El navsat dona latitud i longitud. Per moure'l $d_N$ metres al nord i $d_E$ metres a l'est, amb la Terra esfèrica ($R = 6.371.000$ m):

$$\Delta\text{lat} = \frac{d_N}{R}\cdot\frac{180}{\pi},\qquad \Delta\text{lon} = \frac{d_E}{R\cos(\text{lat})}\cdot\frac{180}{\pi}$$

A Baylands, 1° de latitud ≈ 111 km i 1° de longitud ≈ 88 km: el salt de 10 m al nord és $8{,}99\cdot10^{-5}$ graus (calculat). Mesurat a terra: `step 10 0` → **+10,00 m** sense cap mostra intercalada; `drift 0.40 0` → +4,00 m en 10 s (0,393 m/s per regressió) i la **velocitat** del GPS també +0,40 m/s, perquè un receptor enganyat dona posició i velocitat coherents. L'alçada no es toca mai.

**Per què l'atac es programa a terra (`after_arm S`):** si s'enviés en vol amb un `ros2 topic pub`, seria un procés DDS nou amb el dron a l'aire, i això encalla la visió 260–430 ms ~1 de cada 10 vegades (§25). El programa s'envia en engegar la pila i el dispara el mateix `gps_attacker` quan el dron porta $S$ segons armat.

### 3.2 El residu: comparar dues mesures del mateix instant

El LiDAR arriba a 10 Hz i el GPS a ~31 Hz, i no al mateix instant. Per a cada mostra LiDAR (instant $t$), `fdir_node` **interpola** el GPS entre les dues mostres que l'envolten (separades ~32 ms) i resta:

$$\mathbf r(t) = \mathbf p_{GPS}(t) - \mathbf p_{LiDAR}(t)\quad\text{(nord, est; metres)}$$

Si $t$ és més nou que l'últim GPS, s'espera la mostra següent (`ESPERA`); si cau dins d'un forat de GPS, la mostra es descarta (`PERDUT`). El GPS es passa de lat/lon a metres amb l'origen de l'EKF2 (`ref_lat`, `ref_lon` de `vehicle_local_position`), que és el mateix marc on el LiDAR està ancorat (5a).

### 3.3 El NIS: quant d'estrany és un residu

Amb GPS i LiDAR sans, el residu és soroll petit. Es normalitza per la seva desviació típica $\sigma_r = 0{,}15$ m (mesurada a la 5a):

$$\text{NIS} = \frac{r_N^2 + r_E^2}{\sigma_r^2}$$

Si cada component és normal, el NIS segueix una $\chi^2$ de 2 graus de llibertat, i la probabilitat de superar un valor $x$ és $e^{-x/2}$:

| Llindar | $e^{-x/2}$ | Significat | Residu equivalent |
|---|---|---|---|
| **5,99** | 5 % | sospitós | 0,37 m |
| **8,0** | 1,8 % | mitjana d'1 s alta: deriva | 0,42 m |
| **18,42** | 0,01 % | impossible per atzar: salt | 0,64 m |

(Calculat: $r = \sigma_r\sqrt{\text{NIS}}$.) Exemple mesurat: el salt de 3,5 m va donar NIS 522–551 (calculat: $3{,}5^2/0{,}0225 = 544$). El de 10 m donaria $10^2/0{,}0225 = 4.444$ (calculat).

### 3.4 Les quatre regles d'alarma (tot en segons, mai en mostres)

| Regla | Què detecta | Condició | Per què així |
|---|---|---|---|
| **R1_GAP** | jamming (silenci) | cap GPS des de fa **≥ 0,30 s** | normal: 32 ms entre mostres; a l'arrencada s'han vist forats de 329 ms per DDS → estat `ARRENCANT` 10 s (§32) |
| **R1_SALUT** | receptor que es declara malalt | `fix_type` < 3, < 6 satèl·lits o `eph` alt, durant 0,25 s | |
| **R2_SALT** | salt (*spoofing* brusc) | NIS > 18,42 durant **0,25 s** | 0,25 s i no 0,30: a 10 Hz, "3 intervals" amb jitter poden fer 0,298 s i caldria una 5a mostra (mesurat a `atac_step_v1`: alarma als 467 ms) |
| **R3_DERIVA** | deriva ràpida | mitjana **retallada** del NIS en 1 s > 8,0 | cada mostra hi entra com $\min(\text{NIS}, 18{,}42)$: un *glitch* d'una mostra de 2 m (NIS 177,8) hi pesa com a màxim 1,84 i no dispara (§30) |
| **R4_ABSOLUT** | deriva lenta | \|residu cru\| > **0,75 m** durant **1 s** | xarxa de seguretat del residu sense tendència (§36) |

**Per què "en segons":** el GPS de SITL va a 31,25 Hz i el d'un dron real a ~10 Hz. Una regla de "3 mostres" seria 96 ms en un cas i 300 ms en l'altre. Calculat amb els tests: salt detectat en 0,300 s a 10 Hz i 0,320 s a 31,25 Hz; la diferència és com a màxim un període.

### 3.5 El residu sense tendència (el problema del jutge que també s'equivoca)

Al primer vol de control (`control_sa_v1`, GPS sa) el detector va entrar **7 cops** a `SOSPITA` (mesurat). No era el GPS (GPS−realitat màx 0,086 m), era el LiDAR: LiDAR−realitat fins a **0,468 m** a la Ruta E, canviant a poc a poc (p50 0,03 m/s). Solució (triada manualment, §36): R2, R3 i la sospita miren el residu **menys la seva mitjana entre fa 6 s i fa 1,5 s**:

$$\tilde{\mathbf r}(t) = \mathbf r(t) - \overline{\mathbf r}_{[t-6,\ t-1{,}5]}$$

L'error lent del LiDAR es resta; un salt o una deriva ràpida encara no han entrat a la finestra quan salten les regles (per això s'acaba 1,5 s abans). **Què es perd (calculat):** una deriva de $v$ m/s deixa un residu net estacionari de $v \times 3{,}75$ s (la distància fins al centre de la finestra). Per sota de $v \approx 0{,}11$ m/s, el residu net és < 0,42 m (NIS < 8) i R3 no la veu mai. Aquestes derives les para R4: a 0,11 m/s, $0{,}75/0{,}11 + 1 \approx 7{,}8$ s (calculat, no volat). Resultat mesurat al vol de control amb el detector final: **0 sospites**.

### 3.6 La màquina d'estats

```
ARRENCANT (10 s) → NOMINAL ⇄ SOSPITA → ALARMA_GPS → ISOLAT → RECUPERAT_SENSE_GPS
```
- `NOMINAL → SOSPITA`: un sol indici (NIS > 5,99, silenci ≥ 0,25 s, GPS malalt). Torna a `NOMINAL` si hi ha calma.
- `→ ALARMA_GPS`: una de les regles R1–R4. D'aquí no se surt sol.
- `→ ISOLAT`: l'EKF2 ha acceptat l'ordre i la porta s'ha obert.
- `→ RECUPERAT_SENSE_GPS`: l'EKF2 diu `cs_ev_pos` True i `cs_gnss_pos` False. Hi queda fins al final del vol: **tornar a fer servir el GPS en el mateix vol no està activat** (PRE_AUDITORIA C8).

### 3.7 La seqüència d'aïllament: per què "primer treure, després obrir"

Quan una mostra de visió arriba a l'EKF2 amb el GPS encara actiu, l'EKF2 calcula de cop un **biaix** entre la visió i la seva estimació (que en aquell moment ja està arrossegada pel GPS fals), i el fixa per sempre (PRE_AUDITORIA C1). Per això:

1. `ALARMA_GPS` → ordre **43006** (`VEHICLE_CMD_ESTIMATOR_SENSOR_ENABLE`, param1 = 0 GPS, param3 = 0 apagar) cada 50 ms, **porta tancada**.
2. ACK `ACCEPTED` → s'esperen **30 ms** més.
3. S'obre la porta (`/fdir/ev_gate` = True) i `ev_publisher` comença a enviar la visió a PX4.

Mesurat als vols: ACK als **4–5 ms**, porta oberta als **+34–42 ms** de l'alarma. A l'ulog d'`atac_jamming_v2` i `atac_step35`, la primera mostra de visió que veu l'EKF2 es va mesurar **+26 i +74 ms** després que caigués `cs_gnss_pos`; a les 3 proves a terra, +42 a +128 ms després de l'ordre. En tots els casos analitzats, **cap mostra de visió amb el GPS actiu** (cursa C1 superada).

### 3.8 Per què el canvi triga 0,3 s i no 0,05 s (horitzó retardat)

L'EKF2 no processa cada mesura en arribar, sinó quan ja té les dades de la IMU d'aquell instant: treballa **~155–165 ms en el passat**. I necessita 2 mostres de visió (100 ms a 10 Hz) per començar. Pressupost (calculat, §35):

$$40\ \text{ms (porta)} + \le 100\ \text{ms (1a mostra)} + 160\ \text{ms (horitzó)} + 100\ \text{ms (2a mostra)} \approx 300\text{–}400\ \text{ms}$$

Mesurat: `cs_ev_pos` True **+295 a +380 ms** després de l'ordre (ulog). El blueprint demanava < 250 ms: **no es compleix, i no és un defecte**. Durant aquest temps l'EKF2 vola amb la IMU sola (aguanta 5 s, `EKF2_NOAID_TOUT`): `xy_valid` True el 100 %.

### 3.9 La porta de l'EKF2 té un forat: el salt de 3,5 m

L'EKF2 té la seva pròpia defensa: rebutja una mesura de GPS si la innovació (diferència entre el GPS i el que espera) és massa gran. Ho mesura amb el `test_ratio` ($> 1$ = rebutjada). Mesurat a l'ulog (`estimator_aid_src_gnss_pos`), les 9 mostres falses abans de l'aïllament:

| Salt | `test_ratio` | Rebutjades / fusionades | Què passa |
|---|---|---|---|
| +10 m | 4,86–4,89 | **9 / 0** | l'EKF2 es defensa sol |
| +3,5 m | 0,48–0,59 | **0 / 9** | l'EKF2 s'empassa la mentida ~290 ms: la posició es mou +0,21 m i la velocitat queda contaminada (+0,086 m/s); l'error arriba a **0,34 m** fins que la 1a visió el reinicia a 0,04 m |

Com que $\text{test\_ratio} \propto \text{innovació}^2$, la porta és a $3{,}5/\sqrt{0{,}59} = 4{,}56$ m i $10/\sqrt{4{,}87} = 4{,}53$ m: **≈ 4,5 m** (calculat). Coincideix amb el que havia llegit la pre-auditoria al codi: `EKF2_GPS_P_GATE` = 5 desviacions típiques, ≈ 4,64 m (calculat amb el soroll del GPS simulat). Que el valor desat a `parameters.bson` sigui el per defecte **no s'ha comprovat**. **Missatge:** un atacant que es queda per sota de 4,5 m passa la porta de l'EKF2; el FDIR el va parar en **0,33 s** (mesurat).

### 3.10 L'alçada: consigna relativa (§37)

Als 8 primers vols, l'alçada real de creuer va anar de **1,50 a 2,42 m** tot i que PX4 sempre creia volar a 2,0 m (mesurat). Causa: `waypoint_flyer` volava a $z_{NED} = -2{,}0$ m absoluta, i l'origen vertical de l'EKF2 (baròmetre) ja estava desplaçat a terra entre −0,37 i +0,44 m. La predicció "alçada real = 2,0 − z a terra" encerta els 8 vols amb ±0,10 m (calculat). Ara la consigna és:

$$z_{\text{consigna}} = z_{\text{terra}} - 2{,}0\ \text{m}$$

presa en el moment d'agafar el control (i si $|z_{\text{terra}}| > 1$ m, no s'enlaira). Mesurat després: **2,04 m** i **2,00 m** reals en dues simulacions diferents. Per què l'origen de l'EKF2 es desplaça a terra: **no mesurat**.

---

## 4. Tots els vols de la 5b

Ruta E (`2,4.5 -4,4.5 -4.8,-4.5 2.5,-5.5 5.5,-1.5 8.2,-1.5 5.5,-1.5 0,0`), 0,7 m/s, simulació i agent nous a cada vol. Temps de detecció segons el jutge; `cs_ev_pos` des de l'ordre 43006 a l'ulog.

| Vol | `SOSPITA` / `ALARMA` | `cs_ev_pos` T | atac → EKF2 en visió | PX4−real màx / RMS | marge obstacles | QGC màx | Veredicte |
|---|---|---|---|---|---|---|---|
| `control_sa_v1` (residu cru) | **7 falses** / 0 | — | — | 0,131 / 0,058 m | +0,80 m | 240 ms | NO passa → §36 |
| `atac_jamming` (abans del §36) | +219 / +270 ms | +365 ms | 640 ms | 0,184 / 0,097 m | +0,67 m | 228 ms | passa |
| `control_sa` | 0 / 0 | — | — | 0,135 / 0,066 m | +1,06 m | 232 ms | passa |
| `atac_step_v1` (persistència 0,30 s) | +70 / +467 ms | +336 ms | 806 ms | 0,414 / 0,113 m | +0,92 m | 236 ms | NO passa (> 0,4 s) |
| `atac_step` (+10 m N) | −29 / **+307 ms** | +312 ms | 638 ms | 0,363 / 0,143 m | +0,94 m | 240 ms | **passa** |
| `atac_rana_bullida` (0,40 m/s N) | +966 / **+1.465 ms** | +331 ms | 1.796 ms | 0,729 / 0,097 m | +1,09 m | 228 ms | **passa** |
| `atac_jamming_v2` (detector final) | +206 / **+256 ms** | +295 ms | 565 ms | 0,227 / 0,081 m | +0,82 m | 228 ms | **passa** |
| `atac_step35` (+3,5 m N) | +28 / **+327 ms** | +344 ms | 674 ms | 0,377 / 0,111 m | +0,66 m | 220 ms | **passa** |
| `control_alt` (alçada relativa) | 0 / 0 | — | — | 0,153 / 0,073 m | +1,04 m | **4.844 ms** (§38) | passa (2,04 m) |
| `control_alt2` (QGC reiniciat) | 0 / 0 | — | — | 0,158 / 0,073 m | +1,13 m | 248 ms | **passa** (2,00 m) |

Notes honestes:
- "PX4−real" a la rana és quant s'ha deixat arrossegar l'EKF2 abans de l'alarma. La desviació del dron respecte de la ruta **no s'ha mesurat** a part.
- El marge de la rana és 0,73 m d'un límit de 0,80 m.
- `SOSPITA −29 ms` vol dir que el jutge i el FDIR veuen l'inici de l'atac per camins diferents (tolerància del jutge 0,10 s, §35).
- Cada atac s'ha volat **una vegada** amb el detector final: no hi ha estadística de dispersió.

---

## 5. Què és realista i què no

- **Realista:** la idea de comparar sensors independents (és el que fan els monitors d'integritat), el test χ² sobre el residu, les regles per temps amb persistència, la seqüència "treure abans d'afegir", l'ordre 43006 de PX4 (és nativa, no un pegat) i les limitacions mesurades (horitzó retardat, porta de l'EKF2, error lent del sensor de referència).
- **Simplificat:**
  - Gazebo simula la **solució** GPS, no el senyal de ràdio. El jamming aquí és "no arriba cap missatge"; en un receptor real primer baixa la relació senyal/soroll, puja l'`eph` i es perd el fix (la regla R1_SALUT ho cobriria, però no s'ha provat amb dades reals).
  - Els *spoofings* són ideals: salt net o deriva perfectament lineal, sense soroll afegit.
  - El sensor de referència (LiDAR) no s'ataca i és fiable en aquesta zona amb estructura. En camp obert no ho seria (5a).
  - Un sol vol per atac amb el detector final; no és una campanya estadística de falsos positius (calen hores de vol per afirmar una taxa).
- **Frase honesta:** "el dron detecta per coherència un GPS que menteix o calla, en 0,26–1,5 s, i continua la missió amb el LiDAR, en simulació".

---

## 6. Paràmetres clau

**PX4 (`scripts/px4_fita5b.env`, es desen a `parameters.bson`):**

| Paràmetre | Valor | Per què |
|---|---|---|
| `SIM_GPS_USED` | 10 | GPS sa (10 satèl·lits) fins a l'atac |
| `EKF2_GPS_CTRL` | 7 | l'EKF2 fusiona el GPS (posició, alçada i velocitat) |
| `EKF2_EV_CTRL` | 9 | la visió està configurada, però no rep res fins que s'obre la porta |
| `EKF2_HGT_REF` | 0 | alçada de referència: baròmetre |
| `EKF2_GND_EFF_DZ` | 0 | sense zona morta d'efecte terra (§26) |
| `EKF2_EV_DELAY` | 0 | la visió es data a l'arribada del núvol cru |
| `EKF2_SENS_EN` | 8191 | totes les fonts; l'ordre 43006 deixa **8188** desat (§31) i aquí es restaura a cada arrencada |
| `SIM_GZ_EN_MAG` / `SENS_EN_MAGSIM` | 0 / 1 | magnetòmetre coherent amb la Terra (§15) |

**`fdir_node`:** `sigma_r` 0,15 m · `detrend_from_s` / `detrend_to_s` 6,0 / 1,5 s · `abs_limit_m` 0,75 m (1 s) · `persist_s` 0,25 s · `warmup_s` 10 s · `cmd_period_s` 0,05 s · `ack_margin_s` 0,03 s · `gps_delay_s` 0 (0,11 en un dron real) · R1 silenci 0,30 s · llindars NIS 5,99 / 8,0 / 18,42.

---

## 7. Trampes reals d'aquesta fita (DIARI)

| § | Trampa | Lliçó |
|---|---|---|
| 30 | Una mitjana d'1 s amb un *glitch* d'1 mostra donava alarma o no segons la freqüència | retallar les mostres i escriure els llindars en segons |
| 31 | `EKF2_SENS_EN` "aïllat" és 8188, no 8190 | una màscara de bits es llegeix bit a bit |
| 32 | Forat de 329 ms del GPS en engegar la pila | escalfament (`ARRENCANT` 10 s) abans de fiar-se d'un detector de silenci |
| 33 | El GPS datat 110 ms enrere | saber de quin instant és cada mesura |
| 34 | `pkill -f` es va carregar l'ordre que l'havia cridat | patrons amb el camí de l'executable |
| 35 | L'ulog subscriu tard i desa el GPS a 1 Hz; el canvi real són 0,3–0,4 s | distingir mesura / arribada / procés; refer els criteris amb xifres mesurades |
| 36 | 7 falses sospites al vol de control | calibrar el detector a la ruta real |
| 37 | Alçada real 1,50–2,42 m | consignes relatives al punt d'enlairament |
| 38 | QGC mut 4,84 s (OBERT) | l'estació de terra també es mesura; reiniciar-la abans de volar |

---

## 8. Experiments recomanats

1. **Llindar de la porta de l'EKF2:** volar salts de 4,0, 4,5 i 5,0 m i mirar a l'ulog a partir de quin l'EKF2 rebutja les mostres (predicció calculada: ~4,5 m).
2. **Deriva lenta:** `ATTACK="drift 0.10 0"` i comprovar que salta R4 (predicció calculada: ~7,8 s des de l'inici de l'atac).
3. **Falsos positius:** 5 vols de control seguits amb el detector final i comptar `SOSPITA` (ara: 0 en 3 vols).
4. **GPS a 10 Hz** (com un receptor real): repetir el salt de 10 m i comparar el temps d'alarma amb la predicció dels tests (0,300 s).
5. **Rellotge real:** posar `gps_delay_s` a 0,11 i veure quant puja el residu en un vol de control (predicció: +0,08 m a 0,7 m/s).
