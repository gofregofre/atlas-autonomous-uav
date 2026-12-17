> **Idioma:** [English](../FLIGHT_ANALYSIS_5A.md) | **Català**

# Anàlisi Profunda dels Vols de la Fita 5a (`docs/ANALISI_VOLS_5A.md`)

> **Objectiu:** Tancar amb xifres **mesurades** directament dels ulogs de PX4 (`2026-12-06/*.ulg`), els CSV de ROS 2 (`vols_fita5/*.csv`) i els logs per node (`/root/.ros/log/`) el diagnòstic dels 2 punts oberts de la Fita 5a:
> 1. **DIARI §22:** forats d'arribada de la visió vs temps de mostra (inclosa la causa exacta de `b4` i del retall de `timesync` a PX4), i proposta concreta de millores per a `ev_monitor` (sense aplicar-la encara).
> 2. **DIARI §26:** caracterització estadística del passeig del rumb inicial a terra (autocorrelació sobre 155 minuts continus, eficàcia real d'una mitjana a terra i descomposició de l'error xy dels vols).
> **Vols analitzats:** `v1`, `v2`, `v2b`, `v2c`, `b4`, `b7d` i `b7e` (més referències creuades de `b6`, `b7`, `b7c`, `15_44_35.ulg` [E1/E1b/E2'], `18_39_18.ulg` i `20_04_19.ulg`).
> **Metodologia:** anàlisi 100 % només lectura dins Docker (`pyulog 1.4.0`, `scripts/ulog_seg.py`, `scripts/ulog_yaw.py` i scripts temporals a `tmp_fita5/` esborrats en acabar).

---

## 1. Resum executiu dels veredictes

| Punt obert | Diagnòstic tancat (mesurat) | Estat real per a les Fites 5b–5c |
|---|---|---|
| **DIARI §22 — B4 (`197` i `396 ms`)** | **CAUSA TROBADA I TANCADA:** als logs `/root/.ros/log/` de B4 apareixen **5 processos ROS 2 nous (`python3_69935..70010`)** llençats cada 7,3 s entre `t = +30,2 s` i `+59,3 s`. Els dos forats de B4 (`197 ms` i `396 ms`) passen **2–4 s després de dos d'aquests processos**; durant els 120 s posteriors sense processos nous (amb `depth_points_bridge` + `mapper` + `planner_node` encesos), **0 forats > 116 ms**. **És exactament el mateix fenomen de memòria compartida Fast DDS del §25/§28**, NO la càrrega estable del `mapper`. | **Resoluble / explicat al 100 %.** En 6/6 vols nets (`v1`, `v2`, `v2b`, `v2c`, `b7d`, `b7e`) sense processos nous en vol, l'interval màxim real en vol és **110–133,5 ms** (0 forats > 150 ms). |
| **DIARI §22 — Retall de `timestamp_sample` a PX4** | **MECANISME MESURAT:** el % de mesures retallades (`timestamp_sample == timestamp`, del 0 % al 100 % entre vols) s'explica directament per `timesync_status.estimated_offset − observed_offset`. Quan aquest error supera la latència de la cadena (`~7 ms`), la marca convertida cau al futur de PX4 i `ucdr/msg.h.em` la retalla a l'hora d'**arribada** (93–100 % a `v2`, `v2b`, `v2c`, `b7e`). | **Cal mesurar l'interval d'ARRIBADA a `ev_monitor`** i separar les estadístiques del tram armat (per no contaminar `RESUM TOTAL` amb el forat de `~200 ms` que provoca `gz model -p` 5,6 s després d'aterrar). |
| **DIARI §26 — Passeig del rumb inicial a terra** | **CARACTERITZAT SOBRE 10.547 s (9 sessions, 155 min continus):** passeig aleatori lent del filtre de biaixos del magnetòmetre a terra: mitjana `+0,29°`, $\sigma = 0{,}44^\circ$, RMS `0,52°`, rang `[−1,99°, +1,69°]`, amb **temps d'autocorrelació $\tau \approx 6\text{ min}$** (`r(60 s) = 0,700`, `r(300 s) = 0,542`). | **Refutada la mitjana estàtica curta:** fer mitjana 60–120 s a terra només redueix l'RMS del rumb en un **4–6 %** (`0,504° → 0,484°/0,474°`). En vol real (i a **Fita 5b**!), el remei genuí és alinear el rumb amb GPS/moviment abans de perdre'l, o assumir-ho com a límit físic de la brúixola (±1°). |

---

## 2. Diagnòstic complet del §22: Forats d'arribada vs mostra, B4 i retall de `timesync`

### 2.1 Taula mestra dels 7 casos (`v1`, `v2`, `v2b`, `v2c`, `b4`, `b7d`, `b7e`) — totes les xifres MESURADES

| Cas | Fitxer ulog / log | Tram armat (s) | CSV finestra `[esc−5s..ATERRAT]` arribada / mostra màx | Ulog PX4 `[armat±5s]` arribada / mostra màx | EKF2 entre fusions màx (`armat`) | Retall PX4 (`ts_smp==ts`) | `timesync` `(est−obs)` p50 (ms) | Forat post-aterratge CSV (`gz model -p`) |
|---|---|---|---|---|---|---|---|---|
| **`v1`** | `23_37_00.ulg` | 39,6 s | **109,9** / 110,2 ms | **110,2** / 110,2 ms | 112,0 ms | **0,0 %** | **−0,43 ms** | 192,8 ms (`+5,94 s` post-`ATERRAT`) |
| **`v2`** | `23_41_28.ulg` | 113,6 s | **123,8** / 121,5 ms | **112,0** / 112,3 ms | 112,0 ms | **97,1 %** | **+25,96 ms** | 196,5 ms (`+5,87 s` post-`ATERRAT`) |
| **`v2b`** | `23_47_50.ulg` | 113,2 s | **121,7** / 112,8 ms | **116,0** / 116,0 ms | 120,0 ms | **100,0 %** | **+31,82 ms** | 197,7 ms (`+6,02 s` post-`ATERRAT`) |
| **`v2c`** | `23_53_16.ulg` | 113,4 s | **123,0** / 114,4 ms | **120,0** / 119,4 ms | 124,0 ms | **93,1 %** *(71,4 % tot)* | **+9,81 ms** | 202,2 ms (`+5,61 s` post-`ATERRAT`) |
| **`b7d`** | `22_00_20.ulg` | 35,2 s | **125,2** / 126,3 ms | **124,0** / 124,0 ms | 120,0 ms | **85,2 %** *(63,5 % tot)* | **+0,01 ms** *(+31,9 en clip)* | 205,6 ms (`+5,64 s` post-`ATERRAT`) |
| **`b7e`** | `22_21_21.ulg` | 43,5 s | **133,5** / 121,2 ms | **116,0** / 116,0 ms | 120,0 ms | **100,0 %** | **+74,88 ms** | 203,9 ms (`+5,63 s` post-`ATERRAT`) |
| **`b4`** | `/root/.ros/log/*6966*` *(desarmat, sense ulog)* | 0 s *(180 s a terra)* | **197 ms** (t=30–40 s) i **396 ms** (t=50–60 s); **≤ 116 ms** en t=60–180 s | *N/A (no armat)* | *N/A* | *N/A* | *N/A* | *N/A* |

*Referències històriques (amb processos nous en vol, mesurades amb el mateix script):*
- `b7` (`17_19_15.ulg`): `clip = 0,3 %` (`timesync p50 = +3,16 ms`), `dt_arr_max = 344,0 ms` vs `dt_smp_max = 199,4 ms` (EKF2 fusionà a 200 ms perquè NO va retallar!).
- `b7c` (`18_10_17.ulg`): `clip = 56,1 %` (`timesync med_err(clip) = +12,93 ms`), `dt_arr_max = 368,0 ms` i `dt_smp_max = 368,0 ms` (EKF2 va estar 372 ms sense fusionar).
- `E1/E1b/E2'` (`15_44_35.ulg`, 31 min a terra): `clip = 54,6 %`, únic forat a l'arrencada `376,0 ms` (`dt_smp_max = 372,5 ms`).

### 2.2 Reconstrucció forense de `b4` (tancament definitiu de la incògnita del §22)
Als fitxers originals de `/root/.ros/log/` de la prova `b4` (2026-12-06 `09:35:01 UTC`, PIDs `69660`–`69673`, sense ulog perquè el dron estava desarmat i PX4 només obre ulog en armar) hi ha la prova directa del que va passar:

1. **Cinc processos Python ROS 2 nous van néixer durant la finestra `t = +30 s .. +60 s` de B4**, exactament cada `7,3 s` (ordres de diagnòstic CLI com `ros2 topic hz` executades durant la prova):
   - `python3_69935_1796549731252.log` (`t = +30,2 s`)
   - `python3_69954_1796549738465.log` (`t = +37,4 s`)
   - `python3_69973_1796549745745.log` (`t = +44,7 s`)
   - `python3_69992_1796549753036.log` (`t = +52,0 s`)
   - `python3_70010_1796549760305.log` (`t = +59,3 s`)
2. **Forat #1 (`197 ms`, finestra `t = 30..40 s`):**
   - `2,4–4,4 s` després de néixer `python3_69935` (`+30,2 s`), `odom_monitor` (`69665`) registra un salt sobtat de la latència de KISS-ICP de **`7,0 ms → 308,9 ms`** (entre `1796549733,63` i `1796549735,63`).
   - `ev_publisher` (`69667`) descarta **1 mostra** per vella (`> 300 ms`: `descartats: vells 1`) i envia la següent amb **209 ms** de retard (`9,8 Hz`). `ev_monitor` (`69668`) compta `99 mesures` i `interval màx 197 ms`.
3. **Forat #2 (`396 ms`, finestra `t = 50..60 s`):**
   - `2,6–4,6 s` després de néixer `python3_69992` (`+52,0 s`), `odom_monitor` registra 2 núvols vells descartats (`n`: `523 → 541`, `omesos: 1 → 3 velles`), mentre `ground_filter` (`69662`, `10,0 Hz`, màx `3,1 ms`), `lidar_stabilizer` (`69663`, `10,0 Hz`, màx `6,7 ms`) i `ev_publisher` (`10,0 Hz`, `0 vells`, latència màx **`16 ms`**) processen els 100 núvols sense retards interns!
   - **Per què `ev_monitor` va marcar `100 mesures (10,0 Hz), interval màx 396 ms`?** Perquè l'encallament va ser **abans de `ground_filter` (`lidar3d_bridge` per memòria compartida Fast DDS)**, que va retenir 3 núvols ~300 ms i els va alliberar en ràfega: `ev_publisher` va posar `t_sample_us` = hora d'arribada tardana del núvol cru (per això la seva latència interna va ser ≤ 16 ms), però el salt entre mostres va ser de **396 ms** (idèntic al cas `b7c` del DIARI §25!).
4. **Règim estable (`t = 60..180 s`, 120 s sense cap procés nou, amb `depth_points_bridge` + `mapper` + `planner_node` encesos):**
   - `ev_monitor` en 12 finestres consecutives: `108, 109, 104, 115, 106, 104, 116, 106, 103, 111 ms` (**0 forats > 116 ms**).
- **Conclusió definitiva de B4 (§22):** els forats de B4 (`197` i `396 ms`) **no eren causats per la càrrega contínua del `mapper`**, sinó pels **5 participants DDS nous** llençats entre `t = 30 s` i `t = 60 s` (2 encallaments de 5 arrencades, coherent amb la causa de memòria compartida Fast DDS demostrada al §25!).

### 2.3 Per què canvia el % de retall de `timestamp_sample` entre vols (0 % vs 100 %)
Creuant `vehicle_visual_odometry` amb `timesync_status` dins els 10 ulogs:
- `ev_publisher` envia `timestamp_sample` amb una latència típica de **`p50 = 6,7–7,2 ms`** (`p95 = 8,4–9,6 ms`) respecte del moment d'enviament.
- El client uXRCE de PX4 (`ucdr/msg.h.em:167-169`) converteix `t_px4 = min(t_ros − estimated_offset, now_px4)`. Per tant, la mostra es retalla a `now_px4` (hora d'arribada) exactament quan **`estimated_offset − observed_offset > latència_cadena (~7 ms)`**!
- **Comprovat sobre 10 ulogs:**
  - `v1` (`est−obs p50 = −0,43 ms`) → **0,0 % retallades** (`delay p50 = 5,5 ms`).
  - `b7` (`est−obs p50 = +3,16 ms`) → **0,3 % retallades** (per això el forat d'arribada de 344 ms va ser vist per l'EKF2 com 200 ms!).
  - `v2c` (`+9,81 ms`), `v2` (`+25,96 ms`), `v2b` (`+31,82 ms`), `b7e` (`+74,88 ms`) → **93,1 % a 100,0 % retallades** (`delay p50 = 0,0 ms`), de manera que l'EKF2 veu **exactament l'interval d'arribada**.
- **Motiu físic de la deriva de `timesync`:** en *lockstep* amb Gazebo (`RTF ≈ 0,99` o micro-pauses), el rellotge de PX4 queda endarrerit respecte del rellotge del host (`system_clock` de ROS) i el filtre `timesync` arrossega un desfasament positiu acumulat entre vols d'una mateixa sessió (`v1`: −0,43 ms → `v2`: +25,96 ms → `v2b`: +31,82 ms; `b7d`: +0,01 ms → `b7e`: +74,88 ms).

### 2.4 Artefacte sistemàtic post-aterratge (`6/6` vols)
En **tots 6 vols** (`v1`, `v2`, `v2b`, `v2c`, `b7d`, `b7e`), `ev_monitor` imprimia al final `RESUM TOTAL: interval màx 197–205 ms`, donant la falsa impressió d'un forat de ~200 ms en vol. L'anàlisi temporal exacta demostra que:
- Durant tot el vol (`[ESCALFAMENT − 5 s .. ATERRAT]`): màxim **109,9–133,5 ms** (0 forats > 134 ms!).
- L'únic salt de **`192,8–205,6 ms`** passa sistemàticament **`+5,61 s` a `+6,02 s` DESPRÉS de `-> ATERRAT`** (dron ja desarmat a terra), coincidint exactament amb `sleep 5; gz model -m x500_lidar3d_0 -p` de `vol_sense_gps.sh:101-102` i `vol_nav_sense_gps.sh`!

---

## 3. Proposta concreta de canvis per a `ev_monitor` (sense aplicar encara)

A partir de les 4 troballes del §2, aquests són els canvis mínims i quirúrgics proposats per a `drone_slam_nav/ev_monitor.py` i `drone_slam_nav/ev_check.py` (mantenint 100 % la compatibilitat amb els scripts actuals):

1. **Mesurar i reportar l'interval d'ARRIBADA real (`gap_arr_max`) com a mètrica principal de seguretat:**
   - A `EvMonitor.__init__`: afegir `self.t_ara_ant = None`.
   - A `_on_ev`: calcular tres intervals en ms:
     - `dt_smp = (t - self.t_ev_ant) / 1000.0` (mostra)
     - `dt_env = (t_env - self.t_env_ant) / 1000.0` (enviament `ev_publisher`)
     - **`dt_arr = (ara - self.t_ara_ant) / 1000.0`** (arribada real per DDS a `ev_monitor`)
   - Guardar `gap_arr_max` a `_stats_buides()` i comptar `n_gap_150`, `n_gap_200`, `n_gap_300` sobre `max(dt_arr, dt_env, dt_smp)`.
   - Al log de cada 10 s (`_text`), mostrar explícitament `interval màx arr {gap_arr_max:.0f} ms (env {gap_env_max:.0f}, mostra {gap_max:.0f})` i emetre `self.get_logger().warn(...)` a l'instant si `dt_arr > 200.0` ms amb el dron armat!
2. **Separar estadístiques `ARMAT` vs `TOTAL` (eliminar la contaminació d'arrencada i de `gz model -p`):**
   - Subscriure `/fmu/out/vehicle_status_v4` (`VehicleStatus`, QoS PX4) a `EvMonitor` per seguir `self.armat = (msg.arming_state == VehicleStatus.ARMING_STATE_ARMED)`.
   - Afegir un acumulador `self.armat_st = self._stats_buides()` que només acumula quan `self.armat` és `True` (reiniciant `t_ev_ant_arm` / `t_ara_ant_arm` en canviar d'armat per no comptar la pausa a terra com un forat!).
   - Al `finally` (`resum()`), imprimir dues línies netes:
     - `RESUM TOTAL: ...` (format existent, sense trencar cap `grep` actual)
     - `RESUM ARMAT: ...` (el veredicte net de vol, lliure del forat de +5,6 s post-aterratge!).
3. **Ampliar el CSV amb `t_env_us` i `armat` (retrocompatible al final de la fila):**
   - Capçalera nova: `t_sample_us,arribada_us,ev_n,...,cs_ev_pos,cs_ev_yaw,cs_gnss_pos,t_env_us,armat`.
   - *Important per a `vol_sense_gps.sh:57`!* Atenció: `vol_sense_gps.sh:57` llegeix els 3 flags amb `awk -F, '{print $(NF-2), $(NF-1), $NF}'`! Per tant, per no trencar `vol_sense_gps.sh` ni `vol_nav_sense_gps.sh`, **les 3 últimes columnes han de continuar sent `cs_ev_pos,cs_ev_yaw,cs_gnss_pos`** (inserir `t_env_us,armat` *abans* o adaptar `vol_sense_gps.sh` al mateix commit!). Aquest detall descobert evita una regressió immediata.
4. **Interpolació angular a `ev_check.py` (reduir l'exageració de yaw en girs, DIARI §27):**
   - Afegir a `ev_check.py` la funció pura `interp_angle_at(times, angles, t)` (interpolació lineal usant `angle_diff(a1, a0)`), substituir `self.ekf_yaw[k]` per `interp_angle_at(self.ekf_t, self.ekf_yaw, t)` a `ev_monitor.py:162`, i cobrir-ho amb 4–5 tests nous a `test/test_ev_check.py`.

---

## 4. Diagnòstic complet del §26: Passeig del rumb inicial a terra i descomposició d'error

### 4.1 Caracterització del passeig aleatori del rumb a terra (10.547 s mesurats)
S'han analitzat **9 sessions pre-EV (només magnetòmetre, dron quiet a terra, descartant els primers 15 s d'alineació d'arrencada)** dins `2026-12-06/*.ulg`, totalitzant **10.547 s (2,93 hores)**, incloent dues sessions estacionàries contínues consecutives (`18_39_18.ulg` + `20_04_19.ulg` = **9.295 s = 154,9 minuts**):

| Sessió pre-EV (només mag) | Durada útil | Mitjana (NED) | $\sigma$ | RMS | Mín / Màx | Percentils p5 / p95 |
|---|---|---|---|---|---|---|
| `demo` (`08_49_28.ulg`) | 241 s | −0,16° | 0,39° | 0,43° | −0,88° / +0,75° | −0,82° / +0,44° |
| `b6` (`17_01_27.ulg`) | 105 s | −0,26° | 0,14° | 0,29° | −0,60° / +0,02° | −0,50° / −0,06° |
| `b7c` (`18_10_17.ulg`) | 197 s | **−1,14°** | 0,49° | **1,24°** | **−1,99°** / +0,16° | −1,76° / −0,04° |
| `18_39_18.ulg` (85 min) | 5.086 s | +0,42° | 0,45° | 0,62° | −0,84° / **+1,69°** | −0,33° / +1,05° |
| `20_04_19.ulg` (70 min) | 4.209 s | +0,22° | 0,23° | 0,32° | −0,51° / +0,96° | −0,18° / +0,57° |
| `b7d` (`22_00_20.ulg`) | 510 s | +0,30° | 0,27° | 0,41° | −0,37° / +1,58° | −0,10° / +0,74° |
| `23_18_54.ulg` (terra) | 100 s | +0,68° | 0,20° | 0,71° | +0,21° / +1,03° | +0,33° / +0,95° |
| `v1` (`23_37_00.ulg`) | 53 s | +0,61° | 0,16° | 0,63° | +0,32° / +0,89° | +0,38° / +0,85° |
| `v2c` (`23_53_16.ulg`) | 46 s | +0,04° | 0,11° | 0,12° | −0,26° / +0,27° | −0,13° / +0,20° |
| **TOTAL (9 sessions)** | **10.547 s** | **+0,29°** | **0,44°** | **0,52°** | **−1,99° / +1,69°** | — |

### 4.2 Autocorrelació temporal i prova empírica de la mitjana a terra (sobre 154,9 min continus)
A partir de la sèrie contínua de 9.295 s a 1 Hz (`18_39_18` + `20_04_19`), hem mesurat directament la funció d'autocorrelació i l'efecte d'una finestra de mitjana mòbil $W$ abans d'ancorar:

| Retard $\Delta t$ | Autocorrelació $r(\Delta t)$ | Finestra mitjana $W$ | $\sigma$ resultant | RMS resultant | Màx $|e|$ | $P(|e| > 1{,}0^\circ)$ |
|---|---|---|---|---|---|---|
| 10 s | **+0,915** | 1 s (instantani) | 0,381° | **0,504°** | 1,69° | 4,7 % |
| 30 s | **+0,799** | 30 s | 0,366° | 0,492° (−2,4 %) | 1,35° | 3,4 % |
| 60 s | **+0,700** | **60 s** | 0,354° | **0,484° (−4,0 %)** | 1,23° | 2,7 % |
| 120 s | **+0,683** | **120 s** | 0,340° | **0,474° (−6,0 %)** | 1,14° | 1,7 % |
| 300 s (5 min) | **+0,542** | 300 s (5 min) | 0,320° | 0,460° (−8,7 %) | 1,03° | 1,2 % |
| 600 s (10 min) | +0,314 | 600 s (10 min) | 0,295° | 0,440° (−12,7 %) | 0,99° | 0,0 % |
| 900 s (15 min) | +0,088 | — | — | — | — | — |

- **Diagnòstic físic tancat:** la constant de correlació és **$\tau \approx 5\text{–}6\text{ minuts}$** ($r(300\text{ s}) = 0{,}54$). No és soroll blanc d'alta freqüència, sinó el **passeig aleatori lent dels estats de biaix magnètic de l'EKF2** quan el dron és quiet a terra (sense girs ni moviment, el biaix 3D del magnetòmetre i el rumb són dèbilment observables i intercanvien error lentament).
- **Lliçó quantitativa:** la proposta d'esperar i fer mitjana 1–2 min a terra (citada al DIARI §26 com a possible solució) **no resol el problema**: només retalla l'RMS un **4–6 %** (caldrien > 10 min quiets per baixar del llindar d'1°!).

### 4.3 Descomposició exacta de l'error horitzontal dels 6 vols (`v1`, `v2`, `v2b`, `v2c`, `b7d`, `b7e`)
Per separar l'efecte del rumb inicial (`dyaw_0` en ancorar `ev_publisher`) de la deriva pròpia de KISS-ICP (`odom_monitor`), hem ajustat la rotació 2D òptima (Procrustes) entre la trajectòria de PX4 i la realitat (`vig_*.csv`):

| Vol | Dist. màx origen | `dyaw_NED` armat inici / mitjà | `odom_monitor` (KISS) xy màx / RMS; `eyaw` mín..màx | `vigilant` real xy màx / RMS | Gir Procrustes PX4→GT (NED) | `vigilant` **sense gir fix** xy màx / RMS | % atribuïble al gir (màx / RMS) |
|---|---|---|---|---|---|---|---|
| **`v1`** | 3,06 m | +0,49° / +0,56° | 0,107 / 0,045 m; −0,70°..+0,85° | **0,149 / 0,060 m** | +1,02° | 0,135 / 0,055 m | 10 % / 9 % |
| **`v2`** | 8,55 m | **+0,30°** / +0,72° | 0,284 / 0,092 m; **−1,86°**..+0,49° | **0,369 / 0,124 m** ❌ | **+1,04°** | **0,268 / 0,088 m** ✅ | **27 % / 30 %** |
| **`v2b`** | 8,49 m | **+0,56°** / +0,75° | 0,240 / 0,074 m; **−1,55°**..+0,64° | **0,315 / 0,116 m** ❌ | **+1,04°** | **0,213 / 0,076 m** ✅ | **32 % / 35 %** |
| **`v2c`** | 8,50 m | **−0,06°** / +0,14° | 0,248 / 0,081 m; **−1,60°**..+0,58° | **0,235 / 0,083 m** ✅ | **+0,32°** | 0,203 / 0,078 m | 13 % / 5 % |
| **`b7d`** | 9,86 m | +0,43° / +0,43° | 0,099 / 0,049 m; −1,43°..+0,92° | **0,162 / 0,092 m** ✅ | +0,66° | **0,083 / 0,044 m** | **49 % / 52 %** |
| **`b7e`** | 9,99 m | +0,04° / −0,07° | 0,171 / 0,074 m; −0,74°..+1,02° | **0,194 / 0,082 m** ✅ | **−0,01°** | 0,195 / 0,082 m | 0 % / 0 % |

**Què demostra aquesta taula (tancant el diagnòstic del §26):**
1. **A `v2`, `v2b` i `v2c`, KISS-ICP s'ha comportat gairebé idènticament** (`odom_monitor` RMS `0,074–0,092 m`, `eyaw` al tram sud `−1,55° a −1,86°`, el petit biaix local residual dels arbres llunyans).
2. **La diferència entre fallar (`v2` 0,369 m, `v2b` 0,315 m) i passar amb marge (`v2c` 0,235 m) és purament la suma del signe del rumb inicial (`+0,30°` / `+0,56°` NED) amb el biaix de yaw de KISS-ICP al tram sud** (gir net `+1,04°` a `v2`/`v2b` vs `+0,32°` a `v2c`). En treure aquest gir fix d'1,04°, tant `v2` (`0,268 / 0,088 m`) com `v2b` (`0,213 / 0,076 m`) compleixen folgadament el criteri `≤ 0,30 / 0,10 m`!
3. **Implicació per a Fita 5b i 5c:**
   - A **Fita 5b**, el dron arrenca **amb GPS sa**: el moviment inicial amb GPS refina el rumb abans de l'atac, reduint aquest efecte (i com que el residu GPS−LiDAR s'ancora a terra, convé monitorar el gir a `fdir_monitor`).
   - A **Fita 5c** (vols sense GPS), aquesta dispersió d'uns `±0,5°` RMS (`±1,0°` p95) és una **limitació física real i honesta** de l'alineació per brúixola a terra (en un dron real és d'1–3°); no s'ha de fer cap trampa amb `/ground_truth`, i el marge d'inflat 3D (`R_xy = 0,90 m`) + el `vigilant` (`1,0 m`) cobreixen amb escreix aquest `0,15–0,25 m` a 10 m de distància.
