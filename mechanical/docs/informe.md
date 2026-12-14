---
title: "ATLAS · Lil-Hopper — Diagnòstic, redisseny i conversió a dron autònom"
subtitle: "Programa d'Integració de Nous Membres · Entrega individual (tasques F1, F2, 4.1, 4.2, 4.3 i integració amb el treball opcional de GNC)"
author: "Jofre Lázaro"
date: "14 de desembre de 2026"
lang: ca
---

# Resum

El Lil-Hopper és un quadricòpter de 4″ construït sobre una sola placa de fibra de carboni (CF) de 3,3 mm amb els braços integrats. Munta una **Pixhawk 4**, un ESC 4-en-1 DShot600 i quatre motors Flywoo NIN 1404 II 2750 KV.

A les notes inicials, el motor posterior esquerre (C) no girava. Quan el vaig provar personalment al taller, **el motor C va girar correctament al seu propi canal**: tots quatre motors i l'ESC funcionen, igual que la IMU, el baròmetre i la brúixola.

**La meva proposta és convertir-lo en un dron AUTÒNOM** per a interiors, equipat amb un LiDAR 2D de 360° (LDROBOT LD19), SLAM sobre ROS 2 i el firmware **PX4**, que fusiona l'odometria externa amb la IMU dins del seu estimador EKF2. He decidit reutilitzar la Pixhawk 4 perquè és l'opció més coherent amb el maquinari existent: **Betaflight no té cap target per a la Pixhawk 4**, mentre que PX4 la suporta oficialment, integra ROS 2 de manera nativa i connecta directament amb el meu treball opcional de GNC.

| Resultat clau | Valor |
|---|---|
| Massa al vol estimada | **346 g** (T/W = **2,10**) |
| Autonomia en vol estacionari | **≈ 3,6 min** (bateria 4S 650 mAh) |
| Cost de compra | **186,83 €** + 2 línies PENDENT (BEC i ferreteria) |
| Conjunt mecànic dissenyat (4.1) | 3 peces en PETG (52,4 g, 1,47 € de filament), FS = 20,5 a 20 g |
| Braç real a l'empenta màxima × FS 2 (4.2) | δ extrem **0,576 mm**, σ **17,95 MPa**, FS ≈ **34**; mètode validat amb Ansys (FEM vs analític **+0,2 %**) |
| Firmware (4.3) | **PX4** (QGroundControl), EKF2 amb odometria externa via uXRCE-DDS |
| Treball opcional de GNC (secció 5) | Pila ROS 2 + PX4 + Gazebo (`6b80377`): **8,3 cm RMS** sense GPS (5a), FDIR **0,57–1,80 s** contra 4 atacs (5b), navegació 3D (5c) i **−77 %** fantasmes en fum amb radar 77 GHz (5d) |

## El meu rol com a arquitecte i l'ús transparent d'eines d'IA

Vull deixar molt clar des del principi quin ha estat el meu paper en aquest projecte i com he treballat cada bloc. El meu rol ha estat el d'**arquitecte de sistemes**: jo he definit la direcció tècnica global (convertir el Lil-Hopper en una plataforma autònoma que lligués hardware, mecànica, càlcul estructural i GNC), he fixat els requisits, les restriccions físiques, les hipòtesis de disseny, l'arquitectura de programari i, sobretot, els **criteris d'acceptació i validació independent** per no donar mai res per bo a cegues.

Per accelerar la implementació i l'automatització —en Python, en la macro VBA de SolidWorks (4.1), en els scripts d'Ansys Mechanical (4.2) i en l'escalat del meu prototip inicial de GNC a nodes ROS 2 en temps real (secció 5)— **he fet servir IA com a eina de suport tècnic i programació**, exactament com en un equip d'enginyeria es delega la codificació repetitiva mentre l'arquitecte dirigeix el disseny i audita cada entrega.

Això m'ha obligat a ser encara més exigent amb la verificació:

- **Traçabilitat total:** totes les decisions, fonts (amb URL i data de consulta), hipòtesis i càlculs estan registrats i automatitzats; cap número clau d'aquest informe està escrit a mà sense un script que el generi o una font verificada. Tot el que no té font queda marcat explícitament com a **HIPÒTESI**, i el que encara no he pogut comprovar físicament, com a **PENDENT**.
- **Verificació automatitzada:** els càlculs de propulsió, estructura, BOM, CAD i coherència d'aquest mateix informe passen **177 tests** automàtics (`pytest`), incloent-hi tests adversaris (F = 0, linealitat, δ ∝ L³, entrades no vàlides i sensibilitat ±10 %). A la pila de GNC (`drone_slam_nav`), el paquet compta amb **610 tests unitaris** en verd i **63 entrades** documentades al `DIARI_ERRORS.md`.
- **Entrega completa:** a més d'aquest informe, lliuro la presentació interactiva offline (`01_INFORME_I_PRESENTACIO/presentacio_web/index.html`), els fitxers CAD/SolidWorks (`02_MECANICA_CAD_I_BOM/`), el projecte i els scripts d'Ansys (`03_FEM_ANSYS/`), el dossier, vídeos i logs de GNC (`04_GNC_SLAM_NAV/`) i els dos repositoris de codi (`05_REPOSITORIS_CODI/`).

# F1 — Reverse engineering i diagnòstic

## Inventari i estat

He reconstruït l'estat del dron a partir de les notes de taller (`02_MECANICA_CAD_I_BOM/notes_taller/diagnosi_notes.md`), la inspecció física que vaig fer al taller el 10 de desembre, la lectura amb QGroundControl i la documentació oficial dels fabricants.

| Component | Identificació | Estat observat | La meva decisió |
|---|---|---|---|
| Controladora de vol (FC) | Holybro **Pixhawk 4** (FMUv5, STM32F765; descatalogada però suportada per PX4) | IMU, baròmetre i brúixola detectats i funcionant a QGC | **Reutilitzar** |
| ESC | 4-en-1 **DShot600**, model no identificat | Els 4 canals mouen motor (verificat al taller) | **Reutilitzar** |
| Motors | Flywoo **NIN 1404 II 2750 KV** ×4 | A, B i D funcionen. C no girava al primer test, però **gira al seu canal** a la meva prova de taller | **Reutilitzar els 4** (+1 de recanvi) |
| Hèlixs | Gemfan **4024** bipala ×4 | Petits cops, però utilitzables per a proves | Reutilitzar per a proves; canviar abans de volar (preu PENDENT) |
| Receptor RC | Antena connectada a la FC (port 4 TBS / 5 ELRS) | Pendent de vincular amb l'emissora | Reutilitzar (pilot de seguretat) |
| Càmera | «FX nano 46» (antena de càmera, sense VTX explícit) | No provada | **Retirar**: no aporta res a l'autonomia i estalvia massa |
| GPS | No en té (port GPS1 lliure a la FC) | — | No cal a interior; opcional a l'exterior |
| Mòdul de potència (PM) | No en té: la FC va connectada directament a l'ESC | — | **Afegir un PM** (veure més avall) |
| Frame | Placa de CF d'una peça, **3,3 mm** (mesurat), braços de 10,25 mm inclosos (`mides_dron.jpg`); 25,9 g calculats | Visualment correcte | Reutilitzar |

**Hi falta algun component crític? Sí: l'alimentació de la FC.** Segons la documentació de PX4 (F-PX4HW), la Pixhawk 4 només s'alimenta per POWER1/POWER2 o per USB; el rail de servos **no** l'alimenta. Sense mòdul de potència la controladora no s'engega amb bateria i tampoc pot llegir tensió ni corrent, imprescindibles per als *failsafes* de bateria. Per això hi incorporo un **Holybro PM06 V2**. Molt probablement les proves prèvies del taller s'havien fet amb la FC alimentada per USB.

## Diagnòstic d'avaries: motor C

**Observació inicial:** al primer test de motors (un a un), el motor posterior esquerre (C) no girava, mentre que els altres tres sí. A les connexions físiques hi havia **els pins 3 i 4 creuats** entre la Pixhawk i l'ESC (Pixhawk 3 → ESC 4, Pixhawk 4 → ESC 3), i les notes apuntaven un **cable negre desconnectat** «per verificar».

**El meu raonament:** en configuració Quad X de PX4/ArduPilot, el motor posterior esquerre correspon al **motor 2**. Per tant, el creuament 3↔4 tot sol no explicava per què fallava el motor C (HIPÒTESI). Les causes possibles eren el motor, el canal de l'ESC o bé una fallada de connexió/configuració. Per descartar-les amb ordre vaig plantejar aquest protocol d'intercanvi, sense hèlixs:

| Pas | Si falla… | Conclusió |
|---|---|---|
| 1. Inspecció visual, girar a mà i mesurar resistència entre fases | Fase oberta o fregament | Motor avariat |
| 2. Provar el motor C al seu canal i a un canal bo | No gira enlloc | Motor avariat |
| 3. Connectar un motor bo al canal C | No gira | Canal de l'ESC o sortida de la FC |
| 4. Test de motors de QGC: mapatge, sortides AUX 1-4 (DShot, F-PX4HW) i creuament 3↔4 | Ordre incorrecte | Configuració o cablejat |

**Resultat verificat al taller (10-12-2026): el motor C gira connectat al seu propi canal.** Tant el motor com l'ESC són bons i **no cal comprar cap motor per substituir-lo** (només n'incloc un al BOM com a recanvi per risc d'estoc).

La fallada inicial va ser, per tant, de **connexió o configuració**. No he pogut aïllar quina n'era la causa exacta (HIPÒTESI), però els dos sospitosos principals són el cable negre desconnectat de les notes i el mapatge emprat al test anterior.

**Llista de comprovació obligatòria abans de volar:**

- assegurar mecànicament tots els connectors;
- desfer el creuament 3↔4 entre FC i ESC;
- moure els motors a les sortides AUX 1-4 (necessàries per a DShot a la Pixhawk 4);
- repetir el test de motors a QGroundControl comprovant ordre i sentit de gir.

## Avaluació de reutilització i opcions de millora

- **Reutilitzable:** Pixhawk 4, ESC, els 4 motors, el frame, el receptor RC i les hèlixs (només per a proves a banc).
- **A retirar:** la càmera FPV analògica, que no suma res a un dron autònom amb LiDAR.
- **Incoherències detectades a les notes originals** (les documento en lloc d'inventar-ne el significat): «Chivy» i «ArduDec» no els he pogut identificar amb seguretat (podrien referir-se a PX4 i Mission Planner?); «Dreta superior» apareix repetit als motors A i D; i la frase «Detecta pitch, yaw ni roll» és ambigua. Són punts que convé tornar a comprovar amb el dron al banc.
- **Palanca principal de millora:** a més d'afegir el mòdul de potència i passar els motors a AUX 1-4, el punt on més pes es pot retallar és la controladora: **Pixhawk 4 + PM06 sumen 55 g (16 % del dron)**. A mitjà termini, passar a una FC de format 20 × 20 compatible amb PX4 donaria molt més aire en T/W i autonomia (massa PENDENT de font).

# F2 — Redisseny, arquitectura i pressupost

## Funcionalitat escollida: dron autònom

Les dues alternatives de l'enunciat empenyen el disseny en direccions oposades: un dron *freestyle* busca una relació empenta/pes molt alta i aguantar cops durs, mentre que un dron autònom prioritza l'estabilitat, els sensors i la integració de software. He escollit l'opció **autònoma** per tres raons molt concretes:

1. **Aprofito el maquinari que ja hi ha.** Betaflight, el firmware natural de *freestyle*, no té target per a la Pixhawk 4 (F-BF). Fer un dron *freestyle* m'hauria obligat a llençar la controladora actual; fer-lo autònom treu suc exactament d'allò per al qual va néixer la Pixhawk 4.
2. **La Pixhawk 4 ja porta els sensors base** d'un autopilot (IMU redundant, baròmetre i brúixola). Només em falta afegir-hi una font de posició per a interiors.
3. **Coherència directa amb el meu treball opcional de GNC (secció 5).** Així el dron físic comparteix el mateix ecosistema (PX4 + uXRCE-DDS + ROS 2) que he desenvolupat i validat en simulació. Això sí, mantinc una distinció totalment honesta de plataformes: a la simulació SITL volo un `x500` (~2 kg) amb LiDAR 3D `16×360`, mentre que el Lil-Hopper físic (346 g) porta un LiDAR 2D (LD19); per tant, portar-lo a aquest hardware implica treballar en 2D compensat en inclinació o bé escalar la plataforma física per a navegació 3D completa.

## Arquitectura del sistema

```
 LD19 (LiDAR 2D 360°, UART 230400, 10 Hz)
        │ UART
        ▼
 Raspberry Pi Zero 2 W ── WiFi ──► PC de terra: SLAM (ROS 2)
        │  ▲                              │ odometria (pose)
        │  └──────────────────────────────┘
        │ UART (uXRCE-DDS)  /fmu/in/vehicle_visual_odometry
        ▼
 Pixhawk 4 · PX4 · EKF2 (IMU + baròmetre + odometria externa)
        │ DShot600 (AUX 1-4)
        ▼
 ESC 4-en-1 ──► 4 × NIN 1404 2750 KV + Gemfan 4024
 Bateria 4S 650 mAh ──► PM06 (5 V + mesura V/I a la FC) · BEC 5 V (Pi + LiDAR)
 Receptor RC ──► FC (pilot de seguretat, canvi de mode i parada)
```

La Raspberry Pi Zero 2 W només té **512 MB de RAM**, massa justa per córrer un SLAM complet a bord amb comoditat. Per això plantejo que la Pi actuï de pont lleuger (llegint el LiDAR i enviant els escanejos per WiFi) i que el SLAM s'executi **al PC de terra**. El risc evident d'aquesta arquitectura és la latència del WiFi: es compensa amb el paràmetre `EKF2_EV_DELAY` de PX4, però caldrà mesurar-la experimentalment abans de volar (DECISIÓ PENDENT). Per a la comunicació ROS 2 ↔ PX4 faig servir el pont natiu **uXRCE-DDS** documentat per PX4 (F-PX4).

## Selecció de hardware

| Component nou | Per què l'he triat |
|---|---|
| **LiDAR LDROBOT LD19** | 360°, 10 Hz, 47 g, 5 V / 180 mA, UART (F-LD19) i suport ROS 1/2 al kit. És el sensor de posició principal per a interiors sense GPS |
| **Raspberry Pi Zero 2 W** | El computador d'acompanyament més lleuger viable (≤ 12 g): llegeix l'LD19 i gestiona l'enllaç uXRCE-DDS |
| **Holybro PM06 V2** | Alimenta la Pixhawk 4 (5 V) i mesura tensió/corrent per als *failsafes* de bateria. La compatibilitat directa del connector amb la Pixhawk 4 la marco com a HIPÒTESI |
| **BEC 5 V 3 A** | Alimenta la Pi i el LiDAR en un rail separat per no carregar la sortida del PM (model i preu PENDENT) |
| **Bateria GNB 4S 650 mAh LiHV 120C** | El fabricant del motor recomana 4S 650–1000 mAh (FPV24); he triat la més lleugera del rang (70 g) per protegir la T/W |
| **Motor NIN 1404 V2** ×1 (recanvi, no va a bord) | El motor C funciona, però com que l'estoc és molt just prefereixo assegurar un recanvi per no quedar aturat |
| **Conjunt «capa d'autonomia»** (4.1) | Les 3 peces en PETG que he dissenyat per muntar Pixhawk, Pi i LiDAR sense foradar la fibra de carboni |

## BOM i pressupost

El pressupost complet és al full de càlcul **`02_MECANICA_CAD_I_BOM/bom/bom.xlsx`** (i `bom/bom.xlsx` al repositori), amb preu, botiga, URL, disponibilitat amb data de consulta, massa i justificació de cada línia. Tots els totals es calculen amb **fórmules d'Excel** generades automàticament des de `bom/bom_model.py`, igual que la taula següent:

<!-- BOM_TAULA -->

Notes transparents sobre els preus:

- El LiDAR (103,99 USD) i el PM06 (20,99 USD) estan convertits amb el tipus de canvi oficial del BCE (1 EUR = 1,0880 USD, 9-12-2026).
- **El preu del PM06 és INDICATIU:** l'he tret de l'índex del cercador perquè la web de Holybro retornava HTTP 429 i no es va poder llegir directament.
- El preu de la microSD és de referència (Bechtle ven només a empreses).
- Queden **PENDENT** de cotitzar el BEC i la ferreteria M3 (import petit).
- **Risc d'estoc:** la Pi Zero 2 W apareixia sense estoc (*Currently not available*) a BerryBase, i a FPV24 només quedava 1 unitat del motor de recanvi.

## Rendiment estimat: T/W i autonomia

Per a l'empenta màxima per motor obtinc **1,784 N** (181,9 gf), a partir de l'assaig de Tyto Robotics d'aquest mateix motor i hèlix a 16 V (F-TYTO), extrapolat linealment de 1900 a 2000 µs (HIPÒTESI, perquè l'assaig s'atura cap al ≈ 90 %).

| Magnitud | Valor | Origen |
|---|---|---|
| Massa al vol | 346,0 g | Suma del BOM (amb les HIPÒTESIS de massa marcades) |
| T/W | **2,10** (2,34 amb −10 % de massa; 1,91 amb +10 %) | 4·F100 / (m·g) |
| Empenta de hover per motor | 0,85 N | m·g/4 |
| Acceleració de hover | ≈ 1618 µs | Interpolació sobre l'assaig Tyto |
| Corrent total en hover | 8,6 A | Interpolació sobre l'assaig Tyto |
| Autonomia en vol estacionari | **≈ 3,6 min** | 650 mAh × 80 % utilitzable (HIPÒTESI) / 8,6 A |

**Evolució de l'estimació de massa.** En una primera iteració em sortien 408 g perquè comptava quatre braços separats com el de `brac.STEP` (15 × 5 mm, 15,7 g cadascun) més una placa central de 25 g (HIPÒTESI). En mesurar el dron al taller vaig confirmar que tot el frame és **una sola placa de 3,3 mm amb els braços inclosos**, de manera que la massa calculada (àrea en planta × gruix × densitat de la CF a `calc/frame.py`) baixa de 87,8 g a **25,9 g**.

**Valoració honesta:** una relació T/W = 2,10 compleix la regla habitual de T/W ≈ 2 per a un dron autònom (criteri d'enginyeria, sense font), però queda justa de marge: si el pes real puja un 10 %, la T/W cau a 1,91. A més, 3,6 min de *hover* ideal és curt per fer una missió de mapeig còmoda. Les tres palanques per millorar-ho, de major a menor impacte, són:

1. **Reduir massa a la FC:** Pixhawk 4 + PM06 pesen 55 g (16 % del total); una FC més compacta compatible amb PX4 seria el guany més gran.
2. **Iterar la bateria:** una 4S de 1000 mAh (dins el rang recomanat del motor) allargaria l'autonomia a costa de baixar la T/W; amb el model actual (`bom/bom_model.py`, funció `performance`) ja es pot optimitzar aquest compromís sense endevinar.
3. **Peces 4.1:** els 52,4 g són el volum sòlid (cota superior); impreses al 25 % de farciment pesaran menys.

<!-- INCLUDE: informe_4_1.md -->

# 4.2 Departament de Simulació — Flexió del braç

Per a l'anàlisi estructural he seguit una **estratègia en dos passos**:

1. **Simulació FEM a Ansys** sobre el braç modelat a `inputs/brac.STEP`, contrastada punt per punt contra un model analític independent per validar el mètode, la càrrega i les condicions de contorn.
2. **Aplicació directa al braç real.** Al taller vaig comprovar que els braços reals són més prims i estrets (placa monolítica de 3,3 × 10,25 mm) que el STEP proporcionat (5 × 15 mm). Com que el meu model analític clava els resultats del FEM amb un error ≤ 0,6 %, l'he aplicat directament a la geometria mesurada. **El valor vàlid per a decisions de disseny és el del braç real.**

## Com he plantejat l'Ansys amb IA (el meu rol d'arquitecte)

Igual que a SolidWorks, a la part de simulació estructural vaig separar molt clarament el criteri d'enginyeria de l'automatització amb eines d'IA. Tenia molt clar que no volia limitar-me a clicar menús a l'atzar en un ordinador de la universitat i donar per bona la primera imatge de colors que sortís d'Ansys.

El meu rol com a arquitecte ha estat **definir el model físic i els mecanismes de control d'error**: quines propietats de material agafar de les fitxes tècniques de fibra de carboni 3K (sabent i declarant des del minut zero que modelar-la com a isòtropa equivalent és una simplificació), quina càrrega aplicar (empenta màxima extrapolada de Tyto × FS 2 = 3,567 N), on posar l'encastament i la càrrega, i **com verificar que el FEM no m'estava enganyant**:

- exigir un **estudi de convergència en 3 malles** (2,5 / 1,5 / 1,0 mm);
- comprovar que les **reaccions a l'encastament** claven l'equilibri estàtic ($F_z$ i moment $M$);
- extreure un **path de tensions $\sigma_y$** lluny de la cantonada viva de l'encastament per no deixar-me confondre per la singularitat numèrica de Von Mises;
- contrastar-ho tot contra un **model analític independent** d'Euler-Bernoulli d'amplada variable (`calc/beam.py`).

Com que Ansys només el tenia disponible als laboratoris de la universitat, **he fet servir IA com a eina d'implementació per automatitzar tot el muntatge i el postprocés en scripts reproduïbles** (`03_FEM_ANSYS/scripts_ansys/`: `1_workbench_setup.wbjn`, `2_mechanical_brac.py` i `3_media_export.py`). El 10 de desembre vaig executar els scripts a Ansys Mechanical 2025 R1 a la universitat, vaig comprovar personalment l'equilibri i la convergència al log (`resultats/log.txt`), vaig desar el projecte net de Workbench (`atlas_brac.wbpj`) i vaig exportar les captures i les seqüències giratòries 3D que després he integrat a la presentació web.

## Model (pas 1, validació sobre `brac.STEP`)

| Element | Definició | Font / estat |
|---|---|---|
| Geometria | `inputs/brac.STEP`: secció b × h = 15 × 5 mm; arrodoniments R12,5 a la base; L = **125 mm** de l'encastament al centre del motor; massa 15,7 g | Mesurat al STEP (VERIFICAT) |
| Material | CF 3K T300 / epoxi, **isòtrop equivalent**: E = 55,2 GPa, ρ = 1407 kg/m³, ν = 0,1 | TDS de Customised Composites i Easy Composites (F-CF1, F-CF2); ν = HIPÒTESI |
| Condició de contorn | **Encastament** a la cara d'unió amb el frame (y = −62,5 mm) | Simplificació (frame considerat rígid) |
| Càrrega | Empenta màxima del motor × FS: **F_d = 2,0 × 1,784 = 3,567 N** vertical, aplicada al forat del motor | F-TYTO (extrapolat) · FS = 2 (DECISIÓ, HIPÒTESI) |
| Programari | **Ansys Mechanical 2025 R1**, Static Structural, elements quadràtics, 3 malles (2,5 / 1,5 / 1,0 mm), tot automatitzat per script (`03_FEM_ANSYS/scripts_ansys/`) | Executat per mi a la uni (10-12-2026) |
| Validació independent | Biga d'Euler-Bernoulli amb amplada b(x) variable per integració numèrica (`calc/beam.py`) | Verificat dins els 177 tests |

## Resultats

![Ansys: deformació total (malla h = 1,0 mm). Màxim 0,349 mm a la punta del braç](figures/deformacio_total_h1.00.png)

![Ansys: tensió equivalent de Von Mises (malla h = 1,0 mm). Màxim 7,77 MPa a la cantonada de l'encastament](figures/vonmises_h1.00.png)

**Convergència de malla.** La deformació convergeix completament: entre les dues malles més fines el canvi és del 0,00 %. A les tres malles, les reaccions a l'encastament quadren exactament amb l'equilibri estàtic (Fz = −3,567 N; M = 3,567 N × 125 mm = 445,9 N·mm).

| h [mm] | Nodes | VM màx [MPa] | Deformació màx [mm] |
|---|---|---|---|
| 2,5 | 4 819 | 7,63 | 0,34936 |
| 1,5 | 21 435 | 7,77 | 0,34943 |
| 1,0 | 58 773 | 7,77 | 0,34945 |

**Validació creuada FEM vs analític** (`calc/postprocess.py` → `03_FEM_ANSYS/comparacio_fem_analitic/comparacio.md`):

| Magnitud | FEM (h = 1,0 mm) | Analític | Error |
|---|---|---|---|
| Deformació màxima (punta) | 0,3494 mm | 0,3487 mm | +0,2 % |
| σ_y cara inferior, x = 10 mm | 6,525 MPa | 6,564 MPa | −0,6 % |
| σ_y cara inferior, x = 20 mm | 5,990 MPa | 5,993 MPa | −0,1 % |
| σ_y cara inferior, x = 40 mm | 4,851 MPa | 4,852 MPa | −0,0 % |

![σ_y al llarg del braç: FEM (path a la cara inferior) i model analític](figures/fem_vs_analitic.png)

**La meva lectura dels resultats:**

- **Deformació màxima: 0,349 mm** a la punta del braç (0,267 mm al centre del motor), tot just un 0,3 % de la longitud: el braç del STEP és extremament rígid.
- **Tensions reals de flexió:** el perfil analític situa el màxim de **6,79 MPa a x = 5,6 mm** de l'encastament, dins l'arrodoniment on la secció s'estreny, i no a l'encastament mateix. El FEM dona ≈ 6,6 MPa al mateix punt: el model 1D és lleugerament conservador a la zona de transició perquè suposa que tota l'amplada treballa al 100 %.
- **Per què descarto el pic de Von Mises (7,77 MPa):** apareix just a la cantonada viva de l'encastament ideal i creix a mesura que refino la malla (de 7,63 a 7,77 MPa). És una **singularitat numèrica** i, a més, Von Mises hi barreja tensions locals que no són de flexió pura. **No el faig servir com a valor de disseny**; valido sobre el *path* a 10–40 mm i la deformació, que sí que convergeixen.
- **Factor de seguretat (braç del STEP):** σ_c / σ_max = 615 / 6,79 ≈ **91**.
- **Sensibilitat ±10 %:** variant E un ±10 %, la fletxa al motor passa per 0,296 / 0,267 / 0,242 mm; variant F un ±10 %, la tensió màxima varia linealment entre 6,11 / 6,79 / 7,47 MPa.

## Braç real (pas 2): placa de CF de 3,3 mm, braç de 10,25 mm

Un cop validat el model analític contra Ansys, l'he aplicat directament a la geometria real mesurada al taller (`calc/frame.py`, verificat a `calc/tests/test_frame.py`):

- Voladís de secció constant 10,25 × 3,3 mm (gruix **mesurat**, amplada de la planta `mides_dron.jpg`).
- **Encastament** on la vora del braç surt del costat recte del cos central: s = 23,2 mm al llarg de la diagonal.
- **Càrrega F_d = 3,567 N aplicada a l'extrem** del braç (s = 116,8 mm), és a dir, L = 93,6 mm.

Totes dues hipòtesis geomètriques són **conservadores**: l'altra vora del braç és pràcticament tangent a l'arc Ø110 del cos (penetració 0,02 mm), que fa d'arrodoniment ampli prop de la base, i el centre real del motor queda lleugerament abans de l'extrem.

| Magnitud | Braç real (10,25 × 3,3 mm, L = 93,6 mm) | Braç del STEP (15 × 5 mm, L = 125 mm) |
|---|---|---|
| σ màx (flexió) | **17,95 MPa** | 6,79 MPa |
| Deformació a l'extrem | **0,576 mm** | 0,349 mm |
| FS davant σ_c = 615 MPa | **≈ 34** | ≈ 91 |
| 1a freqüència de flexió (motor de 9,5 g) | **≈ 122 Hz** | ≈ 159 Hz |
| Sensibilitat al gruix ±10 % | σ 22,16 / 17,95 / 14,84 MPa · δ 0,790 / 0,576 / 0,433 mm | — |

**Conclusió estructural:** el braç real flecta més i suporta més tensió que el del STEP perquè és força més prim (I ∝ h³). Tot i així, amb l'empenta doblada manté un factor de seguretat **FS ≈ 34** i una fletxa petita (0,6 % de la longitud). La lectura d'enginyeria és clara: **el braç no està dimensionat per l'empenta en vol, sinó per rigidesa i impactes**.

**Pas següent recomanat:** repetir la simulació d'Ansys sobre el STEP exacte del frame real; els scripts de `03_FEM_ANSYS/scripts_ansys/` ja estan preparats per reutilitzar-los directament.

## Per què m'ha estat útil aquesta simulació

1. **Validar abans de volar:** confirmo quantitativament que l'empenta —fins i tot doblada— queda molt lluny de trencar el carboni, i en quantifico la rigidesa.
2. **Connectar estructura amb control (GNC):** un braç massa flexible inclina l'eix d'empenta i injecta vibracions a la IMU. La primera freqüència pròpia de flexió del braç real (Rayleigh, amb motor de 9,5 g) cau a **≈ 122 Hz**, mentre que els motors arriben a girar fins a ≈ 399 Hz (23 932 rpm). En accelerar, doncs, **es creua aquesta ressonància**: això justifica tècnicament que a la secció 4.1 munti la Pixhawk 4 sobre espuma antivibració i marca l'anàlisi modal i els filtres de la IMU a PX4 com a feina clau abans del primer vol.
3. **Iterar ràpid sense fabricar prototips a cegues:** quan vaig mesurar els 3,3 mm al taller, tenir el model analític ja validat contra Ansys em va permetre recalcular el braç real a l'instant.

## Limitacions que deixo declarades

- **Material isòtrop equivalent:** la fibra de carboni és ortotròpica i laminada. Von Mises **no és un criteri de fallada vàlid per a compòsits**: per certificar-lo caldria aplicar el criteri de **Tsai-Wu** (o tensió màxima per capa) amb l'apilat real del laminat.
- **Cas de càrrega estàtic:** els braços d'un dron no es trenquen per l'empenta del motor, sinó per **impactes i aterratges durs**; caldria una anàlisi d'impacte o un factor dinàmic justificat.
- **F100 extrapolada** (HIPÒTESI) i absència al CAD dels forats dels cargols del motor, que introdueixen concentració local de tensions.
- **Braç real calculat analíticament (1D):** està validat indirectament via el FEM del STEP, però no té encara una malla FEM directa sobre el frame complet (la planta prové d'una imatge amb ±3 mm i la cantonada a l'arrel no està modelada).

# 4.3 Departament de GNC — Firmware

## Comparativa dels firmwares principals

| | **Betaflight** | **INAV** | **ArduPilot** | **PX4** |
|---|---|---|---|---|
| Ús principal | Freestyle i curses (vol manual acrobàtic) | FPV amb navegació GPS (retorn a casa, waypoints) | Autopilot complet: multirotor, ala fixa, VTOL, rover, vaixell… | Autopilot complet, molt estès en recerca i indústria |
| Maquinari | FC FPV (F4/F7/H7) | FC FPV (F4/F7/H7) | Pixhawk i moltes FC FPV | Pixhawk (FMU) i altres |
| **Pixhawk 4** | **No** (cap target, F-BF) | **No** (no consta a la llista oficial `Boards.md`) | **Sí** (llista d'autopilots d'ArduPilot) | **Sí** (FMUv5, descatalogada però suportada, F-PX4HW) |
| Estació de terra | Betaflight Configurator | INAV Configurator | Mission Planner / QGC | **QGroundControl** |
| Autonomia (missions, posició externa) | No és l'objectiu | Limitada (GPS) | Sí | Sí: EKF2 amb odometria externa |
| Integració ROS 2 | — | — | Sí (MAVROS; qualitatiu) | **Nativa (uXRCE-DDS)**, documentada (F-PX4) |
| Llicència | GPL-3.0 | GPL-3.0 | GPL-3.0 o posterior | **BSD-3-Clause** |

Les files «ús principal», «autonomia» i «ROS 2» (excepte PX4) són qualitatives; el suport de maquinari i les llicències provenen de les fonts oficials (Annex B, F-FW).

## La meva elecció: PX4

**Per què l'he triat per a aquest dron:**

- Suporta directament la Pixhawk 4 sense comprar una controladora nova.
- El seu estimador **EKF2** accepta odometria externa (visió o LiDAR) de manera nativa pel tòpic `/fmu/in/vehicle_visual_odometry`, que és exactament la interfície que faig servir a la meva pila SLAM.
- Integra **ROS 2 nativament via uXRCE-DDS** (sense capa intermèdia MAVROS) i ofereix simulació SITL amb **Gazebo Harmonic**, exactament el mateix entorn on he validat el treball opcional de GNC.
- Té llicència permissiva BSD-3-Clause i una documentació tècnica excel·lent.

**Inconvenients que assumeixo:**

- La Pixhawk 4 està descatalogada i és relativament pesada per a un quad de 4″.
- De fàbrica, PX4 ve menys afinat per a drons petits i àgils que Betaflight: hauré d'ajustar PID i filtres de la IMU (especialment tenint en compte la ressonància del braç cap a ≈ 122 Hz vista a 4.2).
- Corba d'aprenentatge més exigent, i a la Pixhawk 4 el protocol DShot només funciona a les sortides FMU/AUX 1-4.

**Per què no ArduPilot?** També seria una alternativa sòlida (suporta la Pixhawk 4 i té modes autònoms complets), però he preferit PX4 per la integració nativa amb ROS 2 via uXRCE-DDS i per mantenir el 100 % de coherència arquitectònica amb la simulació de la secció 5.

## Instal·lació (QGroundControl)

Seguint la documentació oficial de PX4 (F-PX4):

1. Desconnectar la bateria i qualsevol enllaç USB o de telemetria.
2. Obrir QGroundControl → icona **Q** → **Vehicle Setup → Firmware**.
3. Connectar la Pixhawk **directament per USB**, sense hub intermedi (PX4 ho desaconsella).
4. Seleccionar **«PX4 Stable Release»**: QGC detecta la placa automàticament, descarrega i grava el firmware i reinicia la FC.

## Configuració prevista a QGroundControl

Dins de *Vehicle Setup*:

1. **Airframe:** quadricòpter en X genèric.
2. **Sensors:** calibrar acceleròmetre, giroscopi, brúixola i horitzó.
3. **Radio:** calibrar l'emissora. **Flight modes:** manual estabilitzat, *Position* i *Offboard*, i assignar un **kill switch** dedicat a un interruptor físic.
4. **Power:** configurar bateria 4S i calibrar tensió i corrent del PM06.
5. **Actuators:** assignar DShot600 a les sortides AUX 1-4 i verificar ordre i sentit de gir de cada motor (resolent definitivament el creuament 3↔4 detectat a F1).
6. **Safety:** activar *failsafes* de pèrdua de ràdio, bateria baixa i pèrdua d'odometria externa.
7. **Odometria externa (SLAM):**
   - `EKF2_EV_CTRL`: habilitar fusió de posició, velocitat i/o rumb externs.
   - `EKF2_HGT_REF`: definir la referència d'alçada.
   - `EKF2_EV_DELAY`: ajustar la latència real del SLAM (crític amb el SLAM corrent al PC de terra per WiFi).
   - `EKF2_EV_POS_X/Y/Z`: introduir el braç de palanca del LiDAR respecte del centre de masses.
   - Activar el client uXRCE-DDS al port sèrie connectat a la Pi Zero 2 W.
8. **Ajust de vol:** afinar PID i filtres de la IMU, primer en simulació (SITL + Gazebo) i després en proves físiques amb el dron assegurat.

## Sensors necessaris per volar

| Sensor | Funció | On es troba |
|---|---|---|
| **IMU** (acceleròmetre + giroscopi) | Actitud i estabilització. Imprescindible | Integrada: ICM-20689 + BMI055 o ICM-20602 (redundant) |
| **Baròmetre** | Alçada baromètrica | Integrat: MS5611 |
| **Magnetòmetre** | Rumb (yaw). A interiors pateix interferències magnètiques; es pot substituir pel yaw del SLAM | Integrat: IST8310 |
| **Posició externa** | **Imprescindible per a vol autònom a interior** sense GPS: odometria SLAM del LiDAR | LD19 + Pi + ROS 2 (nou) |
| **GPS** (opcional) | Posició a l'exterior | No n'hi ha; port GPS1 lliure |
| **Tensió i corrent de bateria** | Failsafe de bateria baixa | PM06 (nou) |
| *Recomanat (treball futur):* làser 1D al terra o *optical flow* | Alçada precisa a baixa cota (efecte terra) i redundància de velocitat | No inclòs al BOM actual |

Per volar en **mode manual estabilitzat** n'hi ha prou amb la IMU, el baròmetre i el receptor RC. Per volar en **mode posició o autònom**, en canvi, és indispensable una font de posició externa: SLAM a interior o GPS a exterior.

# 5. Treball opcional de GNC — Pila autònoma en simulació (Fites 1–5d) i pont al hardware

Tot i que el dossier complet de GNC es lliura amb la seva pròpia documentació, mètriques i vídeos dins de `04_GNC_SLAM_NAV/`, incloc aquí un resum actualitzat perquè s'entengui com lliga amb les decisions de hardware, mecànica (4.1) i firmware (4.3) d'aquest informe.

## Del meu prototip en Python a una pila de vol en temps real

El punt de partida del treball opcional de GNC va ser un script meu de **516 línies en Python** (`04_GNC_SLAM_NAV/reproduccio_entorn/codi_a_transformar.txt`) per a un robot 2D en una graella de 10 × 10 m, que combinava un EKF 2D, un mapa d'ocupació *log-odds* i un planificador A\* en un sol bucle.

Abans de portar-lo a un dron, el vaig auditar i hi vaig detectar tres errors estructurals que vaig corregir des de la base: l'A\* entrava en bucle infinit si no existia ruta, les cel·les desconegudes (p = 0,5) es tractaven com a murs i els Jacobians de l'EKF feien trampa llegint l'angle real del simulador en lloc de l'estimat (*data leakage*).

A partir d'aquí, seguint el mateix esquema de treball que a SolidWorks i Ansys —**jo definint l'arquitectura, els algorismes base, els casos de prova i els criteris d'acceptació, i usant IA com a eina d'implementació**—, he escalat aquell prototip fins a una pila distribuïda de **20–21 processos** sobre **Ubuntu 24.04 · ROS 2 Jazzy · Gazebo Harmonic 8.15 · PX4 `release/1.18` (C++) · Micro-XRCE-DDS v2.4.3 · KISS-ICP v1.3.0** (`05_REPOSITORIS_CODI/drone_slam_nav/`, commit `6b80377`).

La decisió d'arquitectura més important ha estat separar el sistema en **tres capes estrictes**:

1. **Realitat:** Gazebo, física del dron i sensors simulats (únic lloc on existeix `/ground_truth/pose`).
2. **Cervell:** tots els nodes embarcats (estimació, mapeig, planificació, FDIR i control), que **mai no llegeixen el *ground truth***.
3. **Jutge:** nodes d'auditoria independents (`ekf_monitor`, `odom_monitor`, `ev_monitor`, `nav_monitor`, `fdir_monitor` i el supervisor de seguretat `vigilant`) que mesuren error real, coherència estadística i distància 3D als obstacles.

## Resultats verificats (Fites 1–5d, 610 tests i 63 entrades al `DIARI_ERRORS.md`)

| Fita | Capacitat implementada | Mètriques verificades en vol SITL | Estat |
|---|---|---|---|
| **1** | Control Offboard PX4 + conversions ENU↔NED + nucli pur | Convergència EKF < 0,10 m; Offboard a 10–20 Hz | Tancada |
| **2** | EKF 2D propi adaptat a quadrotor + 4 balises + NEES | **3,7 cm RMS xy**, **0,43° yaw**, NEES **2,87** (95,4 % dins IC 95 %) | Tancada |
| **3–4** | Càmera de profunditat anivellada + mapa 2D + A\* + *string-pulling* | **54 cel·les**, **0 falsos positius**; arribada **0,03–0,07 m**, mínim **0,92–0,95 m** a obstacle, EKF **2,7 cm RMS** | Tancada |
| **5a** | Vol **100 % sense GPS** (LiDAR 3D + filtre de terra + KISS-ICP + PX4 EKF2) | Ruta E (48,7 m reals, 15 obstacles): **8,3 cm RMS** (màx. 23,5 cm), **0/1.556** mesures EV rebutjades (`v2c`), 0 *failsafes* | Tancada |
| **5b** | Supervisor **FDIR** estadístic (NIS $\chi^2_2$) + aïllament PX4 (`43006`) contra 4 atacs GPS | **0 falses alarmes** al control; commutació en **0,57–1,80 s** i error màx. **0,227 m** (*jamming*), **0,363 m** (salt +10 m), **0,377 m** (sub-porta +3,5 m, on l'EKF2 sol s'empassava 9/9) i **0,729 m** (deriva 0,40 m/s) | Tancada |
| **5c** | Navegació **3D sense GPS** (`VoxelMap3D` 663.552 vòxels + Weighted A\* + B-spline + làser 1D) | Sobrevol mur 2,20 m (`c2`): **7,2 cm RMS**, alçada **3,24 m**; sota llosa 3,40 m (`c3`): **9,8 cm RMS**, mínim **1,21 m** *(amb defecte documentat §63 en 2/3 repeticions)* | Tancada |
| **5d** | Fum volumètric Beer-Lambert + radar mmWave 77 GHz + Doppler RANSAC + fusió en 2 capes | Vol `d1`: **8,5 cm RMS**, mínim **0,86 m** (1,08 m repetició `d1m`), fantasmes **1.050 → 243 (−77 %)** en vol real (509 → 32 offline); Doppler **0,013–0,03 m/s**; prova offline fum 360°: KISS-ICP **7,14 m** vs Doppler **0,106–0,120 m** | Tancada (`6b80377`) |

## Pont honest entre la simulació (SITL) i el Lil-Hopper físic

No vull vendre que tota la pila 3D actual pugui pujar tal qual al dron del taller. La frontera *sim-to-real* és molt clara:

- **Què és directament transferible al Lil-Hopper físic (346 g + LD19 2D):** el pont uXRCE-DDS, les conversions ENU↔NED, la màquina d'estats Offboard, l'anivellat del pla d'escaneig amb *roll/pitch* de PX4 (substituint la càmera de Fita 3 pel `/scan` de l'LD19), el mapa 2D *log-odds* + A\* i la lògica FDIR (`43006`).
- **Què exigeix una plataforma física més gran:** la navegació 3D en vòxels (5c) i la fusió amb radar mmWave 77 GHz (5d), que requereixen un LiDAR 3D o càmera estèreo i un computador embarcat més potent (tipus Jetson) que no caben en 346 g.

Tot el detall tècnic, els vídeos 1080p30 (`G1`–`G4`), les taules recalculades (`METRIQUES.md`) i la presentació interactiva offline estan disponibles a `04_GNC_SLAM_NAV/` i `01_INFORME_I_PRESENTACIO/presentacio_web/index.html`.

# Limitacions, riscos i treball futur

Prefereixo posar sobre la taula de manera explícita totes les fronteres reals que he mesurat i el que queda pendent tant a nivell físic com de programari:

- **Hardware i verificació física al taller:**
  - *Verificat (10-12-2026):* el motor C gira al seu canal; el frame fa **3,3 mm** i els braços formen part de la mateixa placa.
  - *Encara PENDENT de mesurar o tancar:* alçada exacta del conjunt motor + hèlix; cotes exactes de la planta del frame (ara extretes d'una foto ±3 mm); masses dels components marcats HIPÒTESI; causa exacta de la fallada inicial del motor C; compra del BEC i la ferreteria (preus PENDENT), verificació del preu del PM06 (indicatiu) i gestió de l'estoc limitat de la Pi Zero 2 W i del motor de recanvi.
- **Marge ajustat de rendiment:** T/W = 2,10 (baixa a 1,91 amb +10 % de massa) i ≈ 3,6 min en *hover* ideal. Les palanques clares són reduir el pes de la FC o iterar la bateria.
- **Estructura i FEM (4.2):** el FEM s'ha executat sobre `brac.STEP` i el braç real s'ha calculat amb el model analític validat; falta repetir el FEM sobre el frame real, aplicar criteri de fallada per a compòsits (**Tsai-Wu**), fer l'anàlisi modal i avaluar casos d'impacte real.
- **Frontera *sim-to-real* (GNC ↔ hardware):** la simulació SITL vola un `x500` (~2 kg) amb LiDAR 3D `16×360`, mentre que el Lil-Hopper físic (346 g) porta l'LD19 2D. A més, amb el SLAM corrent al PC de terra per WiFi caldrà mesurar la latència real i ajustar `EKF2_EV_DELAY` (o pujar a un computador embarcat amb més RAM i massa).
- **Límits mesurats a la pila de GNC (resum de les 63 entrades del `DIARI_ERRORS.md`):**
  - *Camp obert i acoblament feble (5a):* sense obstacles verticals, KISS-ICP deriva 3,7–4,8 m en 39 m, i l'ancoratge inicial depèn del magnetòmetre (0,52° RMS, ~9 cm/10 m). En un dron real convé passar a acoblament fort LiDAR-IMU i afegir càmera o *optical flow*.
  - *Repetibilitat del planificador 3D (5c, §63):* en 2/3 repeticions sobre el mur (`c2m` i `c2n`), tot i arribar a 0,19–0,20 m de l'objectiu efectiu, aquest salta entre 8 cel·les i el dron aterra per encallament. El bug està diagnosticat i la solució (histèresi d'objectiu + prioritzar l'aterratge) és el primer punt pendent.
  - *Fum, radar i Doppler (5d, §62):* el fum és estàtic i el radar és una emulació geomètrica 5°×10° (sense ones RF ni *multipath*); a t = 62 s apareix un transitori on el pla s'acosta a 0,25 m del mur abans de replanificar sol fins a 1,12 m (mínim real 1,08 m). A més, la prova en fum 360° amb Doppler és *offline* i falta connectar la velocitat Doppler directament a l'EKF2.
  - *Temps real i mostra estadística:* he mesurat bloquejos del bus DDS de 260–430 ms (prop de la finestra de 400 ms de l'EKF2) i un tall de QGC > 0,5 s força aterratge; a més, cada ruta té un sol vol oficial (i Gazebo no simula RF al GPS). En producció caldrien nodes crítics en C++ de temps real, enllaç redundant i campanya multi-vol.

# Annex A — Reproduïbilitat i mapa de l'entrega

## Mapa de carpetes de l'entrega (`ATLAS_LILHOPPER_FINAL`)

| Carpeta | Contingut principal |
|---|---|
| `01_INFORME_I_PRESENTACIO/` | Aquest informe (`informe.docx` i `informe_complet.md`) i la presentació web interactiva 100 % offline (`presentacio_web/index.html`) |
| `02_MECANICA_CAD_I_BOM/` | Pressupost `bom.xlsx`, fitxers finals STEP/STL (3,3 mm), assemblatge natiu de SolidWorks (`Assem2.SLDASM` + `Part1–3.SLDPRT`), macro `MacroLilHopper.bas`, `GUIA_SOLIDWORKS.md`, càlculs analítics i notes de taller |
| `03_FEM_ANSYS/` | Projecte net d'Ansys Workbench (`atlas_brac.wbpj`), scripts (`1_workbench_setup.wbjn`, `2_mechanical_brac.py`, `3_media_export.py`), `brac.STEP`, convergència, comparació FEM–analític i animacions |
| `04_GNC_SLAM_NAV/` | Teaser tècnic complet (Fites 1–5d), mètriques recalculades (`METRIQUES.md`), vídeos 1080p30 (`G1`–`G4`), `DIARI_ERRORS.md`, logs de vols i fitxers Docker (`px4_ros2_sim`) |
| `05_REPOSITORIS_CODI/` | Repositori `atlas-lilhopper/` (177 tests) i paquet ROS 2 `drone_slam_nav/` (610 tests, commit `6b80377`) |

## Ordres per reproduir tots els resultats

| Què | Ordre |
|---|---|
| Tests de mecànica, FEM, BOM i informe (177) | `.venv/Scripts/python -m pytest calc -q` *(o `python3 -m pytest calc -q`)* |
| Càlcul analític del braç (STEP i real) | `.venv/Scripts/python calc/run_all.py` → `calc/results/analytic.json` |
| FEM a Ansys | `ansys/1_workbench_setup.wbjn` + `ansys/2_mechanical_brac.py` (guia `ansys/GUIA_ANSYS.md`) → `ansys/results/`; comparació: `calc/postprocess.py` |
| Peces 4.1 i macro SolidWorks | `.venv/Scripts/python -m cad.mount_set` → `cad/out/*.step` i `*.stl`; macro: `cad/solidworks/MacroLilHopper.bas` |
| BOM amb fórmules | `.venv/Scripts/python bom/build_bom.py` → `bom/bom.xlsx` |
| Aquest informe (MD + DOCX) | `.venv/Scripts/python docs/build_docs.py` → `docs/out/informe.docx` |
| Tests de la pila GNC (610) | Dins el contenidor Docker `px4_ros2_sim` (`04_GNC_SLAM_NAV/reproduccio_entorn/`): `pytest` sobre `drone_slam_nav` |

# Annex B — Fonts principals (consultades el 10-12-2026)

Totes les fonts, dades i hipòtesis estan traçades al repositori de codi i als fitxers d'entrega:

- **F-TYTO** · Assaig d'empenta Flywoo NIN 1404 II 2750 KV + Gemfan 4024, 16 V:
  <https://database.tytorobotics.com/tests/4x94/flywoonin-1404-ii-2750kv16v-wi-gemfan-4024x2-kiss>
- **F-CF1** · TDS del laminat CF 3K: <https://customisedcomposites.squarespace.com/s/Technical-data-sheet-Veneer.pdf>
- **F-CF2** · Densitat de la CF: <https://media.easycomposites.co.uk/datasheets/EC-TDS-Double-Sided-High-Strength-Carbon-Sheet.pdf>
- **F-PX4HW** · Pixhawk 4 (sensors, alimentació, DShot):
  - <https://docs.px4.io/main/en/flight_controller/pixhawk4.html>
  - <https://docs.px4.io/main/en/peripherals/dshot.html>
- **F-PX4** · PX4 i ROS 2, odometria externa, instal·lació del firmware:
  - <https://docs.px4.io/main/en/ros2/user_guide.html>
  - <https://docs.px4.io/main/en/ros/external_position_estimation.html>
  - <https://docs.px4.io/main/en/config/firmware.html>
- **F-BF** · Targets de Betaflight: <https://github.com/betaflight/config/tree/master/configs>
- **F-FW** · Suport de maquinari i llicències:
  - ArduPilot: <https://ardupilot.org/copter/docs/common-autopilots.html>
  - INAV (plaques suportades): <https://github.com/iNavFlight/inav/blob/master/docs/Boards.md>
  - Repositoris:
    - <https://github.com/PX4/PX4-Autopilot>
    - <https://github.com/ArduPilot/ardupilot>
    - <https://github.com/betaflight/betaflight>
    - <https://github.com/iNavFlight/inav>
- **F-LD19** · Fitxa tècnica del LD19: <https://botland.com.pl/img/art/inne/21991_Karta%20katalogowa.pdf>
- Preus i disponibilitat: URL a cada línia de `02_MECANICA_CAD_I_BOM/bom/bom.xlsx`. Canvi de moneda: BCE,
  <https://www.ecb.europa.eu/stats/eurofxref/eurofxref-daily.xml>
