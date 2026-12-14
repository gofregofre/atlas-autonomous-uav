# 4.1 Departament de Mecànica — Conjunt «capa d'autonomia»

*(Totes les xifres d'aquesta secció surten dels scripts del repositori: `cad/params.py`, `cad/mount_set.json`, `calc/results/mount.json` i `bom/bom_model.py`; totes les hipòtesis queden explícitament marcades.)*

## Quina peça he dissenyat i per què

Quan vaig afrontar la tasca de mecànica tenia una cosa molt clara des del primer dia: no volia modelar una peça aïllada només per complir l'expedient, sinó dissenyar un conjunt que **complementés directament el meu treball opcional de GNC** i donés sentit físic a tot el projecte. Si el meu objectiu era convertir el Lil-Hopper en un dron autònom (LiDAR 2D + IMU, SLAM amb ROS 2 i PX4 sobre la Pixhawk 4), el problema real del xassís del taller saltava a la vista.

El frame de fibra de carboni no ofereix cap superfície ni patró de muntatge útil per a aquesta electrònica: el cos central fa aproximadament 66 mm d'ample, té un forat quadrat de 23,7 mm i **cap patró de forats** (planta extreta de `mides_dron.jpg`, HIPÒTESI ±3 mm; gruix de la placa **3,3 mm, mesurat** al taller), i la Pixhawk 4 (44 × 84 × 12 mm) senzillament no hi cap al damunt. Per resoldre-ho sense tocar la fibra de carboni, vaig definir l'arquitectura d'un **conjunt modular de 3 peces** —la «capa d'autonomia»— que s'acobla per pinça:

| Peça | Funció | Massa* |
|---|---|---|
| Coberta | Va sobre el frame; porta una espiga quadrada que centra el conjunt al forat central, fa de llit per a la Pixhawk 4 sobre espuma antivibració i ofereix 4 punts d'ancoratge per al mast | 22,0 g |
| Placa inferior | Va sota el frame; allotja les 4 femelles M3 de la pinça, obre una finestra central de cables i incorpora ranures de brida per subjectar la Raspberry Pi Zero 2 W | 13,4 g |
| Mast LiDAR | Placa superior amb els 3 forats de l'LD19 sostinguda per 4 columnes buides; eleva el pla d'escaneig fins a **54 mm** sobre el frame | 16,9 g |

\* Volum sòlid × 1,27 g/cm³ (cota superior conservadora, HIPÒTESI de ρ). Total **52,4 g**.

La decisió mecànica clau ha estat subjectar tot el conjunt per **pinça**: 4 cargols M3 passen per l'aire entre els braços (amb un marge ≥ 4,4 mm respecte de la fibra) i premen la coberta i la placa inferior contra el xassís, mentre que l'espiga central impedeix qualsevol desplaçament en planta. Així evito foradar la fibra de carboni (que debilitaria la placa i generaria pols perillosa). Alhora, elevo el LiDAR perquè vegi net per sobre de les hèlixs i la controladora, i deixo espai per muntar la Pixhawk 4 sobre espuma antivibració tal com recomana PX4.

**Ordre del sandvitx (de baix a dalt):**

1. **Raspberry Pi Zero 2 W**, sota la placa inferior, lligada amb brides a través de les ranures.
2. **Placa inferior** (3,5 mm), amb els allotjaments hexagonals per a les 4 femelles M3.
3. **Frame de CF** (**3,3 mm, mesurat** al taller). L'**espiga buida** de la coberta (23,2 mm exteriors, 0,25 mm de joc per costat) entra al forat quadrat de 23,7 mm i deixa el centre obert: un pas de cables de **17 × 17 mm** directe entre la Pi i la Pixhawk.
4. **Coberta** (2,5 mm), amb la **Pixhawk 4 sobre espuma** antivibració de 3 mm.
5. **Mast** (columnes de 20 mm) amb el **LiDAR LD19** a dalt de tot.

Aquest plantejament paramètric em va salvar d'un error de muntatge real. Al primer disseny havia hagut de suposar un gruix de placa de 5 mm (HIPÒTESI). Quan vaig mesurar el frame real al taller (3,3 mm), em vaig adonar de seguida que aquella espiga hauria quedat 1,7 mm massa llarga: hauria fet topall contra la placa inferior abans que les dues plaques toquessin la fibra i **la pinça no hauria estret mai**. Com que havia estructurat tota la geometria de manera paramètrica, només vaig haver d'actualitzar `T_FRAME = 3,3` a `cad/params.py` i regenerar els STEP, els STL, la macro de SolidWorks i les comprovacions automàtiques (interferència zero i alçades), que tornen a passar totes.

**Recomanació pràctica per imprimir:** deixar l'espiga 0,2 mm més curta que el gruix mesurat (paràmetre `SPIGOT_H`), perquè la pinça continuï estrenyent bé encara que hi hagi una petita tolerància en el gruix real de la placa.

La longitud del cargol de la pinça surt directament del paquet que travessa: 2,5 + 3,3 + 3,5 = 9,3 mm; per tant, passo a **M3×10** avellanat (en lloc de l'M3×12 de la versió de 5 mm).

![Planta de l'acoblament sobre el frame (geometria en planta HIPÒTESI)](figures/layout_planta.png)

## Com he treballat SolidWorks amb IA (el meu rol d'arquitecte)

Aquí vull ser completament transparent amb la manera com he treballat. A casa no disposava de llicència de SolidWorks (només hi tenia accés als ordinadors de la universitat), però tenia clar tant què necessitaven les peces per encaixar amb la meva arquitectura de GNC com quines comprovacions geomètriques volia passar abans de portar res a imprimir.

El meu paper ha estat el d'**arquitecte mecànic i integrador**: jo he definit tots els requisits, l'ordre del sandvitx, la subjecció sense foradar el carboni, les cotes de cada component, els marges respecte de les hèlixs i l'alçada del pla d'escaneig del LiDAR. A partir d'aquestes especificacions, **he fet servir IA com a eina d'implementació** per codificar la geometria paramètrica en Python amb CadQuery (`cad/params.py` i `cad/mount_set.py`) i per generar automàticament una **macro VBA per a SolidWorks** (`MacroLilHopper.bas`) a partir dels mateixos paràmetres.

Aquest flux em donava dos avantatges clars: primer, l'arbre de funcions a SolidWorks queda net i llegible (un croquis i una extrusió amb nom per cada capa), no un sòlid mut importat; segon, en acabar de construir cada peça, la mateixa macro **compara automàticament el volum generat per SolidWorks contra el model CadQuery** per assegurar que no s'ha perdut ni una cota pel camí.

A la universitat **vaig executar la macro primer amb la versió de 5 mm**, vaig acoblar les tres peces amb relacions de posició i vaig comprovar manualment les cotes crítiques a l'acoblament (coberta–placa inferior 5,00 mm, reforç–columna 0 mm, placa inferior–dalt del mast 35,5 mm), que quadraven a la centèsima amb el disseny. La figura següent correspon a aquella primera verificació a SolidWorks; a més, a la carpeta d'entrega (`02_MECANICA_CAD_I_BOM/solidworks_assemblatge/`) hi incloc els fitxers natius de SolidWorks (`Assem2.SLDASM` i `Part1–3.SLDPRT`) i les seqüències de rotació i vista explosionada que vaig exportar a la uni per a la presentació web.

Un cop incorporat el gruix real mesurat de 3,3 mm, he regenerat els fitxers finals de fabricació (`02_MECANICA_CAD_I_BOM/cad_final/{deck,underplate,mast}.step`, `.stl` i `conjunt_capa_autonomia.step`) i la macro `MacroLilHopper.bas`, on els valors de verificació actualitzats passen a ser:

- volums: coberta 17 402 mm³ (17 329 mm³ amb l'avellanat), placa inferior 10 590 mm³, mast 13 327 mm³;
- cotes a l'acoblament: 3,30 mm, 0 mm i 33,8 mm;
- relacions de posició: mast a 7,8 mm cap amunt, placa inferior 3,5 mm avall.

Si es vol regenerar el model natiu de SolidWorks exactament per a 3,3 mm, n'hi ha prou de tornar a llançar `MacroLilHopper.bas` seguint `GUIA_SOLIDWORKS.md`.

![Acoblament de les 3 peces a SolidWorks obtingut amb la macro generada des de params.py (primera prova de laboratori amb frame de 5 mm)](figures/intent_assembly.jpeg)

## Anàlisi d'enginyeria

### Requisits

| # | Requisit | Com el compleix el meu disseny |
|---|---|---|
| R1 | No foradar la CF | Pinça + espiga central (marge dels cargols ≥ 4,4 mm; verificat amb test) |
| R2 | LiDAR per sobre de hèlixs i Pixhawk | Pla d'escaneig a 54 mm; placa del mast a ≥ 4 mm sobre la Pixhawk (verificat amb test) |
| R3 | No envair els discs d'hèlix en planta | 3,8 mm de marge respecte d'hèlixs de 4″ (verificat amb test) |
| R4 | Massa continguda | 52,4 g sòlid (cota superior); T/W resultant 2,10 |
| R5 | Fabricable sense eines especials | Impressió FDM en PETG sense suports |
| R6 | Resistir un aterratge dur | Mast: FS ≈ 20 davant 20 g laterals (HIPÒTESI) |
| R7 | Pas de cables ordenat al centre | Finestra lliure de 17 × 17 mm a través de l'espiga i la placa inferior |

### Material i mètode de fabricació

He triat **PETG imprès per FDM**. Ho he decidit així perquè es pot imprimir en qualsevol impressora accessible, absorbeix millor els cops que un material més fràgil com el PLA i no demana post-procés. Fer aquestes peces en fibra de carboni seria matar mosques a canonades: el braç estructural ja va sobrat (FS ≈ 34 a l'empenta doblada, secció 4.2) i mecanitzar carboni per a un suport auxiliar és car i perillós per la pols. *Aquesta comparativa entre materials (PLA, niló, TPU) és qualitativa, basada en criteri d'enginyeria i no en fitxes experimentals comparades.*

Els paràmetres d'impressió que proposo (HIPÒTESI a ajustar al *slicer*) són: broquet de 0,4 mm, altura de capa de 0,2 mm, 4 perímetres i farciment del 25 %. Quant a l'orientació, la coberta i la placa inferior s'imprimeixen **planes** i el mast amb **la placa recolzada al llit i les columnes cap amunt** per evitar suports. Com que en aquesta orientació el punt feble és la unió entre capes en Z —just la direcció que treballa a flexió—, al càlcul aplico una resistència conservadora σ_Z = 20 MPa (HIPÒTESI).

Els fitxers 3D llestos per laminar i fabricar són a `02_MECANICA_CAD_I_BOM/cad_final/` (i `cad/out/` al repositori), acompanyats de `GUIA_SOLIDWORKS.md`.

### Esforços

Per comprovar el mast he plantejat un cas d'impacte lateral de **20 g** (HIPÒTESI) sobre el conjunt LD19 + mast (63,9 g): això dona una força lateral F = 12,5 N repartida entre les 4 columnes buides Ø7/Ø3,2 mm, modelades com a bigues encastades-guiades (σ = V·H/2·c/I).

| Magnitud | Valor |
|---|---|
| Tensió de flexió a la columna | 0,97 MPa |
| FS davant σ_Z = 20 MPa | 20,5 (18,5–22,6 amb ±10 % de resistència) |
| Força axial per columna (bolcada) | ≈ 4 N |

El factor de seguretat surt molt alt perquè les columnes són curtes (20 mm). **Limitacions que assumeixo:** aquestes peces no les he passat per FEM (el FEM l'he dedicat al braç estructural a la secció 4.2), tant el xoc de 20 g com σ_Z són hipòtesis i queda pendent l'anàlisi modal del conjunt (sé que el braç real ressona cap a ≈ 122 Hz, però el mast muntat no s'ha assajat en vibració).

### Recanvis

**Sí, en tindria un joc complet a punt.** Imprimir un segon joc de les tres peces costa tot just ≈ 1,5 € de filament i, en un aterratge dur, són precisament les peces fusibles que s'emportaran el cop abans que el frame de carboni o el LiDAR. També convé guardar cargoleria M3 de recanvi (preu PENDENT).

### Cost (BOM, `bom/bom.xlsx`)

| Concepte | Cost |
|---|---|
| Coberta (22,0 g) | 0,62 € |
| Placa inferior (13,4 g) | 0,38 € |
| Mast (16,9 g) | 0,47 € |
| **Filament del joc (massa sòlida)** | **1,47 €** (a 28,04 €/kg, Prusament PETG 1 kg amb IVA, en estoc 2026-12-10) |
| Ferreteria 4.1 | PENDENT |

Aquest càlcul compta **només el filament** (suposant impressió pròpia, sense hores de màquina, electricitat ni mà d'obra, HIPÒTESI). Amb un farciment real del 25 % la massa i el cost seran una mica menors, però he preferit mantenir el volum sòlid com a cota superior conservadora.

## Impacte al conjunt (BOM / F2)

Amb el frame real d'una sola placa de 3,3 mm (25,9 g), la massa total al vol estimada queda en **346 g**, amb T/W = **2,10** (2,34 amb −10 % de massa; 1,91 amb +10 %), acceleració de *hover* a ≈ 1618 µs i una autonomia en vol estacionari de **≈ 3,6 min** amb la bateria 4S de 650 mAh (80 % utilitzable, HIPÒTESI). El conjunt de la tasca 4.1 (52,4 g en cota superior) representa el 15 % del pes total del dron.

## Què he verificat al taller i què queda pendent

- **Verificat físicament:**
  - el gruix real del frame és de **3,3 mm** (ja integrat als fitxers finals);
  - els braços formen part de la mateixa placa monolítica, amb els 10,25 mm d'amplada estimats a la planta.
- **Pendent de comprovar abans d'imprimir:**
  - l'alçada real del conjunt motor + hèlix (he suposat 20 mm, HIPÒTESI) per confirmar que el pla d'escaneig del LiDAR (54 mm) queda folgadament per sobre;
  - que els braços no tinguin cap forat ni relleu just sota els quatre punts de suport del mast;
  - les cotes en planta del frame, que ara provenen d'una fotografia (±3 mm).
