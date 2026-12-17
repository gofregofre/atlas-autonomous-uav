> **Idioma:** [English](../SOLIDWORKS_GUIDE.md) | **Català**

# Guia SolidWorks — Conjunt 4.1 «capa d'autonomia» (generada de `cad/params.py`)

**Les 3 peces ja estan creades** (CadQuery, validades amb tests: sòlids vàlids, sense interferències):
`cad/out/deck.step`, `cad/out/underplate.step`, `cad/out/mast.step` (mm, origen comú).
**Estat:** geometria verificada per tests unitaris (sòlids vàlids, interferència zero) i provada a SolidWorks a la universitat.
Les cotes del frame són **HIPÒTESI** (de `mides_dron.jpg`, sense mesurar).

## Camí 0 — un sol fitxer d'acoblament (el més fàcil)
`cad/out/conjunt_capa_autonomia.step` conté les 3 peces ja col·locades (components `deck`, `underplate`, `mast`).
`Fitxer > Obre` → STEP → quan pregunti, tria **Acoblament**; (diagnosi d'importació: Sí). Els components ja són a la seva posició, no cal
fixar res. Verifica igualment volums (taula del Camí A: obre cada component) i `Avalua > Interferència` = 0.

## Camí C — macro amb arbre de funcions (cal per veure «com s'ha fet»)
`cad/solidworks/MacroLilHopper.bas` construeix cada peça amb un croquis + una extrusió per capa (arbre de funcions real, amb noms:
«Croquis Espiga» → «Espiga», «Base coberta», «Bosses mast», «Nous M3», «Forats M3», «Columnes», «Placa LD19»). Els croquis porten
cotes de mida (diàmetres, amples, radis, entre cares); les posicions NO estan acotades (croquis en blau, sub-definits): surten de `cad/params.py`.
La crida d'extrusió correspon a la signatura `FeatureExtrusion2` (23 arguments) de SolidWorks. Si cal fer-ho manualment, vegeu el Camí B.
**Error 91 anterior (corregit, sessió 4):** els procediments auxiliars eren públics i SolidWorks els oferia com a macros; si s'executava
`BeginSketch` (el 1r de la llista alfabètica) en lloc de `main`, el document era `Nothing`. Ara **només `main`** es pot executar.
1. `Fitxer > Nou > Peça` (EN: `File > New > Part > OK`; buida). Una peça nova per a cada opció. Si no veus el menú, passa el ratolí pel logo de SOLIDWORKS (a dalt a l'esquerra).
2. `Eines > Macro > Nou…` (EN: `Tools > Macro > New…`) → desa-la com `LilHopper.swp`; s'obre l'editor VBA. Selecciona-ho TOT (Ctrl+A), esborra-ho
   i **enganxa el contingut de `MacroLilHopper.bas`**. (Si fas servir `Fitxer > Importa` en lloc d'enganxar, esborra el `Module1` buit.) Desa (Ctrl+S) i tanca l'editor (EN: `File > Close and Return to SOLIDWORKS`).
3. Amb la peça buida activa: `Eines > Macro > Executa…` (EN: `Tools > Macro > Run…`) → `LilHopper.swp` → `Open`. Si surt una llista de procediments, tria **`main`** → `Run` (ha de ser l'únic). Escriu **2**
   (placa inferior: és la més simple; prova-la primer).
4. Al final surt el missatge **«Lil-Hopper 4.1 - verificació»** amb volum, Z i nombre de cossos comparats amb CadQuery; ha de dir **OK**.
   Esperat: placa inferior **10590 mm³**, mast **13327 mm³**, coberta **17402 mm³**
   (sense l'avellanat; passa a 17329 mm³ en afegir-lo amb l'Assistent de forats DIN 7991 M3). A l'arbre (EN: *FeatureManager design tree*, panell esquerre), fes doble clic a cada croquis per veure'n les cotes. Desa: EN `File > Save As` → `.SLDPRT`. Per a la peça següent: peça nova i `Tools > Macro > Run…` (no cal tornar a enganxar).
5. Si apareix un missatge d'error, indica el **pas** (capa i acció). Per veure la línia exacta d'un error, a l'editor VBA es pot activar `Const DEPURA As Boolean = True`.
   Si les cotes donen problemes (finestres o errors en posar-les), posa `Const COTES As Boolean = False`: la geometria no canvia.
### C2. Acoblament amb les peces de la macro (NO facis coincidir els orígens)
Cada peça de la macro té l'origen a la seva base, per això amb els orígens coincidents es travessen. Ordre de baix a dalt:
**placa inferior (2) → frame (no modelat, 3.3 mm) → coberta (1) → mast (3)**. Prenent l'origen de la coberta (= cara inferior del frame):
placa inferior de z = −3.5 a 0, coberta de 0 a 7.8 (l'espiga de 3.3 mm entra al forat del frame), mast de 7.8 a 30.3 mm.
1. EN `File > New > Assembly` → `Browse…` → coberta → ✓ verda (queda fixa a l'origen). EN `Insert > Component > Existing Part/Assembly…` → mast i placa inferior.
2. EN `Insert > Mate…`, mast: *Right Plane*↔*Right Plane* **Coincident**; *Top Plane*↔*Top Plane* **Coincident**; *Front Plane*↔*Front Plane* **Distance 7.8 mm**
   (amunt; si queda a sota, `Flip dimension`). Placa inferior: els mateixos, amb **Distance 3.5 mm** (avall). Si una peça gira, botó `Aligned/Anti-Aligned`.
3. EN `Evaluate > Interference Detection > Calculate` → *No Interferences* (contactes de cares que només es toquen = correcte). Les columnes del mast cauen damunt dels
   reforços de la coberta, i els forats M3 de la placa inferior, sota els de subjecció.
Coordenades **locals** (z ≥ 0): per a l'acoblament, deck +3.3 mm, placa inferior +6.8 mm i mast −4.5 mm
respecte del STEP d'acoblament (que ja té tot col·locat: Camí 0).

## Camí A — importar peça a peça (5 min)
1. `Fitxer > Obre` → tipus *STEP (*.step)* → `deck.step`. Obre'l com a **PEÇA** (.sldprt), NO com a acoblament: cada STEP
   és un sol sòlid. A *Opcions* comprova que s'importa com a sòlid (no superfície). Repeteix amb `underplate.step` i `mast.step`.
   L'acoblament es crea després, al pas 4.
2. Material: *Edita material > Material personalitzat*, densitat **1270 kg/m³** (PETG, HIPÒTESI ρ = 1.27 g/cm³).
3. **Verificació (obligatòria):** `Eines > Avalua > Propietats físiques`. Han de sortir (tolerància ±0.5 %):

| Peça | Volum esperat [mm³] | Massa esperada [g] | Caixa envolvent (X × Y × Z) [mm] |
|---|---|---|---|
| deck | 17329 | 22.0 | 76 × 104 × 7.8 |
| underplate | 10590 | 13.4 | 44 × 100 × 3.5 |
| mast | 13327 | 16.9 | 69 × 71 (columnes) / placa 72 × 76 × 22.5 |

   Si el volum no quadra, el STEP s'ha importat malament: no continuïs.
4. **Acoblament:** `Fitxer > Nou > Acoblament`; insereix les 3 peces i **fixa-les a l'origen** (cap relació de posició: ja
   comparteixen coordenades; z = 0 és la cara superior del frame, que ocupa z ∈ [−3.3, 0]).
   Insereix també el frame (STEP del company) al mateix origen i comprova `Avalua > Interferència`: ha de sortir **0** entre
   les 3 peces; la coberta/placa inferior només han de tocar el frame (si el forat real no és 23.7 mm, canvia `SQ_HOLE` i regenera).
5. L'avellanat dels 4 cargols de subjecció ja és al model (con Ø3.2 → Ø6.4, 1.7 mm). Si el STEP no el porta,
   afegeix-lo amb *Assistent de forats > Avellanat > DIN 7991 M3*.

## Camí B — refer-les paramètricament (si et demanen l'arbre de funcions)
Tots els croquis al **Plànol Alçat** (Front Plane): x,y del croquis = X,Y de la peça; l'extrusió va en +Z.
Per a una alçada d'inici diferent de 0: *Extrusió de base > Condició inicial: Desplaçament* (valor = z inicial).
Encaixa els croquis amb cota intel·ligent; els hexàgons són polígons de 6 costats **circumscrits Ø6.58** (cara-cara 5.7).
Un croquis amb contorns interiors s'extrudeix amb forats automàticament (no calen talls).

### B1. Coberta (`deck`)
| # | Croquis (contorns) | Extrusió |
|---|---|---|
| 1 | Rectangle 76 × 104 centrat, cantonades R14; **finestres** rectangulars 32 × 14 centrades a (0, ±25); **forats** Ø3.2 a (14, 38), (-14, 38), (14, -38), (-14, -38); **hexàgons** (nous) a (31, 32), (-31, 32), (31, -32), (-31, -32); **finestra de cables** quadrat 17 centrat | z = 0 → 2.5 |
| 2 | **Boss** de la columna: cercles Ø10 a (31, 32), (-31, 32), (31, -32), (-31, -32), amb forat interior Ø3.2 | z = 2.5 → 4.5 |
| 3 | **Espiga:** quadrat 23.2 exterior, quadrat 17 interior (buit), centrats | z = −3.3 → 0 |
| 4 | Avellanat DIN 7991 M3 als 4 forats de subjecció (Assistent de forats), cares superiors | — |

### B2. Placa inferior (`underplate`) — z de −6.8 a −3.3
Comú als dos croquis: rectangle 44 × 100 centrat amb cantonades R6; finestra de cables quadrat 17;
finestres 26 × 18 centrades a (0, ±21); ranures de brida 1.8 × 4 centrades a (±18, ±20).
| # | Croquis addicional | Extrusió |
|---|---|---|
| 1 | **hexàgons** (nous) a (14, 38), (-14, 38), (14, -38), (-14, -38) | z = −6.8 → −4.3 (profunditat 2.5) |
| 2 | **forats** Ø3.2 a les mateixes posicions | z = −4.3 → −3.3 |

### B3. Mast (`mast`) — z de 4.5 a 27
| # | Croquis | Extrusió |
|---|---|---|
| 1 | **Columnes:** cercles Ø7 amb forat Ø3.2 a (31, 32), (-31, 32), (31, -32), (-31, -32) | z = 4.5 → 24.5 |
| 2 | **Placa:** rectangle 72 × 76 centrat, R4; forats Ø3.2 a les 4 columnes; forats Ø2.4 del LD19 a (-23.4, 21.28), (23.4, 21.28), (0, -10.64); finestra 32 × 33 centrada a (0, 9.5) | z = 24.5 → 27 |

## Fabricació i muntatge (HIPÒTESI de paràmetres; no hi ha font)
- **Material:** PETG (ρ 1.27 g/cm³, HIPÒTESI). **Mètode:** FDM, broquet 0.4 mm, capa 0.2 mm, 4 perímetres, farciment 25 %.
- **Orientació:** deck i underplate planes sobre el llit (espiga cap amunt/avall segons el slicer: sense suports si l'espiga queda a dalt);
  mast amb la **placa sobre el llit i les columnes cap amunt** (les columnes treballen en flexió: capes perpendiculars = punt feble; per això el FS ≈ 21 amb σ_Z conservadora).
- **Ferreteria (compra):** 4× M3×10 avellanats (subjecció), 8× femella M3, 4× M3×30 (mast), 4× M2×6 (LD19).
  Longituds deduïdes de la geometria: subjecció = 2.5 (coberta) + 3.3 (frame) + 3.5 (placa inf.) = 9.3 mm;
  mast = 27 mm. Massa de ferreteria = HIPÒTESI (al BOM).
- **Pixhawk 4:** sobre espuma antivibració 3 mm (HIPÒTESI de gruix), segons PX4 (`vibration_isolation`); sense cargols.
- **Pi Zero 2 W:** sota la placa inferior, amb 2 brides a les ranures. **Bateria:** NO dissenyada (PENDENT).

## Pla d'escaneig i límits
- Pla del LD19 a **54 mm** sobre la cara superior del frame (hèlixs a 20 mm = HIPÒTESI).
- Distància en planta coberta–discs d'hèlix: **3.8 mm** (mínim exigit pel test: 2 mm).
- Compte: la columna (±31, ±32) cau **sobre el braç** del frame (línia de braç y = x); la coberta descansa sobre el braç i la femella queda
  al buit de la coberta, recolzada sobre la fibra: **comprova al taller que no hi ha cap forat/relleu al braç en aquesta posició**.
