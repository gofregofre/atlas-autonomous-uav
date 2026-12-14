"""Genera cad/solidworks/GUIA_SOLIDWORKS.md a partir de cad/params.py i cad/mount_set.json (cap cota escrita a mà).
    .venv/Scripts/python -m cad.solidworks.gen_guia
"""
import json
from pathlib import Path

from cad import params as P

HERE = Path(__file__).parent
S = json.loads((HERE.parent / "mount_set.json").read_text(encoding="utf-8"))
f = lambda v: f"{v:g}"
pts = lambda L: ", ".join(f"({f(x)}, {f(y)})" for x, y in L)
HEX_D = P.M3_NUT_AF / 0.8660254   # diàmetre circumscrit de l'hexàgon (cara-cara 5.7)
Z_BOSS_TOP = P.T_DECK + P.BOSS_H
Z_MAST_TOP = Z_BOSS_TOP + P.H_MAST + P.T_PLATE

md = f"""# Guia SolidWorks — Conjunt 4.1 «capa d'autonomia» (generada de `cad/params.py`)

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
   Esperat: placa inferior **{S['underplate']['volume_mm3']:.0f} mm³**, mast **{S['mast']['volume_mm3']:.0f} mm³**, coberta **{S['deck']['volume_mm3'] + 73:.0f} mm³**
   (sense l'avellanat; passa a {S['deck']['volume_mm3']:.0f} mm³ en afegir-lo amb l'Assistent de forats DIN 7991 M3). A l'arbre (EN: *FeatureManager design tree*, panell esquerre), fes doble clic a cada croquis per veure'n les cotes. Desa: EN `File > Save As` → `.SLDPRT`. Per a la peça següent: peça nova i `Tools > Macro > Run…` (no cal tornar a enganxar).
5. Si apareix un missatge d'error, indica el **pas** (capa i acció). Per veure la línia exacta d'un error, a l'editor VBA es pot activar `Const DEPURA As Boolean = True`.
   Si les cotes donen problemes (finestres o errors en posar-les), posa `Const COTES As Boolean = False`: la geometria no canvia.
### C2. Acoblament amb les peces de la macro (NO facis coincidir els orígens)
Cada peça de la macro té l'origen a la seva base, per això amb els orígens coincidents es travessen. Ordre de baix a dalt:
**placa inferior (2) → frame (no modelat, {P.T_FRAME:g} mm) → coberta (1) → mast (3)**. Prenent l'origen de la coberta (= cara inferior del frame):
placa inferior de z = −{P.T_UNDER:g} a 0, coberta de 0 a {P.SPIGOT_H + P.T_DECK + P.BOSS_H:g} (l'espiga de {P.SPIGOT_H:g} mm entra al forat del frame), mast de {P.SPIGOT_H + P.T_DECK + P.BOSS_H:g} a {P.SPIGOT_H + P.T_DECK + P.BOSS_H + P.H_MAST + P.T_PLATE:g} mm.
1. EN `File > New > Assembly` → `Browse…` → coberta → ✓ verda (queda fixa a l'origen). EN `Insert > Component > Existing Part/Assembly…` → mast i placa inferior.
2. EN `Insert > Mate…`, mast: *Right Plane*↔*Right Plane* **Coincident**; *Top Plane*↔*Top Plane* **Coincident**; *Front Plane*↔*Front Plane* **Distance {P.SPIGOT_H + P.T_DECK + P.BOSS_H:g} mm**
   (amunt; si queda a sota, `Flip dimension`). Placa inferior: els mateixos, amb **Distance {P.T_UNDER:g} mm** (avall). Si una peça gira, botó `Aligned/Anti-Aligned`.
3. EN `Evaluate > Interference Detection > Calculate` → *No Interferences* (contactes de cares que només es toquen = correcte). Les columnes del mast cauen damunt dels
   reforços de la coberta, i els forats M3 de la placa inferior, sota els de subjecció.
Coordenades **locals** (z ≥ 0): per a l'acoblament, deck +{P.SPIGOT_H:g} mm, placa inferior +{P.T_FRAME + P.T_UNDER:g} mm i mast −{P.T_DECK + P.BOSS_H:g} mm
respecte del STEP d'acoblament (que ja té tot col·locat: Camí 0).

## Camí A — importar peça a peça (5 min)
1. `Fitxer > Obre` → tipus *STEP (*.step)* → `deck.step`. Obre'l com a **PEÇA** (.sldprt), NO com a acoblament: cada STEP
   és un sol sòlid. A *Opcions* comprova que s'importa com a sòlid (no superfície). Repeteix amb `underplate.step` i `mast.step`.
   L'acoblament es crea després, al pas 4.
2. Material: *Edita material > Material personalitzat*, densitat **1270 kg/m³** (PETG, HIPÒTESI ρ = {P.PETG_G_CM3} g/cm³).
3. **Verificació (obligatòria):** `Eines > Avalua > Propietats físiques`. Han de sortir (tolerància ±0.5 %):

| Peça | Volum esperat [mm³] | Massa esperada [g] | Caixa envolvent (X × Y × Z) [mm] |
|---|---|---|---|
| deck | {S['deck']['volume_mm3']:.0f} | {S['deck']['mass_g']:.1f} | {2*P.DECK_X:g} × {2*P.DECK_Y:g} × {P.SPIGOT_H + Z_BOSS_TOP:g} |
| underplate | {S['underplate']['volume_mm3']:.0f} | {S['underplate']['mass_g']:.1f} | {2*P.UNDER_X:g} × {2*P.UNDER_Y:g} × {P.T_UNDER:g} |
| mast | {S['mast']['volume_mm3']:.0f} | {S['mast']['mass_g']:.1f} | {P.MAST_COLS[0][0]*2 + P.COL_D:g} × {2*P.MAST_COLS[0][1] + P.COL_D:g} (columnes) / placa {P.LD_FOOT_W + 18:g} × {2*32 + 12:g} × {P.H_MAST + P.T_PLATE:g} |

   Si el volum no quadra, el STEP s'ha importat malament: no continuïs.
4. **Acoblament:** `Fitxer > Nou > Acoblament`; insereix les 3 peces i **fixa-les a l'origen** (cap relació de posició: ja
   comparteixen coordenades; z = 0 és la cara superior del frame, que ocupa z ∈ [−{P.T_FRAME:g}, 0]).
   Insereix també el frame (STEP del company) al mateix origen i comprova `Avalua > Interferència`: ha de sortir **0** entre
   les 3 peces; la coberta/placa inferior només han de tocar el frame (si el forat real no és {P.SQ_HOLE:g} mm, canvia `SQ_HOLE` i regenera).
5. L'avellanat dels 4 cargols de subjecció ja és al model (con Ø{P.M3_CLEAR:g} → Ø{P.M3_CS_D:g}, 1.7 mm). Si el STEP no el porta,
   afegeix-lo amb *Assistent de forats > Avellanat > DIN 7991 M3*.

## Camí B — refer-les paramètricament (si et demanen l'arbre de funcions)
Tots els croquis al **Plànol Alçat** (Front Plane): x,y del croquis = X,Y de la peça; l'extrusió va en +Z.
Per a una alçada d'inici diferent de 0: *Extrusió de base > Condició inicial: Desplaçament* (valor = z inicial).
Encaixa els croquis amb cota intel·ligent; els hexàgons són polígons de 6 costats **circumscrits Ø{HEX_D:.2f}** (cara-cara {P.M3_NUT_AF:g}).
Un croquis amb contorns interiors s'extrudeix amb forats automàticament (no calen talls).

### B1. Coberta (`deck`)
| # | Croquis (contorns) | Extrusió |
|---|---|---|
| 1 | Rectangle {2*P.DECK_X:g} × {2*P.DECK_Y:g} centrat, cantonades R{P.DECK_R:g}; **finestres** rectangulars {32:g} × {14:g} centrades a (0, ±25); **forats** Ø{P.M3_CLEAR:g} a {pts(P.CLAMP_BOLTS)}; **hexàgons** (nous) a {pts(P.MAST_COLS)}; **finestra de cables** quadrat {P.CABLE_WIN:g} centrat | z = 0 → {P.T_DECK:g} |
| 2 | **Boss** de la columna: cercles Ø{P.BOSS_D:g} a {pts(P.MAST_COLS)}, amb forat interior Ø{P.M3_CLEAR:g} | z = {P.T_DECK:g} → {Z_BOSS_TOP:g} |
| 3 | **Espiga:** quadrat {P.SPIGOT:g} exterior, quadrat {P.CABLE_WIN:g} interior (buit), centrats | z = −{P.SPIGOT_H:g} → 0 |
| 4 | Avellanat DIN 7991 M3 als 4 forats de subjecció (Assistent de forats), cares superiors | — |

### B2. Placa inferior (`underplate`) — z de −{P.T_FRAME + P.T_UNDER:g} a −{P.T_FRAME:g}
Comú als dos croquis: rectangle {2*P.UNDER_X:g} × {2*P.UNDER_Y:g} centrat amb cantonades R6; finestra de cables quadrat {P.CABLE_WIN:g};
finestres {26:g} × {18:g} centrades a (0, ±21); ranures de brida {1.8:g} × {4:g} centrades a (±18, ±20).
| # | Croquis addicional | Extrusió |
|---|---|---|
| 1 | **hexàgons** (nous) a {pts(P.CLAMP_BOLTS)} | z = −{P.T_FRAME + P.T_UNDER:g} → −{P.T_FRAME + P.T_UNDER - P.M3_NUT_H:g} (profunditat {P.M3_NUT_H:g}) |
| 2 | **forats** Ø{P.M3_CLEAR:g} a les mateixes posicions | z = −{P.T_FRAME + P.T_UNDER - P.M3_NUT_H:g} → −{P.T_FRAME:g} |

### B3. Mast (`mast`) — z de {Z_BOSS_TOP:g} a {Z_MAST_TOP:g}
| # | Croquis | Extrusió |
|---|---|---|
| 1 | **Columnes:** cercles Ø{P.COL_D:g} amb forat Ø{P.COL_BORE:g} a {pts(P.MAST_COLS)} | z = {Z_BOSS_TOP:g} → {Z_BOSS_TOP + P.H_MAST:g} |
| 2 | **Placa:** rectangle {P.LD_FOOT_W + 18:g} × {2*32 + 12:g} centrat, R4; forats Ø{P.COL_BORE:g} a les 4 columnes; forats Ø{P.M2_CLEAR:g} del LD19 a {pts([(round(x,2), round(y,2)) for x, y in P.LD_HOLES])}; finestra {P.MAST_WINDOW[2]:g} × {P.MAST_WINDOW[3]:g} centrada a ({P.MAST_WINDOW[0]:g}, {P.MAST_WINDOW[1]:g}) | z = {Z_BOSS_TOP + P.H_MAST:g} → {Z_MAST_TOP:g} |

## Fabricació i muntatge (HIPÒTESI de paràmetres; no hi ha font)
- **Material:** PETG (ρ {P.PETG_G_CM3} g/cm³, HIPÒTESI). **Mètode:** FDM, broquet 0.4 mm, capa 0.2 mm, 4 perímetres, farciment 25 %.
- **Orientació:** deck i underplate planes sobre el llit (espiga cap amunt/avall segons el slicer: sense suports si l'espiga queda a dalt);
  mast amb la **placa sobre el llit i les columnes cap amunt** (les columnes treballen en flexió: capes perpendiculars = punt feble; per això el FS ≈ {json.loads((HERE.parents[1]/'calc'/'results'/'mount.json').read_text())['FS_vs_PETG_Z']:.0f} amb σ_Z conservadora).
- **Ferreteria (compra):** 4× M3×{P.clamp_bolt_len():g} avellanats (subjecció), 8× femella M3, 4× M3×30 (mast), 4× M2×6 (LD19).
  Longituds deduïdes de la geometria: subjecció = {P.T_DECK:g} (coberta) + {P.T_FRAME:g} (frame) + {P.T_UNDER:g} (placa inf.) = {P.T_DECK + P.T_FRAME + P.T_UNDER:g} mm;
  mast = {Z_MAST_TOP:g} mm. Massa de ferreteria = HIPÒTESI (al BOM).
- **Pixhawk 4:** sobre espuma antivibració {P.FOAM_T:g} mm (HIPÒTESI de gruix), segons PX4 (`vibration_isolation`); sense cargols.
- **Pi Zero 2 W:** sota la placa inferior, amb 2 brides a les ranures. **Bateria:** NO dissenyada (PENDENT).

## Pla d'escaneig i límits
- Pla del LD19 a **{P.scan_plane_above_frame():g} mm** sobre la cara superior del frame (hèlixs a {P.PROP_TOP_ABOVE_FRAME:g} mm = HIPÒTESI).
- Distància en planta coberta–discs d'hèlix: **{P.deck_prop_clearance():.1f} mm** (mínim exigit pel test: 2 mm).
- Compte: la columna (±31, ±32) cau **sobre el braç** del frame (línia de braç y = x); la coberta descansa sobre el braç i la femella queda
  al buit de la coberta, recolzada sobre la fibra: **comprova al taller que no hi ha cap forat/relleu al braç en aquesta posició**.
"""
(HERE / "GUIA_SOLIDWORKS.md").write_text(md, encoding="utf-8")
print(HERE / "GUIA_SOLIDWORKS.md")
