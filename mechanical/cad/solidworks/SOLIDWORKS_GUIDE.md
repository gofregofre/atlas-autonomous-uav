> **Language:** **English** | [Català](ca/GUIA_SOLIDWORKS.md)

# SolidWorks Guide — Task 4.1 "Autonomy Layer" Assembly (Generated from `cad/params.py`)

**All 3 parts are already created** (CadQuery, validated by unit tests: valid solids, zero interferences):
`cad/out/deck.step`, `cad/out/underplate.step`, `cad/out/mast.step` (mm, shared origin).
**Status:** geometry verified by unit tests (valid solids, zero interference) and tested in SolidWorks at the university.
Frame planform dimensions are an **ASSUMPTION** (extracted from `mides_dron.jpg`, unmeasured).

## Path 0 — Single Assembly File (Easiest)
`cad/out/conjunt_capa_autonomia.step` contains all 3 parts already positioned (`deck`, `underplate`, `mast` components).
`File > Open` → STEP → when prompted, select **Assembly** (import diagnostics: Yes). Components are already in place; no
mating or fixing is needed. Still verify volumes (Path A table: open each component) and `Evaluate > Interference Detection` = 0.

## Path C — Macro with Feature Tree (Required to Show "How It Was Built")
`cad/solidworks/MacroLilHopper.bas` builds each part with one sketch + one extrusion per layer (a genuine feature tree, with named features:
"Croquis Espiga" → "Espiga", "Base coberta", "Bosses mast", "Nous M3", "Forats M3", "Columnes", "Placa LD19"). Sketches include
size dimensions (diameters, widths, radii, across-flats); positions are NOT dimensioned (blue, under-defined sketches): they come from `cad/params.py`.
The extrusion call matches SolidWorks' `FeatureExtrusion2` signature (23 arguments). If manual modeling is required, see Path B.
**Previous Error 91 (fixed, session 4):** helper procedures were public and SolidWorks listed them as runnable macros; if
`BeginSketch` (1st alphabetically) was run instead of `main`, the active document was `Nothing`. Now **only `main`** can be executed.
1. `File > New > Part > OK` (blank part). Create a new part for each option. If the menu bar is hidden, hover over the SOLIDWORKS logo (top-left).
2. `Tools > Macro > New…` → save as `LilHopper.swp`; the VBA editor opens. Select ALL (Ctrl+A), delete it,
   and **paste the contents of `MacroLilHopper.bas`**. (If using `File > Import` instead of pasting, delete the empty `Module1`.) Save (Ctrl+S) and close the editor (`File > Close and Return to SOLIDWORKS`).
3. With the blank part active: `Tools > Macro > Run…` → `LilHopper.swp` → `Open`. If a procedure list appears, choose **`main`** → `Run` (it should be the only one). Enter **2**
   (underplate: the simplest part; test it first).
4. At the end, the **"Lil-Hopper 4.1 - verificació"** dialog displays volume, Z height, and body count compared against CadQuery; it must say **OK**.
   Expected values: underplate **10,590 mm³**, mast **13,327 mm³**, deck **17,402 mm³**
   (without countersinks; drops to 17,329 mm³ after adding them via Hole Wizard DIN 7991 M3). In the *FeatureManager design tree* (left panel), double-click each sketch to inspect its dimensions. Save via `File > Save As` → `.SLDPRT`. For the next part: open a new part and run `Tools > Macro > Run…` (no need to paste again).
5. If an error message appears, note the **step** (layer and action). To see the exact line of an error, set `Const DEPURA As Boolean = True` in the VBA editor.
   If dimensions cause issues (pop-ups or errors while adding them), set `Const COTES As Boolean = False`: geometry remains unchanged.
### C2. Assembling the Macro Parts (Do NOT Coincide Origins)
Each macro part has its origin at its own base, so coinciding origins causes parts to intersect. Bottom-to-top stack order:
**underplate (2) → frame (not modeled, 3.3 mm) → deck (1) → mast (3)**. Taking the deck origin (= bottom face of the frame):
underplate from z = −3.5 to 0, deck from 0 to 7.8 (the 3.3 mm spigot fits into the frame cutout), mast from 7.8 to 30.3 mm.
1. `File > New > Assembly` → `Browse…` → deck → green ✓ (fixed at origin). `Insert > Component > Existing Part/Assembly…` → mast and underplate.
2. `Insert > Mate…`, mast: *Right Plane* ↔ *Right Plane* **Coincident**; *Top Plane* ↔ *Top Plane* **Coincident**; *Front Plane* ↔ *Front Plane* **Distance 7.8 mm**
   (upward; if placed below, click `Flip dimension`). Underplate: same planes, with **Distance 3.5 mm** (downward). If a part flips orientation, toggle `Aligned/Anti-Aligned`.
3. `Evaluate > Interference Detection > Calculate` → *No Interferences* (touching faces with zero overlap = correct). The mast standoffs land on the
   deck bosses, and the M3 holes on the underplate align beneath the clamping holes.
**Local** coordinates (z ≥ 0): for assembly, deck +3.3 mm, underplate +6.8 mm, and mast −4.5 mm
relative to the assembly STEP file (which already has everything positioned: Path 0).

## Path A — Import Part by Part (5 min)
1. `File > Open` → file type *STEP (*.step)* → `deck.step`. Open it as a **PART** (`.sldprt`), NOT as an assembly: each STEP
   is a single solid body. Under *Options*, verify that it imports as a solid (not surfaces). Repeat for `underplate.step` and `mast.step`.
   Create the assembly afterward in step 4.
2. Material: *Edit Material > Custom Material*, density **1270 kg/m³** (PETG, ASSUMPTION ρ = 1.27 g/cm³).
3. **Verification (mandatory):** `Tools > Evaluate > Mass Properties`. Results must match (tolerance ±0.5 %):

| Part | Expected volume [mm³] | Expected mass [g] | Bounding box (X × Y × Z) [mm] |
|---|---|---|---|
| deck | 17329 | 22.0 | 76 × 104 × 7.8 |
| underplate | 10590 | 13.4 | 44 × 100 × 3.5 |
| mast | 13327 | 16.9 | 69 × 71 (columns) / plate 72 × 76 × 22.5 |

   If the volume does not match, the STEP imported incorrectly: do not proceed.
4. **Assembly:** `File > New > Assembly`; insert all 3 parts and **fix them at the origin** (no mates required: they already
   share a common coordinate system; z = 0 is the top face of the frame, which spans z ∈ [−3.3, 0]).
   Also insert the frame (teammate's STEP) at the same origin and check `Evaluate > Interference Detection`: it must report **0** between
   the 3 parts; the deck and underplate should only make surface contact with the frame (if the actual cutout is not 23.7 mm, update `SQ_HOLE` and regenerate).
5. The countersinks for the 4 clamping screws are already modeled (cone Ø3.2 → Ø6.4, 1.7 mm). If the STEP does not include them,
   add them with *Hole Wizard > Countersink > DIN 7991 M3*.

## Path B — Rebuild Parametrically (If a Manual Feature Tree Is Requested)
All sketches lie on the **Front Plane**: sketch x, y = part X, Y; extrusions go in +Z.
For a starting height other than 0: *Boss-Extrude > From: Offset* (value = initial z).
Constrain sketches with Smart Dimension; hexagons are 6-sided **circumscribed polygons Ø6.58** (across flats 5.7).
A sketch containing inner contours automatically extrudes with through-holes (no separate cut features needed).

### B1. Deck (`deck`)
| # | Sketch (contours) | Extrusion |
|---|---|---|
| 1 | Centered 76 × 104 rectangle, R14 fillets; rectangular **cutouts** 32 × 14 centered at (0, ±25); Ø3.2 **holes** at (14, 38), (-14, 38), (14, -38), (-14, -38); **hexagons** (nut traps) at (31, 32), (-31, 32), (31, -32), (-31, -32); centered 17 mm square **cable pass-through** | z = 0 → 2.5 |
| 2 | Column **bosses**: Ø10 circles at (31, 32), (-31, 32), (31, -32), (-31, -32), with Ø3.2 inner holes | z = 2.5 → 4.5 |
| 3 | **Spigot:** 23.2 mm outer square, 17 mm inner square (hollow), centered | z = −3.3 → 0 |
| 4 | DIN 7991 M3 countersinks on the 4 clamping holes (Hole Wizard), top faces | — |

### B2. Underplate (`underplate`) — z from −6.8 to −3.3
Common to both sketches: centered 44 × 100 rectangle with R6 fillets; 17 mm square cable pass-through;
26 × 18 cutouts centered at (0, ±21); 1.8 × 4 zip-tie slots centered at (±18, ±20).
| # | Additional sketch contours | Extrusion |
|---|---|---|
| 1 | **Hexagons** (nut traps) at (14, 38), (-14, 38), (14, -38), (-14, -38) | z = −6.8 → −4.3 (depth 2.5) |
| 2 | Ø3.2 **holes** at the same coordinates | z = −4.3 → −3.3 |

### B3. Mast (`mast`) — z from 4.5 to 27
| # | Sketch | Extrusion |
|---|---|---|
| 1 | **Columns:** Ø7 circles with Ø3.2 bores at (31, 32), (-31, 32), (31, -32), (-31, -32) | z = 4.5 → 24.5 |
| 2 | **Plate:** centered 72 × 76 rectangle, R4 fillets; Ø3.2 holes at the 4 columns; LD19 Ø2.4 mounting holes at (-23.4, 21.28), (23.4, 21.28), (0, -10.64); 32 × 33 cutout centered at (0, 9.5) | z = 24.5 → 27 |

## Manufacturing and Assembly (Parameter ASSUMPTIONS; No External Source)
- **Material:** PETG (ρ = 1.27 g/cm³, ASSUMPTION). **Process:** FDM, 0.4 mm nozzle, 0.2 mm layer height, 4 perimeters, 25 % infill.
- **Print orientation:** deck and underplate flat on the build plate (spigot facing up/down depending on slicer: support-free if the spigot faces up);
  mast with the **plate on the build plate and columns pointing upward** (columns load in bending: perpendicular layer lines = weak plane; hence FS ≈ 21 using conservative σ_Z).
- **Hardware (to purchase):** 4× M3×10 countersunk screws (clamping), 8× M3 nuts, 4× M3×30 screws (mast), 4× M2×6 screws (LD19).
  Lengths derived from geometry: clamping stack = 2.5 (deck) + 3.3 (frame) + 3.5 (underplate) = 9.3 mm;
  mast stack = 27 mm. Hardware mass = ASSUMPTION (in the BOM).
- **Pixhawk 4:** mounted on 3 mm vibration-damping foam (thickness ASSUMPTION), per PX4 (`vibration_isolation`); no screws.
- **Pi Zero 2 W:** beneath the underplate, secured with 2 zip ties through the slots. **Battery mount:** NOT designed (PENDING).

## Scan Plane and Clearances
- LD19 scan plane at **54 mm** above the top face of the frame (propellers at 20 mm = ASSUMPTION).
- In-plane clearance between deck and propeller discs: **3.8 mm** (minimum enforced by unit test: 2 mm).
- Caution: the (±31, ±32) column lands **over the frame arm** (arm centerline y = x); the deck rests on the arm and the nut sits
  inside the deck pocket, backed by the carbon fiber: **verify in the workshop that there is no hole or relief on the arm at this location**.
