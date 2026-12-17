# 4.1 Mechanical Engineering Department — "Autonomy Layer" Assembly

*(All figures in this section are generated directly from the repository scripts: `cad/params.py`, `cad/mount_set.json`, `calc/results/mount.json`, and `bom/bom_model.py`; all assumptions are explicitly flagged.)*

## What Part I Designed and Why

When I approached the mechanical design task, one thing was clear from day one: I did not want to model an isolated bracket just to check a box, but rather design an integrated assembly that would **directly complement my optional GNC work** and give physical coherence to the entire project. Since my goal was to convert the Lil-Hopper into an autonomous UAV (2D LiDAR + IMU, ROS 2 SLAM, and PX4 running on the Pixhawk 4), the physical limitation of the workshop airframe was immediately apparent.

The carbon-fiber (CF) frame provides no usable mounting surface or bolt pattern for this avionics stack: the central body is approximately 66 mm wide, features a 23.7 mm square central cutout, and has **no mounting hole pattern** (planform extracted from `mides_dron.jpg`, ASSUMPTION ±3 mm; plate thickness **3.3 mm, measured** in the workshop), so the Pixhawk 4 (44 × 84 × 12 mm) simply does not fit on top of it. To solve this without modifying the carbon fiber, I architected a **modular 3-piece assembly** — the "autonomy layer" — that mounts by clamping:

| Part | Function | Mass* |
|---|---|---|
| Deck | Sits on top of the frame; features a square spigot that registers the assembly in the central cutout, provides a platform for the Pixhawk 4 on vibration-damping foam, and offers 4 mounting bosses for the mast | 22.0 g |
| Underplate | Sits beneath the frame; houses the 4 M3 clamping nuts, opens a central cable pass-through window, and integrates zip-tie slots to secure the Raspberry Pi Zero 2 W | 13.4 g |
| LiDAR Mast | Upper plate with the 3 LD19 mounting holes supported by 4 hollow standoffs; raises the scan plane to **54 mm** above the frame | 16.9 g |

\* Solid volume × 1.27 g/cm³ (conservative upper bound, ρ ASSUMPTION). Total **52.4 g**.

The key mechanical design decision was to fasten the entire assembly by **clamping**: 4 M3 bolts pass through the open air between the arms (with ≥ 4.4 mm clearance from the carbon fiber) and compress the deck and underplate against the chassis, while the central spigot prevents any in-plane translation or rotation. This avoids drilling into the carbon fiber (which would weaken the plate and generate hazardous carbon dust). At the same time, it elevates the LiDAR for an unobstructed 360° field of view above the propellers and flight controller, and leaves space to mount the Pixhawk 4 on vibration-isolation foam as recommended by PX4.

**Sandwich stack order (bottom to top):**

1. **Raspberry Pi Zero 2 W**, beneath the underplate, secured with zip ties through the integrated slots.
2. **Underplate** (3.5 mm), with hexagonal pockets for the 4 M3 clamping nuts.
3. **Carbon-fiber frame** (**3.3 mm, measured** in the workshop). The deck's **hollow spigot** (23.2 mm outer width, 0.25 mm clearance per side) seats into the 23.7 mm square cutout and leaves the center open: a **17 × 17 mm** direct cable pass-through between the Pi and the Pixhawk.
4. **Deck** (2.5 mm), carrying the **Pixhawk 4 on 3 mm vibration-damping foam**.
5. **Mast** (20 mm standoffs) with the **LD19 LiDAR** mounted on top.

This parametric architecture saved me from a real assembly failure. In the initial iteration I had to assume a 5 mm plate thickness (ASSUMPTION). Once I measured the actual frame in the workshop (3.3 mm), I immediately saw that the original spigot would have been 1.7 mm too long: it would have bottomed out against the underplate before either plate contacted the carbon fiber, so **the clamp would never have tightened**. Because the entire geometry was defined parametrically, I only needed to update `T_FRAME = 3.3` in `cad/params.py` and regenerate the STEP files, STLs, SolidWorks macro, and automated checks (zero interference and vertical clearances), all of which pass again.

**Practical printing recommendation:** make the spigot 0.2 mm shorter than the measured thickness (`SPIGOT_H` parameter) so the clamp continues to tighten properly even with slight thickness tolerances in the actual carbon-fiber plate.

The clamping bolt length follows directly from the stack thickness: 2.5 + 3.3 + 3.5 = 9.3 mm; accordingly, I switched to **M3×10** countersunk screws (replacing the M3×12 screws from the 5 mm version).

![Top-down assembly layout on the frame (planform geometry ASSUMPTION)](figures/layout_planta.png)

## How I Used AI with SolidWorks (My Role as Systems Architect)

I want to be completely transparent about my workflow here. I did not have a SolidWorks license at home (only access on university lab computers), yet I had a clear picture of both what the parts needed to integrate with my GNC architecture and which geometric checks had to pass before printing anything.

My role was that of **mechanical architect and integrator**: I defined all requirements, the sandwich stack order, the drill-free clamping strategy, component dimensions, propeller clearances, and LiDAR scan-plane elevation. From those specifications, **I used AI as an implementation tool** to encode the parametric geometry in Python with CadQuery (`cad/params.py` and `cad/mount_set.py`) and to automatically generate a **SolidWorks VBA macro** (`MacroLilHopper.bas`) from the exact same parameters.

This workflow provided two clear advantages: first, the SolidWorks FeatureManager tree stays clean and readable (one named sketch and one extrusion per layer) rather than an imported dumb solid; second, upon completing each part, the macro itself **automatically compares the volume generated by SolidWorks against the CadQuery model** to verify that not a single dimension was lost along the way.

At the university **I first ran the macro with the 5 mm version**, mated the three parts in an assembly, and manually verified the critical assembly dimensions (deck–underplate gap 5.00 mm, boss–column gap 0 mm, underplate bottom to mast top 35.5 mm), which matched the design to the hundredth of a millimeter. The figure below shows that initial SolidWorks verification; in addition, the deliverable folder (`02_MECANICA_CAD_I_BOM/solidworks_assemblatge/`) includes the native SolidWorks files (`Assem2.SLDASM` and `Part1–3.SLDPRT`) and the turntable and exploded-view sequences exported at the university for the web presentation.

After incorporating the measured 3.3 mm plate thickness, I regenerated the final manufacturing files (`02_MECANICA_CAD_I_BOM/cad_final/{deck,underplate,mast}.step`, `.stl`, and `conjunt_capa_autonomia.step`) and the `MacroLilHopper.bas` macro, where the updated verification values become:

- volumes: deck 17,402 mm³ (17,329 mm³ with countersinks), underplate 10,590 mm³, mast 13,327 mm³;
- assembly dimensions: 3.30 mm, 0 mm, and 33.8 mm;
- assembly mates: mast offset 7.8 mm upward, underplate offset 3.5 mm downward.

To regenerate the native SolidWorks model for the exact 3.3 mm thickness, simply re-run `MacroLilHopper.bas` following `SOLIDWORKS_GUIDE.md`.

![Assembly of the 3 parts in SolidWorks generated via the macro built from params.py (initial lab test with 5 mm frame)](figures/intent_assembly.jpeg)

## Engineering Analysis

### Requirements

| # | Requirement | How My Design Meets It |
|---|---|---|
| R1 | Do not drill the carbon-fiber frame | Clamping + central spigot (bolt clearance ≥ 4.4 mm; verified by unit test) |
| R2 | LiDAR above propellers and Pixhawk | Scan plane at 54 mm; mast plate ≥ 4 mm above Pixhawk (verified by unit test) |
| R3 | Stay clear of propeller discs in planform | 3.8 mm clearance from 4″ propeller discs (verified by unit test) |
| R4 | Controlled mass | 52.4 g solid (upper bound); resulting T/W = 2.10 |
| R5 | Manufacturable without specialized tooling | Support-free FDM 3D printing in PETG |
| R6 | Withstand a hard landing | Mast: FS ≈ 20 under 20 g lateral load (ASSUMPTION) |
| R7 | Clean central cable routing | Clear 17 × 17 mm pass-through window across spigot and underplate |

### Material and Manufacturing Method

I chose **FDM-printed PETG**. I made this decision because it can be printed on any accessible printer, absorbs impact energy better than a more brittle polymer like PLA, and requires no post-processing. Fabricating these parts out of carbon fiber would be overkill: the structural arm already has ample margin (FS ≈ 34 at doubled thrust, Section 4.2), and machining carbon fiber for an auxiliary avionics mount is expensive and creates hazardous dust. *This comparison across candidate materials (PLA, nylon, TPU) is qualitative, based on engineering judgment rather than side-by-side coupon datasheets.*

The proposed printing parameters (ASSUMPTION, to be tuned in the slicer) are: 0.4 mm nozzle, 0.2 mm layer height, 4 perimeters, and 25 % infill. Regarding build orientation, the deck and underplate are printed **flat** and the mast is printed with **its plate on the build bed and the standoffs pointing upward** to eliminate supports. Because interlayer adhesion along Z is the weak plane in this orientation — precisely the direction loaded in bending — I apply a conservative strength value σ_Z = 20 MPa (ASSUMPTION) in the structural check.

The print-ready 3D files are located in `02_MECANICA_CAD_I_BOM/cad_final/` (and `cad/out/` in the repository), accompanied by `SOLIDWORKS_GUIDE.md`.

### Structural Loads

To size the mast, I evaluated a **20 g** lateral impact load case (ASSUMPTION) acting on the LD19 + mast assembly (63.9 g): this yields a lateral force F = 12.5 N shared across the 4 hollow Ø7/Ø3.2 mm columns, modeled as fixed–guided beams (σ = V·H/2·c/I).

| Quantity | Value |
|---|---|
| Column bending stress | 0.97 MPa |
| Safety factor against σ_Z = 20 MPa | 20.5 (18.5–22.6 under ±10 % strength variation) |
| Axial force per column (overturning) | ≈ 4 N |

The safety factor is very high because the standoffs are short (20 mm). **Declared limitations:** these parts were not analyzed via FEA (FEA effort was focused on the structural arm in Section 4.2), both the 20 g shock load and σ_Z are assumptions, and a modal analysis of the assembled stack remains pending (the real arm's first bending mode is around ≈ 122 Hz, but the mounted mast has not been vibration-tested).

### Spare Parts

**Yes, I would keep a complete spare set on hand.** Printing a second set of all three parts costs roughly €1.50 in filament, and in a hard landing these are intentionally the sacrificial ("fuse") components that absorb the impact before the carbon-fiber frame or the LiDAR. Keeping spare M3 hardware on hand is also advisable (price PENDING).

### Cost (BOM, `bom/bom.xlsx`)

| Item | Cost |
|---|---|
| Deck (22.0 g) | €0.62 |
| Underplate (13.4 g) | €0.38 |
| Mast (16.9 g) | €0.47 |
| **Filament for full set (solid mass)** | **€1.47** (at €28.04/kg, Prusament PETG 1 kg incl. VAT, in stock 2026-12-10) |
| Task 4.1 hardware | PENDING |

This calculation accounts for **filament only** (assuming in-house printing, excluding machine depreciation, electricity, and labor, ASSUMPTION). At 25 % actual infill, both mass and material cost will be somewhat lower, but I kept the solid volume as a conservative upper bound.

## System-Level Impact (BOM / F2)

With the actual single-plate 3.3 mm frame (25.9 g), the estimated all-up weight (AUW) is **346 g**, yielding T/W = **2.10** (2.34 at −10 % mass; 1.91 at +10 % mass), hover throttle ≈ 1618 µs, and ideal hover endurance of **≈ 3.6 min** on the 4S 650 mAh battery (80 % usable capacity, ASSUMPTION). The Task 4.1 assembly (52.4 g upper bound) accounts for 15 % of total aircraft mass.

## What I Verified in the Workshop and What Remains Pending

- **Physically verified:**
  - actual frame thickness is **3.3 mm** (already integrated into the final files);
  - the arms are integral to the same monolithic plate, matching the 10.25 mm width estimated from the planform.
- **Pending verification before printing:**
  - exact height of the motor + propeller stack (assumed 20 mm, ASSUMPTION) to confirm ample margin below the 54 mm LiDAR scan plane;
  - confirming there are no cutouts or reliefs on the arms directly underneath the four mast support points;
  - exact planform dimensions of the frame, currently extracted from a photograph (±3 mm).
