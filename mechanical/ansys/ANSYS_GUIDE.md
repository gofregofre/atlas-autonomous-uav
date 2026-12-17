> **Language:** **English** | [Català](ca/GUIA_ANSYS.md)

# Ansys 2025 R1 Guide — Task 4.2 (Carbon-Fiber Arm)

## Plan A — 1 Action (≈ 10–15 min, mostly waiting)
1. Copy the `ansys/` folder (containing `brac.STEP`, `1_workbench_setup.wbjn`, `2_mechanical_brac.py`)
   to **Downloads** (or Desktop/Documents) on the university PC.
2. Open **Workbench 2025 R1** → `File > Scripting > Run Script File…` → `1_workbench_setup.wbjn`.
3. Mechanical will open and automatically configure everything: material, fixed support, force, 3 meshes, 3 solutions, results,
   images, and CSV files. It finishes once `convergencia.csv` and `log.txt` appear in `ansys/results/`.
4. Save the `ansys/results/` folder and run `calc/postprocess.py` for the FEM vs. analytical comparison.

## Plan B1 — If the Journal Fails but Mechanical Opened with the Arm
`Automation > Scripting` → open/paste `2_mechanical_brac.py` → **Run**. Results are written to
`Documents\ATLAS_resultats\`. If it reports that the material is missing, perform step 2 of Plan B2 and run again.

## Plan B2 — Manual Setup (≈ 25 min)
1. Workbench: drag **Static Structural** onto the project schematic.
2. **Engineering Data** → new material `CF_3K_T300`: Density 1407 kg/m³; Isotropic Elasticity
   E = 55,200 MPa, ν = 0.1. (Source and assumptions: `LEDGER.md`.)
3. **Geometry** → Import → `brac.STEP` (units: mm).
4. **Model** (Mechanical): Geometry > solid body > Material = `CF_3K_T300`.
5. **Fixed Support**: flat face at the end y = −62.5 mm (the face joining the frame, 18.5 × 5 mm).
6. **Force**: the 2 inner faces of the Ø7.5 central hole of the motor mount; Define By =
   Components; **Z = +3.567 N** (upward thrust). Y = X = 0.
7. **Mesh**: Element Order = Quadratic; Element Size = 2.5 mm → Solve; record results; repeat with 1.5 mm and 1.0 mm.
8. **Solution**: Equivalent (von-Mises) Stress, Total Deformation, Directional Deformation (Z),
   Force Reaction + Moment Reaction (on the Fixed Support).
9. **Construction Geometry > Path**: from (0, −62, 0) to (0, 50, 0) mm, 113 points. **Normal Stress Y**
   with Scoping Method = Path → right-click > Export > Text File for each mesh.
10. Fill in the table below and capture screenshots (von Mises stress and deformation, fine mesh).

## Verification Checklist Before Leaving (2 min)
- **Reaction Fz ≈ −3.567 N** and **reaction moment ≈ 3.567 × 125 = 446 N·mm**. If these do not match, the force
  or support is misapplied.
- Maximum deformation must occur at the **tip** of the arm (y ≈ 88 mm) and be ~0.35 mm.
- Maximum von Mises stress will occur at the corners of the clamped face and **will grow with mesh refinement**: this is a
  stress singularity (see report, §4.2). It is not an error.

## Template (If Plan A Fails and You Run It Manually)
| h [mm] | nodes | elements | Max VM [MPa] | Max total def. [mm] | Reaction Fz [N] | Reaction M [N·mm] |
|---|---|---|---|---|---|---|
| 2.5 | | | | | | |
| 1.5 | | | | | | |
| 1.0 | | | | | | |

σ_y on the bottom face (path) at 10 / 20 / 40 mm from the clamped root (1.0 mm mesh): ____ / ____ / ____ MPa
