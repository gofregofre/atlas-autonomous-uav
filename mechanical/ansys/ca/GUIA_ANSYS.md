> **Idioma:** [English](../ANSYS_GUIDE.md) | **Català**

# Guia Ansys 2025 R1 — Tasca 4.2 (braç de CF)

## Pla A — 1 acció (≈10–15 min, quasi tot espera)
1. Copia la carpeta `ansys/` (conté `brac.STEP`, `1_workbench_setup.wbjn`, `2_mechanical_brac.py`)
   a **Baixades** (o Escriptori/Documents) del PC de la uni.
2. Obre **Workbench 2025 R1** → `File > Scripting > Run Script File…` → `1_workbench_setup.wbjn`.
3. S'obrirà Mechanical i farà sol: material, encastament, força, 3 malles, 3 solucions, resultats,
   imatges i CSV. Acaba quan a `ansys/results/` hi ha `convergencia.csv` i `log.txt`.
4. Desa la carpeta `ansys/results/` i executa `calc/postprocess.py` per a la comparació FEM vs analític.

## Pla B1 — si el journal falla però Mechanical s'ha obert amb el braç
`Automation > Scripting` → obre/enganxa `2_mechanical_brac.py` → **Run**. Els resultats van a
`Documents\ATLAS_resultats\`. Si diu que falta el material, fes el pas 2 del pla B2 i torna a executar.

## Pla B2 — manual (≈25 min)
1. Workbench: arrossega **Static Structural**.
2. **Engineering Data** → material nou `CF_3K_T300`: Density 1407 kg/m³; Isotropic Elasticity
   E = 55 200 MPa, ν = 0.1. (Font i hipòtesis: LEDGER.md.)
3. **Geometry** → Import → `brac.STEP` (unitats mm).
4. **Model** (Mechanical): Geometry > sòlid > Material = `CF_3K_T300`.
5. **Fixed Support**: cara plana de l'extrem y = −62.5 mm (la que s'uneix al frame, 18.5×5 mm).
6. **Force**: les 2 cares interiors del forat central Ø7.5 del seient del motor; Define By =
   Components; **Z = +3.567 N** (empenta cap amunt). Y = X = 0.
7. **Mesh**: Element Order = Quadratic; Element Size = 2.5 mm → Solve; anota; repeteix amb 1.5 i 1.0 mm.
8. **Solution**: Equivalent (von-Mises) Stress, Total Deformation, Directional Deformation (Z),
   Force Reaction + Moment Reaction (sobre el Fixed Support).
9. **Construction Geometry > Path**: de (0, −62, 0) a (0, 50, 0) mm, 113 punts. **Normal Stress Y**
   amb Scoping Method = Path → clic dret > Export > Text File per a cada malla.
10. Omple la taula de sota i fes captures (Von Mises i deformació, malla fina).

## Què comprovar abans de marxar (2 min)
- **Fz de reacció ≈ −3.567 N** i **moment de reacció ≈ 3.567 × 125 = 446 N·mm**. Si no quadra, la força
  o el suport estan mal posats.
- La deformació màxima ha de sortir a la **punta** del braç (y ≈ 88 mm) i ser ~0.35 mm.
- El VM màxim estarà a les cantonades de la cara encastada i **creixerà en refinar**: és la
  singularitat (vegeu l'informe, §4.2). No és un error.

## Plantilla (si el pla A falla i ho fas a mà)
| h [mm] | nodes | elements | VM màx [MPa] | def. total màx [mm] | Fz reacció [N] | M reacció [N·mm] |
|---|---|---|---|---|---|---|
| 2.5 | | | | | | |
| 1.5 | | | | | | |
| 1.0 | | | | | | |

σ_y a la cara inferior (path) a 10 / 20 / 40 mm de l'encastament (malla 1.0): ____ / ____ / ____ MPa
