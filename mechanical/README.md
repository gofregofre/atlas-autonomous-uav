> **Language:** **English** | [Català](ca/README.md)

# Mechanical Engineering — Structure, CAD, BOM, and Analytical Calculations (F1, F2, 4.1)

| Subfolder | Contents |
|---|---|
| `bom/` | `bom.xlsx` — Budget, masses, and propulsion performance (346.0 g, T/W = 2.10, ≈ 3.6 min, €186.83 + 2 pending) |
| `cad/out/` (`cad_final/`) | Final STEP and STL files ready for manufacturing / PETG 3D printing (`deck`, `underplate`, `mast`, and `conjunt_capa_autonomia.step`) |
| `cad/solidworks/` (`solidworks_assemblatge/`) | **Indivisible unit:** `Assem2.SLDASM` + `Part1.SLDPRT` + `Part2.SLDPRT` + `Part3.SLDPRT` (keep all 4 files in the same folder when opening in SolidWorks) |
| `cad/solidworks/` (`solidworks_macro/`) | `MacroLilHopper.bas` (parametric VBA macro) and [`SOLIDWORKS_GUIDE.md`](cad/solidworks/SOLIDWORKS_GUIDE.md) (execution and manual assembly instructions) |
| `calc/` (`calcul_analitic/`) | Numerical outputs (`calc/results/analytic.json`, `calc/results/mount.json`) and experimental motor curve (`calc/data/tyto_4x94_nin1404v2_2750kv_gf4024x2_16V.csv`) |
| `inputs/` (`notes_taller/`) | [`diagnosis_notes.md`](inputs/diagnosis_notes.md) (physical workshop inspection of the drone) and [`technical_notes.md`](inputs/technical_notes.md) (applied engineering criteria) |
| `docs/figures/` (`figures/`) | `mides_dron.jpg`, `layout_planta.png`, and `intent_assembly.jpeg` |
| `ansys/` | Ansys FEA study of the carbon-fiber arm — see [`ansys/README.md`](ansys/README.md) and [`ansys/ANSYS_GUIDE.md`](ansys/ANSYS_GUIDE.md) |
| `docs/` | Technical report sources — see [`docs/report.md`](docs/report.md) |

The Python code that automatically generates the STEP/STL files, `bom.xlsx`, and the analytical calculations lives in this directory (`bom/`, `cad/`, `calc/`, `docs/`; originally packaged under `05_REPOSITORIS_CODI/atlas-lilhopper/`).
