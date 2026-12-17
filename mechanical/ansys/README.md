> **Language:** **English** | [Català](ca/README.md)

# 03_FEM_ANSYS — Finite Element Analysis of the Arm (Tasks 4.2 and 4.3)

| Subfolder | Contents |
|---|---|
| `workbench/` | **Ansys Workbench unit:** `atlas_brac.wbpj` + `atlas_brac_files/` (keep together; `.lock` file cleaned) |
| `scripts_ansys/` | `1_workbench_setup.wbjn`, `2_mechanical_brac.py`, `3_media_export.py`, and [`ANSYS_GUIDE.md`](ANSYS_GUIDE.md) to reproduce the study from scratch |
| `geometria/` | `brac.STEP` (3K carbon-fiber arm geometry in mm) |
| `results/` | 3-mesh convergence study (*h* = 2.50 / 1.50 / 1.00 mm): `convergencia.csv`, σY and von Mises stress paths, screenshots, and `log.txt` |
| `comparison/` | [`comparison.md`](comparison/comparison.md) and `fem_vs_analytic_en.png` (cross-validation against the analytical Euler–Bernoulli beam model) |
| `animations/` | `animacio_deformacio.avi`, legends, and turntable sequences (`turn_h1.00_deformacio`, `turn_h1.00_vonmises`, `turn_h2.50_malla`) |

## Technical Note on Mesh Animations
The automated Ansys export (`3_media_export.py`) generated a single valid mesh visualization (`turn_h2.50_malla`); identical redundant folders were omitted from this deliverable to avoid confusion. To compare the 3 meshes, refer to the static screenshots `results/malla_h2.50.png`, `malla_h1.50.png`, and `malla_h1.00.png` and the table `results/convergencia.csv`.
