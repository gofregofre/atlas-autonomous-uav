> **Idioma:** [English](../README.md) | **Català**

# 03_FEM_ANSYS — Anàlisi per elements finits del braç (4.2 i 4.3)

| Subcarpeta | Contingut |
|---|---|
| `workbench/` | **Unitat Ansys Workbench:** `atlas_brac.wbpj` + `atlas_brac_files/` (mantenir junts; fitxer `.lock` netejat) |
| `scripts_ansys/` | `1_workbench_setup.wbjn`, `2_mechanical_brac.py`, `3_media_export.py` i `GUIA_ANSYS.md` per reproduir l'estudi des de zero |
| `geometria/` | `brac.STEP` (braç de fibra de carboni 3K en mm) |
| `resultats/` | Estudi de convergència en 3 malles (*h* = 2,50 / 1,50 / 1,00 mm): `convergencia.csv`, camins de tensió σY i von Mises, captures i `log.txt` |
| `comparacio_fem_analitic/` | `comparacio.md` i `fem_vs_analitic.png` (validació creuada contra la biga analítica Euler–Bernoulli) |
| `animacions/` | `animacio_deformacio.avi`, llegendes i seqüències giratòries (`turn_h1.00_deformacio`, `turn_h1.00_vonmises`, `turn_h2.50_malla`) |

## Nota tècnica sobre les animacions de malla
L'exportació automatitzada d'Ansys (`3_media_export.py`) va generar una única visualització de malla vàlida (`turn_h2.50_malla`); les carpetes redundants idèntiques s'han omès d'aquesta entrega per evitar confusions. Per a la comparació de les 3 malles, consulteu les captures estàtiques `resultats/malla_h2.50.png`, `malla_h1.50.png` i `malla_h1.00.png` i la taula `resultats/convergencia.csv`.
