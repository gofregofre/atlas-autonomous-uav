> **Idioma:** [English](../README.md) | **Català**

# 02_MECANICA_CAD_I_BOM — Estructura, CAD, BOM i càlcul analític (F1, F2, 4.1)

| Subcarpeta | Contingut |
|---|---|
| `bom/` | `bom.xlsx` — Pressupost, masses i rendiment propulsiu (346,0 g, T/W = 2,10, ≈ 3,6 min, 186,83 € + 2 pendents) |
| `cad_final/` | Fitxers STEP i STL finals llestos per fabricar / imprimir en PETG (`deck`, `underplate`, `mast` i `conjunt_capa_autonomia.step`) |
| `solidworks_assemblatge/` | **Unitat indivisible:** `Assem2.SLDASM` + `Part1.SLDPRT` + `Part2.SLDPRT` + `Part3.SLDPRT` (mantenir les 4 peces a la mateixa carpeta en obrir amb SolidWorks) |
| `solidworks_macro/` | `MacroLilHopper.bas` (macro paramètrica VBA) i `GUIA_SOLIDWORKS.md` (instruccions d'execució i muntatge manual) |
| `calcul_analitic/` | Sortides numèriques (`resultats/analytic.json`, `mount.json`) i corba experimental del motor (`dades/tyto_4x94_nin1404v2_2750kv_gf4024x2_16V.csv`) |
| `notes_taller/` | `diagnosi_notes.md` (inspecció física del dron al taller) i `notes_tecniques.md` (criteris d'enginyeria aplicats) |
| `figures/` | `mides_dron.jpg`, `layout_planta.png` i `intent_assembly.jpeg` |

El codi Python que genera automàticament els STEP/STL, el `bom.xlsx` i els càlculs analítics és a `05_REPOSITORIS_CODI/atlas-lilhopper/`.
