> **Idioma:** [English](../README.md) | **Català**

# 04_GNC_SLAM_NAV — Guiatge, navegació i control autònom (Fites 1–5d)

Pila verificada en simulació SITL: **Ubuntu 24.04 · ROS 2 Jazzy · Gazebo Harmonic 8.15 · PX4 `release/1.18` · Micro-XRCE-DDS v2.4.3 · KISS-ICP v1.3.0** (contenidor Docker `px4_ros2_sim`).

| Subcarpeta | Contingut |
|---|---|
| `Teaser_Atlas_Dron_SLAM_Nav/` | Document tècnic complet (Fites 1–5d) + 9 captures comentades |
| `dades_i_metriques/` | Dades numèriques dels vols (CSV/JSON G6), mapa Fita 4, `METRIQUES.md` (comparació transparent Teaser vs recalculat), `metriques_g6.json` i `manifest.json` |
| `videos/` | Vídeos finals 1080p30 (`G1` Gazebo HESCO, `G2` RViz vòxels 3D, `G3` comparativa A/B fum + radar, `G4` RViz Fita 4 zenital) i fotogrames comparatius de G3 |
| `documentacio_tecnica/` | Guies d'arquitectura i resultats de cada fita (`EXPLICACIO_FITA_1..5D.md`), `HISTORIAL_FITES.md`, `ANALISI_VOLS_5A.md`, `DIARI_ERRORS.md` i `COM_ENGEGAR.md` |
| `evidencia_vols/` | Logs i CSVs dels vols citats a `METRIQUES.md` (5a `v2c`/`epica`, 5b 4 atacs amb `VEREDICTE FDIR`, 5c/5d `c2g1`/`c2m`/`c2n`/`d1m`/`d1`) + `inventari_voluminos_sha256.csv` dels rosbags (2,5 GB) i `.ulg` de PX4 |
| `reproduccio_entorn/` | `Dockerfile`, `docker-compose.yml`, `start_sim.sh`, prototip inicial `codi_a_transformar.txt` i scripts de `media_export/` + `ab38.py` |

El codi font complet del paquet ROS 2 (`drone_slam_nav`, commit `6b80377`) és a `05_REPOSITORIS_CODI/drone_slam_nav/`.
