> **Language:** **English** | [Català](ca/README.md)

# GNC, SLAM & Autonomous Navigation (Milestones 1–5d)

SITL-verified autonomy stack: **Ubuntu 24.04 · ROS 2 Jazzy · Gazebo Harmonic 8.15 · PX4 `release/1.18` · Micro-XRCE-DDS v2.4.3 · KISS-ICP v1.3.0** (Docker container `px4_ros2_sim`).

| Subfolder | Contents |
|---|---|
| [`teaser/`](teaser/) | Full technical teaser (Milestones 1–5d, [`TECHNICAL_TEASER.md`](teaser/TECHNICAL_TEASER.md)) + 9 annotated captures |
| [`metrics/`](metrics/) | Numerical flight datasets (G6 CSV/JSON), Milestone 4 map, [`METRICS.md`](metrics/METRICS.md) (transparent Teaser vs. recomputed comparison), `metriques_g6.json`, and `manifest.json` |
| [`videos/`](videos/) | Final 1080p30 videos (`G1` Gazebo HESCO, `G2` RViz 3D voxels, `G3` A/B smoke + radar comparison, `G4` RViz Milestone 4 top-down) and G3 comparison frames |
| [`docs/`](docs/) | Architecture and results guides for each milestone ([`MILESTONE_1.md`](docs/MILESTONE_1.md)..[`MILESTONE_5D.md`](docs/MILESTONE_5D.md)), [`MILESTONE_HISTORY.md`](docs/MILESTONE_HISTORY.md), [`FLIGHT_ANALYSIS_5A.md`](docs/FLIGHT_ANALYSIS_5A.md), [`ERROR_LOG.md`](docs/ERROR_LOG.md), and [`GETTING_STARTED.md`](docs/GETTING_STARTED.md) |
| [`flight-evidence/`](flight-evidence/) | Logs and CSVs from the flights cited in [`METRICS.md`](metrics/METRICS.md) (5a `v2c`/`epica`, 5b 4 attacks with `VEREDICTE FDIR`, 5c/5d `c2g1`/`c2m`/`c2n`/`d1m`/`d1`) + `inventari_voluminos_sha256.csv` for the rosbags (2.5 GB) and PX4 `.ulg` logs |
| [`docker-env/`](docker-env/) | `Dockerfile`, `docker-compose.yml`, `start_sim.sh`, initial prototype `codi_a_transformar.txt`, and `media_export/` + `ab38.py` scripts |

The complete source code of the ROS 2 package (`drone_slam_nav`, commit `6b80377`) is located at [`../ros2-ws/drone_slam_nav/`](../ros2-ws/drone_slam_nav/).
