[Deutsch](README.md) | [English](README.en.md)

# Thema 2 – Schienenverkehr: Topologisches Planen
### Autonome Navigation auf topologischen Graphen mit maximaler Hindernisvermeidung

**[Vladyslav, Boris, Leon]**  
*Robotik, SoSe 2026*

## Problemspezifikation

- **Die Aufgabe:** Entwicklung eines autonomen Navigationssystems für ein komplettes Stockwerk. Über eine detaillierte Rasterkarte wird ein topologischer Graph aus benannten Referenzpunkten gelegt. Der Roboter muss den kürzesten Weg finden und dabei sichere Abstände zu den Hindernissen halten.
- **Umgebungsabstraktion:** Transformation einer hochauflösenden Rasterkarte (Stockwerk mit vielen Räumen) in einen logischen, benannten topologischen Graphen.
- **Pfadoptimierung:** Berechnung des mathematisch kürzesten Weges zwischen zwei benannten Knotenpunkten (A nach B) mittels Graphensuche.
- **Sicherheitsabstand:** Optimierung des Abstands zu allen Wänden und Hindernissen während der Fahrt, um Kollisionen zu verhindern.

## Aufgabenaufteilung

- **Vladyslav:** Graph, Pfadplannung, A*-Algorithm & Verfeinerung.
- **Boris:** Online-Linienfinder, Voronoi-Planner & Kommentierung.
- **Leon:** Mapping, Pfadplannung, Online-Linienfinder, Voronoi-Planner & Übersetzungen/Verfeinerungen.

 ## Workspace Struktur

Der ROS-2-Workspace (entwickelt und getestet unter ROS 2 Jazzy) bündelt den Volksbot-Basisstack und Sensoren/Treiber:

```text
src/
├── epos2_motor_controller/     # Motorsteuerung
├── online_line_finder/         # Angepasste Variante zur Türstatus-Erkennung
├── robotik_pfadplannung/       # Topologischer Graph, A*, Pfad-Planner
│   ├── include/robotik_pfadplannung/
│   ├── src/                    # a_star_solver, find_start_pose, graph_provider, path_follower, path_planner
│   ├── config/
│   ├── launch/
│   ├── msg/
│   └── srv/
├── sick_tim/                   # SICK-LiDAR-Treiber
├── sllidar_ros2/               # Slamtec RPLIDAR-Treiber
├── volksbot_bringup/           # Bringup, Nav2, SLAM Toolbox, RViz & Karten (maps/meine_karte2.*)
├── volksbot_driver/            # Robotermodell (URDF/Meshes), IMU/Joy-Configs & Basis-Launchfiles
└── voronoi_planner_v/          # Berechnung maximaler Hindernisabstände / Voronoi-Pfade
```

Paketspezifische Hinweise stehen in den jeweiligen README.md-Dateien unter src/.

## Konfiguration & Karten

- **Bringup- & Navigations-Configs:** `src/volksbot_bringup/config/` (nav2_params.yaml, ekf.yaml, slam_toolbox/, bt/)
- **Rasterkarte:** `src/volksbot_bringup/maps/meine_karte2.yaml`, aufgenommen mit SLAM und Nav2 unter Nutzung des SICK-LiDARs