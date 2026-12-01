[Deutsch](README.md) | [English](README.en.md)

# Robotik Pfadplanung

Backend für topologische Pfadplanung eines autonomen Roboters:

- verwaltet die Raum-Topologie (Graph), 
- reagiert dynamisch auf geschlossene oder blockierte Türen,
- berechnet mithilfe des A*-Algorithmus den mathematisch kürzesten Pfad.

Aktuell nutzt es eine feste Map, die in `src/graph_provider.cpp` und `src/path_planner.cpp` hardkodiert ist.

**Was ist bereits vorhanden?**

- Datenstrukturen für den Graphen (`graph_structure.hpp`) und A*-Suche (`a_star_solver.hpp` / `a_star_solver.cpp`).
- Topologie-Verwaltung, Türstatus-Service (`SetDoorState`) und Verteilung blockierter Türen über `blocked_doors` (`graph_provider.cpp` und `path_planner.cpp`).
- Pfadverfolgung mit `map -> base_link`-TF und Geschwindigkeitsausgabe auf `/cmd_vel` mit 20-Hz-Timer (`path_follower.cpp`).

**Was ist noch offen**

- Direkte Anbindung der 2D-Rasterkarte (`meine_karte2.yaml`) in die topologische Planung und Pfade im Repo.
- End-to-End-Abstimmung und Feinschliff der Tür-Logik, Startpose und Pfadverfolgung (`/cmd_vel`) im Gesamtsystem.

## Ordner-Struktur

- `include/robotik_pfadplannung/`: Header-Dateien (`.hpp`) für Schnittstellen und Bibliotheken.
- `src/`: Implementierung (`.cpp`) der Nodes und Algorithmen (`a_star_solver`, `find_start_pose`, `graph_provider`, `path_follower`, `path_planner`).
- `config/`: Nav2-/Costmap-Konfiguration (`nav2_params_partial.yaml`).
- `launch/`: Launchfiles (`system.launch.py`).
- `msg/` & `srv/` : Definitionen der eigenen ros2-Interfaces.

## Was macht was?

### Kern-Nodes (Knotenpunkte)

- `src/graph_provider.cpp`
    - erstellt beim Start das topologische Layout der Räume und Türen,
    - bietet den Service (`/set_door_state`), über den Türen dynamisch geöffnet/geschlossen werden können, färbt die betroffenen Wege in RViz rot, funkt den neuen Zustand an den Planer.

- `src/path_planner.cpp`
    - lauscht permanent auf Tür-Zustände, 
    - berechnet per A* den optimalen Weg, sobald der Service `/get_path` aufgerufen wird, und wirft den Pfad als orangefarbene Linie nach RViz.

- `src/path_follower.cpp`
    - fragt die Roboterpose über `tf2` ab und publiziert `geometry_msgs/msg/Twist` auf `/cmd_vel` über einen 20-Hz-Timer.

- `src/find_start_pose.cpp` - steuert das Anfahren der Startpose im `map`-Frame.

- `launch/system.launch.py` - startet die Komponenten des Pakets gebündelt.

### Algorithmen & Strukturen

- `include/robotik_pfadplannung/graph_structure.hpp` - definiert grundlegenden C++ Datenstrukturen für `Node` (Knoten mit X/Y-Koordinaten) und `Edge` (Verbindungen zwischen Räumen).
    
- `include/robotik_pfadplannung/a_star_solver.hpp` - enthält die mathematische Logik des A*-Suchalgorithmus inklusive euklidischer Distanz als Heuristik.

### Custom-Schnittstellen (Interfaces)

- `msg/GraphState.msg` - Übertragung der Liste aktuell blockierter Räume/Türen zwischen Nodes.
- `srv/SetDoorState.srv` - Service zum Ändern des Zustands einer Tür.
- `srv/GetPath.srv` - Hauptschnittstelle für die Pfadsuche.

## Nützliche ROS 2 Befehle für dieses Projekt

### 1. Workspace bauen & sourcen

```bash
colcon build --packages-select robotik_pfadplannung
source install/setup.bash
```

### 2.1. System per Launch-File starten

```bash
ros2 launch robotik_pfadplannung system.launch.py
```

### 2.2. oder einzelne Nodes starten

```bash
ros2 run robotik_pfadplannung graph_provider
ros2 run robotik_pfadplannung path_planner
ros2 run robotik_pfadplannung path_follower
ros2 run robotik_pfadplannung find_start_pose
```

### 3. Services aufrufen & testen

#### Einen Pfad anfordern (Normalfall oder Umleitung):

```bash
ros2 service call /get_path robotik_pfadplannung/srv/GetPath "{start_node_name: 'Raum_1', target_node_name: 'Raum_2'}"
```

#### Eine Tür schließen (Umweg erzwingen):

```bash
ros2 service call /set_door_state robotik_pfadplannung/srv/SetDoorState "{door_node_name: 'Flurtür_1', is_open: false}"
```

#### Eine Tür wieder öffnen:

```bash
ros2 service call /set_door_state robotik_pfadplannung/srv/SetDoorState "{door_node_name: 'Flurtür_1', is_open: true}"
```

### 4. System-Diagnose

```bash
ros2 topic list
ros2 topic echo /blocked_doors
ros2 node info /path_planner_node
ros2 run rviz2 rviz2
```
