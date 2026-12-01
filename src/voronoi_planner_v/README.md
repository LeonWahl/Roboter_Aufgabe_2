[Deutsch](README.md) | [English](README.en.md)

## Aktivierung des `voronoi_planner`

```bash
ros2 run voronoi_planner_v voronoi_planner_node
auto bot
ros2 launch nav2_bringup bringup_launch.py map:=src/volksbot_bringup/maps/meine_karte2.yaml
ros2 run rviz2 rviz2 -d /opt/ros/jazzy/share/nav2_bringup/rviz/nav2_default_view.rviz
```

In RViz2 über **Add** das Topic `visualization_marker` aktivieren — danach sind die mittleren Strecken mit maximalem Abstand sichtbar. Falls das nicht sofort klappt, nur Schritt 3 neu starten, damit die Pfade erscheinen.

*Um gezielt Koordinaten eines Punktes abzufragen:* im Terminal `ros2 topic echo /clicked_point` starten und in RViz2 **Publish Point** verwenden, um die exakten Koordinaten auszugeben.
