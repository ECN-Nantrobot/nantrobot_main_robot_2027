# nantrobot_pathfinding (ROS 2 Jazzy)

Package C++ / ROS 2 Jazzy de planification de trajectoire 2D/3D basée sur l'arithmétique rationnelle exacte (`Boost.Multiprecision`), couplé en fonctionnalités avec le prototype Python `NantralRobot` (hors interface graphique) et adapté pour tourner sur **Raspberry Pi 4/5 (Ubuntu 24.04 ARM64)**.

## Modes de planification

Les trois planificateurs du projet Python sont disponibles dans la librairie C++ (`nantrobot::PathPlanner`) et dans le nœud ROS 2 (`planner_mode`) :

- **`graph`** : graphe de visibilité exact + Dijkstra (plus court chemin polygonal, rotations sur place prises en compte dans la durée).
- **`dubins`** : Hybrid A* multi-rayons + courbes analytiques de Dubins (`LSL`, `RSR`, `LSR`, `RSL`, `RLR`, `LRL`) + profil temporel continu respectant `(v, a, ω, α)`.
- **`diff`** : robot différentiel 2 roues (marche avant/arrière + pivots sur place, coins dégagés et arrondis par arcs tangents, programmation dynamique temps-optimal sur le sens de marche).

Le changement des paramètres suivants est possible à chaud via `ros2 param set` (sans redémarrer le nœud) :

- `planner_mode` (`graph`, `dubins`, `diff`)
- `use_start_orientation`, `use_goal_orientation` (`bool`)
- `sample_step` (`> 0`)
- `robot_speed`, `robot_acceleration`, `robot_angular_speed`, `robot_angular_acceleration`, `robot_wheelbase`, `robot_turning_radius` (`> 0`)
- `marker_line_width`, `waypoint_marker_scale` (`> 0`)

```bash
ros2 param set /path_planner_node planner_mode dubins
ros2 param set /path_planner_node planner_mode diff
ros2 param set /path_planner_node planner_mode graph
```

## Formats de fichiers compatibles (C++ & Python)

Les deux projets lisent désormais les mêmes fichiers (avec commentaires `#` pleine ligne ou en fin de ligne) :

- **Carte** :
  - Format C++ (`|` entre sommets, `;` entre polygones) : `0,0,0 | 10,0,0 | 10,10,0 | 0,10,0 ; 3,2,0 | 5,2,0 | 5,6,0 | 3,6,0`
  - Format Python (un polygone par ligne, `;` entre sommets) :
    ```text
    0,0,0; 10,0,0; 10,10,0; 0,10,0
    3,2,0; 5,2,0; 5,6,0; 3,6,0
    ```
- **Paramètres robot** (`robot_data.txt` / `robot_data`) :
  - Requis : `robot_size`, `robot_speed`, `robot_acceleration`.
  - Optionnels (valeurs par défaut identiques Python/C++) : `robot_angular_speed` (`3`), `robot_angular_acceleration` (`2`), `robot_wheelbase` (`2 * robot_size` ou `1/5`), `robot_turning_radius` (`2 * robot_size` ou `1/5`).

La projection 3D -> 2D (`Map3D::transform_map_2d` / `map_3D.Transform_map_2D`) accepte désormais un paramètre optionnel `max_height` pour ignorer les obstacles aériens sous lesquels le robot peut passer.

## Dépendances et compilation

```bash
cd ROS2
source /opt/ros/jazzy/setup.bash
rosdep update
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select nantrobot_pathfinding --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

## Tests unitaires

```bash
cd ROS2
colcon test --packages-select nantrobot_pathfinding --event-handlers console_direct+
colcon test-result --verbose
```

## Lancement du nœud ROS 2

```bash
source install/setup.bash
ros2 launch nantrobot_pathfinding path_planner.launch.py
# Ou directement :
ros2 run nantrobot_pathfinding path_planner_node
```

Le nœud expose :

- **Service** : `/compute_path` (`nav_msgs/srv/GetPlan`) — les coordonnées `start`/`goal` sont projetées automatiquement sur le plan 2D de la carte.
- **Topics publiés** (QoS `reliable` + `transient_local`) :
  - `/planned_path` (`nav_msgs/msg/Path`)
  - `/path_duration` (`std_msgs/msg/Float64`, en secondes)
  - `/map_markers` (`visualization_msgs/msg/MarkerArray` pour RViz2)

Exemple d'appel :

```bash
ros2 service call /compute_path nav_msgs/srv/GetPlan "{
  start: {header: {frame_id: 'map'}, pose: {position: {x: 1.0, y: 5.0, z: 0.0}}},
  goal: {header: {frame_id: 'map'}, pose: {position: {x: 9.0, y: 5.0, z: 0.0}}},
  tolerance: 0.0
}"
```
