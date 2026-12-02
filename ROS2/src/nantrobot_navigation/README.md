# nantrobot_navigation

`nantrobot_navigation` follows the planned path. It runs Nav2's controller server with its local costmap and computes forward speed and yaw rate from the path and the robot's odometry. Its commands go to `nantrobot_control`, which decides what reaches the MCU.

## Build and launch

Run these commands from the workspace:

```sh
source /opt/ros/jazzy/setup.bash
colcon build --packages-select nantrobot_navigation
source install/setup.bash
```

Launch it after `nantrobot_hardware` and `nantrobot_description`, and before `nantrobot_control`.

```sh
ros2 launch nantrobot_navigation navigation.launch.xml use_objects_map:=false
```

With `use_objects_map:=false`, the costmap then cannot see the boxes, so use this only on the bench and in tests.

## Recording a run

Recording is off by default. Enable it at launch:

```sh
ros2 launch nantrobot_navigation navigation.launch.xml record:=true
```

It records what navigation reads and writes: odometry, the speed limit, the `follow_path` action, the nav command, the local costmap and footprint, the plans, the object map and the transforms. Bags are MCAP files in `~/bags`, named `nantrobot_navigation_<date-time>`, and split every 200 MB. Pass `bag_dir:=...` to record elsewhere, or `bag_topics:=...` with a regular expression to record other topics. Open them in [Foxglove](https://foxglove.dev/download).

## Tests

`test/` launches navigation with a simulated base and a one-cell object map. The path tracking tests check a straight path, the turn in place before a misaligned path, and stopping before an obstacle. The costmap tests check that the object cell is lethal, that inflation stops at its radius, and that free space stays free.

```sh
colcon build --packages-select nantrobot_navigation --cmake-args -DBUILD_TESTING=ON
source install/setup.bash
colcon test --packages-select nantrobot_navigation --return-code-on-test-failure
colcon test-result --test-result-base build/nantrobot_navigation --verbose
```

Set `TEST_BAG_DIR` to record the run to an MCAP bag, one per package, with each test's name on `/test/name` so you can see where it starts. For example, `TEST_BAG_DIR=/nantrobot_ws/.local/bags colcon test --packages-select nantrobot_navigation`.

## Package layout

| Files | Responsibility |
| --- | --- |
| [`launch/navigation.launch.xml`](launch/navigation.launch.xml) | Controller server and its lifecycle manager in the `/control` namespace. |
| [`config/controller.yaml`](config/controller.yaml) | Path tracking controller. |
| [`config/local_costmap.yaml`](config/local_costmap.yaml) | Rolling local costmap in `odom` with obstacle and inflation layers. |
| [`config/objects_layer.yaml`](config/objects_layer.yaml) | Overlay that adds the box map layer. Skipped with `use_objects_map:=false`. |
| [`test/`](test/) | Path tracking and local costmap tests, and the simulated base they run against. |
| [`CMakeLists.txt`](CMakeLists.txt)<br>[`package.xml`](package.xml) | Build and test targets, installation rules, and package dependencies. |

## Algorithms

### Path tracking ([Rotation Shim Controller](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/controller_plugins/configuring_rotation_shim_controller/) · [Regulated Pure Pursuit](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/controller_plugins/configuring_regulated_pp/))

When starting a path, Nav2's Rotation Shim Controller checks the robot's heading against the start of the path. If the robot is misaligned, it rotates in place until the heading is within tolerance. It then hands off to Regulated Pure Pursuit, which follows the path and computes forward speed and yaw rate. It can slow for tight turns, nearby obstacles, and goal approach. With collision checking enabled, it projects the commanded motion against the local costmap and stops if it predicts a collision. A detour requires a new path from planning.

### [Local costmap](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/costmap_plugins/)

The costmap rolls with the robot in the `odom` frame. The objects layer copies the box map from `/objects/map`. The obstacle layer has no sources yet; a camera package can add detections later. The inflation layer grows every occupied cell by 0.18 m. The LiDAR is reserved for localization and is not used here.

## Contracts

These are the contracts with the other packages.

### `nantrobot_path_planning`

| Direction | Contract |
| --- | --- |
| Planning → navigation | Send an ordered `nav_msgs/msg/Path` in the `map` frame as a goal to the `/control/follow_path` action (`nav2_msgs/action/FollowPath`). Navigation reports progress and the outcome through the same action. |
| Planning → navigation | Optionally limit speed with `nav2_msgs/msg/SpeedLimit` on `/control/speed_limit`. |

### `nantrobot_localization`

| Direction | Contract |
| --- | --- |
| Localization → navigation | Provide timestamped `nav_msgs/msg/Odometry` on `/odometry/filtered` with the pose in `odom` and the twist in `base_link`. |
| Localization → navigation | Broadcast the `map → odom → base_link` transforms. |

### `nantrobot_mapping`

| Direction | Contract |
| --- | --- |
| Mapping → navigation | Serve the box map as `nav_msgs/msg/OccupancyGrid` on `/objects/map` in the `map` frame with transient-local durability. |

### `nantrobot_description`

| Direction | Contract |
| --- | --- |
| Description → navigation | Publish the footprint as `geometry_msgs/msg/Polygon` on `/control/local_costmap/footprint`. |

### `nantrobot_control`

| Direction | Contract |
| --- | --- |
| Navigation → control | Publish commands as `geometry_msgs/msg/TwistStamped` on `/control/cmd_vel/nav`. |
| Navigation → control | Publish the costmap on `/control/local_costmap/costmap_raw` and the footprint on `/control/local_costmap/published_footprint`. |
