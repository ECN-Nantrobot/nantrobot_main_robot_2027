# nantrobot_description

`nantrobot_description` publishes the robot's navigation footprint: one rectangle around the whole robot (body, wheels, caster and gripper) in `base_link`. While the robot carries a box, the front extends to cover it.

## Build and launch

Run these commands from the workspace:

```sh
source /opt/ros/jazzy/setup.bash
colcon build --packages-select nantrobot_description
source install/setup.bash
```

Launch it before `nantrobot_navigation`. The full bring-up order is in [`nantrobot_control`](../nantrobot_control/README.md#build-and-launch).

```sh
ros2 launch nantrobot_description description.launch.xml
```

Pass `robot_config:=...` to use other dimensions.

## Recording a run

Recording is off by default. Enable it at launch:

```sh
ros2 launch nantrobot_description description.launch.xml record:=true
```

It records `/strategy/carrying_box` and the footprint it publishes on `/control/local_costmap/footprint`. Bags are MCAP files in `~/bags`, named `nantrobot_description_<date-time>`, and split every 200 MB. Pass `bag_dir:=...` to record elsewhere, or `bag_topics:=...` with a regular expression to record other topics. Open them in [Foxglove](https://foxglove.dev/download).

## Tests

The tests check the footprint rectangle, the carrying extension, and rejection of invalid dimensions.

```sh
colcon build --packages-select nantrobot_description --cmake-args -DBUILD_TESTING=ON
colcon test --packages-select nantrobot_description --return-code-on-test-failure
colcon test-result --test-result-base build/nantrobot_description --verbose
```

## Package layout

| Files | Responsibility |
| --- | --- |
| [`config/robot.yaml`](config/robot.yaml) | Footprint `front`, `rear` and `width`, the `carrying_offset` (box length plus gap), and the publish rate. The values are provisional and should be measured on the robot. |
| [`src/footprint_publisher.py`](src/footprint_publisher.py)<br>[`launch/description.launch.xml`](launch/description.launch.xml) | Footprint node and its launch. |
| [`test/test_footprint.py`](test/test_footprint.py) | Rectangle and carrying geometry tests. |
| [`CMakeLists.txt`](CMakeLists.txt)<br>[`package.xml`](package.xml) | Build and test targets, installation rules, and package dependencies. |

The Gazebo robot model and arena world live in `nantrobot_simulation`.

## Algorithms

### Footprint

The rectangle spans `front` ahead of and `rear` behind `base_link`, and `width` across. While carrying, the front grows by `carrying_offset`. The node republishes the current rectangle at `publish_frequency` and immediately when the carrying state changes.

## Contracts

These are the contracts with the other packages.

### `nantrobot_navigation`

| Direction | Contract |
| --- | --- |
| Description → navigation | Publish the footprint as `geometry_msgs/msg/Polygon` in `base_link` on `/control/local_costmap/footprint` with transient-local durability. |

### Strategy

| Direction | Contract |
| --- | --- |
| Strategy → description | Publish `std_msgs/msg/Bool` on `/strategy/carrying_box` with transient-local durability. `true` once a box is confirmed held, `false` after release. |
