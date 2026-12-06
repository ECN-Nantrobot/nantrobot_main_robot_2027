# nantrobot_control

`nantrobot_control` decides which velocity command reaches the robot. It runs Nav2's behavior server (BackUp, Spin, DriveOnHeading), arbitrates between path following, behaviors and teleop, smooths the winner, and optionally passes it through the collision monitor before the MCU bridge.

```mermaid
flowchart LR
    controller[controller_server] -- "/control/cmd_vel/nav<br>priority 70" --> mux[twist_mux]
    behavior[behavior_server] -- "/control/cmd_vel/behavior<br>priority 80" --> mux
    teleop -- "/control/cmd_vel/teleop<br>priority 90" --> mux
    mux -- /control/cmd_vel/raw --> smoother[velocity_smoother]
    smoother -- /control/cmd_vel --> hardware[mcu_bridge]
    smoother -. "/control/cmd_vel/smoothed<br>enable_collision_monitor:=true" .-> monitor[collision_monitor]
    monitor -. /control/cmd_vel .-> hardware
```

## Build and launch

Run these commands from the workspace:

```sh
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to nantrobot_control nantrobot_navigation nantrobot_description
source install/setup.bash
```

For normal launch:

```sh
ros2 launch nantrobot_control control.launch.xml
```

## Recording a run

Recording is off by default. Enable it at launch:

```sh
ros2 launch nantrobot_control control.launch.xml record:=true
```

It writes an MCAP bag in `~/bags` named `nantrobot_control_<date-time>` (split every 200 MB) with the topics this package reads or writes: the command chain (`/control/cmd_vel/*`), the behavior actions, the game lock and fault locks, the footprint, `/objects/points` for the collision monitor, and the transforms. Pass `bag_dir:=...` to record elsewhere, or `bag_topics:=...` with a regular expression to record other topics, such as `/odometry/filtered` for comparing commands with the robot's response. `/objects/points` can be large, so drop it from `bag_topics` if the bags grow too fast.

To plot a run, open the bag in [Foxglove](https://foxglove.dev/download) and add a Plot panel. Useful paths:

- `/control/cmd_vel/teleop.twist.linear.x`, `/control/cmd_vel/nav.twist.linear.x`, `/control/cmd_vel/behavior.twist.linear.x`: what each input asked for.
- `/control/cmd_vel/raw.twist.linear.x`: the mux output, before smoothing.
- `/control/cmd_vel.twist.linear.x`: the final command.
- The same paths with `angular.z` for yaw rate.
- `/control/lock/game_on.data`: the lock.
- `/hardware/fault/drive.data`, `/hardware/fault/imu.data`, `/hardware/fault/gripper.data`, `/hardware/fault/sync.data`: the fault locks.

## Tests

`test/test_command_pipeline.py` launches control with the collision monitor against a simulated base. It checks the game lock, the hardware fault locks, teleop priority and fallback, the smoother's speed, acceleration and deceleration limits against `config/velocity_smoother.yaml`, `DriveOnHeading`, and the monitor stopping for points inside the footprint.

```sh
colcon build --packages-up-to nantrobot_control --cmake-args -DBUILD_TESTING=ON
source install/setup.bash
colcon test --packages-select nantrobot_control --return-code-on-test-failure
colcon test-result --test-result-base build/nantrobot_control --verbose
```

Set `TEST_BAG_DIR` to record the run to an MCAP bag, one per package, with each test's name on `/test/name` so you can see where it starts. For example, `TEST_BAG_DIR=/nantrobot_ws/.local/bags colcon test --packages-select nantrobot_control`.

## Package layout

| Files | Responsibility |
| --- | --- |
| [`launch/control.launch.xml`](launch/control.launch.xml)<br>[`config/behaviors.yaml`](config/behaviors.yaml)<br>[`config/twist_mux.yaml`](config/twist_mux.yaml)<br>[`config/velocity_smoother.yaml`](config/velocity_smoother.yaml) | Behavior server, command mux and velocity smoother. |
| [`launch/collision_monitor.launch.xml`](launch/collision_monitor.launch.xml)<br>[`config/collision_monitor.yaml`](config/collision_monitor.yaml) | Optional final command filter. `control.launch.xml` starts it when `enable_collision_monitor:=true`. |
| [`test/test_command_pipeline.py`](test/test_command_pipeline.py)<br>[`test/conftest.py`](test/conftest.py) | Command pipeline tests and the simulated base they run against. |
| [`CMakeLists.txt`](CMakeLists.txt)<br>[`package.xml`](package.xml) | Build and test targets, installation rules, and package dependencies. |

## Algorithms

### [Twist Mux](https://github.com/ros-teleop/twist_mux)

`twist_mux` forwards the highest-priority input that has published in the last 0.5 s. Teleop is 90, behaviors 80, path following 70. When a higher input goes quiet, the next one resumes.

### Game lock

`twist_mux` has a lock on `/control/lock/game_on` (`std_msgs/msg/Bool`) at priority 100. While it is `true`, every input is blocked: path following (70), behaviors (80) and teleop (90). The hardware bridge follows the same topic to stop the gripper. The lock has no timeout, so it stays at the last value it received.

`control.launch.xml` publishes `true` once, so the robot is locked until something publishes `false`. It waits until `twist_mux` is subscribed and publishes to every subscriber seen by then, so a bag recorder or Foxglove can't take the message before the mux does. Pass `lock_on_start:=false` to skip it. Nothing is locked if the lock never receives a message. Restarting `twist_mux` also clears it, so the owner of the lock republishes it. Strategy owns it during a match.

### Hardware fault locks

`twist_mux` locks on the four faults the hardware bridge raises (see [Faults](../nantrobot_hardware/README.md#faults)). Each is a `std_msgs/msg/Bool` the bridge publishes at 10 Hz, with a 0.5 s timeout, so control also locks when the bridge stops publishing. Control fails safe even if strategy ignores the faults.

| Lock | Priority | Blocks |
| --- | --- | --- |
| `/hardware/fault/drive` | 110 | Every input, teleop included. |
| `/hardware/fault/imu` | 85 | Path following and behaviors. Teleop still drives. |
| `/hardware/fault/gripper` | 85 | Path following and behaviors. Teleop still drives. |
| `/hardware/fault/sync` | 85 | Path following and behaviors. Teleop still drives: it needs no timestamps, but odometry does. |

### [Velocity Smoother](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/velocity_smoother/)

Nav2's Velocity Smoother limits speed and acceleration at 50 Hz in open loop. It stamps its output with the smoothing time so the bridge sees fresh commands. The limits in `config/velocity_smoother.yaml` are provisional and need tuning on the robot.

### [Collision Monitor](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/collision_monitor/)

Nav2's Collision Monitor checks vision points against the robot footprint and slows the robot as it approaches them. It filters every command, including teleop. If the points stop arriving for 0.5 s, it stops the robot.

### [BackUp](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/bt_plugins/actions/BackUp/)

Nav2's Behavior Server runs `BackUp` as a straight reverse maneuver with zero commanded yaw rate. It can be used to back away from a target and retry a maneuver. It is supplied the reverse distance, speed, and time allowance.

### [Spin](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/bt_plugins/actions/Spin/)

Nav2's Behavior Server runs `Spin` as an in-place turn. It is supplied a signed yaw change in radians relative to the current heading and a time allowance. It can be used to reorient the robot.

### [DriveOnHeading](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/core_servers/bt_plugins/actions/DriveOnHeading/)

Nav2's Behavior Server runs `DriveOnHeading` as a straight move along the current heading with zero commanded yaw rate. It can be used for a short forward move.

## Contracts

These are the contracts with the other packages.

### `nantrobot_path_planning`

| Direction | Contract |
| --- | --- |
| Planning → control | Request a straight reverse maneuver through the `/control/backup` action (`nav2_msgs/action/BackUp`). Send the distance, speed, and time allowance. Control returns distance traveled and the final result. |
| Planning → control | Request an in-place turn through the `/control/spin` action (`nav2_msgs/action/Spin`). Send the relative yaw change in radians and a time allowance. Control returns angular distance traveled and the final result. |
| Planning → control | Request a straight move through the `/control/drive_on_heading` action (`nav2_msgs/action/DriveOnHeading`). Send the distance along the robot's X axis in metres, speed in m/s, and a time allowance. Distance and speed must have the same sign. Control returns distance traveled and the final result. |

### `nantrobot_navigation`

| Direction | Contract |
| --- | --- |
| Navigation → control | Publish path-following commands as `geometry_msgs/msg/TwistStamped` on `/control/cmd_vel/nav`. |
| Navigation → control | Publish the local costmap on `/control/local_costmap/costmap_raw` and the footprint on `/control/local_costmap/published_footprint` for the behaviors and the monitor. |

### `nantrobot_hardware`

| Direction | Contract |
| --- | --- |
| Control → hardware | Publish the final command as `geometry_msgs/msg/TwistStamped` on `/control/cmd_vel`. Only one node publishes it: the velocity smoother, or the collision monitor when enabled. |
| Hardware → control | Publish `std_msgs/msg/Bool` on `/hardware/fault/drive`, `/hardware/fault/imu`, `/hardware/fault/gripper` and `/hardware/fault/sync` at 10 Hz, `true` while that subsystem is faulted. Silence for 0.5 s counts as a fault. |

### `nantrobot_localization`

| Direction | Contract |
| --- | --- |
| Localization → control | Provide `nav_msgs/msg/Odometry` on `/odometry/filtered` and the `map → odom → base_link` transforms used by the behaviors and the monitor. |

### `nantrobot_strategy`

| Direction | Contract |
| --- | --- |
| Strategy → control | Publish `std_msgs/msg/Bool` on `/control/lock/game_on`. `true` blocks all motion, including teleop, and `false` releases it. Strategy is the only node that publishes it after startup: `false` when the match starts, `true` when it ends. |
| Strategy → control | Republish the current value at a few hertz, so a dropped message or a restarted `twist_mux` corrects itself. Control publishes `true` once at start. |

### `nantrobot_vision`

| Direction | Contract |
| --- | --- |
| Vision → control | Publish obstacle points as `sensor_msgs/msg/PointCloud2` on `/objects/points` at more than 2 Hz while the collision monitor runs. |
