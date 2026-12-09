# nantrobot_control

`nantrobot_control` decides which commands reach the robot. For driving, it runs Nav2's behavior server (BackUp, Spin, DriveOnHeading), arbitrates between path following, behaviors and teleop, smooths the winner, and optionally passes it through the collision monitor before the MCU bridge. For the gripper, `gripper_mux` arbitrates between teleop and strategy and forwards to the bridge.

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

```mermaid
flowchart LR
    teleop -- "/control/gripper/teleop/*<br>priority 90" --> gmux[gripper_mux]
    strategy -- "/control/gripper/strategy/*<br>priority 70" --> gmux
    gmux -- "/hardware/gripper/rotate<br>/hardware/gripper/set_suction" --> hardware[mcu_bridge]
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

## Tests

`test/test_command_pipeline.py` launches control with the collision monitor against a simulated base. It checks the game lock, the hardware fault locks, teleop priority and fallback, the smoother's speed, acceleration and deceleration limits against `config/velocity_smoother.yaml` in the full pipeline, `DriveOnHeading`, and the monitor stopping for points inside the footprint.

`test/test_velocity_smoother.py` runs the smoother alone with the limits from `config/velocity_smoother.yaml`. Each output is one fixed step along the planned trajectory, so it checks speed, acceleration and jerk exactly from the samples, along with curvature during a turn's start and stop, scaling of commands over the speed limit, the stop after a timeout, and ignored non-finite commands.

`test/test_gripper_mux.py` runs `gripper_mux` with the sources, priorities and lock from `config/gripper_mux.yaml` against a fake bridge. It checks the game lock on strategy goals and suction, teleop bypassing it, the gripper fault stopping and blocking every source, teleop preempting strategy, cancels, and goals the bridge rejects.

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
| [`launch/control.launch.xml`](launch/control.launch.xml)<br>[`config/behaviors.yaml`](config/behaviors.yaml)<br>[`config/twist_mux.yaml`](config/twist_mux.yaml) | Behavior server and command mux. |
| [`include/velocity_smoother.hpp`](include/velocity_smoother.hpp)<br>[`src/velocity_smoother.cpp`](src/velocity_smoother.cpp)<br>[`config/velocity_smoother.yaml`](config/velocity_smoother.yaml) | Jerk-limited velocity smoother. |
| [`include/gripper_mux.hpp`](include/gripper_mux.hpp)<br>[`src/gripper_mux.cpp`](src/gripper_mux.cpp)<br>[`src/gripper_mux/`](src/gripper_mux/)<br>[`config/gripper_mux.yaml`](config/gripper_mux.yaml) | Gripper command mux: setup and parameters, locks, rotation goals and suction requests. |
| [`launch/collision_monitor.launch.xml`](launch/collision_monitor.launch.xml)<br>[`config/collision_monitor.yaml`](config/collision_monitor.yaml) | Optional final command filter. `control.launch.xml` starts it when `enable_collision_monitor:=true`. |
| [`test/test_command_pipeline.py`](test/test_command_pipeline.py)<br>[`test/conftest.py`](test/conftest.py) | Command pipeline tests and the simulated base they run against. |
| [`test/test_velocity_smoother.py`](test/test_velocity_smoother.py) | Velocity smoother tests. |
| [`test/test_gripper_mux.py`](test/test_gripper_mux.py) | Gripper mux tests and the fake bridge they run against. |
| [`CMakeLists.txt`](CMakeLists.txt)<br>[`package.xml`](package.xml) | Build and test targets, installation rules, and package dependencies. |

## Algorithms

### [Twist Mux](https://github.com/ros-teleop/twist_mux)

`twist_mux` forwards the highest-priority input that has published in the last 0.5 s. Teleop is 90, behaviors 80, path following 70. When a higher input goes quiet, the next one resumes.

### Game lock

`twist_mux` and `gripper_mux` both lock on `/control/lock/game_on` (`std_msgs/msg/Bool`) at priority 85. While it is engaged, path following (70), behaviors (80) and strategy's gripper commands (70) are blocked. Teleop (90) bypasses it: its safety is the gamepad's deadman button, RB, without which teleop sends nothing.

The lock has a 0.5 s timeout, so `false` only releases it while it keeps arriving. It is engaged when the last message was `true`, when no message arrived in the last 0.5 s, and at startup, because `twist_mux` treats a lock that never received a message as timed out. Nothing has to publish `true` at boot, and the robot stops on its own if whoever released the lock crashes or loses the link. Strategy streams `false` during a match.

`twist_mux` measures the timeout against the node clock. With `use_sim_time`, the clock starts at 0 before `/clock` arrives, and the lock would count as released for the first 0.5 s of sim time.

### Hardware fault locks

`twist_mux` locks on the drive, IMU and sync faults the hardware bridge raises, and `gripper_mux` on the gripper fault (see [Faults](../nantrobot_hardware/README.md#faults)). Each is a `std_msgs/msg/Bool` the bridge publishes at 10 Hz, with a 0.5 s timeout, so control also locks when the bridge stops publishing. Control fails safe even if strategy ignores the faults.

| Lock | Priority | Blocks |
| --- | --- | --- |
| `/hardware/fault/drive` | 110 | Every input, teleop included. |
| `/control/lock/game_on` | 85 | Path following and behaviors. Teleop still drives. |
| `/hardware/fault/imu` | 85 | Path following and behaviors. Teleop still drives. |
| `/hardware/fault/gripper` | 110 in `gripper_mux` only | Every gripper input, teleop included. Driving is not affected. |
| `/hardware/fault/sync` | 85 | Path following and behaviors. Teleop still drives: it needs no timestamps, but odometry does. |

### Gripper mux

`gripper_mux` does for the gripper what `twist_mux` does for driving. Each source in `config/gripper_mux.yaml` gets a `RotateGripper` action and a `SetSuction` service under its namespace, with a priority: teleop is 90, strategy 70. Locks use the same rules and topics as `twist_mux`, measured on the steady clock: the game lock at 85 blocks strategy, and the gripper fault at 110 blocks every source, as the drive fault does for driving. No existing ROS package arbitrates actions or services, so this is our own node.

* A goal is rejected while a lock of higher priority than its source is engaged, while a source of higher priority has a goal running, or while the bridge is unavailable.
* A goal from the same or a higher source replaces the running one. The bridge runs one goal at a time and ends the old one with `PREEMPTED`.
* When a lock engages, the running goals it blocks are canceled at the bridge and end with `LOCKED`. The message names the lock, such as `game_on` or `gripper_fault`. Suction is left as it is, so a held part is not dropped.
* Cancels, feedback and results pass through. A goal the bridge rejects ends with `FAULT`.
* A suction request is refused while a lock blocks its source, and is otherwise forwarded as it is.

### Velocity smoother

`velocity_smoother` limits speed, acceleration and jerk at 50 Hz in open loop, for every input, path following included. Nav2's smoother limits acceleration only, so acceleration jumps at the start and end of every ramp. No ROS package filters `cmd_vel` with a jerk limit, so this is our own node around [Ruckig](https://github.com/pantor/ruckig).

* Each cycle, Ruckig plans a time-optimal transition from the smoother's own state (the speed and acceleration it last sent, not odometry) to the latest command, and the smoother sends the next step along it. Ruckig replans only when the command or a limit changes.
* Linear and angular speed are phase synchronized: when the change is along the current command, as when starting from rest, stopping, or changing speed on a constant curve, their ratio stays fixed and the robot keeps its curvature. Otherwise they are time synchronized and reach the command together.
* A command over a speed limit is scaled on both axes by the same factor, which also keeps the curvature.
* `max_accel` applies while the speed moves away from zero, `max_decel` while it moves toward zero, including a reversal up to the zero crossing.
* With no command for `velocity_timeout`, it ramps to zero and then stops publishing, as Nav2's does. Non-finite commands are ignored.
* Output is stamped with the smoothing time so the bridge sees fresh commands.

The parameters keep Nav2's `[x, y, theta]` layout, with `y` ignored. The limits in `config/velocity_smoother.yaml`, `max_jerk` included, are provisional and need tuning on the robot.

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
| Control → hardware | Forward gripper goals to the `/hardware/gripper/rotate` action (`nantrobot_interfaces/action/RotateGripper`) and suction requests to the `/hardware/gripper/set_suction` service (`nantrobot_interfaces/srv/SetSuction`). Only `gripper_mux` calls them. |
| Hardware → control | Publish `std_msgs/msg/Bool` on `/hardware/fault/drive`, `/hardware/fault/imu`, `/hardware/fault/gripper` and `/hardware/fault/sync` at 10 Hz, `true` while that subsystem is faulted. Silence for 0.5 s counts as a fault. The gripper fault locks the gripper, the others driving. |

### `nantrobot_localization`

| Direction | Contract |
| --- | --- |
| Localization → control | Provide `nav_msgs/msg/Odometry` on `/odometry/filtered` and the `map → odom → base_link` transforms used by the behaviors and the monitor. |

### `nantrobot_strategy`

| Direction | Contract |
| --- | --- |
| Strategy → control | Publish `std_msgs/msg/Bool` on `/control/lock/game_on`. `true` blocks path following, behaviors and strategy's gripper commands, and `false` releases them. Teleop is not affected. Strategy owns it during a match: it streams `false` from the start of the match and publishes `true` at the end. |
| Strategy → control | Stream `false` faster than every 0.5 s, for example at 10 Hz. When it stops arriving the lock engages, so a crashed or stalled strategy stops the robot. |
| Strategy → control | Rotate the gripper through the `/control/gripper/strategy/rotate` action (`nantrobot_interfaces/action/RotateGripper`) and switch cups through the `/control/gripper/strategy/set_suction` service (`nantrobot_interfaces/srv/SetSuction`). Goals end with `LOCKED` when the game lock or the gripper fault engages, and `PREEMPTED` when teleop takes over. Switching a cup on succeeds once its vacuum sensor detects a part. |

### `nantrobot_vision`

| Direction | Contract |
| --- | --- |
| Vision → control | Publish obstacle points as `sensor_msgs/msg/PointCloud2` on `/objects/points` at more than 2 Hz while the collision monitor runs. |
