# nantrobot_bringup

`nantrobot_bringup` starts the robot. It holds launch files that include the other packages' launches in the right order, the teleop launch, and a systemd service that starts the robot at boot. It has no nodes of its own.

## Build and launch

Run these commands from the workspace:

```sh
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to nantrobot_bringup
source install/setup.bash
```

```sh
ros2 launch nantrobot_bringup robot.launch.xml
```

The robot starts locked: control blocks path following and behaviors until the [game lock](../nantrobot_control/README.md#game-lock) is released. Release it by hand with:

```sh
ros2 topic pub --once /control/lock/game_on std_msgs/msg/Bool '{data: false}'
```

### Teleop

Teleop is a standalone launch for driving the robot around with an Xbox controller. It starts hardware, description and control itself, so do not run it alongside `robot.launch.xml`.

```sh
ros2 launch nantrobot_bringup teleop.launch.xml
```

Control starts with the [game lock](../nantrobot_control/README.md#game-lock) engaged, which blocks teleop too. Press Start on the controller to release it and Back to lock again. Hold RB to drive.

### Start at boot

Install the service on the robot, after editing `User` and `WORKSPACE` in it:

```sh
sudo cp install/nantrobot_bringup/share/nantrobot_bringup/systemd/nantrobot.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable --now nantrobot
journalctl -u nantrobot -f
sudo systemctl restart nantrobot
```

The service runs `robot.launch.xml` with its defaults and restarts it after a crash. To change arguments, edit the `ExecStart` line.

## Tests

`test_launch_files.py` checks that every launch file parses, every config loads, and every file a launch names exists. `test_robot.py` starts `robot.launch.xml` against a simulated MCU, checks that the robot does not move while locked, then releases the lock and checks that a path reaches the serial port.

```sh
colcon build --packages-up-to nantrobot_bringup --cmake-args -DBUILD_TESTING=ON
source install/setup.bash
colcon test --packages-select nantrobot_bringup --return-code-on-test-failure
colcon test-result --test-result-base build/nantrobot_bringup --verbose
```

## Package layout

| Files | Responsibility |
| --- | --- |
| [`launch/robot.launch.xml`](launch/robot.launch.xml) | Hardware, description, navigation and control. |
| [`launch/teleop.launch.xml`](launch/teleop.launch.xml) | Gamepad bring-up, publishing `/control/cmd_vel/teleop`. |
| [`systemd/nantrobot.service`](systemd/nantrobot.service) | Starts `robot.launch.xml` at boot. |
| [`test/`](test/) | Launch file checks and the whole-robot test. |
| [`CMakeLists.txt`](CMakeLists.txt)<br>[`package.xml`](package.xml) | Build and test targets, installation rules, and package dependencies. |

## Contracts

These are the contracts with the other packages.

### `nantrobot_control`

| Direction | Contract |
| --- | --- |
| Bringup → control | Publish `geometry_msgs/msg/TwistStamped` from the gamepad on `/control/cmd_vel/teleop`. Control gives it priority 90. |
