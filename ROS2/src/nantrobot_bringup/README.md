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

The robot starts locked: control blocks path following and behaviors until the [game lock](../nantrobot_control/README.md#game-lock) is released. The release only holds while `false` keeps arriving, so to release it by hand, stream it and press Ctrl-C to lock again:

```sh
ros2 topic pub -r 10 /control/lock/game_on std_msgs/msg/Bool '{data: false}'
```

### Recording a run

`robot.launch.xml` takes `record:=true` and writes one bag with everything the stack reads and writes: the command chain, the lock, the actions, the gripper, the costmap, wheel and IMU data, odometry, diagnostics, the transforms and `/teleop/joy`. It's one bag for the whole stack, so the launches it includes don't record on their own. The bag is an MCAP file in `~/bags`, named `nantrobot_bringup_<date-time>`. `teleop.launch.xml` also takes `record:=true` and records only the gamepad and its commands, as `nantrobot_teleop_<date-time>`. Pass `bag_dir:=...` or `bag_topics:=...` to change where and what. To record at boot, add `record:=true` to the `ExecStart` line of the service.

### Teleop

Teleop drives the robot with an Xbox controller. It starts only the gamepad nodes, so launch it next to `robot.launch.xml`, which runs the rest:

```sh
ros2 launch nantrobot_bringup teleop.launch.xml
```

Teleop bypasses the [game lock](../nantrobot_control/README.md#game-lock) and outranks strategy for both driving and the gripper, so it works while strategy runs or is locked. Its safety is RB, the deadman button: every binding needs it. The bindings are in [`config/teleop.yaml`](config/teleop.yaml):

| Buttons | Action |
| --- | --- |
| Hold RB + left stick (forward) and right stick (turn) | Drive. |
| RB + A, B or X | Switch suction cup 0, 1 or 2 on. |
| RB + LB + A, B or X | Switch suction cup 0, 1 or 2 off. |
| RB + D-pad up, left or right | Rotate the gripper to 0, +90° or −90°. |

The gripper bindings fire once per press, through `/control/gripper/teleop/*`. A gripper fault blocks them, as a drive fault blocks driving. Releasing RB stops driving, but not a gripper rotation already in progress: it ends on its own, within the bridge's goal timeout. Button numbers follow `game_controller_node`'s layout, listed at the top of the file.

### Set up the Pi

The MCU link runs on the Pi's GPIO UART (pins 8 and 10). Run this once on each Pi, then reboot:

```sh
sudo install/nantrobot_bringup/lib/nantrobot_bringup/setup_pi.sh
sudo reboot
```

[`scripts/setup_pi.sh`](scripts/setup_pi.sh) edits `/boot/firmware/config.txt` and `cmdline.txt`, keeping a `.nantrobot.bak` copy of each:

* **Pi 3 and 4:** it enables the UART and moves Bluetooth off the full UART, so that `/dev/serial0` is the PL011 and not the mini-UART, whose baud rate follows the CPU clock.
* **Pi 5:** it enables UART0 on GPIO 14/15 as `/dev/ttyAMA0`.
* **On both:** it removes the serial console from the kernel command line, disables serial logins on the UART, and adds the user to `dialout`.

It prints the `serial_port` to set in [`hardware.yaml`](../nantrobot_hardware/config/hardware.yaml) (`/dev/serial0` on a Pi 4, `/dev/ttyAMA0` on a Pi 5). Running it again changes nothing. It is a script rather than a launch because it needs root and a reboot, once.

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

Before each start the service runs [`scripts/prune_bags.sh`](scripts/prune_bags.sh), which deletes the oldest bags in `BAG_DIR` until the folder is under `BAG_MAX_MB` (5000 by default; both are set in the service). It only removes folders that contain a bag (`metadata.yaml` or an `.mcap` file), runs before the new bag exists, and a failure doesn't stop the robot from starting. Run it by hand with `BAG_MAX_MB=1000 install/nantrobot_bringup/lib/nantrobot_bringup/prune_bags.sh`.

## Tests

`test_launch_files.py` checks that every launch file parses, every config loads, and every file a launch names exists. `test_setup_pi.py` runs the Pi setup against fake boot files for a Pi 4 and a Pi 5. `test_robot.py` starts `robot.launch.xml` against a simulated MCU, checks that the robot does not move while locked, then releases the lock and checks that a path reaches the serial port.

```sh
colcon build --packages-up-to nantrobot_bringup --cmake-args -DBUILD_TESTING=ON
source install/setup.bash
colcon test --packages-select nantrobot_bringup --return-code-on-test-failure
colcon test-result --test-result-base build/nantrobot_bringup --verbose
```

Set `TEST_BAG_DIR` to record the robot test to an MCAP bag. For example, `TEST_BAG_DIR=/nantrobot_ws/.local/bags colcon test --packages-select nantrobot_bringup`.

## Package layout

| Files | Responsibility |
| --- | --- |
| [`launch/robot.launch.xml`](launch/robot.launch.xml) | Hardware, description, navigation and control. |
| [`launch/teleop.launch.xml`](launch/teleop.launch.xml)<br>[`config/teleop.yaml`](config/teleop.yaml) | Gamepad bring-up, publishing `/control/cmd_vel/teleop` and calling `/control/gripper/teleop/*`. |
| [`scripts/setup_pi.sh`](scripts/setup_pi.sh) | One-time Pi setup for the MCU UART. |
| [`systemd/nantrobot.service`](systemd/nantrobot.service)<br>[`scripts/prune_bags.sh`](scripts/prune_bags.sh) | Starts `robot.launch.xml` at boot, and prunes old bags before it starts. |
| [`test/`](test/) | Launch file checks and the whole-robot test. |
| [`CMakeLists.txt`](CMakeLists.txt)<br>[`package.xml`](package.xml) | Build and test targets, installation rules, and package dependencies. |

## Contracts

These are the contracts with the other packages.

### `nantrobot_control`

| Direction | Contract |
| --- | --- |
| Bringup → control | Publish `geometry_msgs/msg/TwistStamped` from the gamepad on `/control/cmd_vel/teleop`. Control gives it priority 90. |
| Bringup → control | Send gamepad gripper commands to `/control/gripper/teleop/rotate` and `/control/gripper/teleop/set_suction`. Control gives them priority 90. |
