# nantrobot_interfaces

`nantrobot_interfaces` holds the actions and services that the robot's packages share.

| Interface | Server | Purpose |
| --- | --- | --- |
| [`action/RotateGripper.action`](action/RotateGripper.action) | `nantrobot_hardware` on `/hardware/gripper/rotate`; `nantrobot_control`'s `gripper_mux` on `/control/gripper/{teleop,strategy}/rotate` | Rotate the gripper to an absolute angle; succeeds at the target. |
| [`srv/SetSuction.srv`](srv/SetSuction.srv) | `nantrobot_hardware` on `/hardware/gripper/set_suction`; `nantrobot_control`'s `gripper_mux` on `/control/gripper/{teleop,strategy}/set_suction` | Switch suction cup 0, 1 or 2 on or off; replies once the cup's vacuum sensor confirms it, so switching on succeeds only once the cup holds an item. |

## Build

```sh
source /opt/ros/jazzy/setup.bash
colcon build --packages-select nantrobot_interfaces
source install/setup.bash
ros2 interface show nantrobot_interfaces/action/RotateGripper
```
