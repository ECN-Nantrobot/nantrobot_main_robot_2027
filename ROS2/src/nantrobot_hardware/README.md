# nantrobot_hardware

`nantrobot_hardware` is the bridge between ROS and the MCU. It sends drive and gripper commands over serial, and publishes wheel, gripper and IMU feedback with MCU timestamps converted to ROS time. It refuses stale commands and stops the robot when the link or feedback goes quiet.

## Build and launch

Run these commands from the workspace:

```sh
source /opt/ros/jazzy/setup.bash
colcon build --packages-select nantrobot_hardware
source install/setup.bash
```

Set `serial_by_id` in [`config/hardware.yaml`](config/hardware.yaml) to the MCU's `/dev/serial/by-id/...`.

```sh
ros2 launch nantrobot_hardware hardware.launch.xml
```


## Recording a run

Recording is off by default. Enable it at launch:

```sh
ros2 launch nantrobot_hardware hardware.launch.xml record:=true
```

It records what the bridge reads and writes: `/control/cmd_vel`, the gripper commands and suction state under `/control/gripper/`, `/joint_states`, `/imu/data_raw` and `/diagnostics`. Bags are MCAP files in `~/bags`, named `nantrobot_hardware_<date-time>`, and split every 200 MB. Pass `bag_dir:=...` to record elsewhere, or `bag_topics:=...` with a regular expression to record other topics. Open them in [Foxglove](https://foxglove.dev/download).

## Tests

The build compiles a test-only Python binding for the codec and clock sync. The protocol tests check the wire format and recovery from corrupt frames. The bridge tests run the node against a simulated serial port and check drive safety (stale commands, lost or frozen feedback, reconnect), the published wheel, IMU and gripper data, and rejected gripper commands.

```sh
colcon build --packages-select nantrobot_hardware --cmake-args -DBUILD_TESTING=ON
colcon test --packages-select nantrobot_hardware --return-code-on-test-failure
colcon test-result --test-result-base build/nantrobot_hardware --verbose
```

## Package layout

| Files | Responsibility |
| --- | --- |
| [`src/mcu_bridge_node.cpp`](src/mcu_bridge_node.cpp)<br>[`include/bridge_node.hpp`](include/bridge_node.hpp) | Bridge node: topics, timers and command freshness. |
| [`src/bridge_node/`](src/bridge_node/) | Serial I/O, USB reconnection, parameter loading and validation, and diagnostics. |
| [`src/payloads/`](src/payloads/) | Drive, gripper and IMU message handlers. |
| [`src/protocol/`](src/protocol/)<br>[`include/protocol.hpp`](include/protocol.hpp)<br>[`include/clock_sync.hpp`](include/clock_sync.hpp) | Wire protocol encoding and decoding, framing, and clock sync. |
| [`launch/hardware.launch.xml`](launch/hardware.launch.xml)<br>[`config/hardware.yaml`](config/hardware.yaml) | Bridge bring-up, topics, serial settings, rates and timeouts. |
| [`test/`](test/) | Protocol and clock-sync unit tests, bridge tests against a simulated serial port, and the wire helpers they share. |
| [`CMakeLists.txt`](CMakeLists.txt)<br>[`package.xml`](package.xml) | Build and test targets, installation rules, and package dependencies. |

## Algorithms

### Framing

Each message is checked with CRC-16/CCITT-FALSE, COBS-encoded, and terminated by a `0x00` byte. A corrupted frame is dropped at the next delimiter without losing the frames after it.

### Clock sync

The bridge sends a `TimeSyncRequest` and treats the reply's MCU time as the midpoint of the round trip. Replies slower than 100 ms are rejected. Every MCU timestamp is converted with that mapping. The mapping is dropped after a firmware reboot or once it is older than `sync_timeout_ms`, and feedback is not published until a new sync succeeds.

### Command safety

The bridge sends a `DriveCommand` at 25 Hz. It permits drive only while the latest `/control/cmd_vel` is younger than `command_timeout_ms` and drive feedback is fresh. Otherwise it sends a zero command with drive permission cleared. After a reconnect or firmware reboot, it ignores commands stamped before the link came back. Gripper commands follow the same rules with `gripper_command_timeout_ms`.

## Contracts

These are the contracts with the other packages.

### `nantrobot_control`

| Direction | Contract |
| --- | --- |
| Control → hardware | Publish `geometry_msgs/msg/TwistStamped` on `/control/cmd_vel` with a current stamp. `linear.x` is forward speed in m/s and `angular.z` is yaw rate in rad/s. |

### `nantrobot_strategy`

| Direction | Contract |
| --- | --- |
| Strategy → hardware | Publish gripper targets as `trajectory_msgs/msg/JointTrajectory` on `/control/gripper/joint_trajectory` with a current stamp, joints `gripper_lift_joint` (m) and `gripper_rotation_joint` (rad), and exactly one point with positions only and zero `time_from_start`. |
| Strategy → hardware | Publish `std_msgs/msg/Bool` on `/control/gripper/suction` to switch suction on or off. |
| Hardware → strategy | Publish the measured suction state as `std_msgs/msg/Bool` on `/control/gripper/suction_state`. |
| Hardware → strategy | Publish gripper lift and rotation positions as `sensor_msgs/msg/JointState` on `/joint_states`. |

### `nantrobot_localization`

| Direction | Contract |
| --- | --- |
| Hardware → localization | Publish wheel positions (rad) and speeds (rad/s) as `sensor_msgs/msg/JointState` on `/joint_states` for `left_wheel_joint` and `right_wheel_joint`. |
| Hardware → localization | Publish IMU samples as `sensor_msgs/msg/Imu` on `/imu/data_raw` in `imu_frame`, with no orientation (covariance `-1`). |

The bridge also reports link, sync and feedback health on `/diagnostics`.

### `nantrobot_firmware`

The firmware in [`Firmware/`](../../../Firmware/) and the bridge exchange the following wire-protocol messages.

| Direction | Contract |
| --- | --- |
| Hardware → firmware | Send `DriveCommand` with target forward speed, target yaw rate, and drive permission. |
| Hardware → firmware | Send `GripperCommand` with absolute lift and rotation targets, motion permission, and suction state. |
| Hardware → firmware | Send `TimeSyncRequest` on connect, after a firmware reboot, and every second. |
| Firmware → hardware | Stream `DriveFeedback` with measured wheel positions and speeds, sample time, and drive status. |
| Firmware → hardware | Stream `GripperFeedback` with measured lift and rotation positions, sample time, and gripper status. |
| Firmware → hardware | Answer each `TimeSyncRequest` with `TimeSyncReply`. |
| Firmware → hardware | Stream `ImuFeedback` with angular velocity in rad/s, acceleration in m/s², and sample time. |

#### Settings

* Baud `115200`
* Data bits `8`
* Parity `None`
* Stop bits `1`

#### Message structure

Both endpoints COBS-encode the complete message below, including its CRC, and append one `0x00` byte as the frame delimiter. The table gives offsets after COBS decoding. Receivers discard malformed frames through the delimiter and resume at the next frame. All fields are little-endian.

| Position | Field | Type | Meaning |
| --- | --- | --- | --- |
| 0 | `version` | `u8` | Protocol version, `0x01`. |
| 1 | `type` | `u8` | Selects a payload layout below. |
| 2 | `payload_length` | `u8` | Number of decoded payload bytes. |
| 3 | `payload` | byte array | Message fields in the order listed below. |
| 3 + `payload_length` | `crc` | `u16` | CRC-16/CCITT-FALSE over the header and payload, stored low byte first. |

#### `DriveCommand`

* Type `0x01`
* Payload `13 bytes`
* Frequency `25 Hz`
* Timeout `5 samples (200 ms)`

| Payload offset | Field | Type | Meaning |
| --- | --- | --- | --- |
| 0 | `sequence` | `u32` | Increments for each new command. |
| 4 | `forward_speed_mps` | `f32` | Signed target linear speed in m/s, positive forward. |
| 8 | `yaw_rate_radps` | `f32` | Signed target yaw rate in rad/s, positive counterclockwise viewed from above. |
| 12 | `drive_flags` | `u8` | Flags below. |

| Bit | Flag | Meaning when set |
| --- | --- | --- |
| 0 | `enable` | The Pi permits drive output. When cleared, the MCU should stop motion and disable the drives. |
| 1-7 | `N/A` | Reserved, zero. |

#### `DriveFeedback`

* Type `0x02`
* Payload `33 bytes`
* Frequency `50 Hz`
* Timeout `5 samples (100 ms)`

| Payload offset | Field | Type | Meaning |
| --- | --- | --- | --- |
| 0 | `boot_id` | `u32` | Identifier that changes on each firmware boot. |
| 4 | `sample_time_us` | `u64` | Encoder measurement time in µs since boot. |
| 12 | `left_wheel_position_rad` | `f32` | Accumulated left wheel angle in radians since boot. |
| 16 | `right_wheel_position_rad` | `f32` | Accumulated right wheel angle in radians since boot. |
| 20 | `left_wheel_speed_radps` | `f32` | Measured left wheel speed in rad/s. |
| 24 | `right_wheel_speed_radps` | `f32` | Measured right wheel speed in rad/s. |
| 28 | `last_applied_sequence` | `u32` | Sequence of the most recent applied drive command. |
| 32 | `feedback_flags` | `u8` | Flags below. |

| Bit | Flag | Meaning when set |
| --- | --- | --- |
| 0 | `enabled` | The MCU has enabled drive output. A permitted zero target can still be enabled. |
| 1 | `command_timeout` | The MCU stopped locally because fresh drive commands stopped arriving. |
| 2-7 | `N/A` | Reserved |

#### `TimeSyncRequest`

* Type `0x03`
* Payload `4 bytes`

| Payload offset | Field | Type | Meaning |
| --- | --- | --- | --- |
| 0 | `request_id` | `u32` | Identifies the request. |

#### `TimeSyncReply`

* Type `0x04`
* Payload `16 bytes`
* Timeout `100 ms (5 retries)`

| Payload offset | Field | Type | Meaning |
| --- | --- | --- | --- |
| 0 | `request_id` | `u32` | Echoes the request ID so the Pi can match the reply. |
| 4 | `boot_id` | `u32` | Identifier that changes on each firmware boot. |
| 8 | `time_us` | `u64` | MCU uptime in µs, captured while handling the request. |

#### `ImuFeedback`

* Type `0x05`
* Payload `36 bytes`
* Frequency `50 Hz`

| Payload offset | Field | Type | Meaning |
| --- | --- | --- | --- |
| 0 | `boot_id` | `u32` | Current MCU boot ID, shared with the other feedback messages. |
| 4 | `sample_time_us` | `u64` | IMU acquisition time in µs since boot. |
| 12 | `angular_velocity_x_radps` | `f32` | Angular velocity about the IMU X axis in rad/s. |
| 16 | `angular_velocity_y_radps` | `f32` | Angular velocity about the IMU Y axis in rad/s. |
| 20 | `angular_velocity_z_radps` | `f32` | Angular velocity about the IMU Z axis in rad/s. |
| 24 | `linear_acceleration_x_mps2` | `f32` | Accelerometer reading along the IMU X axis in m/s². |
| 28 | `linear_acceleration_y_mps2` | `f32` | Accelerometer reading along the IMU Y axis in m/s². |
| 32 | `linear_acceleration_z_mps2` | `f32` | Accelerometer reading along the IMU Z axis in m/s². |

#### `GripperCommand`

* Type `0x06`
* Payload `13 bytes`
* Frequency `25 Hz`
* Timeout `5 samples (200 ms)`

| Payload offset | Field | Type | Meaning |
| --- | --- | --- | --- |
| 0 | `sequence` | `u32` | Increments for each transmitted command. |
| 4 | `height_m` | `f32` | Absolute lift target in metres. |
| 8 | `rotation_rad` | `f32` | Absolute rotation target in radians. |
| 12 | `gripper_flags` | `u8` | Flags below. |

| Bit | Flag | Meaning when set |
| --- | --- | --- |
| 0 | `permit_motion` | The Pi permits axis motion toward the targets. When cleared, the MCU should hold the axes still. |
| 1 | `suction_on` | Requested suction state. Read only when `update_suction` is set. |
| 2 | `update_suction` | Apply `suction_on`. When cleared, keep the current suction state. |
| 3-7 | `N/A` | Reserved, zero. |

#### `GripperFeedback`

* Type `0x07`
* Payload `25 bytes`
* Frequency `25 Hz`
* Timeout `200 ms`

| Payload offset | Field | Type | Meaning |
| --- | --- | --- | --- |
| 0 | `boot_id` | `u32` | Current MCU boot ID, shared with the other feedback messages. |
| 4 | `sample_time_us` | `u64` | Gripper sample time in µs since boot. |
| 12 | `height_m` | `f32` | Measured lift position in metres. |
| 16 | `rotation_rad` | `f32` | Measured rotation position in radians. |
| 20 | `last_applied_sequence` | `u32` | Sequence of the last applied gripper command. |
| 24 | `status` | `u8` | Flags below. |

| Bit | Flag | Meaning when set |
| --- | --- | --- |
| 0 | `enabled` | The MCU permits gripper axis motion. |
| 1 | `lift_homed` | Lift position is referenced to home. |
| 2 | `rotation_homed` | Rotation position is referenced to home. |
| 3 | `suction_on` | Suction is on. |
| 4 | `command_timeout` | The MCU stopped axis motion because gripper commands timed out. |
| 5 | `fault` | The MCU detected a gripper fault. |
| 6-7 | `N/A` | Reserved |
