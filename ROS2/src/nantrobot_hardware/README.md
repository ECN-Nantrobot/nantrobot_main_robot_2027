# nantrobot_hardware

`nantrobot_hardware` is the bridge between ROS and the MCU. It sends drive and gripper commands over serial, and publishes wheel, gripper and IMU feedback with MCU timestamps converted to ROS time. It refuses stale commands and stops the robot when the link or feedback goes quiet.

## Build and launch

Run these commands from the workspace:

```sh
source /opt/ros/jazzy/setup.bash
colcon build --packages-select nantrobot_hardware
source install/setup.bash
```

Set the MCU's port in [`config/hardware.yaml`](config/hardware.yaml):

* `serial_port`: the GPIO UART that carries the link, `/dev/ttyAMA0` (UART0 on GPIO 14/15 of a Pi 5).
* `serial_by_id`: the MCU's USB device, `/dev/serial/by-id/...`. The link uses it when `serial_port` is empty.

```sh
ros2 launch nantrobot_hardware hardware.launch.xml
```


## Recording a run

Recording is off by default. Enable it at launch:

```sh
ros2 launch nantrobot_hardware hardware.launch.xml record:=true
```

It records what the bridge reads and writes: `/control/cmd_vel`, the gripper action, service and suction state under `/hardware/gripper/`, `/joint_states`, `/imu/data_raw` and `/diagnostics`. Bags are MCAP files in `~/bags`, named `nantrobot_hardware_<date-time>`, and split every 200 MB. Pass `bag_dir:=...` to record elsewhere, or `bag_topics:=...` with a regular expression to record other topics. Open them in [Foxglove](https://foxglove.dev/download).

## Tests

The build compiles a test-only Python binding for the codec and clock sync. The protocol tests check the wire format and recovery from corrupt frames. The bridge tests run the node against a simulated serial port and check drive safety (stale commands, lost or frozen feedback, reconnect), the fault topics including a lost clock sync, the published wheel, IMU and gripper data, the gripper action (success, tolerance, rejected goals, fault, timeout, preemption and cancel) and the suction service.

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

The bridge sends a `TimeSyncRequest` and treats the reply's MCU time as the midpoint of the round trip. It sends one at `sync_request_rate_hz`, waits `sync_feedback_timeout_ms` for each reply, and retries up to `sync_request_retries` times. Replies slower than `sync_feedback_timeout_ms` are rejected. Every MCU timestamp is converted with the latest mapping. The mapping is dropped after a firmware reboot or when a request and all its retries go unanswered, since the MCU clock can no longer be trusted. The sync fault is then raised (see [Faults](#faults)) and the bridge keeps sending requests until one is answered. Feedback is not published until a new sync succeeds.

### Faults

The bridge keeps running when feedback stops. It raises one fault per subsystem as `std_msgs/msg/Bool` under `fault_namespace` (`/hardware/fault`), at `fault_rate_hz` and at once on every change. Each fault is `true` while that feedback is not reaching ROS:

| Topic | Raised while | Effect in the bridge |
| --- | --- | --- |
| `/hardware/fault/drive` | The MCU is disconnected or drive feedback is older than `drive_feedback_timeout_ms`. | Drive permission is cleared. |
| `/hardware/fault/imu` | The MCU is disconnected or IMU feedback is older than `imu_feedback_timeout_ms`. | None. |
| `/hardware/fault/gripper` | The MCU is disconnected, gripper feedback is older than `gripper_feedback_timeout_ms`, or the MCU reports a gripper fault. | The `RotateGripper` goal aborts with `FAULT` and new goals are rejected. Suction is left as it is. |
| `/hardware/fault/sync` | The MCU is disconnected or the clock is not synced. | Wheel, gripper and IMU feedback can't be stamped, so `/joint_states` and `/imu/data_raw` stop. |

Freshness is judged by arrival time, so drive and the gripper work without clock sync: only the feedback published to ROS needs it. Other packages decide what each fault means for them: control locks every velocity input on the drive fault, the autonomous velocity inputs (path following and behaviors) on the IMU and sync faults, and every gripper input on the gripper fault. `/diagnostics` gives the reason for each.

### Command safety

The bridge sends a `DriveCommand` at `drive_command_rate_hz`. It permits drive only while the latest `/control/cmd_vel` is younger than `cmd_vel_timeout_ms` and there is no drive fault. Otherwise it sends a zero command with drive permission cleared. After a reconnect or firmware reboot, it ignores commands stamped before the link came back.

The bridge sends a `GripperCommand` at `gripper_command_rate_hz` whenever the MCU is connected, so the MCU's timeout means a lost link rather than an idle gripper. The command carries every cup's state, so the bridge sends none on a connection until the first `GripperFeedback` reports the cups. A cup the strategy has not switched stays on only while its sensor reports a held part, so a bridge restart does not drop a part. The bridge enables rotation only while a `RotateGripper` goal is active:

* It accepts a goal only while there is no gripper fault. It rejects a non-finite target, a negative tolerance or a negative timeout.
* It succeeds (`SUCCEEDED`) once the measured rotation is within `tolerance_rad`, or `gripper_goal_tolerance_rad` when that is zero.
* It fails with `FAULT` on a gripper fault or a firmware reboot, and with `TIMED_OUT` when the target is not reached within `timeout`, or `gripper_goal_timeout_ms` when that is zero.
* A new goal ends the active one with `PREEMPTED`. A canceled goal ends at once with `CANCELED`.
* After the goal ends, the target stays in the frames but rotation is not enabled, so the MCU holds the rotation still.

The `suction` bits in `GripperFeedback` come from each cup's vacuum sensor. A `SetSuction` request succeeds once the sensor reports the requested state for that cup: switching on succeeds once the cup holds a part, and switching off once it has released it. It fails after `suction_confirm_timeout_ms`, for a cup other than 0 to 2, or when a newer request for the same cup replaces it. A failed request to switch on leaves the cup on, so strategy can wait longer or switch it off.

The bridge does not arbitrate or follow the game lock: `gripper_mux` in [`nantrobot_control`](../nantrobot_control/README.md#gripper-mux) does both, and is the only caller of the bridge's gripper action and service. A reconnect or firmware reboot aborts the goal, fails pending suction requests and forgets the targets, so every cup follows the MCU's report again.

## Contracts

These are the contracts with the other packages.

### `nantrobot_control`

| Direction | Contract |
| --- | --- |
| Control → hardware | Publish `geometry_msgs/msg/TwistStamped` on `/control/cmd_vel` with a current stamp. `linear.x` is forward speed in m/s and `angular.z` is yaw rate in rad/s. |
| Hardware → control | Publish `/hardware/fault/drive`, `/hardware/fault/imu`, `/hardware/fault/gripper` and `/hardware/fault/sync` (`std_msgs/msg/Bool`) at 10 Hz. Control locks all drive inputs on the drive fault, the autonomous drive inputs on the IMU and sync faults, and all gripper inputs on the gripper fault. See [Faults](#faults). |
| Control → hardware | Rotate the gripper with the [`nantrobot_interfaces/action/RotateGripper`](../nantrobot_interfaces/action/RotateGripper.action) action `/hardware/gripper/rotate`, and switch suction cup 0, 1 or 2 with the [`nantrobot_interfaces/srv/SetSuction`](../nantrobot_interfaces/srv/SetSuction.srv) service `/hardware/gripper/set_suction`. Only `gripper_mux` calls them. See [Command safety](#command-safety). |

### `nantrobot_strategy`

| Direction | Contract |
| --- | --- |
| Hardware → strategy | Publish whether each cup holds a part, from its vacuum sensor, as `std_msgs/msg/Bool` on `/hardware/gripper/suction_N/state`. |
| Hardware → strategy | Publish the gripper rotation as `sensor_msgs/msg/JointState` on `/joint_states`. |
| Hardware → strategy | Publish `/hardware/fault/gripper` (`std_msgs/msg/Bool`) at 10 Hz. |

### `nantrobot_localization`

| Direction | Contract |
| --- | --- |
| Hardware → localization | Publish wheel positions (rad) and speeds (rad/s) as `sensor_msgs/msg/JointState` on `/joint_states` for `left_wheel_joint` and `right_wheel_joint`. |
| Hardware → localization | Publish IMU samples as `sensor_msgs/msg/Imu` on `/imu/data_raw` in `imu_frame`, with no orientation (covariance `-1`). |
| Hardware → localization | Publish `/hardware/fault/drive`, `/hardware/fault/imu` and `/hardware/fault/sync` (`std_msgs/msg/Bool`) at 10 Hz. |

The bridge also reports link, sync and feedback health on `/diagnostics`, with separate drive, gripper, IMU and sync statuses. Each subsystem also raises its own fault topic (see [Faults](#faults)).

### `nantrobot_firmware`

The firmware in [`Firmware/`](../../../Firmware/) and the bridge exchange the following wire-protocol messages.

| Direction | Contract |
| --- | --- |
| Hardware → firmware | Send `DriveCommand` with target forward speed, target yaw rate, and drive permission. |
| Hardware → firmware | Send `GripperCommand` with the absolute rotation target, the state of each suction cup, and rotation permission. |
| Hardware → firmware | Send `TimeSyncRequest` on connect, after a firmware reboot, after a failed sync, and at `sync_request_rate_hz` (0.1 Hz). |
| Firmware → hardware | Stream `DriveFeedback` with measured wheel positions and speeds, sample time, and drive status. |
| Firmware → hardware | Stream `GripperFeedback` with the measured rotation, each cup's vacuum sensor, sample time, and gripper status. |
| Firmware → hardware | Answer each `TimeSyncRequest` with `TimeSyncReply`. |
| Firmware → hardware | Stream `ImuFeedback` with angular velocity in rad/s, acceleration in m/s², and sample time. |

#### Settings

* Baud `460800`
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
* Frequency `50 Hz`
* Timeout `5 samples (100 ms)`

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
* Timeout `100 ms (3 retries)`

| Payload offset | Field | Type | Meaning |
| --- | --- | --- | --- |
| 0 | `request_id` | `u32` | Echoes the request ID so the Pi can match the reply. |
| 4 | `boot_id` | `u32` | Identifier that changes on each firmware boot. |
| 8 | `time_us` | `u64` | MCU uptime in µs, captured while handling the request. |

#### `ImuFeedback`

* Type `0x05`
* Payload `36 bytes`
* Frequency `100 Hz`
* Timeout `5 samples (50 ms)`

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
* Payload `10 bytes`
* Frequency `20 Hz`, sent whenever the link is up and the MCU has reported its cups
* Timeout `5 samples (250 ms)`

| Payload offset | Field | Type | Meaning |
| --- | --- | --- | --- |
| 0 | `sequence` | `u32` | Increments for each transmitted command. |
| 4 | `rotation_rad` | `f32` | Absolute rotation target in radians. Ignored while `enable` is cleared. |
| 8 | `suction` | `u8` | Bit N switches cup N on (bits 0 to 2). Bits 3 to 7 are reserved, zero. Applied whatever `enable` says. |
| 9 | `flags` | `u8` | Flags below. |

| Bit | Flag | Meaning when set |
| --- | --- | --- |
| 0 | `enable` | The Pi permits rotation toward the target. When cleared, the MCU should hold the rotation still. |
| 1-7 | `N/A` | Reserved, zero. |

#### `GripperFeedback`

* Type `0x07`
* Payload `22 bytes`
* Frequency `20 Hz`
* Timeout `5 samples (250 ms)`

| Payload offset | Field | Type | Meaning |
| --- | --- | --- | --- |
| 0 | `boot_id` | `u32` | Current MCU boot ID, shared with the other feedback messages. |
| 4 | `sample_time_us` | `u64` | Gripper sample time in µs since boot. |
| 12 | `rotation_rad` | `f32` | Measured rotation in radians. |
| 16 | `suction` | `u8` | Bit N is set while cup N's vacuum sensor detects a held part (bits 0 to 2). |
| 17 | `last_applied_sequence` | `u32` | Sequence of the last applied gripper command. |
| 21 | `status` | `u8` | Flags below. |

| Bit | Flag | Meaning when set |
| --- | --- | --- |
| 0 | `enabled` | The MCU permits rotation. |
| 1 | `command_timeout` | The MCU stopped the rotation because gripper commands timed out. |
| 2 | `fault` | The MCU detected a gripper fault. |
| 3-7 | `N/A` | Reserved |
