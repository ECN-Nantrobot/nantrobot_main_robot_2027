import os
import struct
import time

import rclpy
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from nantrobot_interfaces.action import RotateGripper
from nantrobot_interfaces.srv import SetSuction
from rclpy.action import ActionClient
from sensor_msgs.msg import Imu, JointState
from simulated_wire import drive_feedback, gripper_feedback, imu_feedback
from std_msgs.msg import Bool


def test_drive_command_reaches_the_mcu_once_feedback_is_healthy(bridge):
    bridge.start(cmd_vel_timeout_ms=250)
    assert next(bridge.frames)[1:] == (0, 0, 0)
    bridge.enable()


def test_serial_port_takes_precedence_over_serial_by_id(bridge, tmp_path):
    bridge.start(serial_port=str(bridge.device), serial_by_id=str(tmp_path / 'missing_usb'),
                 cmd_vel_timeout_ms=250)
    assert next(bridge.frames)[1:] == (0, 0, 0)
    bridge.enable()


def test_serial_by_id_is_used_when_serial_port_is_empty(bridge):
    bridge.start(serial_port="''", serial_by_id=str(bridge.device), cmd_vel_timeout_ms=250)
    assert next(bridge.frames)[1:] == (0, 0, 0)
    bridge.enable()


def test_reserved_feedback_bits_do_not_change_drive_state(bridge):
    bridge.start(cmd_vel_timeout_ms=250)
    bridge.enable()
    deadline = time.monotonic() + 0.35
    for sequence, _, _, flags in bridge.frames:
        assert flags == 1
        os.write(bridge.master, drive_feedback(sequence, flags | 0xfc))
        os.write(bridge.master, imu_feedback())
        bridge.publish_command()
        if time.monotonic() >= deadline:
            break


def test_frozen_encoder_clock_stops_drive(bridge):
    bridge.start(cmd_vel_timeout_ms=250)
    bridge.enable()
    # Commands and packets keep flowing, but the sample time stops advancing and
    # sometimes goes backwards.
    frozen = time.monotonic_ns() // 1000
    for sequence, _, _, flags in bridge.frames:
        os.write(bridge.master, drive_feedback(sequence, flags, sample_time_us=frozen - sequence % 2))
        os.write(bridge.master, imu_feedback())
        bridge.publish_command()
        if flags == 0:
            break


def test_stale_command_stops_drive(bridge):
    bridge.start(cmd_vel_timeout_ms=250)
    bridge.enable()
    for sequence, speed, yaw, flags in bridge.frames:
        bridge.healthy(sequence, flags)
        if flags == 0:
            assert (speed, yaw) == (0, 0)
            break


def test_lost_drive_feedback_stops_drive_and_reports_an_error(bridge):
    bridge.start(cmd_vel_timeout_ms=250)
    bridge.enable()
    for _, speed, yaw, flags in bridge.frames:
        os.write(bridge.master, imu_feedback())
        bridge.publish_command()
        if flags == 0:
            assert (speed, yaw) == (0, 0)
            break
    bridge.spin_until(lambda: 'Drive feedback missing or stale' in bridge.errors, timeout=2)


class Faults:
    def __init__(self, bridge):
        self.latest = {}
        for name in ('drive', 'imu', 'gripper', 'sync'):
            bridge.node.create_subscription(
                Bool, bridge.topic('fault/' + name),
                lambda msg, name=name: self.latest.__setitem__(name, msg.data), 10)

    def __getitem__(self, name):
        return self.latest.get(name)


def test_faults_are_raised_until_feedback_arrives(bridge):
    faults = Faults(bridge)
    bridge.start()
    bridge.pump(lambda: all(faults[name] for name in ('drive', 'imu', 'gripper', 'sync')))

    def feed():
        bridge.healthy()
        os.write(bridge.master, gripper_feedback())

    bridge.pump(lambda: not any(faults.latest.values()) and len(faults.latest) == 4, feed)


def test_lost_imu_raises_its_fault_without_stopping_drive(bridge):
    faults = Faults(bridge)
    bridge.start(cmd_vel_timeout_ms=250)
    bridge.enable()
    deadline = time.monotonic() + 0.5
    for sequence, _, _, flags in bridge.frames:
        assert flags == 1
        os.write(bridge.master, drive_feedback(sequence, flags))
        bridge.publish_command()
        rclpy.spin_once(bridge.node, timeout_sec=0)
        if time.monotonic() >= deadline:
            break
    bridge.spin_until(lambda: faults['imu'] and 'IMU feedback missing or stale' in bridge.errors,
                      timeout=2)
    assert faults['drive'] is False


def test_lost_clock_sync_raises_its_fault_without_stopping_drive(bridge):
    faults = Faults(bridge)
    bridge.start(cmd_vel_timeout_ms=250, sync_request_rate_hz=5.0)
    bridge.enable()
    bridge.answer_sync = False
    deadline = time.monotonic() + 1.0
    for sequence, _, _, flags in bridge.frames:
        assert flags == 1
        bridge.healthy(sequence, flags)
        bridge.publish_command()
        rclpy.spin_once(bridge.node, timeout_sec=0)
        if time.monotonic() >= deadline:
            break
    bridge.spin_until(lambda: faults['sync'] and 'Clock not synced' in bridge.errors, timeout=2)
    assert faults['drive'] is False
    bridge.answer_sync = True
    for sequence, _, _, flags in bridge.frames:
        bridge.healthy(sequence, flags)
        rclpy.spin_once(bridge.node, timeout_sec=0)
        if faults['sync'] is False:
            break

def test_drive_resumes_after_feedback_returns(bridge):
    bridge.start(cmd_vel_timeout_ms=250)
    bridge.enable()
    for _, _, _, flags in bridge.frames:
        if flags == 0:
            break
    bridge.enable()


def test_drive_stops_and_reconnects_when_the_mcu_is_replaced(bridge):
    bridge.start(cmd_vel_timeout_ms=250)
    bridge.enable()
    bridge.replace_mcu()
    assert next(bridge.frames)[1:] == (0, 0, 0)


def test_drive_feedback_and_imu_are_published(bridge, settings):
    bridge.start()
    joints, imu = [], []
    bridge.node.create_subscription(JointState, bridge.topic('joint_states'), joints.append, 10)
    bridge.node.create_subscription(Imu, bridge.topic('imu'), imu.append, 10)

    def feed():
        os.write(bridge.master, drive_feedback(0, 0, wheels=(1.5, -2.5, 0.5, -0.25)))
        os.write(bridge.master, imu_feedback(angular=(0.125, 0.25, -0.5), linear=(1.0, -2.0, 9.5)))

    bridge.pump(lambda: joints and imu, feed)
    assert joints[-1].name == [settings['left_wheel_joint'], settings['right_wheel_joint']]
    assert list(joints[-1].position) == [1.5, -2.5]
    assert list(joints[-1].velocity) == [0.5, -0.25]
    assert imu[-1].header.frame_id == settings['imu_frame']
    assert imu[-1].orientation_covariance[0] == -1
    angular, linear = imu[-1].angular_velocity, imu[-1].linear_acceleration
    assert (angular.x, angular.y, angular.z) == (0.125, 0.25, -0.5)
    assert (linear.x, linear.y, linear.z) == (1.0, -2.0, 9.5)


FAULT = 1 << 2
ENABLE = 1


def cup(index):
    return 1 << index


class Gripper:
    def __init__(self, bridge, settings, locked=False):
        self.bridge = bridge
        self.locked = locked
        self.lock = bridge.node.create_publisher(Bool, bridge.topic('lock'), 10)
        self.status = 0
        self.rotation = 0.0
        self.cups = 0
        self.client = ActionClient(bridge.node, RotateGripper, bridge.topic('gripper/rotate'))
        bridge.cleanup.callback(self.client.destroy)
        self.suction = bridge.node.create_client(SetSuction, bridge.topic('gripper/set_suction'))
        bridge.cleanup.callback(self.suction.destroy)
        joint = settings['gripper_rotation_joint']
        self.joints = []
        bridge.node.create_subscription(JointState, bridge.topic('joint_states'),
                                        self.joints.append, 10)
        bridge.pump(lambda: self.client.server_is_ready() and self.suction.service_is_ready() and
                    (self.locked is None or self.lock.get_subscription_count()) and
                    any(m.name == [joint] for m in self.joints), self.feed)
        # One more round, so the bridge has the lock value published since it subscribed.
        self.pump_frames(1)

    def feed(self):
        if self.locked is not None:  # None: nobody publishes the lock
            self.lock.publish(Bool(data=self.locked))
        os.write(self.bridge.master, gripper_feedback(
            0, self.status, rotation_rad=self.rotation, suction=self.cups))

    def wait(self, future, timeout=5):
        self.bridge.pump(future.done, self.feed, timeout=timeout)
        return future.result()

    def send(self, rotation, **fields):
        return self.wait(self.client.send_goal_async(RotateGripper.Goal(rotation_rad=rotation, **fields)))

    def set_suction(self, index, on):
        return self.suction.call_async(SetSuction.Request(cup=index, on=on))

    def frames(self):
        """(sequence, rotation, suction, flags) of each gripper command sent so far."""
        return [struct.unpack('<IfBB', frame[3:-2]) for frame in self.bridge.seen if frame[1] == 6]

    def pump_frames(self, count):
        target = len(self.frames()) + count
        self.bridge.pump(lambda: len(self.frames()) >= target, self.feed)
        return self.frames()[-1]


def test_gripper_feedback_publishes_rotation_and_suction_state(bridge, settings):
    bridge.start()
    joints, health = [], []
    suction = {index: [] for index in range(3)}
    bridge.node.create_subscription(JointState, bridge.topic('joint_states'), joints.append, 10)
    for index in range(3):
        bridge.node.create_subscription(Bool, bridge.topic(f'gripper/suction_{index}/state'),
                                        lambda msg, index=index: suction[index].append(msg.data), 10)
    bridge.node.create_subscription(
        DiagnosticArray, '/diagnostics',
        lambda report: health.extend(
            status.level for status in report.status
            if status.name == bridge.ns + '/mcu_bridge/gripper'), 10)

    def feed():
        bridge.healthy()
        os.write(bridge.master, gripper_feedback(7, 0, rotation_rad=-0.5, suction=cup(0) | cup(2)))

    bridge.pump(lambda: joints and all(suction.values()) and DiagnosticStatus.OK in health, feed)
    gripper_joints = [m for m in joints if m.name == [settings['gripper_rotation_joint']]]
    assert list(gripper_joints[-1].position) == [-0.5]
    assert [suction[index][-1] for index in range(3)] == [True, False, True]


def test_no_gripper_command_before_the_mcu_reports_its_cups(bridge, settings):
    bridge.start()
    drive_frames = lambda: [frame for frame in bridge.seen if frame[1] == 1]
    bridge.pump(lambda: len(drive_frames()) >= 10, bridge.healthy)
    assert not [frame for frame in bridge.seen if frame[1] == 6]
    gripper = Gripper(bridge, settings)
    gripper.pump_frames(1)


def test_gripper_heartbeat_never_enables_rotation_without_a_goal(bridge, settings):
    bridge.start()
    gripper = Gripper(bridge, settings)
    gripper.pump_frames(3)
    assert all(flags == 0 for _, _, _, flags in gripper.frames())


def test_gripper_goal_moves_to_the_target_and_succeeds(bridge, settings):
    bridge.start()
    gripper = Gripper(bridge, settings)
    handle = gripper.send(0.5)
    assert handle.accepted
    result = handle.get_result_async()

    _, rotation, _, flags = gripper.pump_frames(2)
    assert (rotation, flags) == (0.5, ENABLE)
    assert not result.done()

    gripper.rotation = 0.49  # inside the default 0.02 rad tolerance
    outcome = gripper.wait(result)
    assert outcome.status == GoalStatus.STATUS_SUCCEEDED
    assert outcome.result.code == RotateGripper.Result.SUCCEEDED
    assert abs(outcome.result.rotation_rad - 0.49) < 1e-6

    _, rotation, _, flags = gripper.pump_frames(2)
    assert (rotation, flags) == (0.5, 0)


def test_gripper_goal_uses_its_own_tolerance(bridge, settings):
    bridge.start()
    gripper = Gripper(bridge, settings)
    gripper.rotation = 0.4
    outcome = gripper.wait(gripper.send(0.5, tolerance_rad=0.15).get_result_async())
    assert outcome.result.code == RotateGripper.Result.SUCCEEDED


def test_gripper_rejects_invalid_goals_and_a_faulted_gripper(bridge, settings):
    bridge.start()
    gripper = Gripper(bridge, settings)
    assert not gripper.send(float('nan')).accepted
    assert not gripper.send(0.5, tolerance_rad=-0.1).accepted
    assert not gripper.send(0.5, timeout=Duration(sec=-1)).accepted

    gripper.status = FAULT
    gripper.pump_frames(3)
    assert not gripper.send(0.5).accepted
    assert all(flags == 0 for _, _, _, flags in gripper.frames())


def test_gripper_goal_fails_on_a_fault(bridge, settings):
    bridge.start()
    gripper = Gripper(bridge, settings)
    handle = gripper.send(0.5)
    gripper.pump_frames(1)
    gripper.status = FAULT
    outcome = gripper.wait(handle.get_result_async())
    assert outcome.status == GoalStatus.STATUS_ABORTED
    assert outcome.result.code == RotateGripper.Result.FAULT
    assert gripper.pump_frames(2)[3] == 0


def test_gripper_fault_keeps_suction_and_is_raised(bridge, settings):
    faults = Faults(bridge)
    bridge.start()
    gripper = Gripper(bridge, settings)
    gripper.cups = cup(1)
    gripper.status = FAULT
    bridge.pump(lambda: faults['gripper'], gripper.feed)
    _, _, suction, flags = gripper.pump_frames(2)
    assert (suction, flags) == (cup(1), 0)


def test_gripper_starts_locked(bridge, settings):
    bridge.start()
    gripper = Gripper(bridge, settings, locked=None)
    assert not gripper.send(0.5).accepted
    response = gripper.wait(gripper.set_suction(0, True))
    assert not response.success


def test_game_lock_stops_the_gripper_but_keeps_suction(bridge, settings):
    bridge.start()
    gripper = Gripper(bridge, settings)
    gripper.cups = cup(1)
    handle = gripper.send(0.5)
    assert handle.accepted
    gripper.pump_frames(1)

    gripper.locked = True
    outcome = gripper.wait(handle.get_result_async())
    assert outcome.status == GoalStatus.STATUS_ABORTED
    assert outcome.result.code == RotateGripper.Result.LOCKED
    _, _, suction, flags = gripper.pump_frames(2)
    assert (suction, flags) == (cup(1), 0)
    assert not gripper.send(0.5).accepted
    response = gripper.wait(gripper.set_suction(1, False))
    assert not response.success and 'Game lock' in response.message

    gripper.locked = False
    gripper.pump_frames(2)
    assert gripper.send(0.5).accepted


def test_gripper_goal_times_out(bridge, settings):
    bridge.start()
    gripper = Gripper(bridge, settings)
    handle = gripper.send(0.5, timeout=Duration(nanosec=300_000_000))
    outcome = gripper.wait(handle.get_result_async())
    assert outcome.status == GoalStatus.STATUS_ABORTED
    assert outcome.result.code == RotateGripper.Result.TIMED_OUT


def test_gripper_goal_is_preempted_and_canceled(bridge, settings):
    bridge.start()
    gripper = Gripper(bridge, settings)
    first = gripper.send(0.5)
    second = gripper.send(-0.5)
    assert gripper.wait(first.get_result_async()).result.code == RotateGripper.Result.PREEMPTED
    _, rotation, _, flags = gripper.pump_frames(1)
    assert (rotation, flags) == (-0.5, ENABLE)

    gripper.wait(second.cancel_goal_async())
    outcome = gripper.wait(second.get_result_async())
    assert outcome.status == GoalStatus.STATUS_CANCELED
    assert outcome.result.code == RotateGripper.Result.CANCELED
    assert gripper.pump_frames(2)[3] == 0


def test_suction_request_succeeds_once_the_mcu_confirms_it(bridge, settings):
    bridge.start()
    gripper = Gripper(bridge, settings)
    response = gripper.set_suction(1, True)

    _, _, suction, _ = gripper.pump_frames(2)
    assert suction == cup(1)
    assert not response.done()

    gripper.cups = cup(1)
    assert gripper.wait(response).success


def test_cups_not_requested_keep_the_state_the_mcu_reports(bridge, settings):
    bridge.start()
    gripper = Gripper(bridge, settings)
    gripper.cups = cup(2)
    assert gripper.pump_frames(2)[2] == cup(2)
    gripper.set_suction(0, True)
    assert gripper.pump_frames(2)[2] == cup(0) | cup(2)


def test_suction_request_fails_without_confirmation_or_for_an_unknown_cup(bridge, settings):
    bridge.start(suction_confirm_timeout_ms=300)
    gripper = Gripper(bridge, settings)
    response = gripper.wait(gripper.set_suction(2, True))
    assert not response.success
    assert 'did not confirm' in response.message

    response = gripper.wait(gripper.set_suction(3, True))
    assert not response.success
    assert 'cup must be' in response.message
