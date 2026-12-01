import os
import struct
import time

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from sensor_msgs.msg import Imu, JointState
from simulated_wire import drive_feedback, gripper_feedback, imu_feedback
from std_msgs.msg import Bool
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


def test_drive_command_reaches_the_mcu_once_feedback_is_healthy(bridge):
    bridge.start(command_timeout_ms=250)
    assert next(bridge.frames)[1:] == (0, 0, 0)
    bridge.enable()


def test_reserved_feedback_bits_do_not_change_drive_state(bridge):
    bridge.start(command_timeout_ms=250)
    bridge.enable()
    deadline = time.monotonic() + 0.35
    for sequence, _, _, flags in bridge.frames:
        assert flags == 1
        os.write(bridge.master, drive_feedback(sequence, flags | 0xfc))
        bridge.publish_command()
        if time.monotonic() >= deadline:
            break


def test_frozen_encoder_clock_stops_drive(bridge):
    bridge.start(command_timeout_ms=250)
    bridge.enable()
    # Commands and packets keep flowing, but the sample time stops advancing and
    # sometimes goes backwards.
    frozen = time.monotonic_ns() // 1000
    for sequence, _, _, flags in bridge.frames:
        os.write(bridge.master, drive_feedback(sequence, flags, sample_time_us=frozen - sequence % 2))
        bridge.publish_command()
        if flags == 0:
            break


def test_stale_command_stops_drive(bridge):
    bridge.start(command_timeout_ms=250)
    bridge.enable()
    for sequence, speed, yaw, flags in bridge.frames:
        os.write(bridge.master, drive_feedback(sequence, flags))
        if flags == 0:
            assert (speed, yaw) == (0, 0)
            break


def test_lost_drive_feedback_stops_drive_and_reports_an_error(bridge):
    bridge.start(command_timeout_ms=250)
    bridge.enable()
    # IMU frames and commands keep flowing while drive feedback stops.
    for _, speed, yaw, flags in bridge.frames:
        os.write(bridge.master, imu_feedback())
        bridge.publish_command()
        if flags == 0:
            assert (speed, yaw) == (0, 0)
            break
    bridge.spin_until(lambda: 'Drive feedback missing or stale' in bridge.errors, timeout=2)


def test_drive_resumes_after_feedback_returns(bridge):
    bridge.start(command_timeout_ms=250)
    bridge.enable()
    for _, _, _, flags in bridge.frames:
        if flags == 0:
            break
    bridge.enable()


def test_drive_stops_and_reconnects_when_the_mcu_is_replaced(bridge):
    bridge.start(command_timeout_ms=250)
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


def test_gripper_feedback_publishes_joint_and_suction_state(bridge, settings):
    bridge.start()
    joints, suction, health = [], [], []
    bridge.node.create_subscription(JointState, bridge.topic('joint_states'), joints.append, 10)
    bridge.node.create_subscription(Bool, bridge.topic('suction_state'),
                                    lambda msg: suction.append(msg.data), 10)
    bridge.node.create_subscription(
        DiagnosticArray, '/diagnostics',
        lambda report: health.extend(
            status.level for status in report.status
            if status.name == bridge.ns + '/mcu_bridge/gripper'), 10)

    def feed():
        os.write(bridge.master, gripper_feedback(7, 0b00001111, height_m=0.125, rotation_rad=-0.5))

    bridge.pump(lambda: joints and suction and DiagnosticStatus.OK in health, feed)
    assert joints[-1].name == [settings['gripper_lift_joint'], settings['gripper_rotation_joint']]
    assert list(joints[-1].position) == [0.125, -0.5]
    assert suction[-1] is True


def test_gripper_command_forwards_valid_targets_and_rejects_malformed_ones(bridge, settings):
    lift, rotation = settings['gripper_lift_joint'], settings['gripper_rotation_joint']
    bridge.start()
    publisher = bridge.node.create_publisher(JointTrajectory, bridge.topic('gripper'), 1)

    def publish(names, positions):
        message = JointTrajectory()
        message.header.stamp = bridge.node.get_clock().now().to_msg()
        message.joint_names = names
        message.points = [JointTrajectoryPoint(positions=positions)]
        publisher.publish(message)

    def gripper_frames():
        return [frame for frame in bridge.seen if frame[1] == 6]

    def feed(names, positions):
        def send():
            os.write(bridge.master, gripper_feedback(0, 0b00001111))
            publish(names, positions)
        return send

    # A target that names only one joint is dropped, so no gripper frame is sent.
    end = time.monotonic() + 0.4
    bridge.pump(lambda: time.monotonic() > end, feed([lift], [0.125]))
    assert not gripper_frames()

    bridge.pump(gripper_frames, feed([lift, rotation], [0.125, 0.5]))
    _, height, angle, flags = struct.unpack('<IffB', gripper_frames()[-1][3:-2])
    assert (height, angle) == (0.125, 0.5)
    assert flags & 1
