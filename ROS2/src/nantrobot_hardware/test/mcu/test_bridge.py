from simulated_wire import consume_frames, drive_feedback, encode_feedback, gripper_feedback
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from contextlib import ExitStack
import os
import pty
import select
import signal
import struct
import subprocess
import time
import uuid

from geometry_msgs.msg import TwistStamped
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool
import rclpy


def open_mcu(device, files):
    master, slave = pty.openpty()
    files.callback(os.close, slave)
    files.callback(os.close, master)
    device.symlink_to(os.ttyname(slave))
    return master


def drive_frames(master, timeout=6):
    """Read complete frames, including when a PTY read splits or joins them."""
    pending = bytearray()
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if not select.select([master], [], [], 0.1)[0]:
            continue
        pending.extend(os.read(master, 4096))
        for frame in consume_frames(pending):
            if frame[1] == 1:
                yield struct.unpack('<IffB', frame[3:-2])
    raise AssertionError('Timed out waiting for the expected drive frame')


def test_drive_timeout_and_reconnect(tmp_path):
    # Unique ROS names and a temporary device keep this test off real robot topics and ports.
    name = 'bridge_test_' + uuid.uuid4().hex
    topic = '/' + name + '/cmd_vel'
    device = tmp_path / 'mcu'
    with ExitStack() as cleanup:
        rclpy.init()
        cleanup.callback(rclpy.shutdown)
        node = rclpy.create_node(name + '_publisher')
        cleanup.callback(node.destroy_node)
        pub = node.create_publisher(TwistStamped, topic, 1)
        errors = []
        def record_diagnostics(report):
            for status in report.status:
                if status.name.startswith('/' + name + '/') and status.level == DiagnosticStatus.ERROR:
                    errors.append(status.message)
        node.create_subscription(DiagnosticArray, '/diagnostics', record_diagnostics, 10)
        first_port = cleanup.enter_context(ExitStack())
        master = open_mcu(device, first_port)
        process = subprocess.Popen([
            os.environ['BRIDGE_EXECUTABLE'], '--ros-args', '-r', '__ns:=/' + name,
            '-p', 'serial_by_id:=' + str(device), '-p', 'cmd_vel_topic:=' + topic,
            '-p', 'command_timeout_ms:=250',
            '-p', 'imu_topic:=imu', '-p', 'joint_states_topic:=joint_states',
        ])
        try:
            frames = drive_frames(master)
            assert next(frames)[1:] == (0, 0, 0)
            command = TwistStamped()
            command.twist.linear.x = 0.25
            command.twist.angular.z = -0.5
            def publish_command():
                command.header.stamp = node.get_clock().now().to_msg()
                pub.publish(command)

            def enable():
                for sequence, speed, yaw, flags in frames:
                    os.write(master, drive_feedback(sequence, flags))
                    if flags == 1:
                        assert (speed, yaw) == (0.25, -0.5)
                        return
                    publish_command()

            enable()
            # Reserved feedback bits carry no drive permission or fault meaning.
            deadline = time.monotonic() + 0.35
            for sequence, _, _, flags in frames:
                assert flags == 1
                os.write(master, drive_feedback(sequence, flags | 0xfc))
                publish_command()
                if time.monotonic() >= deadline:
                    break
            # Keep commands and packets flowing while the encoder sample clock
            # freezes and occasionally delivers an older measurement.
            frozen_stamp = time.monotonic_ns() // 1000
            for sequence, _, _, flags in frames:
                stamp = frozen_stamp - (sequence % 2)
                os.write(master, drive_feedback(sequence, flags, sample_time_us=stamp))
                publish_command()
                if flags == 0:
                    break
            enable()
            # A stale velocity command stops drive even with healthy feedback.
            for sequence, speed, yaw, flags in frames:
                os.write(master, drive_feedback(sequence, flags))
                if flags == 0:
                    assert (speed, yaw) == (0, 0)
                    break
            enable()
            # Keep velocity commands and IMU frames flowing while drive feedback stops.
            imu = encode_feedback(5, bytes(36))
            for _, speed, yaw, flags in frames:
                os.write(master, imu)
                publish_command()
                if flags == 0:
                    assert (speed, yaw) == (0, 0)
                    break
            deadline = time.monotonic() + 2
            while 'Drive feedback missing or stale' not in errors:
                assert time.monotonic() < deadline
                rclpy.spin_once(node, timeout_sec=0.05)
            # Drain buffered stop frames and hold healthy feedback without a new command.
            until = time.monotonic() + 0.35
            for sequence, speed, yaw, flags in frames:
                assert (speed, yaw, flags) == (0, 0, 0)
                os.write(master, drive_feedback(sequence, 0))
                if time.monotonic() >= until:
                    break
            enable()
            device.unlink()
            first_port.close()
            master = open_mcu(device, cleanup)
            assert next(drive_frames(master))[1:] == (0, 0, 0)
        finally:
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=4)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
                raise
        assert process.returncode == 0


def test_gripper_feedback_publishes_joint_and_suction_state(tmp_path):
    name = 'gripper_test_' + uuid.uuid4().hex
    device = tmp_path / 'mcu'
    joints_topic = '/' + name + '/joint_states'
    suction_topic = '/' + name + '/suction_state'
    with ExitStack() as cleanup:
        rclpy.init()
        cleanup.callback(rclpy.shutdown)
        node = rclpy.create_node(name + '_observer')
        cleanup.callback(node.destroy_node)
        joints = []
        suction = []
        health = []
        node.create_subscription(JointState, joints_topic, joints.append, 10)
        node.create_subscription(Bool, suction_topic, lambda msg: suction.append(msg.data), 10)
        node.create_subscription(
            DiagnosticArray, '/diagnostics',
            lambda report: health.extend(
                status.level for status in report.status
                if status.name == '/' + name + '/mcu_bridge/gripper'), 10)
        master = open_mcu(device, cleanup)
        process = subprocess.Popen([
            os.environ['BRIDGE_EXECUTABLE'], '--ros-args', '-r', '__ns:=/' + name,
            '-p', 'serial_by_id:=' + str(device),
            '-p', 'joint_states_topic:=' + joints_topic,
            '-p', 'suction_state_topic:=' + suction_topic,
        ])
        try:
            pending = bytearray()
            sync_sent = False
            next_feedback = float('inf')
            deadline = time.monotonic() + 5
            while time.monotonic() < deadline and not (joints and suction and DiagnosticStatus.OK in health):
                if select.select([master], [], [], 0.01)[0]:
                    pending.extend(os.read(master, 4096))
                    for frame in consume_frames(pending):
                        if frame[1] == 3:
                            request_id = struct.unpack('<I', frame[3:-2])[0]
                            sample_us = time.monotonic_ns() // 1000
                            os.write(master, encode_feedback(
                                4, struct.pack('<IIQ', request_id, 1, sample_us)))
                            sync_sent = True
                            next_feedback = time.monotonic() + 0.05
                if sync_sent and time.monotonic() >= next_feedback:
                    os.write(master, gripper_feedback(
                        7, 0b00000111, height_m=0.125, rotation_rad=-0.5))
                    next_feedback = time.monotonic() + 0.04
                rclpy.spin_once(node, timeout_sec=0.01)
            assert joints and suction and DiagnosticStatus.OK in health
            assert joints[-1].name == ['gripper_lift_joint', 'gripper_rotation_joint']
            assert list(joints[-1].position) == [0.125, -0.5]
            assert suction[-1] is True
        finally:
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=4)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
                raise
        assert process.returncode == 0
