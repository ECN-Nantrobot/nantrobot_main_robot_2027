from contextlib import ExitStack
import os
from pathlib import Path
import pty
import select
import signal
import struct
import subprocess
import time
import uuid

from ament_index_python.packages import get_package_share_directory
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus
from geometry_msgs.msg import TwistStamped
import pytest
import rclpy
import yaml
from simulated_wire import consume_frames, drive_feedback, imu_feedback, sync_reply


@pytest.fixture
def settings():
    """The bridge parameters that ship in config/hardware.yaml."""
    share = Path(get_package_share_directory('nantrobot_hardware'))
    return yaml.safe_load((share / 'config/hardware.yaml').read_text())['mcu_bridge']['ros__parameters']


def drive_frames(master, answer_sync, timeout=6):
    """Yield (sequence, speed, yaw, flags) from each drive command the bridge sends.

    Time sync requests are answered on the way, so the bridge stays synced.
    """
    pending = bytearray()
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if not select.select([master], [], [], 0.1)[0]:
            continue
        pending.extend(os.read(master, 4096))
        for frame in consume_frames(pending):
            if frame[1] == 3 and answer_sync():
                os.write(master, sync_reply(frame))
            if frame[1] == 1:
                deadline = time.monotonic() + timeout
                yield struct.unpack('<IffB', frame[3:-2])
    raise AssertionError('Timed out waiting for the expected drive frame')


class Bridge:
    def __init__(self, tmp_path, cleanup):
        self.name = 'bridge_test_' + uuid.uuid4().hex
        self.ns = '/' + self.name
        self.device = tmp_path / 'mcu'
        self.cleanup = cleanup
        self.process = None
        self.port = None
        self.pending = bytearray()
        self.seen = []
        self.errors = []
        self.answer_sync = True
        self.node = rclpy.create_node(self.name + '_observer')
        cleanup.callback(self.node.destroy_node)
        self.command = TwistStamped()
        self.command_pub = self.node.create_publisher(TwistStamped, self.topic('cmd_vel'), 1)
        self.node.create_subscription(DiagnosticArray, '/diagnostics', self._diagnostics, 10)
        self.master = self.open_mcu()
        self.frames = drive_frames(self.master, lambda: self.answer_sync)

    def topic(self, name):
        return self.ns + '/' + name

    def _diagnostics(self, report):
        for status in report.status:
            if status.name.startswith(self.ns + '/') and status.level == DiagnosticStatus.ERROR:
                self.errors.append(status.message)

    def open_mcu(self):
        self.port = ExitStack()
        self.cleanup.enter_context(self.port)
        master, slave = pty.openpty()
        self.port.callback(os.close, slave)
        self.port.callback(os.close, master)
        self.device.symlink_to(os.ttyname(slave))
        return master

    def replace_mcu(self):
        self.device.unlink()
        self.port.close()
        self.master = self.open_mcu()
        self.frames = drive_frames(self.master, lambda: self.answer_sync)

    def start(self, **params):
        params = {
            'serial_port': str(self.device),
            'cmd_vel_topic': self.topic('cmd_vel'),
            'rotate_gripper_action': self.topic('gripper/rotate'),
            'set_suction_service': self.topic('gripper/set_suction'),
            'suction_namespace': self.topic('gripper'),
            'joint_states_topic': self.topic('joint_states'),
            'imu_topic': self.topic('imu'),
            'fault_namespace': self.topic('fault'),
            'game_lock_topic': self.topic('lock'),
            **params,
        }
        arguments = [item for key, value in params.items() for item in ('-p', f'{key}:={value}')]
        self.process = subprocess.Popen(
            [os.environ['BRIDGE_EXECUTABLE'], '--ros-args', '-r', '__ns:=' + self.ns, *arguments])

    def publish_command(self, speed=0.25, yaw=-0.5):
        self.command.twist.linear.x = speed
        self.command.twist.angular.z = yaw
        self.command.header.stamp = self.node.get_clock().now().to_msg()
        self.command_pub.publish(self.command)

    def healthy(self, sequence=0, flags=0):
        os.write(self.master, drive_feedback(sequence, flags))
        os.write(self.master, imu_feedback())

    def enable(self):
        for sequence, speed, yaw, flags in self.frames:
            self.healthy(sequence, flags)
            if flags == 1:
                assert (speed, yaw) == (0.25, -0.5)
                return
            self.publish_command()

    def spin_until(self, condition, timeout=5):
        deadline = time.monotonic() + timeout
        while not condition():
            assert time.monotonic() < deadline, 'Timed out'
            rclpy.spin_once(self.node, timeout_sec=0.05)

    def pump(self, until, feed=lambda: None, period=0.02, timeout=5):
        """Answer time sync, record every frame in self.seen, and call feed() every period.

        Nothing is written until the bridge has sent a frame. Before it opens the port the pty
        echoes what it receives, which would corrupt the frames read back here.
        """
        deadline = time.monotonic() + timeout
        next_feed = 0.0
        while not until():
            assert time.monotonic() < deadline, 'Timed out'
            if select.select([self.master], [], [], 0.01)[0]:
                self.pending.extend(os.read(self.master, 4096))
                for frame in consume_frames(self.pending):
                    self.seen.append(frame)
                    if frame[1] == 3 and self.answer_sync:
                        os.write(self.master, sync_reply(frame))
            if self.seen and time.monotonic() >= next_feed:
                feed()
                next_feed = time.monotonic() + period
            rclpy.spin_once(self.node, timeout_sec=0.01)

    def stop(self):
        self.process.send_signal(signal.SIGINT)
        try:
            self.process.wait(timeout=4)
        except subprocess.TimeoutExpired:
            self.process.kill()
            self.process.wait()
            raise
        assert self.process.returncode == 0


@pytest.fixture
def bridge(tmp_path):
    with ExitStack() as cleanup:
        rclpy.init()
        cleanup.callback(rclpy.shutdown)
        instance = Bridge(tmp_path, cleanup)
        try:
            yield instance
        finally:
            if instance.process:
                instance.stop()
