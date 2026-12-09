"""velocity_smoother on its own, with the limits from config/velocity_smoother.yaml.

Each output is one fixed step of 1 / smoothing_frequency along the planned trajectory, so finite
differences over the samples give its acceleration and jerk exactly, whatever the timer jitter.
"""

from contextlib import ExitStack
import math
import os
from pathlib import Path
import signal
import subprocess
import time

from ament_index_python.packages import get_package_share_directory
from domain_coordinator import domain_id
from geometry_msgs.msg import TwistStamped
import pytest
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import QoSProfile
import yaml

CONFIG = Path(get_package_share_directory('nantrobot_control')) / 'config/velocity_smoother.yaml'
# Rounding in the planner and in the finite differences.
SLACK = 1e-3


class Limits:
    def __init__(self):
        params = yaml.safe_load(CONFIG.read_text())['/control/velocity_smoother']['ros__parameters']
        self.dt = 1.0 / params['smoothing_frequency']
        self.timeout = params['velocity_timeout']
        # Index 0 is linear x, index 1 angular z, as the smoother reads [x, y, theta].
        pick = lambda name: (params[name][0], params[name][2])
        self.max_velocity = pick('max_velocity')
        self.min_velocity = pick('min_velocity')
        self.accel = pick('max_accel')
        self.decel = tuple(-value for value in pick('max_decel'))
        self.jerk = pick('max_jerk')


class Smoother:
    def __init__(self, cleanup):
        self.limits = Limits()
        self.node = rclpy.create_node('smoother_test')
        cleanup.callback(self.node.destroy_node)
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.input = self.node.create_publisher(TwistStamped, '/control/cmd_vel/raw', 10)
        self.output = []  # (receipt time, linear, angular)
        self.node.create_subscription(
            TwistStamped, '/control/cmd_vel', self._receive, QoSProfile(depth=200))
        self.process = subprocess.Popen(
            [os.environ['SMOOTHER_EXECUTABLE'], '--ros-args', '-r', '__node:=velocity_smoother',
             '-r', '__ns:=/control', '--params-file', str(CONFIG),
             '-r', 'cmd_vel:=/control/cmd_vel/raw', '-r', 'cmd_vel_smoothed:=/control/cmd_vel'])
        cleanup.callback(self.stop)
        self.spin_until(lambda: self.input.get_subscription_count() > 0 and
                        self.node.count_publishers('/control/cmd_vel') > 0)

    def _receive(self, msg):
        self.output.append((time.monotonic(), msg.twist.linear.x, msg.twist.angular.z))

    def stop(self):
        self.process.send_signal(signal.SIGINT)
        try:
            self.process.wait(timeout=4)
        except subprocess.TimeoutExpired:
            self.process.kill()
            self.process.wait()

    def spin_until(self, condition, timeout=10):
        deadline = time.monotonic() + timeout
        while not condition():
            assert self.process.poll() is None, 'velocity_smoother exited'
            assert time.monotonic() < deadline, 'Timed out'
            self.executor.spin_once(timeout_sec=0.005)

    def command(self, linear, angular, seconds):
        """Stream one command at 50 Hz, as the mux does."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            msg = TwistStamped()
            msg.header.stamp = self.node.get_clock().now().to_msg()
            msg.twist.linear.x = linear
            msg.twist.angular.z = angular
            self.input.publish(msg)
            next_publish = time.monotonic() + 0.02
            self.spin_until(lambda: time.monotonic() >= next_publish)

    def quiet(self, seconds):
        end = time.monotonic() + seconds
        self.spin_until(lambda: time.monotonic() >= end, seconds + 5)

    def axis(self, index):
        return [sample[1 + index] for sample in self.output]


def differences(values, dt):
    return [(b - a) / dt for a, b in zip(values, values[1:])]


@pytest.fixture
def smoother():
    with ExitStack() as cleanup:
        os.environ['ROS_DOMAIN_ID'] = str(cleanup.enter_context(domain_id()))
        os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
        rclpy.init()
        cleanup.callback(rclpy.shutdown)
        yield Smoother(cleanup)


@pytest.mark.parametrize('axis', [0, 1], ids=['linear', 'angular'])
def test_speed_acceleration_and_jerk_stay_within_limits(smoother, axis):
    limits = smoother.limits
    top, bottom = limits.max_velocity[axis], limits.min_velocity[axis]
    over = lambda speed: (2 * speed, 0.0) if axis == 0 else (0.0, 2 * speed)
    # Up past the limit, reverse through zero, then stop.
    smoother.command(*over(top), top / limits.accel[axis] + 1.0)
    from_rest = len(smoother.output)
    smoother.command(*over(bottom), (top - bottom) / limits.decel[axis] + 1.0)
    smoother.command(0.0, 0.0, -bottom / limits.decel[axis] + 1.0)

    speed = smoother.axis(axis)
    accel = differences(speed, limits.dt)
    jerk = differences(accel, limits.dt)
    assert max(speed) == pytest.approx(top, abs=SLACK)
    assert min(speed) == pytest.approx(bottom, abs=SLACK)
    assert speed[-1] == pytest.approx(0.0, abs=SLACK)
    assert max(abs(j) for j in jerk) <= limits.jerk[axis] * (1 + SLACK)
    # Speeding up from rest uses the acceleration limit, and reaches it. Slowing down, reversal
    # included, uses the deceleration limit, the larger of the two.
    rising = [abs(a) for a in accel[:from_rest - 1]]
    assert max(rising) <= limits.accel[axis] * (1 + SLACK)
    assert max(rising) == pytest.approx(limits.accel[axis], rel=0.02)
    assert max(abs(a) for a in accel) <= limits.decel[axis] * (1 + SLACK)
    assert max(abs(a) for a in accel) == pytest.approx(limits.decel[axis], rel=0.02)


def test_curvature_holds_while_speeding_up_and_stopping(smoother):
    limits = smoother.limits
    # A tight turn, so the angular limits set the pace and linear speed has to follow them.
    ratio = 1.5 * limits.accel[1] / limits.accel[0]
    linear = 0.5 * min(limits.max_velocity[0], limits.max_velocity[1] / ratio)
    smoother.command(linear, ratio * linear, 1.5)
    smoother.quiet(1.5)

    samples = [(v, w) for _, v, w in smoother.output if abs(v) > 0.01 * linear]
    assert max(v for v, _ in samples) == pytest.approx(linear, abs=SLACK)
    assert all(w / v == pytest.approx(ratio, rel=0.01) for v, w in samples)


def test_a_command_over_the_limit_is_scaled_on_both_axes(smoother):
    top = smoother.limits.max_velocity[0]
    smoother.command(2 * top, 1.0, 2.0)
    _, linear, angular = smoother.output[-1]
    assert linear == pytest.approx(top, abs=SLACK)
    assert angular == pytest.approx(0.5, abs=SLACK)


def test_it_stops_when_commands_stop_and_then_goes_quiet(smoother):
    limits = smoother.limits
    smoother.command(0.5, 0.0, 1.0)
    smoother.quiet(limits.timeout + 0.5 / limits.decel[0] + 0.5)
    stopped = len(smoother.output)
    _, linear, angular = smoother.output[-1]
    assert (linear, angular) == pytest.approx((0.0, 0.0), abs=1e-9)
    smoother.quiet(0.5)
    assert len(smoother.output) == stopped


def test_non_finite_commands_are_ignored(smoother):
    smoother.command(0.3, 0.0, 1.0)
    smoother.command(math.nan, 0.0, 1.0)
    speed = smoother.axis(0)
    assert all(math.isfinite(v) for v in speed)
    assert speed[-1] == pytest.approx(0.0, abs=1e-9)
