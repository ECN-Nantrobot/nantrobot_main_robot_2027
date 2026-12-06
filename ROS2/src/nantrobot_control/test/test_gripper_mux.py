"""gripper_mux against a fake bridge, with the sources, priorities and locks from config/gripper_mux.yaml."""

from contextlib import ExitStack
import os
from pathlib import Path
import signal
import subprocess
import time
import uuid

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from domain_coordinator import domain_id
from nantrobot_interfaces.action import RotateGripper
from nantrobot_interfaces.srv import SetSuction
import pytest
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.executors import SingleThreadedExecutor
from rclpy.task import Future
from std_msgs.msg import Bool
import yaml

Result = RotateGripper.Result


class FakeBridge:
    """Runs one goal at a time like the bridge: a new goal ends the running one with PREEMPTED."""

    def __init__(self, node, ns):
        self.reject = False
        self.goals = []  # [handle, outcome future]
        self.suction_requests = []
        ActionServer(node, RotateGripper, ns + '/rotate', execute_callback=self._execute,
                     goal_callback=lambda goal: GoalResponse.REJECT if self.reject else GoalResponse.ACCEPT,
                     cancel_callback=self._cancel)
        node.create_service(SetSuction, ns + '/set_suction', self._suction)

    async def _execute(self, handle):
        for _, outcome in self.goals:
            if not outcome.done():
                outcome.set_result(('abort', Result.PREEMPTED))
        outcome = Future()
        self.goals.append([handle, outcome])
        how, code = await outcome
        getattr(handle, {'succeed': 'succeed', 'abort': 'abort', 'cancel': 'canceled'}[how])()
        return Result(code=code, rotation_rad=handle.request.rotation_rad)

    def _cancel(self, handle):
        for goal, outcome in self.goals:
            if goal is handle and not outcome.done():
                outcome.set_result(('cancel', Result.CANCELED))
        return CancelResponse.ACCEPT

    def _suction(self, request, response):
        self.suction_requests.append((request.cup, request.on))
        response.success = True
        return response

    @property
    def running(self):
        return [goal for goal, outcome in self.goals if not outcome.done()]

    def finish(self, how='succeed', code=Result.SUCCEEDED):
        _, outcome = self.goals[-1]
        outcome.set_result((how, code))


class Mux:
    def __init__(self, cleanup):
        self.ns = '/mux_test_' + uuid.uuid4().hex
        self.node = rclpy.create_node('mux_test_' + uuid.uuid4().hex)
        cleanup.callback(self.node.destroy_node)
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.bridge = FakeBridge(self.node, self.ns + '/hardware')
        # The value streamed on each lock, None for silence. The gripper fault is cleared, as a
        # healthy bridge does, so that only the tests about it see it engaged.
        self.held = {}
        self.locks = {}
        self.next_lock = 0.0
        self.rotate = {}
        self.suction = {}
        share = Path(get_package_share_directory('nantrobot_control'))
        config = yaml.safe_load((share / 'config/gripper_mux.yaml').read_text())
        params = config['/control/gripper_mux']['ros__parameters']
        arguments = ['-p', f'output:={self.ns}/hardware']
        for name, source in params['sources'].items():
            arguments += ['-p', f'sources.{name}.namespace:={self.ns}/{name}',
                          '-p', f'sources.{name}.priority:={source["priority"]}']
            self.rotate[name] = ActionClient(self.node, RotateGripper, f'{self.ns}/{name}/rotate')
            self.suction[name] = self.node.create_client(SetSuction, f'{self.ns}/{name}/set_suction')
        for name, lock in params['locks'].items():
            topic = f'{self.ns}/lock/{name}'
            arguments += ['-p', f'locks.{name}.topic:={topic}',
                          '-p', f'locks.{name}.timeout:={float(lock["timeout"])}',
                          '-p', f'locks.{name}.priority:={lock["priority"]}']
            self.locks[name] = self.node.create_publisher(Bool, topic, 10)
            self.held[name] = False if name == 'gripper_fault' else None
        self.lock_timeout = max(float(lock['timeout']) for lock in params['locks'].values())
        self.process = subprocess.Popen(
            [os.environ['MUX_EXECUTABLE'], '--ros-args', '-r', '__node:=gripper_mux', *arguments])
        cleanup.callback(self.stop)
        self.spin_until(lambda: all(client.server_is_ready() for client in self.rotate.values()) and
                        all(client.service_is_ready() for client in self.suction.values()))

    def stop(self):
        self.process.send_signal(signal.SIGINT)
        try:
            self.process.wait(timeout=4)
        except subprocess.TimeoutExpired:
            self.process.kill()
            self.process.wait()

    def spin_until(self, condition, timeout=5):
        deadline = time.monotonic() + timeout
        while not condition():
            assert self.process.poll() is None, 'gripper_mux exited'
            assert time.monotonic() < deadline, 'Timed out'
            if time.monotonic() >= self.next_lock:
                for name, value in self.held.items():
                    if value is not None:
                        self.locks[name].publish(Bool(data=value))
                self.next_lock = time.monotonic() + 0.05
            self.executor.spin_once(timeout_sec=0.01)

    def wait(self, future, timeout=5):
        self.spin_until(future.done, timeout)
        return future.result()

    def send(self, source, rotation=0.5):
        return self.wait(self.rotate[source].send_goal_async(RotateGripper.Goal(rotation_rad=rotation)))

    def send_until_accepted(self, source, rotation=0.5, timeout=10):
        """Send until accepted.

        Right after startup, the mux may not have discovered the bridge or received the lock
        stream yet, and rejects goals until it has. A request can also be lost outright if the mux
        has not yet matched this client, even though this client already sees the mux, so an
        unanswered request is sent again.
        """
        deadline = time.monotonic() + timeout
        while True:
            assert time.monotonic() < deadline, 'The mux kept rejecting the goal'
            reply = self.rotate[source].send_goal_async(RotateGripper.Goal(rotation_rad=rotation))
            end = time.monotonic() + 1.0
            self.spin_until(lambda: reply.done() or time.monotonic() >= end, 2)
            if reply.done() and reply.result().accepted:
                return reply.result()
            self.spin_for(0.1)

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        self.spin_until(lambda: time.monotonic() >= end, seconds + 5)

    def set_suction(self, source, cup, on):
        return self.wait(self.suction[source].call_async(SetSuction.Request(cup=cup, on=on)))


@pytest.fixture
def mux():
    with ExitStack() as cleanup:
        os.environ['ROS_DOMAIN_ID'] = str(cleanup.enter_context(domain_id()))
        os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
        rclpy.init()
        cleanup.callback(rclpy.shutdown)
        yield Mux(cleanup)


def test_strategy_is_locked_until_the_release_streams(mux):
    assert not mux.send('strategy').accepted
    response = mux.set_suction('strategy', 0, True)
    assert not response.success and 'game_on' in response.message
    assert mux.bridge.goals == [] and mux.bridge.suction_requests == []

    mux.held['game_on'] = False
    handle = mux.send_until_accepted('strategy', 0.75)
    mux.spin_until(lambda: mux.bridge.running)
    assert mux.bridge.running[0].request.rotation_rad == 0.75
    mux.bridge.finish()
    outcome = mux.wait(handle.get_result_async())
    assert outcome.status == GoalStatus.STATUS_SUCCEEDED
    assert outcome.result.rotation_rad == 0.75
    assert mux.set_suction('strategy', 1, True).success
    assert mux.bridge.suction_requests == [(1, True)]


def test_teleop_bypasses_the_game_lock(mux):
    mux.held['game_on'] = True
    handle = mux.send_until_accepted('teleop')
    mux.spin_until(lambda: mux.bridge.running)
    mux.bridge.finish()
    assert mux.wait(handle.get_result_async()).status == GoalStatus.STATUS_SUCCEEDED
    assert mux.set_suction('teleop', 2, False).success
    assert mux.bridge.suction_requests == [(2, False)]


@pytest.mark.parametrize('engage', ['true', 'silence'])
def test_the_lock_stops_a_running_strategy_goal(mux, engage):
    mux.held['game_on'] = False
    handle = mux.send_until_accepted('strategy')
    mux.spin_until(lambda: mux.bridge.running)
    mux.held['game_on'] = True if engage == 'true' else None
    outcome = mux.wait(handle.get_result_async(), mux.lock_timeout + 3)
    assert outcome.status == GoalStatus.STATUS_ABORTED
    assert outcome.result.code == Result.LOCKED
    assert not mux.bridge.running


def test_teleop_preempts_strategy_and_blocks_it_until_done(mux):
    mux.held['game_on'] = False
    strategy = mux.send_until_accepted('strategy')
    mux.spin_until(lambda: mux.bridge.running)
    teleop = mux.send('teleop', -0.5)
    assert teleop.accepted
    outcome = mux.wait(strategy.get_result_async())
    assert outcome.status == GoalStatus.STATUS_ABORTED
    assert outcome.result.code == Result.PREEMPTED
    mux.spin_until(lambda: len(mux.bridge.running) == 1 and
                   mux.bridge.running[0].request.rotation_rad == -0.5)

    assert not mux.send('strategy').accepted
    mux.bridge.finish()
    assert mux.wait(teleop.get_result_async()).status == GoalStatus.STATUS_SUCCEEDED
    assert mux.send('strategy').accepted


def test_a_cancel_reaches_the_bridge(mux):
    handle = mux.send_until_accepted('teleop')
    mux.spin_until(lambda: mux.bridge.running)
    mux.wait(handle.cancel_goal_async())
    outcome = mux.wait(handle.get_result_async())
    assert outcome.status == GoalStatus.STATUS_CANCELED
    assert outcome.result.code == Result.CANCELED


def test_a_goal_the_bridge_rejects_ends_as_a_fault(mux):
    mux.bridge.reject = True
    handle = mux.send_until_accepted('teleop')
    outcome = mux.wait(handle.get_result_async())
    assert outcome.status == GoalStatus.STATUS_ABORTED
    assert outcome.result.code == Result.FAULT


@pytest.mark.parametrize('engage', ['true', 'silence'])
def test_a_gripper_fault_stops_and_blocks_every_source(mux, engage):
    mux.held['game_on'] = False
    handle = mux.send_until_accepted('teleop')
    mux.spin_until(lambda: mux.bridge.running)
    mux.held['gripper_fault'] = True if engage == 'true' else None
    outcome = mux.wait(handle.get_result_async(), mux.lock_timeout + 3)
    assert outcome.status == GoalStatus.STATUS_ABORTED
    assert outcome.result.code == Result.LOCKED
    assert 'gripper_fault' in outcome.result.message
    assert not mux.bridge.running

    for source in ('teleop', 'strategy'):
        assert not mux.send(source).accepted
        response = mux.set_suction(source, 0, False)
        assert not response.success and 'gripper_fault' in response.message
    assert mux.bridge.suction_requests == []

    mux.held['gripper_fault'] = False
    assert mux.send_until_accepted('teleop').accepted
