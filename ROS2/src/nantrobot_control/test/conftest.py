from contextlib import contextmanager, ExitStack
import math
import os
from pathlib import Path
import signal
import struct
import subprocess
import time

from bond.msg import Status
from domain_coordinator import domain_id
from geometry_msgs.msg import Point, PolygonStamped, Point32, TransformStamped, TwistStamped
from nav2_msgs.action import DriveOnHeading
from nav2_msgs.msg import Costmap
from nav_msgs.msg import Odometry
import pytest
import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import Bool, String
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

TOPICS = r'^/control/(cmd_vel(/.*)?|lock/game_on|local_costmap/.*)$|^/(tf|tf_static|odometry/filtered|objects/points|test/name|hardware/fault/.*)$'

FOOTPRINT = ((0.21, 0.1225), (0.21, -0.1225), (-0.13, -0.1225), (-0.13, 0.1225))


@contextmanager
def recording(name, topics):
    """Record a bag of the matching topics to $TEST_BAG_DIR while the block runs. Off when unset."""
    root = os.environ.get('TEST_BAG_DIR')
    if not root:
        yield
        return
    Path(root).mkdir(parents=True, exist_ok=True)
    output = Path(root) / time.strftime(f'{name}_%Y%m%d-%H%M%S')
    recorder = subprocess.Popen(
        ['ros2', 'bag', 'record', '--storage', 'mcap', '--regex', topics, '--output', str(output)],
        start_new_session=True)
    try:
        yield
    finally:
        # SIGINT lets the recorder close the bag and write its metadata.
        os.killpg(recorder.pid, signal.SIGINT)
        try:
            recorder.wait(timeout=10)
        except subprocess.TimeoutExpired:
            os.killpg(recorder.pid, signal.SIGKILL)
            recorder.wait()


class Harness:
    def __init__(self, node, process):
        self.node = node
        self.process = process
        self.tf = TransformBroadcaster(node)
        self.odom = node.create_publisher(Odometry, '/odometry/filtered', 1)
        self.inputs = {
            name: node.create_publisher(TwistStamped, '/control/cmd_vel/' + name, 1)
            for name in ('teleop', 'nav')}
        self.held = {}
        self.lock_publisher = node.create_publisher(Bool, '/control/lock/game_on', 1)
        self.fault_publishers = {
            name: node.create_publisher(Bool, '/hardware/fault/' + name, 1)
            for name in ('drive', 'imu', 'sync')}
        # Stands in for the hardware bridge: no fault, published every step. None is silence.
        self.faults = dict.fromkeys(self.fault_publishers, False)
        self.marker = node.create_publisher(String, '/test/name', 10)
        self.points_publisher = node.create_publisher(PointCloud2, '/objects/points', 1)
        self.footprint = node.create_publisher(PolygonStamped, '/control/local_costmap/published_footprint', 1)
        # The behavior server's subscriber asks for transient-local durability, like the real costmap.
        self.costmap = node.create_publisher(
            Costmap, '/control/local_costmap/costmap_raw',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.output = []
        # Stands in for strategy. None is silence, which twist_mux treats as locked.
        self.held_lock = None
        node.create_subscription(TwistStamped, '/control/cmd_vel', self._output, 10)
        self.points = PointCloud2()
        self.points.header.frame_id = 'base_link'
        self.points.height = 1
        self.points.is_dense = True
        self.points.point_step = 12
        self.points.fields = [
            PointField(name=name, offset=offset, datatype=PointField.FLOAT32, count=1)
            for name, offset in (('x', 0), ('y', 4), ('z', 8))]
        self.slow_publish = 0.0
        self.reset()


    def _output(self, msg):
        self.output.append((time.monotonic(), msg.twist.linear.x))

    @property
    def speed(self):
        recent = self.output and time.monotonic() - self.output[-1][0] < 0.3
        return self.output[-1][1] if recent else 0.0

    def reset(self):
        """Stop all inputs, clear obstacles and forget old output. The lock is left as it is."""
        self.held.clear()
        self.obstacle_ahead(False)
        self.x = 0.0
        self.previous = time.monotonic()
        for _ in range(5):
            self.step()
        self.output.clear()

    def hold(self, name, speed):
        self.held[name] = speed

    def release(self, name):
        self.held.pop(name, None)

    def lock(self, locked):
        """Hold the lock at this value, republishing it every step as strategy does. None stops publishing."""
        self.held_lock = locked
        if locked is not None:
            self.lock_publisher.publish(Bool(data=locked))

    def obstacle_ahead(self, present):
        # The monitor's polygon needs several readings to trigger.
        count = 4 if present else 0
        self.points.width = count
        self.points.row_step = count * 12
        self.points.data = struct.pack('<fff', 0.06, 0.0, 0.0) * count

    def step(self):
        now = time.monotonic()
        dt, self.previous = now - self.previous, now
        self.x += self.speed * dt
        stamp = self.node.get_clock().now().to_msg()
        transform = TransformStamped()
        transform.header.stamp = stamp
        transform.header.frame_id, transform.child_frame_id = 'odom', 'base_link'
        transform.transform.translation.x = self.x
        transform.transform.rotation.w = 1.0
        self.tf.sendTransform(transform)
        sample = Odometry()
        sample.header.stamp = stamp
        sample.header.frame_id, sample.child_frame_id = 'odom', 'base_link'
        sample.pose.pose.position.x = self.x
        sample.pose.pose.orientation.w = 1.0
        sample.twist.twist.linear.x = self.speed
        self.odom.publish(sample)
        self.points.header.stamp = stamp
        self.points_publisher.publish(self.points)
        if self.held_lock is not None:
            self.lock_publisher.publish(Bool(data=self.held_lock))
        for name, fault in self.faults.items():
            if fault is not None:
                self.fault_publishers[name].publish(Bool(data=fault))
        for name, speed in self.held.items():
            command = TwistStamped()
            command.header.stamp = stamp
            command.twist.linear.x = speed
            self.inputs[name].publish(command)
        if now >= self.slow_publish:
            # The behaviors read the footprint and local costmap, which navigation provides on the robot.
            self.slow_publish = now + 0.5
            shape = PolygonStamped()
            shape.header.frame_id = 'base_link'
            shape.header.stamp = stamp
            shape.polygon.points = [Point32(x=x, y=y) for x, y in FOOTPRINT]
            self.footprint.publish(shape)
            grid = Costmap()
            grid.header.frame_id = 'odom'
            grid.header.stamp = stamp
            grid.metadata.resolution = 0.05
            grid.metadata.size_x = grid.metadata.size_y = 100
            grid.metadata.origin.position.x = grid.metadata.origin.position.y = -2.5
            grid.metadata.origin.orientation.w = 1.0
            grid.data = bytes(100 * 100)
            self.costmap.publish(grid)
        rclpy.spin_once(self.node, timeout_sec=0.02)
        time.sleep(0.005)

    def run_until(self, condition, timeout=10):
        deadline = time.monotonic() + timeout
        while not condition():
            assert self.process.poll() is None, 'The control launch exited'
            assert time.monotonic() < deadline, f'Timed out at x={self.x:.3f}, speed={self.speed:.3f}'
            self.step()

    def run_for(self, seconds):
        end = time.monotonic() + seconds
        self.run_until(lambda: time.monotonic() >= end, seconds + 5)

    def drive_on_heading(self, distance, speed):
        client = ActionClient(self.node, DriveOnHeading, '/control/drive_on_heading')
        self.run_until(client.server_is_ready)
        goal = DriveOnHeading.Goal(
            target=Point(x=distance), speed=speed, time_allowance=Duration(seconds=10).to_msg())
        pending = client.send_goal_async(goal)
        self.run_until(pending.done)
        assert pending.result().accepted
        return pending.result().get_result_async()


@pytest.fixture(scope='session')
def control():
    with ExitStack() as cleanup:
        environment = dict(
            os.environ, ROS_DOMAIN_ID=str(cleanup.enter_context(domain_id())),
            ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
        os.environ.update(environment)
        cleanup.enter_context(recording('nantrobot_control', TOPICS))
        process = subprocess.Popen(
            ['ros2', 'launch', 'nantrobot_control', 'control.launch.xml',
             'enable_collision_monitor:=true'],
            start_new_session=True, env=environment)

        def shutdown():
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait()

        cleanup.callback(shutdown)
        rclpy.init()
        cleanup.callback(rclpy.shutdown)
        node = rclpy.create_node('simulated_base')
        cleanup.callback(node.destroy_node)
        fixed = StaticTransformBroadcaster(node)
        identity = TransformStamped()
        identity.header.frame_id, identity.child_frame_id = 'map', 'odom'
        identity.transform.rotation.w = 1.0
        fixed.sendTransform(identity)

        harness = Harness(node, process)
        # Lifecycle-managed servers publish heartbeats after activation.
        active = set()
        node.create_subscription(
            Status, '/control/bond', lambda status: status.active and active.add(status.id), 10)
        harness.run_until(lambda: {'behavior_server', 'collision_monitor'} <= active, 40)
        # The smoother is a plain node, so it has no bond; wait for it on the graph instead.
        harness.run_until(
            lambda: 'velocity_smoother' in
            [p.node_name for p in node.get_publishers_info_by_topic('/control/cmd_vel/smoothed')])
        # Graph discovery lags activation, so wait for the monitor to be the only final publisher.
        harness.run_until(
            lambda: [p.node_name for p in node.get_publishers_info_by_topic('/control/cmd_vel')]
            == ['collision_monitor'])
        yield harness


@pytest.fixture(autouse=True)
def mark_test(request):
    """Publish each test's name, so a recorded bag shows where every test starts."""
    if 'control' in request.fixturenames:
        request.getfixturevalue('control').marker.publish(String(data=request.node.name))
