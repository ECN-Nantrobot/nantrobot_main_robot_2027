"""Runs the navigation launch against a simulated base that obeys /control/cmd_vel/nav."""
from contextlib import contextmanager, ExitStack
import math
import os
from pathlib import Path as FilePath
import signal
import subprocess
import time

from action_msgs.msg import GoalStatus  # noqa: F401  (re-exported for the tests)
from bond.msg import Status
from domain_coordinator import domain_id
from geometry_msgs.msg import PoseStamped, Polygon, Point32, TransformStamped, TwistStamped
from nav2_msgs.action import FollowPath
from nav2_msgs.msg import Costmap
from nav_msgs.msg import OccupancyGrid, Odometry, Path
import pytest
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster

# Recorded when TEST_BAG_DIR is set.
TOPICS = r'^/control/(cmd_vel/nav|local_costmap/.*)$|^/(tf|tf_static|odometry/filtered|objects/map|test/name)$'

# One occupied cell of the object map, 0.5 m ahead and 1 m to the left of the start.
OBSTACLE = (0.525, 1.025)
TRANSIENT_LOCAL = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def quaternion(yaw):
    return math.sin(yaw / 2), math.cos(yaw / 2)


@contextmanager
def recording(name, topics):
    """Record a bag of the matching topics to $TEST_BAG_DIR while the block runs. Off when unset."""
    root = os.environ.get('TEST_BAG_DIR')
    if not root:
        yield
        return
    FilePath(root).mkdir(parents=True, exist_ok=True)
    output = FilePath(root) / time.strftime(f'{name}_%Y%m%d-%H%M%S')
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
        self.commands = []
        self.costmap = None
        node.create_subscription(TwistStamped, '/control/cmd_vel/nav', self._command, 10)
        node.create_subscription(Costmap, '/control/local_costmap/costmap_raw', self._costmap, 1)
        self.client = ActionClient(node, FollowPath, '/control/follow_path')
        self.marker = node.create_publisher(String, '/test/name', 10)
        self.place()

    def _command(self, msg):
        self.commands.append((time.monotonic(), msg.twist.linear.x, msg.twist.angular.z))

    def _costmap(self, msg):
        self.costmap = msg

    def place(self, x=0.0, y=0.0, yaw=0.0):
        self.x, self.y, self.yaw = x, y, yaw
        self.commands.clear()
        self.previous = time.monotonic()

    def reset(self, x=0.0, y=0.0, yaw=0.0):
        """Move the robot and publish the new pose, so the controller never sees the old one."""
        self.place(x, y, yaw)
        for _ in range(10):
            self.step()

    def step(self):
        now = time.monotonic()
        dt, self.previous = now - self.previous, now
        speed = turn = 0.0
        if self.commands and now - self.commands[-1][0] < 0.5:
            _, speed, turn = self.commands[-1]
        self.x += speed * math.cos(self.yaw) * dt
        self.y += speed * math.sin(self.yaw) * dt
        self.yaw += turn * dt
        z, w = quaternion(self.yaw)
        stamp = self.node.get_clock().now().to_msg()
        transform = TransformStamped()
        transform.header.stamp = stamp
        transform.header.frame_id, transform.child_frame_id = 'odom', 'base_link'
        transform.transform.translation.x, transform.transform.translation.y = self.x, self.y
        transform.transform.rotation.z, transform.transform.rotation.w = z, w
        self.tf.sendTransform(transform)
        sample = Odometry()
        sample.header.stamp = stamp
        sample.header.frame_id, sample.child_frame_id = 'odom', 'base_link'
        sample.pose.pose.position.x, sample.pose.pose.position.y = self.x, self.y
        sample.pose.pose.orientation.z, sample.pose.pose.orientation.w = z, w
        sample.twist.twist.linear.x, sample.twist.twist.angular.z = speed, turn
        self.odom.publish(sample)
        rclpy.spin_once(self.node, timeout_sec=0.02)
        time.sleep(0.005)

    def run_until(self, condition, timeout=15):
        deadline = time.monotonic() + timeout
        while not condition():
            assert self.process.poll() is None, 'The navigation launch exited'
            assert time.monotonic() < deadline, f'Timed out at x={self.x:.3f}, y={self.y:.3f}'
            self.step()

    def follow(self, start, end):
        """Send a straight FollowPath goal in the map frame and return its result future."""
        path = Path()
        path.header.frame_id = 'map'
        path.header.stamp = self.node.get_clock().now().to_msg()
        length = math.dist(start, end)
        z, w = quaternion(math.atan2(end[1] - start[1], end[0] - start[0]))
        for i in range(round(length / 0.05) + 1):
            pose = PoseStamped()
            pose.header = path.header
            pose.pose.position.x = start[0] + (end[0] - start[0]) * i * 0.05 / length
            pose.pose.position.y = start[1] + (end[1] - start[1]) * i * 0.05 / length
            pose.pose.orientation.z, pose.pose.orientation.w = z, w
            path.poses.append(pose)
        pending = self.client.send_goal_async(FollowPath.Goal(path=path))
        self.run_until(pending.done)
        assert pending.result().accepted
        return pending.result().get_result_async()

    def cost(self, x, y):
        """Costmap value at a point in the odom frame, or None outside the window."""
        meta = self.costmap.metadata
        column = int((x - meta.origin.position.x) / meta.resolution)
        row = int((y - meta.origin.position.y) / meta.resolution)
        if not (0 <= column < meta.size_x and 0 <= row < meta.size_y):
            return None
        return self.costmap.data[row * meta.size_x + column]


@pytest.fixture(scope='session')
def nav():
    with ExitStack() as cleanup:
        environment = dict(
            os.environ, ROS_DOMAIN_ID=str(cleanup.enter_context(domain_id())),
            ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
        os.environ.update(environment)
        cleanup.enter_context(recording('nantrobot_navigation', TOPICS))
        process = subprocess.Popen(
            ['ros2', 'launch', 'nantrobot_navigation', 'navigation.launch.xml'],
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

        # The robot sits in an empty map except for one occupied cell.
        fixed = StaticTransformBroadcaster(node)
        identity = TransformStamped()
        identity.header.frame_id, identity.child_frame_id = 'map', 'odom'
        identity.transform.rotation.w = 1.0
        fixed.sendTransform(identity)
        footprint = Polygon(points=[Point32(x=x, y=y) for x, y in
                                    ((0.15, 0.15), (0.15, -0.15), (-0.15, -0.15), (-0.15, 0.15))])
        node.create_publisher(Polygon, '/control/local_costmap/footprint', TRANSIENT_LOCAL).publish(footprint)
        grid = OccupancyGrid()
        grid.header.frame_id = 'map'
        grid.info.resolution = 0.05
        grid.info.width, grid.info.height = 20, 60
        grid.info.origin.position.y = -1.5
        grid.info.origin.orientation.w = 1.0
        grid.data = [0] * (20 * 60)
        grid.data[int((OBSTACLE[1] + 1.5) / 0.05) * 20 + int(OBSTACLE[0] / 0.05)] = 100
        node.create_publisher(OccupancyGrid, '/objects/map', TRANSIENT_LOCAL).publish(grid)

        harness = Harness(node, process)
        # The action server exists as soon as the node is configured, but it rejects goals until
        # the lifecycle manager has activated it, and the manager's heartbeat shows that.
        active = set()
        node.create_subscription(
            Status, '/control/bond', lambda status: status.active and active.add(status.id), 10)
        harness.run_until(lambda: 'controller_server' in active and harness.costmap is not None, 40)
        harness.run_until(lambda: harness.cost(*OBSTACLE) == 254, 10)
        yield harness


@pytest.fixture(autouse=True)
def mark_test(request, nav):
    """Publish each test's name, so a recorded bag shows where every test starts."""
    nav.marker.publish(String(data=request.node.name))
