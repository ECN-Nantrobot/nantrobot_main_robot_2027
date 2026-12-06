from contextlib import contextmanager, ExitStack
import os
from pathlib import Path
import pty
import signal
import struct
import subprocess
import time

from action_msgs.msg import GoalStatus
from bond.msg import Status
from ament_index_python.packages import get_package_share_directory
from domain_coordinator import domain_id
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav2_msgs.action import FollowPath
from nav_msgs.msg import Odometry, Path as RobotPath
from simulated_wire import consume_frames, drive_feedback, gripper_feedback, imu_feedback, sync_reply
from std_msgs.msg import Bool
from tf2_ros import StaticTransformBroadcaster, TransformBroadcaster
import rclpy
from rclpy.action import ActionClient
import yaml


TOPICS = r'^/control/.*|^/(tf|tf_static|odometry/filtered|joint_states|imu/data_raw|diagnostics|hardware/fault/.*)$'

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


def test_robot_launch_drives_a_path_to_the_serial_port_once_unlocked(tmp_path, monkeypatch):
    with ExitStack() as cleanup:
        monkeypatch.setenv('ROS_DOMAIN_ID', str(cleanup.enter_context(domain_id())))
        monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
        cleanup.enter_context(recording('nantrobot_bringup', TOPICS))
        master, slave = pty.openpty()
        cleanup.callback(os.close, master)
        cleanup.callback(os.close, slave)
        os.set_blocking(master, False)
        hardware_share = Path(get_package_share_directory('nantrobot_hardware'))
        settings = yaml.safe_load((hardware_share / 'config/hardware.yaml').read_text())
        settings['mcu_bridge']['ros__parameters']['serial_port'] = os.ttyname(slave)
        params = tmp_path / 'hardware.yaml'
        params.write_text(yaml.safe_dump(settings))
        launch = subprocess.Popen(
            ['ros2', 'launch', 'nantrobot_bringup', 'robot.launch.xml',
             'hardware_params_file:=' + str(params), 'use_objects_map:=false'],
            start_new_session=True)

        def shutdown():
            if launch.poll() is None:
                os.killpg(launch.pid, signal.SIGINT)
                try:
                    launch.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    os.killpg(launch.pid, signal.SIGKILL)
                    launch.wait()

        cleanup.callback(shutdown)
        rclpy.init()
        cleanup.callback(rclpy.shutdown)
        node = rclpy.create_node('simulated_base')
        cleanup.callback(node.destroy_node)
        odom = node.create_publisher(Odometry, '/odometry/filtered', 1)
        lock = node.create_publisher(Bool, '/control/lock/game_on', 1)
        tf = TransformBroadcaster(node)
        fixed_tf = StaticTransformBroadcaster(node)
        transform = TransformStamped()
        transform.header.frame_id = 'map'
        transform.child_frame_id = 'odom'
        transform.transform.rotation.w = 1.0
        fixed_tf.sendTransform(transform)
        transform.header.frame_id = 'odom'
        transform.child_frame_id = 'base_link'
        sample = Odometry()
        sample.header.frame_id = 'odom'
        sample.child_frame_id = 'base_link'
        sample.pose.pose.orientation.w = 1.0
        buffer = bytearray()
        x = speed = 0.0
        held_lock = None
        previous = time.monotonic()

        def step_until(condition, timeout=20):
            nonlocal previous, x, speed
            deadline = time.monotonic() + timeout
            while not condition():
                now = time.monotonic()
                assert launch.poll() is None
                assert now < deadline, f'Timed out at x={x:.3f}, speed={speed:.3f}'
                x += speed * (now - previous)
                previous = now
                try:
                    buffer.extend(os.read(master, 65536))
                except BlockingIOError:
                    pass
                for frame in consume_frames(buffer):
                    if frame[1] == 3:
                        os.write(master, sync_reply(frame))
                    if frame[1] == 1:
                        sequence, target, _, enabled = struct.unpack('<IffB', frame[3:-2])
                        os.write(master, drive_feedback(sequence, enabled))
                        os.write(master, imu_feedback())
                        os.write(master, gripper_feedback())
                        speed = target if enabled else 0.0
                stamp = node.get_clock().now().to_msg()
                transform.header.stamp = sample.header.stamp = stamp
                transform.transform.translation.x = sample.pose.pose.position.x = x
                sample.twist.twist.linear.x = speed
                tf.sendTransform(transform)
                odom.publish(sample)
                if held_lock is not None:
                    lock.publish(Bool(data=held_lock))
                rclpy.spin_once(node, timeout_sec=0.02)
                time.sleep(0.005)

        # Subscribe before anything is up, so the one-off lock message cannot be missed.
        locked = []
        node.create_subscription(Bool, '/control/lock/game_on', lambda m: locked.append(m.data), 10)
        # Goals are rejected until the lifecycle managers have activated the servers.
        active = set()
        node.create_subscription(
            Status, '/control/bond', lambda status: status.active and active.add(status.id), 10)
        step_until(lambda: {'controller_server', 'velocity_smoother'} <= active, 60)
        # The launch publishes the lock once, after twist_mux is up.
        step_until(lambda: True in locked, 30)
        client = ActionClient(node, FollowPath, '/control/follow_path')
        step_until(client.server_is_ready)
        path = RobotPath()
        path.header.frame_id = 'map'
        path.header.stamp = node.get_clock().now().to_msg()
        for i in range(21):
            pose = PoseStamped()
            pose.header = path.header
            pose.pose.position.x = i * 0.05
            pose.pose.orientation.w = 1.0
            path.poses.append(pose)
        pending = client.send_goal_async(FollowPath.Goal(path=path))
        step_until(pending.done)
        assert pending.result().accepted
        result = pending.result().get_result_async()

        # The robot starts locked, so the goal produces no motion on the wire.
        end = time.monotonic() + 2
        step_until(lambda: time.monotonic() >= end)
        assert x == 0.0 and speed == 0.0

        # Release the lock and keep republishing it, as strategy does.
        held_lock = False
        step_until(result.done)
        assert result.result().status == GoalStatus.STATUS_SUCCEEDED
        assert abs(x - 1.0) <= 0.26
        step_until(lambda: speed == 0, 5)
