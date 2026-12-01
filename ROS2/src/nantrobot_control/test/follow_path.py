"""Drive a straight simulated base using only the MCU bridge's serial output."""
from simulated_wire import consume_frames, drive_feedback
from contextlib import ExitStack
import os
from pathlib import Path
import pty
import signal
import struct
import subprocess
import time

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from domain_coordinator import domain_id
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav2_msgs.action import FollowPath
from bond.msg import Status
from nav_msgs.msg import Odometry, Path as RobotPath
import rclpy
from rclpy.action import ActionClient
from sensor_msgs.msg import PointCloud2, PointField
from tf2_ros import TransformBroadcaster, StaticTransformBroadcaster
import yaml


def test_follow_path_to_serial(tmp_path, monkeypatch):
    with ExitStack() as cleanup:
        monkeypatch.setenv('ROS_DOMAIN_ID', str(cleanup.enter_context(domain_id())))
        monkeypatch.setenv('ROS_AUTOMATIC_DISCOVERY_RANGE', 'LOCALHOST')
        master, slave = pty.openpty()
        cleanup.callback(os.close, master)
        cleanup.callback(os.close, slave)
        os.set_blocking(master, False)
        share = Path(get_package_share_directory('nantrobot_control'))
        hardware_share = Path(get_package_share_directory('nantrobot_hardware'))
        settings = yaml.safe_load((hardware_share / 'config/hardware.yaml').read_text())
        settings['mcu_bridge']['ros__parameters']['serial_by_id'] = os.ttyname(slave)
        params = tmp_path / 'hardware.yaml'
        params.write_text(yaml.safe_dump(settings))
        launches = [
            ('nantrobot_hardware', 'hardware.launch.xml',
             ['hardware_params_file:=' + str(params)]),
            ('nantrobot_description', 'description.launch.xml', []),
            ('nantrobot_navigation', 'navigation.launch.xml', ['use_objects_map:=false']),
            ('nantrobot_control', 'control.launch.xml', ['enable_collision_monitor:=true']),
        ]
        processes = [
            subprocess.Popen(['ros2', 'launch', package, file, *arguments],
                             start_new_session=True)
            for package, file, arguments in launches
        ]

        def shutdown(child):
            if child.poll() is not None:
                return
            os.killpg(child.pid, signal.SIGINT)
            try:
                child.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(child.pid, signal.SIGKILL)
                child.wait()

        for child in processes:
            cleanup.callback(shutdown, child)
        rclpy.init()
        cleanup.callback(rclpy.shutdown)
        node = rclpy.create_node('simulated_base')
        cleanup.callback(node.destroy_node)
        odom = node.create_publisher(Odometry, '/odometry/filtered', 1)
        boxes = node.create_publisher(PointCloud2, '/objects/points', 1)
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
        points = PointCloud2()
        points.header.frame_id = 'base_link'
        points.height = 1
        points.is_dense = True
        points.point_step = 12
        points.fields = [
            PointField(name=name, offset=offset, datatype=PointField.FLOAT32, count=1)
            for name, offset in (('x', 0), ('y', 4), ('z', 8))
        ]
        buffer = bytearray()
        x = speed = 0.0
        previous = time.monotonic()

        def step_until(condition, timeout=12):
            nonlocal previous, x, speed
            deadline = time.monotonic() + timeout
            while not condition():
                now = time.monotonic()
                assert all(child.poll() is None for child in processes)
                assert now < deadline, f'Timed out at x={x:.3f}, speed={speed:.3f}'
                x += speed * (now - previous)
                previous = now
                try:
                    buffer.extend(os.read(master, 65536))
                except BlockingIOError:
                    pass
                for frame in consume_frames(buffer):
                    if frame[1] == 1:
                        sequence, target, _, enabled = struct.unpack('<IffB', frame[3:-2])
                        os.write(master, drive_feedback(sequence, enabled))
                        speed = target if enabled else 0.0
                stamp = node.get_clock().now().to_msg()
                transform.header.stamp = sample.header.stamp = points.header.stamp = stamp
                transform.transform.translation.x = sample.pose.pose.position.x = x
                sample.twist.twist.linear.x = speed
                tf.sendTransform(transform)
                boxes.publish(points)
                odom.publish(sample)
                rclpy.spin_once(node, timeout_sec=0.02)
                time.sleep(0.005)

        # Lifecycle-managed servers publish heartbeats after activation.
        active_servers = set()

        def record_heartbeat(status):
            if status.active:
                active_servers.add(status.id)

        node.create_subscription(Status, '/control/bond', record_heartbeat, 10)
        expected_servers = {'controller_server', 'behavior_server', 'velocity_smoother', 'collision_monitor'}
        step_until(lambda: expected_servers <= active_servers)

        def final_publishers():
            return [pub.node_name for pub in node.get_publishers_info_by_topic('/control/cmd_vel')]

        # Graph discovery lags activation, so wait for the monitor to appear.
        step_until(lambda: final_publishers() == ['collision_monitor'])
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
        handle = pending.result()
        assert handle.accepted
        result = handle.get_result_async()
        step_until(lambda: x > 0.05 and speed > 0)
        # The monitor's polygon needs min_points (default 4) readings to trigger.
        points.width = 4
        points.row_step = 4 * 12
        points.data = struct.pack('<fff', 0.06, 0.0, 0.0) * 4
        step_until(lambda: speed == 0, 2)
        points.width = 0
        points.row_step = 0
        points.data = b''
        step_until(lambda: speed > 0)
        step_until(result.done)
        assert result.result().status == GoalStatus.STATUS_SUCCEEDED
        assert abs(x - 1.0) <= 0.26
        step_until(lambda: speed == 0, 2)
