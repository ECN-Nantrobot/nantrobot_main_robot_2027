"""Drive a straight simulated base using only the MCU bridge's serial output."""
from simulated_wire import consume_frames, drive_feedback
from contextlib import ExitStack
import math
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
from sensor_msgs.msg import LaserScan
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
        nav2 = yaml.safe_load((share / 'config/nav2.yaml').read_text())
        nav2['/control/lifecycle_manager_control']['ros__parameters']['autostart'] = True
        local_costmap = nav2['/control/local_costmap/local_costmap']['ros__parameters']
        local_costmap['plugins'].remove('objects_layer')
        local_costmap.pop('objects_layer')
        collision_monitor = nav2['/control/collision_monitor']['ros__parameters']
        collision_monitor['observation_sources'].remove('boxes')
        collision_monitor.pop('boxes')
        nav2_params = tmp_path / 'nav2.yaml'
        nav2_params.write_text(yaml.safe_dump(nav2))
        process = subprocess.Popen([
            'ros2', 'launch', 'nantrobot_control', 'control.launch.xml',
            'hardware_params_file:=' + str(params), 'nav2_params_file:=' + str(nav2_params),
            'start_objects:=false'], start_new_session=True)

        def shutdown():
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
        odom = node.create_publisher(Odometry, '/odometry/filtered', 1)
        scan = node.create_publisher(LaserScan, '/scan/data_raw', 1)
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
        laser = LaserScan()
        laser.header.frame_id = 'base_link'
        laser.angle_min, laser.angle_max = -math.pi, math.pi
        laser.angle_increment = math.pi / 180
        laser.range_min, laser.range_max = 0.05, 8.0
        laser.ranges = [6.0] * 361
        buffer = bytearray()
        x = speed = 0.0
        send_odom = True
        previous = time.monotonic()

        def step_until(condition, timeout=12):
            nonlocal previous, x, speed
            deadline = time.monotonic() + timeout
            while not condition():
                now = time.monotonic()
                assert process.poll() is None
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
                transform.header.stamp = sample.header.stamp = laser.header.stamp = stamp
                transform.transform.translation.x = sample.pose.pose.position.x = x
                sample.twist.twist.linear.x = speed
                tf.sendTransform(transform)
                scan.publish(laser)
                if send_odom:
                    odom.publish(sample)
                rclpy.spin_once(node, timeout_sec=0.02)
                time.sleep(0.005)

        # Lifecycle-managed servers publish heartbeats after activation.
        active_servers = set()

        def record_heartbeat(status):
            if status.active:
                active_servers.add(status.id)

        node.create_subscription(Status, '/control/bond', record_heartbeat, 10)
        step_until(lambda: 'collision_monitor' in active_servers)
        final_publishers = node.get_publishers_info_by_topic('/control/cmd_vel')
        assert [pub.node_name for pub in final_publishers] == ['collision_monitor']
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
        clear_ranges = list(laser.ranges)
        blocked_ranges = clear_ranges.copy()
        blocked_ranges[177:184] = [0.06] * 7
        laser.ranges = blocked_ranges
        step_until(lambda: speed == 0, 2)
        laser.ranges = clear_ranges
        step_until(lambda: speed > 0)
        send_odom = False
        step_until(lambda: speed == 0, 2)
        send_odom = True
        step_until(result.done)
        assert result.result().status == GoalStatus.STATUS_SUCCEEDED
        assert abs(x - 1.0) <= 0.26
        step_until(lambda: speed == 0, 2)
