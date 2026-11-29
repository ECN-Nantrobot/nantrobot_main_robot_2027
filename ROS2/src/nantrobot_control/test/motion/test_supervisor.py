from contextlib import ExitStack
import os
import signal
import subprocess
import time
import uuid

from geometry_msgs.msg import TwistStamped
from nav_msgs.msg import Odometry
import rclpy


def wait_until(node, condition, seconds=5):
    deadline = time.monotonic() + seconds
    while not condition():
        assert time.monotonic() < deadline, 'Timed out waiting for supervisor'
        rclpy.spin_once(node, timeout_sec=0.02)


def test_odometry_gate():
    ns = '/motion_test_' + uuid.uuid4().hex
    with ExitStack() as cleanup:
        rclpy.init()
        cleanup.callback(rclpy.shutdown)
        node = rclpy.create_node('probe', namespace=ns)
        cleanup.callback(node.destroy_node)
        cmd = node.create_publisher(TwistStamped, 'request', 1)
        odom = node.create_publisher(Odometry, 'odom', 1)
        received = []
        output = node.create_subscription(TwistStamped, 'output', received.append, 10)
        with subprocess.Popen([
            os.environ['SUPERVISOR_EXECUTABLE'], '--ros-args', '-r', '__ns:=' + ns,
            '-r', '/control/cmd_vel/requested:=request',
            '-r', '/control/cmd_vel:=output', '-p', 'odom_topic:=odom',
            '-p', 'odometry_timeout_ms:=400',
        ]) as supervisor:
            try:
                wait_until(node, lambda: cmd.get_subscription_count() and
                           odom.get_subscription_count() and output.get_publisher_count())
                wait_until(node, lambda: len(received) >= 3)
                assert all(msg.twist == TwistStamped().twist for msg in received)
                received.clear()
                request = TwistStamped()
                request.twist.linear.x = 0.25
                cmd.publish(request)
                wait_until(node, lambda: received)
                assert received.pop().twist.linear.x == 0.0

                sample = Odometry()
                sample.header.frame_id = 'odom'
                sample.child_frame_id = 'base_link'
                sample.pose.pose.orientation.w = 1.0

                def send_until_forwarded():
                    if any(msg == request for msg in received):
                        return True
                    sample.header.stamp = node.get_clock().now().to_msg()
                    odom.publish(sample)
                    cmd.publish(request)
                    return False

                request.header.stamp = node.get_clock().now().to_msg()
                wait_until(node, send_until_forwarded)
                received.clear()
                wait_until(node, lambda: sum(msg.twist == TwistStamped().twist for msg in received) >= 3)
                received.clear()
                sample.header.stamp = node.get_clock().now().to_msg()
                odom.publish(sample)
                end = time.monotonic() + 0.1
                while time.monotonic() < end:
                    rclpy.spin_once(node, timeout_sec=0.02)
                assert all(msg.twist == TwistStamped().twist for msg in received)
                wait_until(node, send_until_forwarded)
                received.clear()
                sample.child_frame_id = 'wrong_frame'
                odom.publish(sample)
                wait_until(node, lambda: any(msg.twist.linear.x == 0 for msg in received))
            finally:
                supervisor.send_signal(signal.SIGINT)
                supervisor.wait(timeout=5)
