#!/usr/bin/env python3
"""Publish the robot's navigation footprint: one rectangle, longer while carrying a box."""

import math
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Point32, Polygon
import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool
import yaml


def _number(value, name, minimum_exclusive=None):
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value):
        raise ValueError(f"{name} must be a finite number")
    if minimum_exclusive is not None and value <= minimum_exclusive:
        raise ValueError(f"{name} must be greater than {minimum_exclusive}")
    return float(value)


def _corners(front, rear, side):
    return [(front, side), (front, -side), (-rear, -side), (-rear, side)]


def drive_footprint(robot):
    """Return the rectangle (front-left first, counterclockwise) around the whole robot."""
    box = robot["footprint"]
    front = _number(box["front"], "footprint.front", 0)
    rear = _number(box["rear"], "footprint.rear", 0)
    width = _number(box["width"], "footprint.width", 0)
    return _corners(front, rear, width / 2)


def carrying_footprint(robot):
    """Extend the front by the carrying offset (held box plus its gap)."""
    offset = _number(robot["carrying_offset"], "carrying_offset", 0)
    (front, side), _, (rear, _), _ = drive_footprint(robot)
    return _corners(front + offset, -rear, side)


def main():
    rclpy.init()
    node = Node("robot_footprint_publisher")
    description = Path(get_package_share_directory("nantrobot_description"))
    node.declare_parameter("robot_config", str(description / "config/robot.yaml"))
    robot = yaml.safe_load(Path(node.get_parameter("robot_config").value).read_text(encoding="utf-8"))
    frequency = _number(robot["publish_frequency"], "publish_frequency", 0)
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    publisher = node.create_publisher(Polygon, "/control/local_costmap/footprint", qos)
    carrying = False

    def publish_current():
        outline = carrying_footprint(robot) if carrying else drive_footprint(robot)
        polygon = Polygon()
        polygon.points = [Point32(x=x, y=y, z=0.0) for x, y in outline]
        publisher.publish(polygon)

    def on_carrying(message):
        nonlocal carrying
        carrying = bool(message.data)
        publish_current()

    node.create_subscription(Bool, "/strategy/carrying_box", on_carrying, qos)
    node.create_timer(1.0 / frequency, publish_current)
    publish_current()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
