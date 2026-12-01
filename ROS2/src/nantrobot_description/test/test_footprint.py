"""Footprint rectangle and the carrying extension."""

import math
from pathlib import Path
import sys

import pytest
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from footprint_publisher import carrying_footprint, drive_footprint  # noqa: E402

CONFIG = Path(__file__).resolve().parents[1] / "config/robot.yaml"


def close(points, expected):
    return all(math.isclose(a, b) for point, other in zip(points, expected) for a, b in zip(point, other))


def test_drive_footprint_is_the_configured_rectangle():
    robot = yaml.safe_load(CONFIG.read_text())
    assert close(drive_footprint(robot), [(0.21, 0.1225), (0.21, -0.1225), (-0.13, -0.1225), (-0.13, 0.1225)])
    robot["footprint"].update(front=0.3, rear=0.2, width=0.4)
    assert close(drive_footprint(robot), [(0.3, 0.2), (0.3, -0.2), (-0.2, -0.2), (-0.2, 0.2)])


def test_carrying_footprint_extends_the_front_by_the_offset():
    robot = yaml.safe_load(CONFIG.read_text())
    base = drive_footprint(robot)
    carrying = carrying_footprint(robot)
    assert math.isclose(carrying[0][0], 0.21 + 0.34)
    assert carrying[0][1] == base[0][1]
    assert carrying[2] == base[2]
    robot["carrying_offset"] = 0.4
    assert math.isclose(carrying_footprint(robot)[0][0], 0.61)


def test_invalid_footprint_is_rejected():
    robot = yaml.safe_load(CONFIG.read_text())
    robot["footprint"]["width"] = 0
    with pytest.raises(ValueError, match="footprint.width"):
        drive_footprint(robot)
