"""Every launch file parses, every config loads, and every file a launch names exists."""
from pathlib import Path
import re

from launch import LaunchContext
from launch.launch_description_sources import AnyLaunchDescriptionSource
import pytest
import yaml

WORKSPACE = Path(__file__).resolve().parents[2]
PACKAGES = ('bringup', 'control', 'description', 'hardware', 'navigation')
LAUNCH_FILES = sorted(f for p in PACKAGES for f in WORKSPACE.glob(f'nantrobot_{p}/launch/*.xml'))
CONFIG_FILES = sorted(f for p in PACKAGES for f in WORKSPACE.glob(f'nantrobot_{p}/config/*.yaml'))


def test_the_workspace_was_found():
    assert LAUNCH_FILES and CONFIG_FILES


@pytest.mark.parametrize('path', LAUNCH_FILES, ids=lambda p: f'{p.parent.parent.name}/{p.name}')
def test_launch_file_parses_and_its_package_files_exist(path):
    AnyLaunchDescriptionSource(str(path)).get_launch_description(LaunchContext())
    for package, relative in re.findall(r'\$\(find-pkg-share (\w+)\)/([\w./-]+)', path.read_text()):
        assert (WORKSPACE / package / relative).exists(), f'{package}/{relative}'


@pytest.mark.parametrize('path', CONFIG_FILES, ids=lambda p: f'{p.parent.parent.name}/{p.name}')
def test_config_file_loads(path):
    assert yaml.safe_load(path.read_text())
