from pathlib import Path

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
import pytest
import yaml


def test_robot_starts_locked_until_the_lock_is_released(control):
    # Nothing has published the lock yet, and a lock that never received a message counts as engaged.
    control.reset()
    control.hold('nav', 0.2)
    control.run_for(1.5)
    assert all(abs(speed) < 0.01 for _, speed in control.output)
    control.lock(False)
    control.run_until(lambda: control.speed > 0.05)


def test_unlocking_lets_commands_through_and_locking_stops_them(control):
    control.reset()
    control.hold('nav', 0.2)
    control.lock(False)
    control.run_until(lambda: control.speed > 0.05)
    control.lock(True)
    control.run_until(lambda: abs(control.speed) < 0.01)


def test_teleop_bypasses_the_game_lock(control):
    # Its safety is the gamepad's deadman button, which gates teleop_twist_joy upstream.
    control.reset()
    control.lock(True)
    control.hold('nav', 0.2)
    control.hold('teleop', 0.15)
    control.run_until(lambda: control.speed > 0.05)
    control.release('teleop')
    control.run_until(lambda: abs(control.speed) < 0.01)
    assert max(speed for _, speed in control.output) < 0.2


def test_the_lock_engages_when_the_release_stops_arriving(control):
    control.reset()
    control.hold('nav', 0.2)
    control.lock(False)
    control.run_until(lambda: control.speed > 0.05)
    control.lock(None)
    # The lock times out after 0.5 s; allow for the smoother's deceleration on top.
    control.run_until(lambda: abs(control.speed) < 0.01, 3)


def test_drive_fault_or_a_silent_bridge_stops_every_input(control):
    control.reset()
    control.lock(False)
    try:
        for name in ('nav', 'teleop'):
            control.reset()
            control.hold(name, 0.2)
            control.run_until(lambda: control.speed > 0.05)
            control.faults['drive'] = True
            control.run_until(lambda: abs(control.speed) < 0.01)
            control.faults['drive'] = False
            control.run_until(lambda: control.speed > 0.05)
            control.faults['drive'] = None
            control.run_until(lambda: abs(control.speed) < 0.01)
            control.faults['drive'] = False
    finally:
        control.faults['drive'] = False


@pytest.mark.parametrize('fault', ['imu', 'sync'])
def test_imu_and_sync_faults_stop_autonomy_but_not_teleop(control, fault):
    control.reset()
    control.lock(False)
    control.hold('nav', 0.2)
    control.run_until(lambda: control.speed > 0.05)
    try:
        control.faults[fault] = True
        control.run_until(lambda: abs(control.speed) < 0.01)
        control.hold('teleop', 0.15)
        control.run_until(lambda: control.speed > 0.05)
        control.release('teleop')
        control.faults[fault] = None
        control.run_until(lambda: abs(control.speed) < 0.01)
    finally:
        control.faults[fault] = False


def test_teleop_overrides_path_following_and_path_following_resumes(control):
    control.reset()
    control.lock(False)
    control.hold('nav', 0.2)
    control.hold('teleop', -0.2)
    control.run_until(lambda: control.speed < -0.05)
    assert max(speed for _, speed in control.output) <= 0.01
    control.release('teleop')
    control.run_until(lambda: control.speed > 0.05)


def smoother_limits():
    """Linear max velocity, accel and decel from the installed config, so tuning it needs no test edit."""
    share = Path(get_package_share_directory('nantrobot_control'))
    config = yaml.safe_load((share / 'config/velocity_smoother.yaml').read_text())
    params = config['/control/velocity_smoother']['ros__parameters']
    return params['max_velocity'][0], params['max_accel'][0], params['max_decel'][0]


def ramp_rate(samples, start, end):
    """Average rate of change between the first samples that pass start and end."""
    rising = end > start
    first = next(s for s in samples if (s[1] >= start if rising else s[1] <= start))
    last = next(s for s in samples if (s[1] >= end if rising else s[1] <= end))
    return (last[1] - first[1]) / (last[0] - first[0])


def test_smoother_holds_the_configured_limits(control):
    top, accel, decel = smoother_limits()
    control.reset()
    control.lock(False)
    control.hold('nav', 2 * top)
    control.run_for(top / accel + 1.0)
    assert max(speed for _, speed in control.output) == pytest.approx(top, abs=0.01)
    # Measured between 10 % and 90 % of the top speed, which averages out the smoother's 50 Hz steps.
    assert ramp_rate(control.output, 0.1 * top, 0.9 * top) == pytest.approx(accel, rel=0.15)
    stopping = len(control.output)
    control.hold('nav', 0.0)
    control.run_for(top / -decel + 1.0)
    assert ramp_rate(control.output[stopping:], 0.9 * top, 0.1 * top) == pytest.approx(decel, rel=0.15)


def test_drive_on_heading_travels_the_requested_distance(control):
    control.reset()
    control.lock(False)
    result = control.drive_on_heading(0.2, 0.1)
    control.run_until(result.done)
    assert result.result().status == GoalStatus.STATUS_SUCCEEDED
    assert 0.15 <= control.x <= 0.35


def test_collision_monitor_stops_the_robot_for_points_inside_the_footprint(control):
    control.reset()
    control.lock(False)
    control.hold('nav', 0.2)
    control.run_until(lambda: control.speed > 0.05)
    control.obstacle_ahead(True)
    control.run_until(lambda: abs(control.speed) < 0.01, 3)
    control.obstacle_ahead(False)
    control.run_until(lambda: control.speed > 0.05)
