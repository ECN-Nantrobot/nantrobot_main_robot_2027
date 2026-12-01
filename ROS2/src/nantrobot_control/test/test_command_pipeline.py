from action_msgs.msg import GoalStatus


def test_robot_starts_locked(control):
    # The launch engages the lock with a one-off publish, which lands shortly after startup.
    control.run_until(lambda: control.locked is True, 20)
    control.reset()
    control.hold('nav', 0.2)
    control.run_for(1.5)
    assert all(abs(speed) < 0.01 for _, speed in control.output)


def test_unlocking_lets_commands_through_and_locking_stops_them(control):
    control.reset()
    control.hold('nav', 0.2)
    control.lock(False)
    control.run_until(lambda: control.speed > 0.05)
    control.lock(True)
    control.run_until(lambda: abs(control.speed) < 0.01)


def test_teleop_overrides_path_following_and_path_following_resumes(control):
    control.reset()
    control.lock(False)
    control.hold('nav', 0.2)
    control.hold('teleop', -0.2)
    control.run_until(lambda: control.speed < -0.05)
    assert max(speed for _, speed in control.output) <= 0.01
    control.release('teleop')
    control.run_until(lambda: control.speed > 0.05)


def test_smoother_limits_speed(control):
    control.reset()
    control.lock(False)
    control.hold('nav', 5.0)
    control.run_for(3)
    assert 0.05 < max(speed for _, speed in control.output) <= 0.31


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
