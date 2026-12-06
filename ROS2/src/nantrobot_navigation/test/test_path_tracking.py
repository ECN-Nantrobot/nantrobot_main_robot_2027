import math

from conftest import GoalStatus, OBSTACLE


def test_follows_a_straight_path_to_its_goal(nav):
    nav.reset()
    result = nav.follow((0.0, 0.0), (1.0, 0.0))
    nav.run_until(result.done)
    assert result.result().status == GoalStatus.STATUS_SUCCEEDED
    assert abs(nav.x - 1.0) <= 0.04
    assert abs(nav.y) <= 0.04


def test_turns_in_place_before_following_a_misaligned_path(nav):
    nav.reset(yaw=math.pi / 2)
    result = nav.follow((0.0, 0.0), (1.0, 0.0))
    nav.run_until(lambda: any(speed or turn for _, speed, turn in nav.commands))
    _, speed, turn = next(c for c in nav.commands if c[1] or c[2])
    assert abs(speed) < 0.01 and abs(turn) > 0.1
    nav.run_until(result.done)
    assert result.result().status == GoalStatus.STATUS_SUCCEEDED


def test_stops_before_an_obstacle_on_the_path(nav):
    # Drive straight up the line through the occupied cell.
    nav.reset(x=OBSTACLE[0], yaw=math.pi / 2)
    result = nav.follow((OBSTACLE[0], 0.0), (OBSTACLE[0], 1.5))
    nav.run_until(result.done, 30)
    assert result.result().status != GoalStatus.STATUS_SUCCEEDED
    assert nav.y < OBSTACLE[1] - 0.15
