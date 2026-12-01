from conftest import OBSTACLE


def test_object_map_cell_is_lethal_in_the_local_costmap(nav):
    nav.reset()
    nav.run_until(lambda: nav.cost(*OBSTACLE) == 254)


def test_inflation_surrounds_the_obstacle_and_stops_at_its_radius(nav):
    nav.reset()
    x, y = OBSTACLE
    nav.run_until(lambda: nav.cost(x, y) == 254)
    assert nav.cost(x, y - 0.1) > 0
    assert nav.cost(x, y - 0.5) == 0


def test_free_space_is_free(nav):
    nav.reset()
    nav.run_until(lambda: nav.costmap is not None)
    assert nav.cost(0.0, 0.0) == 0
