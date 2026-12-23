import numpy as np
from cosmos_bridge.survey import survey_points


def _room() -> np.ndarray:
    """Two 4 x 4 m rooms at 0.1 m, walls around, joined by a 1 m door."""
    grid = np.full((40, 90), 100, dtype=np.int8)
    grid[1:39, 1:40] = 0
    grid[1:39, 50:89] = 0
    grid[15:25, 40:50] = 0  # the door
    return grid


def test_spots_cover_both_rooms_and_keep_clear_of_walls() -> None:
    spots = survey_points(_room(), 0.1, (0.0, 0.0), (2.0, 2.0), 1.5, 0.4)
    assert any(x < 4.0 for x, _ in spots) and any(x > 5.0 for x, _ in spots)
    assert all(0.4 <= x <= 8.5 and 0.4 <= y <= 3.6 for x, y in spots)


def test_a_closed_room_is_left_out() -> None:
    grid = _room()
    grid[15:25, 40:50] = 100  # door shut
    spots = survey_points(grid, 0.1, (0.0, 0.0), (2.0, 2.0), 1.5, 0.4)
    assert spots and all(x < 4.0 for x, _ in spots)


def test_unknown_space_is_never_visited() -> None:
    grid = _room()
    grid[1:39, 50:89] = -1
    spots = survey_points(grid, 0.1, (0.0, 0.0), (2.0, 2.0), 1.5, 0.4)
    assert all(x < 4.0 for x, _ in spots)


def test_robot_off_the_map_gives_nothing() -> None:
    assert survey_points(_room(), 0.1, (0.0, 0.0), (50.0, 2.0), 1.5, 0.4) == []


def test_open_spot_moves_a_corner_goal_into_the_room() -> None:
    from cosmos_bridge.survey import open_spot

    grid = np.full((40, 40), 100, dtype=np.int8)
    grid[1:-1, 1:-1] = 0  # a 2 m room in 0.05 m cells, walls all round
    spot = open_spot(grid, 0.05, (0.0, 0.0), (0.08, 0.08), 0.35, 1.0)
    assert spot is not None and min(spot) >= 0.35
    assert open_spot(grid, 0.05, (0.0, 0.0), (0.08, 0.08), 0.35, 0.1) is None
