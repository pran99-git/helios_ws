import json

from cosmos_bridge.mission import Mission


def test_reaching_the_target_goal_is_arrival() -> None:
    mission = Mission()
    mission.start("the door")
    mission.goal = (6.8670669879862505, -4.540796881073137)
    assert mission.arrived(json.loads(json.dumps(mission.goal)))
    assert not mission.arrived([1.0, 2.0])
    assert not mission.arrived(None)


def test_frontier_goals_and_old_missions_do_not_end_a_mission() -> None:
    mission = Mission()
    mission.start("the door")
    assert not mission.arrived([1.0, 2.0])
    mission.goal = (1.0, 2.0)
    number = mission.number
    mission.start("the chair")
    assert mission.number != number
    assert not mission.arrived([1.0, 2.0])


def test_two_agreeing_sightings_confirm_a_target() -> None:
    mission = Mission()
    mission.start("the door")
    assert mission.sight((5.0, 0.0)) and not mission.confirmed
    assert mission.sight((5.5, 0.4)) and mission.confirmed


def test_one_stray_sighting_does_not_move_a_confirmed_target() -> None:
    mission = Mission()
    mission.start("the door")
    mission.sight((5.0, 0.0))
    mission.sight((5.0, 0.0))
    assert not mission.sight((-4.0, 2.0))
    assert mission.seen == (5.0, 0.0)
    assert mission.sight((-4.1, 2.0)) and mission.seen == (-4.1, 2.0)


def test_an_unreachable_target_is_ignored_for_a_while() -> None:
    mission = Mission()
    mission.start("the door")
    mission.sight((5.0, 0.0))
    mission.goal = (4.4, 0.0)
    mission.give_up(until=120.0)
    assert mission.goal is None and mission.sightings == 0
    assert mission.is_blocked((5.2, 0.0), 10.0)
    assert not mission.is_blocked((9.0, 0.0), 10.0)
    assert not mission.is_blocked((5.2, 0.0), 121.0)


def test_home_needs_no_sighting_to_count_as_reached() -> None:
    mission = Mission()
    mission.start("home", "home")
    mission.goal = (0.1, 0.2)
    assert mission.confirmed and mission.arrived([0.1, 0.2])
    mission.start("the door")
    assert not mission.confirmed


def test_unconfirmed_arrival_looks_before_giving_up() -> None:
    mission = Mission()
    mission.start("trash can")
    mission.sight((1.0, 1.0))
    mission.goal = (0.5, 0.5)
    mission.look_on_arrival(2)
    assert not mission.arrived([0.5, 0.5])  # no second arrival report
    assert mission.seen == (1.0, 1.0)
    mission.sight((1.1, 1.0))
    assert mission.confirmed and mission.looks == 0


def test_looking_ends_after_the_given_frames() -> None:
    mission = Mission()
    mission.start("chair")
    mission.sight((1.0, 1.0))
    mission.look_on_arrival(2)
    assert not mission.missed_look()
    assert mission.missed_look()
