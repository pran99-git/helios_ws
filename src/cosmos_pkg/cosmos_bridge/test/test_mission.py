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
