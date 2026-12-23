"""Tests for the reasoner's answer schema. No ROS, no server."""

import json

import pytest
from cosmos_bridge.decision import (
    SCHEMA,
    Decision,
    DecisionError,
    parse_decision,
    parse_explore_point,
    parse_target_name,
)


def test_a_goto_answer_parses() -> None:
    d = parse_decision('{"command":"goto","point":[532,411]}')
    assert d == Decision("goto", (532, 411))
    assert d.is_goto


def test_explore_still_carries_its_point() -> None:
    """The model often points at the target while answering explore."""
    d = parse_decision('{"command":"explore","point":[798,328]}')
    assert not d.is_goto
    assert d.point == (798, 328)


@pytest.mark.parametrize(
    "text",
    [
        "not json",
        '{"command":"stop","point":[1,1]}',
        '{"command":"goto","point":[1]}',
        '{"command":"goto","point":[1001,5]}',
        '{"command":"goto","point":[-1,5]}',
        '{"command":"goto","point":[1.5,5]}',
        '{"command":"goto","point":[true,5]}',
        '{"command":"goto"}',
        '{"command":"goto","point":[1,1],"extra":0}',
        "[]",
    ],
)
def test_answers_outside_the_schema_are_refused(text: str) -> None:
    with pytest.raises(DecisionError):
        parse_decision(text)


def test_the_schema_and_the_parser_agree_on_commands() -> None:
    """A command added to one side only would be refused at runtime."""
    assert SCHEMA["properties"]["command"]["enum"] == ["goto", "explore"]
    for command in SCHEMA["properties"]["command"]["enum"]:
        parse_decision(json.dumps({"command": command, "point": [0, 1000]}))


def test_an_exploration_point_parses() -> None:
    assert parse_explore_point('{"point":[430,505]}') == (430, 505)


def test_an_exploration_answer_with_extra_keys_is_rejected() -> None:
    with pytest.raises(DecisionError):
        parse_explore_point('{"command":"none","point":[1,2]}')


def test_a_photo_description_is_trimmed() -> None:
    assert (
        parse_target_name('{"target":" the blue recycling bin. "}')
        == "the blue recycling bin"
    )


def test_a_blank_description_is_rejected() -> None:
    with pytest.raises(DecisionError):
        parse_target_name('{"target":" . "}')


def test_scan_keeps_each_name_once() -> None:
    from cosmos_bridge.decision import DecisionError, parse_scan

    text = (
        '{"scene": " a kitchen ", "visible": [{"name": "Red Chair", "point": [10, 20]},'
        ' {"name": "red chair", "point": [1, 2]}]}'
    )
    assert parse_scan(text) == ("a kitchen", [("red chair", (10, 20))])
    assert parse_scan('{"visible": []}') == ("", [])
    with pytest.raises(DecisionError):
        parse_scan('{"visible": [{"point": [1, 2]}]}')


def test_recall_answer_is_a_ranked_list() -> None:
    from cosmos_bridge.decision import DecisionError, parse_recall

    assert parse_recall('{"places": [2, 0, 2]}', 3) == [2, 0]
    for bad in ('{"places": [3]}', '{"places": [true]}', '{"place": 1}', "nope"):
        with pytest.raises(DecisionError):
            parse_recall(bad, 3)


def test_verify_answer_is_a_boolean() -> None:
    from cosmos_bridge.decision import DecisionError, parse_verify

    assert parse_verify('{"present": false}') is False
    with pytest.raises(DecisionError):
        parse_verify('{"present": "yes"}')
