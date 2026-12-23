import math

import pytest
from cosmos_bridge.commands import Command, parse_command


@pytest.mark.parametrize(
    ("heard", "expected"),
    [
        ("Go to the red crate.", Command("goto", "the red crate")),
        (
            "Rover, find the blue recycling bin.",
            Command("goto", "the blue recycling bin"),
        ),
        ("Take me to the kitchen please.", Command("goto", "the kitchen")),
        ("Look for the office chair.", Command("goto", "the office chair")),
        ("navigate to the door on the left.", Command("goto", "the door on the left")),
        ("Hey rover, go find Sam's backpack", Command("goto", "sam's backpack")),
        ("Okay, go to the door.", Command("goto", "the door")),
    ],
)
def test_goals_keep_the_speakers_wording(heard: str, expected: Command) -> None:
    assert parse_command(heard) == expected


@pytest.mark.parametrize(
    "heard",
    [
        "Stop.",
        "Top.",
        "Rover, stop.",
        "Hold.",
        "Cancel that.",
        "never mind",
        "STOP!",
        "please stop",
        "Rover, please stop",
        "wait",
        "Okay, stop.",
        "ok stop now",
    ],
)
def test_stop_is_matched_generously(heard: str) -> None:
    assert parse_command(heard).kind == "stop"


@pytest.mark.parametrize(
    "heard",
    [
        "What time is it?",
        "",
        "Go to.",
        "I think the crate is red",
        "topology",
        "top shelf",
        "stopwatch",
    ],
)
def test_anything_else_is_ignored(heard: str) -> None:
    assert parse_command(heard).kind == "ignore"


@pytest.mark.parametrize(
    ("heard", "kind"),
    [
        ("Explore.", "explore"),
        ("explore the room please", "explore"),
        ("Rover, explore again", "explore"),
        ("Go home.", "home"),
        ("go back to start", "home"),
        ("return to the starting point please", "home"),
        ("come back home", "home"),
    ],
)
def test_explore_and_home_are_commands_not_targets(heard: str, kind: str) -> None:
    assert parse_command(heard).kind == kind


def test_objects_that_mention_home_stay_targets() -> None:
    assert parse_command("go to the home button") == Command("goto", "the home button")


@pytest.mark.parametrize(
    ("heard", "expected"),
    [
        ("go and find the trash can", Command("goto", "the trash can")),
        ("go the person", Command("goto", "the person")),
        ("go and look for my laundry basket", Command("goto", "my laundry basket")),
        (
            "go to the document shredder, go stand next to it",
            Command("goto", "the document shredder"),
        ),
        ("go to the box then go to the chair", Command("goto", "the chair")),
    ],
)
def test_more_ways_to_name_a_goal(heard: str, expected: Command) -> None:
    assert parse_command(heard) == expected


@pytest.mark.parametrize(
    "heard", ["go to the left", "go left slightly", "go back", "go straight"]
)
def test_directions_never_become_targets(heard: str) -> None:
    assert parse_command(heard).kind != "goto"


def test_it_names_the_current_target() -> None:
    assert parse_command("go stand next to it", "the shredder") == Command(
        "goto", "the shredder"
    )
    assert parse_command("go to it").kind == "ignore"


@pytest.mark.parametrize(
    ("heard", "kind", "amount"),
    [
        ("take a left", "turn", math.pi / 2),
        ("take a right", "turn", -math.pi / 2),
        ("turn left slightly", "turn", math.pi / 6),
        ("rotate 360 degree", "turn", 2 * math.pi),
        ("rotate on the spot", "turn", 2 * math.pi),
        ("turn around", "turn", math.pi),
        ("go back", "drive", -0.30),
        ("back up a bit", "drive", -0.15),
        ("go forward", "drive", 0.30),
    ],
)
def test_fixed_moves(heard: str, kind: str, amount: float) -> None:
    command = parse_command(heard)
    assert command.kind == kind and command.amount == pytest.approx(amount)
