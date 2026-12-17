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
