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
