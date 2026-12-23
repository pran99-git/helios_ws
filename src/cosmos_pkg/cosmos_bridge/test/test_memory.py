from pathlib import Path

from cosmos_bridge.memory import Memory, Place, is_localized, key


def test_names_match_without_filler_words() -> None:
    assert key("My Laundry Basket!") == key("the laundry basket") == "laundry basket"


def test_memory_survives_a_restart(tmp_path: Path) -> None:
    path = tmp_path / "home.objects.json"
    Memory(str(path)).remember("the fridge", (2.0, -1.5))
    found = Memory(str(path)).recall("fridge")
    assert found is not None and found[0] == (2.0, -1.5)


def test_forget_and_newest_wins(tmp_path: Path) -> None:
    memory = Memory(str(tmp_path / "m.json"))
    memory.remember("sofa", (1.0, 1.0))
    memory.remember("the sofa", (3.0, 0.0))
    found = memory.recall("sofa")
    assert found is not None and found[0] == (3.0, 0.0)
    memory.forget("my sofa")
    assert memory.recall("sofa") is None
    assert not list(tmp_path.glob("*.tmp"))


def test_empty_path_keeps_memory_off() -> None:
    memory = Memory("")
    memory.remember("fridge", (1.0, 1.0))
    assert not memory.enabled and memory.recall("fridge") is None


def test_localized_needs_tight_position_and_yaw() -> None:
    cov = [0.0] * 36
    cov[0], cov[7], cov[35] = 0.04, 0.01, 0.01
    assert is_localized(cov, 0.25, 0.15)
    cov[7] = 0.25  # 0.5 m
    assert not is_localized(cov, 0.25, 0.15)
    cov[7], cov[35] = 0.01, 0.09  # 0.3 rad
    assert not is_localized(cov, 0.25, 0.15)


def test_watch_list_item_needs_two_agreeing_looks() -> None:
    from cosmos_bridge.memory import Candidates

    candidates = Candidates(1.5)
    assert not candidates.sight("chair", (0.0, 0.0))
    assert not candidates.sight("chair", (5.0, 0.0))  # far: starts over
    assert candidates.sight("chair", (5.5, 0.0))
    assert not candidates.sight("chair", (5.5, 0.0))  # confirmed ones start over


def test_free_names_are_filtered() -> None:
    from cosmos_bridge.memory import worth_saving

    assert worth_saving("the paper shredder") and worth_saving("wall clock")
    assert not worth_saving("a person") and not worth_saving("white wall")
    assert not worth_saving("a big old wooden desk with drawers")


def test_a_different_wording_finds_and_forgets_the_entry(tmp_path: Path) -> None:
    memory = Memory(str(tmp_path / "m.json"))
    memory.remember("paper shredder", (1.0, 1.0))
    found = memory.recall("the document shredder")
    assert found is not None and found[0] == (1.0, 1.0)
    assert memory.recall("shredding machine") is None
    memory.forget("document shredder")
    assert memory.recall("paper shredder") is None


def test_views_replace_near_repeats_and_survive_a_restart(tmp_path: Path) -> None:
    path = tmp_path / "m.json"
    memory = Memory(str(path))
    memory.remember("fridge", (2.0, 1.0))
    memory.describe((0.0, 0.0, 0.0), "hallway with a door")
    memory.describe((0.3, 0.0, 0.2), "hallway, closer to the door")
    memory.describe((0.3, 0.0, 3.0), "the other way: a sofa")
    places = Memory(str(path)).places()
    assert places == [
        Place("fridge", (2.0, 1.0)),
        Place("hallway, closer to the door", (0.3, 0.0), 0.2),
        Place("the other way: a sofa", (0.3, 0.0), 3.0),
    ]


def test_an_objects_only_file_still_loads(tmp_path: Path) -> None:
    path = tmp_path / "old.json"
    path.write_text('{"sofa": [1.0, 2.0, 5.0]}')
    memory = Memory(str(path))
    assert memory.places() == [Place("sofa", (1.0, 2.0))]
    memory.describe((0.0, 0.0, 0.0), "a room")
    assert '"objects"' in path.read_text()


def test_needs_are_not_saved_as_objects() -> None:
    from cosmos_bridge.memory import worth_saving

    assert worth_saving("red crate")
    assert not worth_saving("somewhere to sit")
    assert not worth_saving("where i can throw away rubbish")
