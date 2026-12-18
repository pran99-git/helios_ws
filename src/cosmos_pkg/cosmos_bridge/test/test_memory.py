from pathlib import Path

from cosmos_bridge.memory import Memory, is_localized, key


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
