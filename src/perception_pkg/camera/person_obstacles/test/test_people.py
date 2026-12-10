import math

from person_obstacles.people import (
    TRACKING_TERMINATE,
    Detection,
    clearing_fan,
    disk_points,
    select_people,
)


def person(
    x: float = 2.0, conf: float = 80.0, state: int = 1, label: str = "Person"
) -> Detection:
    return Detection(label, conf, (x, 0.0, 0.0), state)


def test_select_keeps_confident_tracked_people() -> None:
    assert select_people([person()], "Person", 50.0, 8.0) == [(2.0, 0.0, 0.0)]


def test_select_rejects_other_classes_low_confidence_far_and_terminated() -> None:
    rejected = [
        person(label="Bag"),
        person(conf=40.0),
        person(x=9.0),
        person(state=TRACKING_TERMINATE),
        Detection("Person", 80.0, (math.nan, 0.0, 0.0), 1),
    ]
    assert select_people(rejected, "Person", 50.0, 8.0) == []


def test_select_matches_the_wrappers_upper_case_label() -> None:
    assert select_people([person(label="PERSON")], "Person", 50.0, 8.0)


def test_select_keeps_a_briefly_lost_person() -> None:
    searching = 2
    assert select_people([person(state=searching)], "Person", 50.0, 8.0)


def test_disk_covers_every_cell_and_stays_inside_radius() -> None:
    pts = disk_points(1.0, -1.0, 0.6, 0.04, 0.12)
    assert all(
        math.hypot(x - 1.0, y + 1.0) <= 0.6 + 1e-9 and z == 0.12 for x, y, z in pts
    )
    cell = 0.05
    marked = {(math.floor(x / cell), math.floor(y / cell)) for x, y, _ in pts}
    # Every cell whose centre lies inside a slightly smaller disk is marked.
    for i in range(-20, 21):
        for j in range(-20, 21):
            cx, cy = 1.0 + (i + 0.5) * cell, -1.0 + (j + 0.5) * cell
            if math.hypot(cx - 1.0, cy + 1.0) < 0.55:
                assert (math.floor(cx / cell), math.floor(cy / cell)) in marked


def test_disk_reaches_its_radius() -> None:
    pts = disk_points(0.0, 0.0, 0.45, 0.04, 0.0)
    assert math.isclose(max(math.hypot(x, y) for x, y, _ in pts), 0.45)


def test_clearing_fan_spacing() -> None:
    pts = clearing_fan(6.0, 0.05, 0.12)
    assert all(math.isclose(math.hypot(x, y), 6.0) for x, y, _ in pts)
    gaps = [math.dist(pts[k][:2], pts[(k + 1) % len(pts)][:2]) for k in range(len(pts))]
    assert max(gaps) <= 0.05
