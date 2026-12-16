"""Tests for frontier choice and commitment."""

import math

from cosmos_bridge.exploration import Commitment, Frontier, choose_frontier

AHEAD = Frontier(4.0, 0.0, 0.0, edge=1.0)
LEFT = Frontier(0.0, 3.0, math.pi / 2, edge=2.5)
BEHIND = Frontier(-3.0, 0.2, math.pi, edge=0.8)


def test_without_a_hint_the_widest_frontier_wins() -> None:
    chosen, how = choose_frontier(0.0, 0.0, [AHEAD, LEFT, BEHIND], None, 0.44, 0.8)
    assert chosen == LEFT and how == "widest frontier"


def test_a_hint_picks_the_frontier_along_it() -> None:
    chosen, how = choose_frontier(0.0, 0.0, [AHEAD, LEFT, BEHIND], 0.1, 0.44, 0.8)
    assert chosen == AHEAD and "heading" in how


def test_a_hint_pointing_at_no_frontier_falls_back_to_the_widest() -> None:
    chosen, how = choose_frontier(
        0.0, 0.0, [AHEAD, LEFT, BEHIND], -math.pi / 2, 0.44, 0.8
    )
    assert chosen == LEFT and how == "widest frontier"


def test_frontiers_the_rover_stands_on_are_skipped() -> None:
    near = Frontier(0.3, 0.0, 0.0, edge=9.0)
    chosen, _ = choose_frontier(0.0, 0.0, [near, BEHIND], None, 0.44, 0.8)
    assert chosen == BEHIND


def test_no_frontier_far_enough_gives_none() -> None:
    assert (
        choose_frontier(0.0, 0.0, [Frontier(0.1, 0.0, 0.0)], 0.0, 0.44, 0.8)[0] is None
    )


def test_bearing_wraps_across_pi() -> None:
    chosen, _ = choose_frontier(0.0, 0.0, [AHEAD, BEHIND], -3.1, 0.44, 0.8)
    assert chosen == BEHIND


def commitment() -> Commitment:
    c = Commitment(
        arrival_radius=0.6, match_radius=1.5, timeout=60.0, rejection_time=120.0
    )
    c.commit(AHEAD, 0.0)
    return c


def test_commitment_holds_while_the_frontier_stays() -> None:
    assert commitment().holds(0.0, 0.0, [Frontier(4.5, 0.3, 0.0)], 10.0)


def test_commitment_ends_on_arrival() -> None:
    assert not commitment().holds(3.7, 0.0, [AHEAD], 10.0)


def test_commitment_ends_when_the_frontier_is_mapped_away() -> None:
    assert not commitment().holds(0.0, 0.0, [LEFT], 10.0)


def test_commitment_ends_after_the_timeout() -> None:
    c = commitment()
    assert not c.holds(0.0, 0.0, [AHEAD], 61.0)
    assert c.goal is None


def test_a_timed_out_frontier_is_skipped_for_a_while() -> None:
    c = commitment()
    c.holds(0.0, 0.0, [AHEAD], 61.0)
    assert c.available([AHEAD, LEFT], 100.0) == [LEFT]
    assert c.available([AHEAD, LEFT], 182.0) == [AHEAD, LEFT]


def test_reaching_a_frontier_does_not_reject_it() -> None:
    c = commitment()
    c.holds(3.7, 0.0, [AHEAD], 10.0)
    assert c.available([AHEAD], 11.0) == [AHEAD]


def test_an_unreachable_frontier_is_skipped_for_a_while() -> None:
    c = commitment()
    c.reject(5.0)
    assert c.goal is None
    assert c.available([AHEAD, LEFT], 6.0) == [LEFT]
