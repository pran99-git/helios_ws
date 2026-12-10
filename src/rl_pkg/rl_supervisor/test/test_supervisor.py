import math

from rl_supervisor.supervisor import Command, Limits, Mode, Supervisor

LIMITS = Limits(
    status_timeout=3.0,
    fault_hold=2.0,
    progress_window=15.0,
    min_progress=0.3,
    retry_period=10.0,
)


def healthy(now: float = 0.0) -> Supervisor:
    s = Supervisor(LIMITS)
    s.on_rl_status("idle | clearance 2.00 m", now)
    return s


def test_goal_goes_to_rl_when_bridge_reports() -> None:
    s = healthy()
    assert s.on_goal(3.0, 0.0, 0.5) == [Command.SEND_RL]
    assert s.mode is Mode.RL


def test_goal_goes_to_nav2_when_bridge_silent() -> None:
    s = Supervisor(LIMITS)
    assert s.on_goal(3.0, 0.0, 10.0) == [Command.SEND_NAV2]
    assert s.mode is Mode.NAV2


def test_silent_bridge_demotes_to_nav2() -> None:
    s = healthy()
    s.on_goal(3.0, 0.0, 0.0)
    assert s.tick(3.0, 2.0) == []
    assert s.tick(3.0, 3.5) == [Command.CANCEL_RL, Command.SEND_NAV2]
    assert s.mode is Mode.NAV2


def test_brief_fault_is_tolerated_persistent_fault_demotes() -> None:
    s = healthy()
    s.on_goal(3.0, 0.0, 0.0)
    s.on_rl_status("scan stale | clearance 2.00 m", 1.0)
    assert s.tick(2.9, 2.5) == []
    s.on_rl_status("driving | clearance 2.00 m", 2.6)
    s.on_rl_status("scan stale | clearance 2.00 m", 2.8)
    assert s.tick(2.8, 4.0) == []
    s.on_rl_status("scan stale | clearance 2.00 m", 4.9)
    assert s.tick(2.7, 4.9) == [Command.CANCEL_RL, Command.SEND_NAV2]
    assert "scan stale" in s.reason


def test_no_progress_demotes() -> None:
    s = healthy()
    s.on_goal(3.0, 0.0, 0.0)
    t = 0.0
    while t < 15.0:
        s.on_rl_status("driving", t)
        assert s.tick(2.9, t) == []
        t += 1.0
    s.on_rl_status("driving", 16.0)
    assert s.tick(2.9, 16.0) == [Command.CANCEL_RL, Command.SEND_NAV2]


def test_steady_progress_keeps_rl() -> None:
    s = healthy()
    s.on_goal(10.0, 0.0, 0.0)
    for t in range(60):
        s.on_rl_status("driving", float(t))
        assert s.tick(10.0 - 0.1 * t, float(t)) == []
    assert s.mode is Mode.RL


def test_rl_arrival_ends_the_goal() -> None:
    s = healthy()
    s.on_goal(3.0, 0.0, 0.0)
    s.on_rl_status("driving", 1.0)
    assert s.tick(0.2, 1.0) == [Command.CANCEL_RL]
    assert s.mode is Mode.DONE and s.goal is None


def test_nav2_failure_waits_then_retries() -> None:
    s = Supervisor(LIMITS)
    s.on_goal(3.0, 0.0, 0.0)
    assert s.on_nav2_result(False, 5.0) == []
    assert s.mode is Mode.WAITING
    assert s.tick(None, 14.0) == []
    assert s.tick(None, 15.0) == [Command.SEND_NAV2]
    assert s.mode is Mode.NAV2


def test_nav2_attempt_limit_stops() -> None:
    s = Supervisor(Limits(max_nav2_attempts=2))
    s.on_goal(3.0, 0.0, 0.0)
    s.on_nav2_result(False, 1.0)
    s.tick(None, 100.0)
    assert s.on_nav2_result(False, 101.0) == []
    assert s.mode is Mode.STOPPED


def test_failed_rl_not_retried_for_same_goal() -> None:
    s = healthy()
    s.on_goal(3.0, 0.0, 0.0)
    s.tick(3.0, 4.0)  # bridge silent -> nav2
    s.on_rl_status("idle", 5.0)
    assert s.on_goal(3.2, 0.1, 5.0) == [Command.SEND_NAV2]
    assert s.mode is Mode.NAV2


def test_new_far_goal_resets_to_rl() -> None:
    s = healthy()
    s.on_goal(3.0, 0.0, 0.0)
    s.tick(3.0, 4.0)
    s.on_rl_status("idle", 5.0)
    assert s.on_goal(-4.0, 2.0, 5.0) == [Command.CANCEL_NAV2, Command.SEND_RL]
    assert s.mode is Mode.RL


def test_cancel_stands_everyone_down() -> None:
    s = healthy()
    s.on_goal(3.0, 0.0, 0.0)
    assert s.on_goal(math.nan, math.nan, 1.0) == [Command.CANCEL_RL]
    assert s.mode is Mode.IDLE and s.goal is None


def test_stale_nav2_result_after_cancel_is_ignored() -> None:
    s = Supervisor(LIMITS)
    s.on_goal(3.0, 0.0, 0.0)
    s.on_goal(math.nan, 0.0, 1.0)
    assert s.on_nav2_result(False, 2.0) == []
    assert s.mode is Mode.IDLE


def test_nav2_stall_cancels_and_waits() -> None:
    s = Supervisor(Limits(nav2_progress_window=30.0, retry_period=10.0))
    s.on_goal(3.0, 0.0, 0.0)
    for t in range(0, 31, 2):
        assert s.tick(0.5, float(t)) == []
    assert s.tick(0.5, 32.0) == [Command.CANCEL_NAV2]
    assert s.mode is Mode.WAITING
    assert s.tick(None, 42.0) == [Command.SEND_NAV2]


def test_nav2_gets_the_longer_window() -> None:
    s = healthy()
    s.on_goal(5.0, 0.0, 0.0)
    s.tick(5.0, 4.0)  # bridge silent -> nav2
    for t in range(5, 34):
        assert s.tick(4.9, float(t)) == []
    assert s.mode is Mode.NAV2


def test_arrival_reports_the_goal_reached_until_the_next_goal() -> None:
    s = healthy()
    s.on_goal(3.0, 0.5, 0.0)
    s.tick(0.1, 1.0)
    assert (s.mode, s.goal, s.reached) == (Mode.DONE, None, (3.0, 0.5))
    s.on_goal(5.0, 0.0, 2.0)
    assert s.reached is None
    s.on_goal(math.nan, math.nan, 3.0)
    assert s.reached is None


def test_nav2_arrival_reports_the_goal_reached() -> None:
    s = Supervisor(LIMITS)
    s.on_goal(3.0, 0.5, 10.0)
    s.on_nav2_result(True, 11.0)
    assert s.reached == (3.0, 0.5)
