"""Unit tests for the autonomous get-up RecoveryLogic."""

import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from yantra_safety.fall_logic import STATE_FALLEN, STATE_FALLING, STATE_UPRIGHT  # noqa: E402
from yantra_safety.recovery_logic import (  # noqa: E402
    RecoveryLogic, RecoveryParams, STATE_GETTING_UP, STATE_HARDWARE_PROBLEM,
)


def test_disabled_in_sprint_never_gets_up():
    r = RecoveryLogic(RecoveryParams(auto_getup=False))
    assert r.update(STATE_FALLEN, 85.0, 0.0) is None
    assert r.update(STATE_FALLEN, 85.0, 5.0) is None
    assert r.attempts == 0


def test_fallen_waits_settle_then_triggers_getup():
    r = RecoveryLogic(RecoveryParams(auto_getup=True, settle_delay_s=1.5))
    assert r.update(STATE_FALLEN, 82.0, 10.0) is None
    assert r.update(STATE_FALLEN, 82.0, 11.4) is None
    assert r.update(STATE_FALLEN, 82.0, 11.5) == STATE_GETTING_UP
    assert r.attempts == 1


def test_timeout_retries_up_to_max_attempts_then_stops():
    r = RecoveryLogic(RecoveryParams(
        auto_getup=True, settle_delay_s=1.0, attempt_timeout_s=5.0, max_attempts=2))
    # Attempt 1
    assert r.update(STATE_FALLEN, 80.0, 0.0) is None
    assert r.update(STATE_FALLEN, 80.0, 1.0) == STATE_GETTING_UP
    assert r.update(STATE_GETTING_UP, 70.0, 5.9) is None
    assert r.update(STATE_GETTING_UP, 70.0, 6.0) == STATE_FALLEN
    # Attempt 2
    assert r.update(STATE_FALLEN, 80.0, 7.0) == STATE_GETTING_UP
    assert r.update(STATE_GETTING_UP, 70.0, 12.0) == STATE_FALLEN
    # Exhausted max_attempts=2 -> no attempt 3
    assert r.update(STATE_FALLEN, 80.0, 15.0) is None
    assert r.attempts == 2


def test_upright_resets_attempt_counter():
    r = RecoveryLogic(RecoveryParams(auto_getup=True, settle_delay_s=1.0))
    r.update(STATE_FALLEN, 80.0, 0.0)
    assert r.update(STATE_FALLEN, 80.0, 1.0) == STATE_GETTING_UP
    assert r.attempts == 1
    assert r.update(STATE_UPRIGHT, 5.0, 4.0) is None
    assert r.attempts == 0


def test_hardware_problem_suppresses_recovery():
    r = RecoveryLogic(RecoveryParams(auto_getup=True, settle_delay_s=1.0))
    r.update(STATE_FALLEN, 80.0, 0.0)
    assert r.update(STATE_HARDWARE_PROBLEM, 80.0, 2.0) is None
    assert r.fallen_since is None
    assert r.update(STATE_FALLING, 60.0, 3.0) is None
