"""ROS-free autonomous get-up recovery state logic for Yantra humanoid.

State codes follow yantra_msgs/msg/RobotControlState:
  0  CONTROLLABLE
  1  FALLING
  2  FALLEN
  3  GETTING_UP
  13 HARDWARE_PROBLEM
"""

from dataclasses import dataclass
from typing import Optional

from yantra_safety.fall_logic import STATE_FALLEN, STATE_FALLING, STATE_UPRIGHT

STATE_GETTING_UP = 3
STATE_HARDWARE_PROBLEM = 13


@dataclass
class RecoveryParams:
    """Parameters governing automatic get-up attempts."""

    auto_getup: bool = True
    settle_delay_s: float = 1.5
    attempt_timeout_s: float = 10.0
    max_attempts: int = 3
    upright_tilt_deg: float = 30.0


class RecoveryLogic:
    """Supervises FALLEN -> GETTING_UP transitions with bounded retries."""

    def __init__(self, params=None):
        self.p = params or RecoveryParams()
        self.attempts = 0
        self.fallen_since = None
        self.attempt_started = None
        self.last_event = ''

    def update(self, robot_state: Optional[int], tilt_deg: float, now: float) -> Optional[int]:
        """Advance recovery supervision.

        Returns RobotControlState.GETTING_UP or RobotControlState.FALLEN when the
        manager should publish a state transition, otherwise None.
        """
        if robot_state is None:
            return None

        if robot_state == STATE_HARDWARE_PROBLEM:
            self.fallen_since = None
            self.attempt_started = None
            return None

        if robot_state == STATE_UPRIGHT and tilt_deg < self.p.upright_tilt_deg:
            if self.attempts > 0 or self.attempt_started is not None:
                self.last_event = 'recovery complete: upright'
            self.attempts = 0
            self.fallen_since = None
            self.attempt_started = None
            return None

        if not self.p.auto_getup:
            return None

        if robot_state == STATE_GETTING_UP:
            if self.attempt_started is None:
                self.attempt_started = now
            elif (now - self.attempt_started) >= self.p.attempt_timeout_s:
                self.attempt_started = None
                self.fallen_since = now
                if self.attempts >= self.p.max_attempts:
                    self.last_event = (
                        'get-up timed out after %d/%d attempts; giving up in FALLEN'
                        % (self.attempts, self.p.max_attempts))
                else:
                    self.last_event = (
                        'get-up timed out at attempt %d/%d; returning to FALLEN for retry'
                        % (self.attempts, self.p.max_attempts))
                return STATE_FALLEN
            return None

        if robot_state == STATE_FALLEN:
            self.attempt_started = None
            if self.attempts >= self.p.max_attempts:
                return None
            if self.fallen_since is None:
                self.fallen_since = now
                return None
            if (now - self.fallen_since) >= self.p.settle_delay_s:
                self.attempts += 1
                self.fallen_since = None
                self.attempt_started = now
                self.last_event = 'FALLEN -> GETTING_UP (attempt %d/%d)' % (
                    self.attempts, self.p.max_attempts)
                return STATE_GETTING_UP
            return None

        if robot_state == STATE_FALLING:
            self.fallen_since = None

        return None
