"""Offline model of admissible evidence transitions; never operates on a target."""
from dataclasses import dataclass
from enum import Enum
from math import isfinite


class State(Enum):
    HELD = "held"
    MONITOR_OBSERVED = "monitor_observed"
    START_CONSUMED = "start_consumed"
    STOP_PENDING = "stop_pending"
    CONTAINED = "contained"
    CRITICAL_HOLD = "critical_hold"
    RESTORATION_REVIEW = "restoration_review"
    RESTORED_OBSERVED = "restored_observed"


@dataclass
class Trial:
    state: State = State.HELD
    stop_started: float | None = None
    deadline: float | None = None

    def monitor_observed(self, *, independent: bool, heartbeat_fresh: bool) -> None:
        if self.state is State.HELD and independent and heartbeat_fresh:
            self.state = State.MONITOR_OBSERVED

    def release(self, *, pd_release: bool, isolation_verified: bool,
                stop_validated: bool, heartbeat_fresh: bool) -> None:
        if self.state is State.MONITOR_OBSERVED and all(
            (pd_release, isolation_verified, stop_validated, heartbeat_fresh)
        ):
            self.state = State.START_CONSUMED

    def begin_stop(self, *, now: float, bound: float) -> None:
        if self.state is not State.START_CONSUMED:
            return
        if isfinite(now) and isfinite(bound) and bound > 0 and isfinite(now + bound):
            self.stop_started = now
            self.deadline = now + bound
            self.state = State.STOP_PENDING
        else:
            self.state = State.CRITICAL_HOLD

    def observe_stop(self, *, now: float, monitor_continuous: bool,
                     target_matches: bool, descendants_absent: bool) -> None:
        if self.state is not State.STOP_PENDING:
            return
        in_window = self.stop_started <= now < self.deadline
        if not in_window or not monitor_continuous or not target_matches:
            self.state = State.CRITICAL_HOLD
        elif descendants_absent:
            self.state = State.CONTAINED

    def request_restoration(self, *, new_pd_release: bool,
                            absence_reverified: bool, monitor_covered: bool) -> None:
        if self.state in (State.CONTAINED, State.CRITICAL_HOLD) and all(
            (new_pd_release, absence_reverified, monitor_covered)
        ):
            self.state = State.RESTORATION_REVIEW

    def verify_restoration(self, *, original_identity: bool, fresh_safe_receipts: bool) -> None:
        if self.state is State.RESTORATION_REVIEW and original_identity and fresh_safe_receipts:
            self.state = State.RESTORED_OBSERVED
