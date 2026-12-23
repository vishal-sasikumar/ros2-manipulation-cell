"""Decide what to do after a pick and place attempt."""

from enum import Enum

from manip_cell_interfaces.action import PickPlace

Result = PickPlace.Result
Feedback = PickPlace.Feedback


class Decision(Enum):
    NEXT = 'next'    # The job is done.
    RETRY = 'retry'  # Send the same goal again.
    SKIP = 'skip'    # Give up on this job and go to the next one.
    STOP = 'stop'    # Stop the whole list and wait for a person.


def decide(error_code, last_phase, attempt, max_attempts):
    """Return the decision for one finished attempt. Attempts count from 1."""
    if error_code == Result.SUCCESS:
        return Decision.NEXT
    if error_code == Result.INVALID_GOAL:
        return Decision.SKIP  # The same goal would fail again every time.

    # From LIFT on, the gripper may hold the part. A retry starts by opening
    # the gripper, which would drop it.
    may_hold_part = last_phase in (Feedback.LIFT, Feedback.PLACE)
    can_retry = error_code in (Result.PLANNING_FAILED, Result.GRASP_FAILED)
    if may_hold_part or not can_retry:
        return Decision.STOP
    return Decision.RETRY if attempt < max_attempts else Decision.SKIP
