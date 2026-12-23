from manip_cell_interfaces.action import PickPlace
from manip_cell_tasks.decisions import decide, Decision
import pytest

R = PickPlace.Result
F = PickPlace.Feedback


@pytest.mark.parametrize('error_code, phase, attempt, expected', [
    (R.SUCCESS, F.PLACE, 1, Decision.NEXT),
    # The same bad goal fails every time.
    (R.INVALID_GOAL, None, 1, Decision.SKIP),
    # The planner is random, so another try can work.
    (R.PLANNING_FAILED, F.APPROACH, 1, Decision.RETRY),
    (R.GRASP_FAILED, F.GRASP, 2, Decision.RETRY),
    # Three tries are enough.
    (R.PLANNING_FAILED, F.APPROACH, 3, Decision.SKIP),
    # The gripper may hold the part, and a retry would drop it.
    (R.PLANNING_FAILED, F.PLACE, 1, Decision.STOP),
    (R.GRASP_FAILED, F.LIFT, 1, Decision.STOP),
    # Something is wrong with the arm, or a person stopped it.
    (R.EXECUTION_FAILED, F.APPROACH, 1, Decision.STOP),
    (R.CANCELED, F.APPROACH, 1, Decision.STOP),
])
def test_decision(error_code, phase, attempt, expected):
    assert decide(error_code, phase, attempt, max_attempts=3) == expected
