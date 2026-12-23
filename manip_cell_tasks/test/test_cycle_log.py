import csv

from manip_cell_interfaces.action import PickPlace
from manip_cell_tasks.cycle_log import CycleLog
from manip_cell_tasks.decisions import Decision
from manip_cell_tasks.jobs import Job

JOB = Job('part_green', (0.5, 0.0, 0.23), (0.5, 0.3, 0.23))


def make_result(error_code, seconds, message=''):
    return PickPlace.Result(
        error_code=error_code, cycle_time_s=seconds, message=message)


def test_writes_one_row_per_attempt(tmp_path):
    log = CycleLog(tmp_path / 'new_folder' / 'cycles.csv')
    failed = make_result(PickPlace.Result.PLANNING_FAILED, 1.5, 'no path, sorry')
    log.add(1, JOB, 1, failed, Decision.RETRY)
    log.add(1, JOB, 2, make_result(PickPlace.Result.SUCCESS, 9.0), Decision.NEXT)

    with open(log.path, newline='') as file:
        rows = list(csv.DictReader(file))
    assert [row['attempt'] for row in rows] == ['1', '2']
    assert rows[0]['message'] == 'no path, sorry'
    assert rows[0]['decision'] == 'retry'
    assert rows[1]['cycle_time_s'] == '9.000'


def test_summary_counts_cycles_and_not_attempts(tmp_path):
    log = CycleLog(tmp_path / 'cycles.csv')
    log.add(1, JOB, 1, make_result(PickPlace.Result.PLANNING_FAILED, 1.0), Decision.RETRY)
    log.add(1, JOB, 2, make_result(PickPlace.Result.SUCCESS, 8.0), Decision.NEXT)
    log.add(2, JOB, 1, make_result(PickPlace.Result.SUCCESS, 10.0), Decision.NEXT)
    log.add(3, JOB, 1, make_result(PickPlace.Result.INVALID_GOAL, 0.0), Decision.SKIP)
    assert log.summary(3) == '2 of 3 cycles succeeded (67%), average cycle time 9.0 s'
