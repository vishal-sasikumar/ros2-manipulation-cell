"""Run the operator node against a fake pick and place node."""

import threading
import time

from manip_cell_interfaces.action import PickPlace
from manip_cell_interfaces.msg import CellStatus
from manip_cell_tasks.cell_operator import CellOperator
import pytest
import rclpy
from rclpy.action import ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.parameter import Parameter
from std_srvs.srv import Trigger


class FakeSkill:
    """Accepts goals and takes a moment for each one, without a robot."""

    def __init__(self):
        self.node = rclpy.create_node('fake_skill')
        self.seconds = 0.05
        self.server = ActionServer(
            self.node, PickPlace, 'pick_place', self.execute,
            callback_group=ReentrantCallbackGroup(),
            cancel_callback=lambda _: CancelResponse.ACCEPT)
        self.executor = MultiThreadedExecutor(num_threads=3)
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()

    def execute(self, goal_handle):
        # Report twice, because the first message can get lost.
        for _ in range(2):
            time.sleep(0.02)
            goal_handle.publish_feedback(
                PickPlace.Feedback(phase=PickPlace.Feedback.LIFT))
        end = time.monotonic() + self.seconds
        while time.monotonic() < end:
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                return PickPlace.Result(error_code=PickPlace.Result.CANCELED)
            time.sleep(0.01)
        goal_handle.succeed()
        return PickPlace.Result(error_code=PickPlace.Result.SUCCESS, cycle_time_s=1.0)

    def close(self):
        self.executor.shutdown()
        self.thread.join(timeout=5.0)
        self.node.destroy_node()


@pytest.fixture
def cell(tmp_path):
    """Yield the fake skill and the operator."""
    rclpy.init()
    skill = FakeSkill()
    operator = CellOperator(parameter_overrides=[
        Parameter('log_file', value=str(tmp_path / 'cycles.csv'))])
    yield skill, operator
    skill.close()
    operator.destroy_node()
    rclpy.shutdown()


def call(callback):
    return callback(Trigger.Request(), Trigger.Response())


def test_start_runs_the_whole_list(cell):
    _, operator = cell
    assert call(operator.on_start).success
    operator.run_requested()
    assert operator.status.state == CellStatus.IDLE
    assert operator.status.succeeded == operator.status.cycles == 2
    assert operator.status.message == 'All jobs done'


def test_cancel_stops_the_list_and_warns_about_the_part(cell):
    skill, operator = cell
    skill.seconds = 30.0
    operator.create_timer(0.5, lambda: call(operator.on_cancel))
    call(operator.on_start)
    started = time.monotonic()
    operator.run_requested()

    assert time.monotonic() - started < 5.0
    assert operator.status.state == CellStatus.STOPPED
    assert operator.status.cycle == 1
    assert operator.status.may_hold_part


def test_second_start_is_refused_while_busy(cell):
    _, operator = cell
    assert call(operator.on_start).success
    assert not call(operator.on_start).success
    assert not call(operator.on_home).success


def test_cancel_does_nothing_when_idle(cell):
    _, operator = cell
    assert not call(operator.on_cancel).success
    assert operator.status.state == CellStatus.IDLE
