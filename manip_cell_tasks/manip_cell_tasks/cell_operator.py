"""Let an operator run the cell with three services: start, cancel and home.

Everything runs in one thread. The services only write down what the operator
wants, and the main loop does the work. While the arm moves, the main loop keeps
handling messages, so a cancel request is noticed right away.
"""

from manip_cell_interfaces.action import PickPlace
from manip_cell_interfaces.msg import CellStatus
from moveit_msgs.action import MoveGroup
from moveit_msgs.msg import Constraints, JointConstraint, MoveItErrorCodes
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from std_srvs.srv import Trigger

from manip_cell_tasks.decisions import Decision
from manip_cell_tasks.task_manager import TaskManager

Feedback = PickPlace.Feedback
PHASES = {
    Feedback.APPROACH: 'approach',
    Feedback.GRASP: 'grasp',
    Feedback.LIFT: 'lift',
    Feedback.PLACE: 'place',
}
HOME = [0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785]  # radians, joints 1 to 7


class CellOperator(TaskManager):

    def __init__(self, **node_options):
        super().__init__(**node_options)
        self.status = CellStatus(state=CellStatus.IDLE, message='Ready')
        self.requested = None  # the action to run next, set by a service
        self.arm = ActionClient(self, MoveGroup, 'move_action')
        self.publisher = self.create_publisher(CellStatus, 'cell/status', 10)
        self.create_timer(0.2, lambda: self.publisher.publish(self.status))
        self.create_service(Trigger, 'cell/start', self.on_start)
        self.create_service(Trigger, 'cell/home', self.on_home)
        self.create_service(Trigger, 'cell/cancel', self.on_cancel)

    def busy(self):
        moving = self.status.state in (CellStatus.RUNNING, CellStatus.HOMING)
        return moving or self.requested is not None

    def request(self, action, response):
        """Accept an action if the cell is free."""
        response.success = not self.busy()
        if response.success:
            self.requested = action
            response.message = 'Accepted'
        else:
            response.message = 'The cell is busy'
        return response

    def on_start(self, _, response):
        return self.request(self.start, response)

    def on_home(self, _, response):
        return self.request(self.home, response)

    def on_cancel(self, _, response):
        response.success = self.busy()
        response.message = 'Canceling' if response.success else 'Nothing to cancel'
        self.requested = None
        if response.success:
            self.request_stop()
        return response

    def run_requested(self):
        """Run the action that the operator asked for, if there is one."""
        action, self.requested = self.requested, None
        if action is not None:
            self.stop_requested = False
            action()

    def start(self):
        """Run the job list."""
        repeat = self.get_parameter('repeat').value
        self.status = CellStatus(
            state=CellStatus.RUNNING, cycles=len(self.jobs) * repeat, message='Working through the job list')
        self.log = None
        succeeded = self.run_all()
        self.status.phase = ''
        if self.status.state == CellStatus.RUNNING:
            self.status.state = CellStatus.STOPPED if self.stop_requested else CellStatus.IDLE
            self.status.message = 'All jobs done' if succeeded else 'Some jobs failed'
            if self.stop_requested:
                self.status.message = 'Canceled'
            if self.log is None:
                self.status.message = 'The pick and place node is not running'

    def run_job(self, number, job):
        self.status.cycle = number
        self.status.object_id = job.object_id
        decision = super().run_job(number, job)
        self.status.succeeded = len(self.log.cycle_times)
        if decision == Decision.STOP:
            self.status.state = CellStatus.STOPPED
            self.status.may_hold_part = self.last_phase in (
                Feedback.GRASP, Feedback.LIFT, Feedback.PLACE)
            self.status.message = (
                'Canceled' if self.stop_requested else 'Stopped after a failure')
        return decision

    def on_feedback(self, message):
        super().on_feedback(message)
        self.status.phase = PHASES.get(message.feedback.phase, '')

    def home(self):
        """Move the arm to its home pose, planned by MoveIt."""
        self.status.state = CellStatus.HOMING
        self.status.message = 'Moving home'
        error = self.move_home()
        if error is None:
            holding = self.status.may_hold_part
            self.status.state = CellStatus.STOPPED if holding else CellStatus.IDLE
            self.status.message = 'At home'
        else:
            self.status.state = CellStatus.STOPPED
            self.status.message = error

    def move_home(self):
        """Return None on success, or the reason why it failed."""
        if not self.arm.wait_for_server(timeout_sec=5.0):
            return 'MoveIt is not running'
        goal = MoveGroup.Goal()
        goal.request.group_name = 'panda_arm'
        goal.request.num_planning_attempts = 8
        goal.request.allowed_planning_time = 5.0
        goal.request.max_velocity_scaling_factor = 0.3
        goal.request.max_acceleration_scaling_factor = 0.3
        goal.request.goal_constraints = [Constraints(joint_constraints=[
            JointConstraint(
                joint_name=f'panda_joint{number}', position=position,
                tolerance_above=0.001, tolerance_below=0.001, weight=1.0)
            for number, position in enumerate(HOME, start=1)
        ])]
        sent = self.arm.send_goal_async(goal)
        self.wait_for(sent)
        if not sent.result().accepted:
            return 'MoveIt rejected the home motion'

        self.goal_handle = sent.result()
        if self.stop_requested:
            self.goal_handle.cancel_goal_async()
        done = self.goal_handle.get_result_async()
        self.wait_for(done)
        self.goal_handle = None
        if self.stop_requested:
            return 'Canceled'
        if done.result().result.error_code.val != MoveItErrorCodes.SUCCESS:
            return 'The home motion failed'
        return None


def main():
    rclpy.init()
    node = CellOperator()
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            node.run_requested()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
