"""Send the jobs in a list to the pick and place node, one after another."""

from datetime import datetime
from pathlib import Path
import sys

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from manip_cell_interfaces.action import PickPlace
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions

from manip_cell_tasks.cycle_log import CycleLog
from manip_cell_tasks.decisions import decide, Decision
from manip_cell_tasks.jobs import load_jobs


def make_pose(position):
    """Return an upright pose at [x, y, z] in the world frame."""
    pose = PoseStamped()
    pose.header.frame_id = 'world'
    pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = position
    pose.pose.orientation.w = 1.0
    return pose


class TaskManager(Node):

    def __init__(self, **node_options):
        super().__init__('task_manager', **node_options)
        share = Path(get_package_share_directory('manip_cell_tasks'))
        default_jobs = share / 'config' / 'jobs.yaml'
        self.declare_parameter('jobs_file', str(default_jobs))
        self.declare_parameter('log_file', '')
        self.declare_parameter('repeat', 1)
        self.declare_parameter('max_attempts', 3)

        self.jobs = load_jobs(self.get_parameter('jobs_file').value)
        self.log = None
        self.max_attempts = self.get_parameter('max_attempts').value
        self.client = ActionClient(self, PickPlace, 'pick_place')
        self.goal_handle = None
        self.last_phase = None
        self.stop_requested = False

    def make_log_path(self):
        """Return the log_file parameter, or a new file name for this run."""
        name = f'~/manip_logs/cycles_{datetime.now():%Y%m%d_%H%M%S}.csv'
        return self.get_parameter('log_file').value or name

    def run_all(self):
        """Run the job list. Return True if every cycle succeeded."""
        if not self.client.wait_for_server(timeout_sec=30.0):
            self.get_logger().error('The pick and place node is not running')
            return False

        self.stop_requested = False
        self.log = CycleLog(self.make_log_path())
        cycles = self.jobs * self.get_parameter('repeat').value
        started = 0
        for number, job in enumerate(cycles, start=1):
            if self.stop_requested:
                break
            started = number
            self.get_logger().info(f'Cycle {number} of {len(cycles)}: {job.object_id}')
            if self.run_job(number, job) == Decision.STOP:
                self.get_logger().error('Stopped. Check the cell before starting again')
                break

        self.get_logger().info(self.log.summary(started))
        self.get_logger().info(f'Log: {self.log.path}')
        return len(self.log.cycle_times) == len(cycles)

    def run_job(self, number, job):
        """Try one job until it succeeds or the decision is to give up."""
        attempt = 1
        while True:
            result = self.send(job)
            if result is None:
                self.get_logger().error('Goal rejected: the node is busy or not active')
                return Decision.STOP

            decision = decide(
                result.error_code, self.last_phase, attempt, self.max_attempts)
            self.log.add(number, job, attempt, result, decision)
            if decision == Decision.NEXT:
                self.get_logger().info(f'Done in {result.cycle_time_s:.1f} s')
            else:
                self.get_logger().warning(
                    f'Attempt {attempt} failed: {result.message} -> {decision.value}')
            if decision != Decision.RETRY:
                return decision
            attempt += 1

    def send(self, job):
        """Send one goal and wait. Return the result, or None if it was rejected."""
        goal = PickPlace.Goal(
            object_id=job.object_id,
            pick_pose=make_pose(job.pick),
            place_pose=make_pose(job.place),
        )
        self.last_phase = None
        sent = self.client.send_goal_async(goal, feedback_callback=self.on_feedback)
        self.wait_for(sent)
        if not sent.result().accepted:
            return None

        self.goal_handle = sent.result()
        if self.stop_requested:  # Canceled before the node accepted the goal.
            self.goal_handle.cancel_goal_async()
        done = self.goal_handle.get_result_async()
        self.wait_for(done)
        self.goal_handle = None
        return done.result().result

    def wait_for(self, future):
        """Wait in short steps, so that Ctrl+C is noticed while the arm moves."""
        while not future.done():
            rclpy.spin_once(self, timeout_sec=0.1)

    def on_feedback(self, message):
        self.last_phase = message.feedback.phase

    def request_stop(self):
        """Cancel the running goal and the rest of the list, without waiting."""
        self.stop_requested = True
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()

    def cancel(self):
        """Stop the arm if a goal is running."""
        if self.goal_handle is not None:
            canceled = self.goal_handle.cancel_goal_async()
            rclpy.spin_until_future_complete(self, canceled, timeout_sec=5.0)


def main():
    # Handle Ctrl+C ourselves, so that ROS still works while we cancel the goal.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    try:
        node = TaskManager()
    except (OSError, ValueError) as error:
        print(f'Cannot start the task manager: {error}', file=sys.stderr)
        rclpy.shutdown()
        return 1

    succeeded = False
    try:
        succeeded = node.run_all()
    except KeyboardInterrupt:
        node.get_logger().warning('Ctrl+C: canceling the running goal')
        node.cancel()
    node.destroy_node()
    rclpy.shutdown()
    return 0 if succeeded else 1


if __name__ == '__main__':
    sys.exit(main())
