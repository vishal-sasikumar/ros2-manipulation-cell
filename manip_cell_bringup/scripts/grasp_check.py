#!/usr/bin/env python3
"""Pick up the green part, check the grip, and put it back.

This uses fixed joint angles, so it only tests the gripper and the physics.
The real pick and place, planned with MoveIt, comes later.
"""

import argparse
import sys

from control_msgs.action import FollowJointTrajectory, ParallelGripperCommand
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from trajectory_msgs.msg import JointTrajectoryPoint

ARM_JOINTS = [f'panda_joint{i}' for i in range(1, 8)]
ABOVE_PART = [0.0, -0.159, 0.0, -2.192, 0.0, 2.034, 0.785]
AT_PART = [0.0, -0.009, 0.0, -2.353, 0.0, 2.345, 0.785]

# Finger positions in metres. Each finger moves half of the total gap.
OPEN = 0.035
CLOSED = 0.001  # Not 0.0: the simulated fingers jam at their exact limit.
HALF_PART_WIDTH = 0.02
TOLERANCE = 0.003


class GraspCheck(Node):

    def __init__(self):
        super().__init__('grasp_check')
        self.arm = ActionClient(
            self, FollowJointTrajectory,
            '/panda_arm_controller/follow_joint_trajectory')
        self.gripper = ActionClient(
            self, ParallelGripperCommand, '/panda_hand_controller/gripper_cmd')

    def run(self, client, goal):
        """Send a goal, wait for it to finish and return the result."""
        client.wait_for_server()
        sent = client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, sent)
        if not sent.result().accepted:
            raise RuntimeError('Goal was rejected')
        done = sent.result().get_result_async()
        rclpy.spin_until_future_complete(self, done)
        return done.result().result

    def move_arm(self, positions, seconds):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = ARM_JOINTS
        point = JointTrajectoryPoint(positions=positions)
        point.time_from_start.sec = seconds
        goal.trajectory.points.append(point)
        result = self.run(self.arm, goal)
        if result.error_code != FollowJointTrajectory.Result.SUCCESSFUL:
            raise RuntimeError(f'Arm motion failed: {result.error_string}')

    def move_fingers(self, position):
        """Move the fingers and return where they stopped."""
        goal = ParallelGripperCommand.Goal()
        goal.command.name = ['panda_finger_joint1']
        goal.command.position = [position]
        return self.run(self.gripper, goal).state.position[0]

    def try_grasp(self):
        """Return True if the part is still held after lifting it."""
        self.move_fingers(OPEN)
        self.move_arm(ABOVE_PART, 3)
        self.move_arm(AT_PART, 2)
        self.move_fingers(CLOSED)
        self.move_arm(ABOVE_PART, 2)

        # Close again: with a part in the way, the fingers cannot move further.
        finger = self.move_fingers(CLOSED)
        held = abs(finger - HALF_PART_WIDTH) < TOLERANCE

        self.move_arm(AT_PART, 2)
        self.move_fingers(OPEN)
        self.move_arm(ABOVE_PART, 2)
        self.get_logger().info(
            f"{'HELD' if held else 'MISSED'}: finger stopped at {finger * 1000:.1f} mm")
        return held


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--runs', type=int, default=1)
    runs = parser.parse_args().runs

    rclpy.init()
    node = GraspCheck()
    held = sum(node.try_grasp() for _ in range(runs))
    node.get_logger().info(f'Held the part in {held} of {runs} runs')
    node.destroy_node()
    rclpy.shutdown()
    return 0 if held == runs else 1


if __name__ == '__main__':
    sys.exit(main())
