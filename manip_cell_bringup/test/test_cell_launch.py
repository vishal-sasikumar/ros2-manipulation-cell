"""Start the whole cell without windows and check that it really works.

The other tests check single pieces. This one starts Gazebo, MoveIt, our nodes
and the panel together, and lets the arm move a part.
"""

import os
from pathlib import Path
import subprocess
import time
import unittest
from urllib.request import urlopen

from ament_index_python.packages import get_package_share_directory
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseStamped
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
import launch_testing
import launch_testing.actions
from manip_cell_interfaces.action import PickPlace
import rclpy
from rclpy.action import ActionClient

# Keep this test apart from a cell that may be running on the same computer.
os.environ['ROS_DOMAIN_ID'] = '77'
os.environ['GZ_PARTITION'] = 'manip_cell_launch_test'

STARTUP_SECONDS = 120.0  # CI machines are slow and have no graphics card.
GOAL_SECONDS = 120.0


def generate_test_description():
    share = Path(get_package_share_directory('manip_cell_bringup'))
    cell = IncludeLaunchDescription(
        str(share / 'launch' / 'cell.launch.py'),
        launch_arguments={'headless': 'true', 'rviz': 'false'}.items(),
    )
    return LaunchDescription([cell, launch_testing.actions.ReadyToTest()])


def make_pose(x, y, z):
    pose = PoseStamped()
    pose.header.frame_id = 'world'
    pose.pose.position.x = x
    pose.pose.position.y = y
    pose.pose.position.z = z
    pose.pose.orientation.w = 1.0
    return pose


class TestCell(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('cell_launch_test')
        cls.heartbeat = None
        cls.subscription = cls.node.create_subscription(
            DiagnosticArray, '/diagnostics', cls.on_diagnostics, 10)

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    @classmethod
    def on_diagnostics(cls, message):
        for status in message.status:
            if status.name == 'pick_place_node: Heartbeat':
                cls.heartbeat = status.message

    def wait_until(self, condition, seconds, problem):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.1)
            if condition():
                return
        self.fail(problem)

    # unittest runs the tests in alphabetical order, so the names are numbered.

    def test_1_cell_becomes_ready(self):
        self.wait_until(
            lambda: self.heartbeat == 'Ready for goals', STARTUP_SECONDS,
            f'The node is not ready. Last heartbeat: {self.heartbeat}')

    def test_2_arm_moves_a_part(self):
        client = ActionClient(self.node, PickPlace, 'pick_place')
        self.addCleanup(client.destroy)
        self.assertTrue(client.wait_for_server(timeout_sec=10.0))
        goal = PickPlace.Goal(
            object_id='part_green',
            pick_pose=make_pose(0.5, 0.0, 0.23),
            place_pose=make_pose(0.5, 0.3, 0.23))

        sent = client.send_goal_async(goal)
        self.wait_until(sent.done, 10.0, 'No answer to the goal')
        self.assertTrue(sent.result().accepted)
        done = sent.result().get_result_async()
        self.wait_until(done.done, GOAL_SECONDS, 'The goal did not finish')

        result = done.result().result
        self.assertEqual(result.error_code, PickPlace.Result.SUCCESS, result.message)

    def test_3_panel_is_served(self):
        with urlopen('http://127.0.0.1:8000/', timeout=10.0) as page:
            self.assertIn('Manipulation cell', page.read().decode())


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):

    def test_gazebo_can_be_stopped(self):
        """Stop Gazebo, which survives when the launch system shuts down.

        ros_gz_sim starts Gazebo through a shell, and only the shell gets the stop
        signal. A Gazebo that keeps running would disturb the next test run.
        """
        answer = subprocess.run(
            ['gz', 'service', '-s', '/server_control',
             '--reqtype', 'gz.msgs.ServerControl', '--reptype', 'gz.msgs.Boolean',
             '--timeout', '5000', '--req', 'stop: true'],
            capture_output=True, text=True, timeout=30.0)
        self.assertIn('data: true', answer.stdout)
