"""Check that the robot model and the controller config agree."""

from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import pytest
import xacro
import yaml

SHARE = Path(get_package_share_directory('manip_cell_bringup'))


@pytest.fixture(scope='module')
def robot():
    xml = xacro.process_file(str(SHARE / 'urdf' / 'panda_cell.urdf.xacro')).toxml()
    return ET.fromstring(xml)


@pytest.fixture(scope='module')
def arm_joints():
    config = yaml.safe_load((SHARE / 'config' / 'controllers.yaml').read_text())
    return config['panda_arm_controller']['ros__parameters']['joints']


def test_arm_is_fixed_to_world(robot):
    joint = robot.find("joint[@name='world_to_base']")
    assert joint.get('type') == 'fixed'
    assert joint.find('parent').get('link') == 'world'


def test_controller_joints_accept_position_commands(robot, arm_joints):
    assert len(arm_joints) == 7
    for name in arm_joints:
        joint = robot.find(f"ros2_control/joint[@name='{name}']")
        assert joint is not None, f'{name} is missing from ros2_control'
        assert joint.find("command_interface[@name='position']") is not None


def test_start_pose_is_inside_joint_limits(robot, arm_joints):
    for name in arm_joints:
        start = float(robot.find(
            f"ros2_control/joint[@name='{name}']/state_interface/param").text)
        limit = robot.find(f"joint[@name='{name}']/limit")
        assert float(limit.get('lower')) < start < float(limit.get('upper')), name
