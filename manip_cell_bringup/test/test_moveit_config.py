"""Check that MoveIt and ros2_control describe the same arm."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
import yaml

BRINGUP = Path(get_package_share_directory('manip_cell_bringup'))
PANDA_MOVEIT = Path(
    get_package_share_directory('moveit_resources_panda_moveit_config'))


def test_moveit_uses_our_arm_controller():
    ours = yaml.safe_load((BRINGUP / 'config' / 'controllers.yaml').read_text())
    moveit = yaml.safe_load(
        (PANDA_MOVEIT / 'config' / 'moveit_controllers.yaml').read_text())
    manager = moveit['moveit_simple_controller_manager']

    assert manager['controller_names'] == ['panda_arm_controller']
    assert (manager['panda_arm_controller']['joints']
            == ours['panda_arm_controller']['ros__parameters']['joints'])
