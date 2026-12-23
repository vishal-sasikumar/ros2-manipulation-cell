"""Check the Gazebo world: the parts sit on the table and fit the gripper."""

from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
import pytest

WORLD = Path(get_package_share_directory('manip_cell_bringup')) / 'worlds' / 'cell.sdf'
PARTS = ['part_red', 'part_green', 'part_blue']
MAX_GRIPPER_GAP = 0.08  # metres, both Panda fingers fully open


def box(name):
    """Return the centre and size of a box model in the world."""
    model = ET.parse(WORLD).getroot().find(f".//model[@name='{name}']")
    centre = [float(v) for v in model.find('pose').text.split()[:3]]
    size = [float(v) for v in model.find('.//collision//size').text.split()]
    return centre, size


@pytest.mark.parametrize('name', PARTS)
def test_part_rests_on_table(name):
    table_centre, table_size = box('table')
    centre, size = box(name)

    table_top = table_centre[2] + table_size[2] / 2
    assert centre[2] - size[2] / 2 == pytest.approx(table_top)
    for axis in (0, 1):
        reach = abs(centre[axis] - table_centre[axis]) + size[axis] / 2
        assert reach <= table_size[axis] / 2, 'part hangs over the edge'


@pytest.mark.parametrize('name', PARTS)
def test_part_fits_in_gripper(name):
    _, size = box(name)
    assert size[1] < MAX_GRIPPER_GAP
