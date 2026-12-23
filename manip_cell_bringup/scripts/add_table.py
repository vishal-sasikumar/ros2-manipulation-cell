#!/usr/bin/env python3
"""Tell MoveIt about the table, using the size and pose from cell.sdf."""

from pathlib import Path
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Pose
from moveit_msgs.msg import CollisionObject, PlanningScene
from moveit_msgs.srv import ApplyPlanningScene
import rclpy
from shape_msgs.msg import SolidPrimitive


def read_table(world_file):
    """Return the table centre and size, both as [x, y, z] in metres."""
    table = ET.parse(world_file).getroot().find(".//model[@name='table']")
    centre = [float(v) for v in table.find('pose').text.split()[:3]]
    size = [float(v) for v in table.find('.//collision//size').text.split()]
    return centre, size


def make_scene(centre, size):
    """Build a planning scene update that adds the table as a box."""
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = centre
    pose.orientation.w = 1.0

    table = CollisionObject(id='table', operation=CollisionObject.ADD)
    table.header.frame_id = 'world'
    table.primitives.append(
        SolidPrimitive(type=SolidPrimitive.BOX, dimensions=size))
    table.primitive_poses.append(pose)

    scene = PlanningScene(is_diff=True)  # Add to the scene, do not replace it.
    scene.world.collision_objects.append(table)
    return scene


def main():
    share = Path(get_package_share_directory('manip_cell_bringup'))
    centre, size = read_table(share / 'worlds' / 'cell.sdf')

    rclpy.init()
    node = rclpy.create_node('add_table')
    client = node.create_client(ApplyPlanningScene, '/apply_planning_scene')
    client.wait_for_service()

    request = ApplyPlanningScene.Request(scene=make_scene(centre, size))
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future)
    if future.result().success:
        node.get_logger().info('MoveIt knows about the table')
    else:
        node.get_logger().error('MoveIt rejected the table')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
