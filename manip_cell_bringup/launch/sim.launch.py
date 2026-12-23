"""Start Gazebo, spawn the Panda and load its controllers."""

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    RegisterEventHandler,
)
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def gazebo(flags, condition):
    """Return an action that starts Gazebo with our world."""
    world = PathJoinSubstitution(
        [FindPackageShare('manip_cell_bringup'), 'worlds', 'cell.sdf'])
    return IncludeLaunchDescription(
        PathJoinSubstitution(
            [FindPackageShare('ros_gz_sim'), 'launch', 'gz_sim.launch.py']),
        launch_arguments={
            'gz_args': [flags, ' ', world],
            'on_exit_shutdown': 'true',
        }.items(),
        condition=condition,
    )


def generate_launch_description():
    headless = LaunchConfiguration('headless')

    urdf_file = PathJoinSubstitution(
        [FindPackageShare('manip_cell_bringup'), 'urdf', 'panda_cell.urdf.xacro'])
    robot_description = ParameterValue(Command(['xacro ', urdf_file]), value_type=str)

    # Publishes the robot model and its TF frames.
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
    )

    # Copies Gazebo's clock into ROS, so every node uses simulation time.
    clock_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'],
    )

    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-topic', 'robot_description', '-name', 'panda'],
    )

    load_controllers = Node(
        package='controller_manager',
        executable='spawner',
        arguments=[
            'joint_state_broadcaster',
            'panda_arm_controller',
            'panda_hand_controller',
        ],
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'headless', default_value='false',
            description='Run Gazebo without a window'),
        gazebo('-r', UnlessCondition(headless)),
        gazebo('-r -s', IfCondition(headless)),
        robot_state_publisher,
        clock_bridge,
        spawn_robot,
        # The controller manager only exists once the robot is in Gazebo.
        RegisterEventHandler(
            OnProcessExit(target_action=spawn_robot, on_exit=[load_controllers])),
    ])
