"""Start the simulated arm together with MoveIt and RViz."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    bringup = Path(get_package_share_directory('manip_cell_bringup'))
    skills = Path(get_package_share_directory('manip_cell_skills'))
    panda_moveit = Path(
        get_package_share_directory('moveit_resources_panda_moveit_config'))

    # Our robot model, plus the MoveIt settings that ship with the Panda.
    moveit_config = (
        MoveItConfigsBuilder('moveit_resources_panda')
        .robot_description(file_path=str(bringup / 'urdf' / 'panda_cell.urdf.xacro'))
        .robot_description_semantic(file_path='config/panda.srdf')
        .trajectory_execution(file_path='config/moveit_controllers.yaml')
        .planning_pipelines(pipelines=['ompl'])
        .to_moveit_configs()
    )

    simulation = IncludeLaunchDescription(
        str(bringup / 'launch' / 'sim.launch.py'),
        launch_arguments={'headless': LaunchConfiguration('headless')}.items(),
    )

    # Plans collision-free paths and sends them to panda_arm_controller.
    move_group = Node(
        package='moveit_ros_move_group',
        executable='move_group',
        output='screen',
        parameters=[moveit_config.to_dict(), {'use_sim_time': True}],
    )

    # MoveIt cannot see Gazebo, so we tell it where the table is.
    add_table = Node(
        package='manip_cell_bringup',
        executable='add_table.py',
        output='screen',
    )

    # Our C++ node. It configures and activates itself once MoveIt is up.
    pick_place = Node(
        package='manip_cell_skills',
        executable='pick_place_node',
        output='screen',
        parameters=[
            str(skills / 'config' / 'pick_place.yaml'),
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            {'use_sim_time': True, 'autostart': True},
        ],
    )

    rviz = Node(
        package='rviz2',
        executable='rviz2',
        arguments=['-d', str(panda_moveit / 'launch' / 'moveit.rviz')],
        parameters=[
            moveit_config.robot_description,
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            moveit_config.planning_pipelines,
            moveit_config.joint_limits,
            {'use_sim_time': True},
        ],
        condition=IfCondition(LaunchConfiguration('rviz')),
    )

    panel = IncludeLaunchDescription(
        str(Path(get_package_share_directory('manip_cell_panel'))
            / 'launch' / 'panel.launch.py'),
        condition=IfCondition(LaunchConfiguration('panel')),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            'panel', default_value='true',
            description='Start the web operator panel'),
        DeclareLaunchArgument(
            'headless', default_value='false',
            description='Run Gazebo without a window'),
        DeclareLaunchArgument(
            'rviz', default_value='true',
            description='Open RViz'),
        simulation,
        move_group,
        add_table,
        pick_place,
        panel,
        rviz,
    ])
