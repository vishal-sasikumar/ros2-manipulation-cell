"""Start the operator node, rosbridge and a web server for the panel."""

from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def text(value):
    """Keep a value that looks like a list as plain text."""
    return ParameterValue(value, value_type=str)


def generate_launch_description():
    web = PathJoinSubstitution([FindPackageShare('manip_cell_panel'), 'web'])

    cell_operator = Node(
        package='manip_cell_tasks',
        executable='cell_operator',
        output='screen',
    )

    # Only this computer can connect, and a browser can only read these topics
    # and call the three operator services. It cannot command the arm directly.
    rosbridge = Node(
        package='rosbridge_server',
        executable='rosbridge_websocket',
        parameters=[{
            'address': '127.0.0.1',
            'port': 9090,
            'topics_sub_glob': text("['/cell/status', '/diagnostics', '/joint_states']"),
            'topics_pub_glob': text('[]'),
            'services_glob': text("['/cell/start', '/cell/home', '/cell/cancel']"),
            'actions_glob': text('[]'),
        }],
    )

    web_server = ExecuteProcess(
        cmd=['python3', '-m', 'http.server', '8000',
             '--bind', '127.0.0.1', '--directory', web],
    )

    return LaunchDescription([cell_operator, rosbridge, web_server])
