"""Sort the objects on the table. Needs the simulation to be running."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    keep_running = DeclareLaunchArgument(
        "keep_running",
        default_value="false",
        description="Wait for new objects when the table is empty, instead of finishing.",
    )
    task = Node(
        package="sorting_cell_task",
        executable="task_node",
        parameters=[
            PathJoinSubstitution([FindPackageShare("sorting_cell_task"), "config", "task.yaml"]),
            {
                "use_sim_time": True,
                "keep_running": ParameterValue(
                    LaunchConfiguration("keep_running"), value_type=bool
                ),
            },
        ],
        output="screen",
    )
    return LaunchDescription([keep_running, task])
