"""Open RViz on its own, for a simulation that is already running."""

from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    moveit_config = (
        MoveItConfigsBuilder("ur", package_name="ur_moveit_config")
        .robot_description_semantic("srdf/ur.srdf.xacro", {"name": "ur5e"})
        .to_moveit_configs()
    )
    config = PathJoinSubstitution(
        [FindPackageShare("sorting_cell_bringup"), "rviz", "sorting_cell.rviz"]
    )
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        arguments=["-d", config],
        parameters=[
            moveit_config.robot_description_semantic,
            moveit_config.robot_description_kinematics,
            moveit_config.planning_pipelines,
            moveit_config.joint_limits,
            {"use_sim_time": True},
        ],
        output="log",
    )
    return LaunchDescription([rviz])
