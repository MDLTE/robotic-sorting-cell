"""Open RViz on its own, for a simulation that is already running."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    srdf = Path(get_package_share_directory("sorting_cell_moveit_config"), "srdf")
    moveit_config = (
        MoveItConfigsBuilder("ur", package_name="ur_moveit_config")
        .robot_description_semantic(srdf / "sorting_cell.srdf.xacro")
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
