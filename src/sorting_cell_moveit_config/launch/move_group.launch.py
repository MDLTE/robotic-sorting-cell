"""Start MoveIt for the robot published in /robot_description."""

from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def generate_launch_description():
    # The UR configuration with our own SRDF, which knows the gripper.
    srdf = Path(get_package_share_directory("sorting_cell_moveit_config"), "srdf")
    moveit_config = (
        MoveItConfigsBuilder("ur", package_name="ur_moveit_config")
        .robot_description_semantic(srdf / "sorting_cell.srdf.xacro")
        .to_moveit_configs()
    )

    wait_for_robot = Node(package="ur_robot_driver", executable="wait_for_robot_description")
    move_group = Node(
        package="moveit_ros_move_group",
        executable="move_group",
        output="screen",
        parameters=[
            moveit_config.to_dict(),
            {"use_sim_time": True, "publish_robot_description_semantic": True},
        ],
    )
    return LaunchDescription(
        [
            wait_for_robot,
            RegisterEventHandler(
                OnProcessExit(target_action=wait_for_robot, on_exit=[move_group])
            ),
        ]
    )
