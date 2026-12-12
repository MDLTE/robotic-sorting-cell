"""Start the sorting cell in Gazebo, with MoveIt and RViz."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def share_path(package, *path):
    return PathJoinSubstitution([FindPackageShare(package), *path])


def generate_launch_description():
    # Named differently from the "gazebo_gui" and "launch_rviz" arguments of the
    # included files, which would otherwise overwrite these values.
    arguments = [
        DeclareLaunchArgument("gui", default_value="true", description="Open the Gazebo window."),
        DeclareLaunchArgument("rviz", default_value="true", description="Open RViz."),
    ]

    # Gazebo, robot model and controllers.
    simulation = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            share_path("ur_simulation_gz", "launch", "ur_sim_control.launch.py")
        ),
        launch_arguments={
            "ur_type": "ur5e",
            "description_file": share_path(
                "sorting_cell_description", "urdf", "sorting_cell.urdf.xacro"
            ),
            "world_file": share_path("sorting_cell_description", "worlds", "sorting_cell.sdf"),
            "gazebo_gui": LaunchConfiguration("gui"),
            "launch_rviz": "false",
        }.items(),
    )

    # Motion planning.
    moveit = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            share_path("ur_moveit_config", "launch", "ur_moveit.launch.py")
        ),
        launch_arguments={
            "ur_type": "ur5e",
            "use_sim_time": "true",
            "launch_rviz": LaunchConfiguration("rviz"),
        }.items(),
    )

    return LaunchDescription([*arguments, simulation, moveit])
