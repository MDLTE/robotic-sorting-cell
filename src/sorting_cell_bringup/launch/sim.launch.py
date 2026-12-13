"""Start the sorting cell in Gazebo, with MoveIt and RViz."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, SetEnvironmentVariable
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def share_path(package, *path):
    return PathJoinSubstitution([FindPackageShare(package), *path])


def generate_launch_description():
    # Named differently from the "gazebo_gui" and "launch_rviz" arguments of the
    # included files, which would otherwise overwrite these values.
    arguments = [
        DeclareLaunchArgument("gui", default_value="true", description="Open the Gazebo window."),
        DeclareLaunchArgument("rviz", default_value="true", description="Open RViz."),
        DeclareLaunchArgument(
            "suction_failure_rate",
            default_value="0.0",
            description="Share of grasps that fail on purpose, from 0 to 1.",
        ),
    ]

    # Read by the robot model. The launch file that expands it does not accept
    # extra arguments.
    failure_rate = SetEnvironmentVariable(
        "SUCTION_FAILURE_RATE", LaunchConfiguration("suction_failure_rate")
    )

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

    moveit = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            share_path("sorting_cell_moveit_config", "launch", "move_group.launch.py")
        )
    )

    # Our own RViz layout, which adds the camera and the detected objects.
    rviz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            share_path("sorting_cell_bringup", "launch", "rviz.launch.py")
        ),
        condition=IfCondition(LaunchConfiguration("rviz")),
    )

    # Camera and suction topics, plus the services to add and remove objects.
    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="cell_bridge",
        parameters=[
            {
                "config_file": share_path("sorting_cell_bringup", "config", "bridge.yaml"),
                "use_sim_time": True,
            }
        ],
        output="screen",
    )

    # Gazebo labels the point cloud with the optical frame, but its points are in
    # camera_link (x forward). The override applies to every topic of a bridge,
    # so the cloud needs its own.
    cloud_bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        name="cloud_bridge",
        arguments=["/camera/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked"],
        parameters=[{"override_frame_id": "camera_link", "use_sim_time": True}],
        output="screen",
    )

    perception = Node(
        package="sorting_cell_perception",
        executable="perception_node",
        name="perception_node",
        parameters=[
            share_path("sorting_cell_perception", "config", "perception.yaml"),
            {"use_sim_time": True},
        ],
        output="screen",
    )

    return LaunchDescription(
        [*arguments, failure_rate, simulation, moveit, rviz, bridge, cloud_bridge, perception]
    )
