from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    default_config = PathJoinSubstitution(
        [FindPackageShare("backend"), "config", "backend.yaml"]
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("config_file", default_value=default_config),
            DeclareLaunchArgument(
                "pcd_file",
                description="Absolute path of the target PCD map",
                default_value=PathJoinSubstitution(
                    [FindPackageShare("bringup"), "map", "rmuc_2027.pcd"]
                ),
            ),
            DeclareLaunchArgument(
                "cloud_topic",
                default_value="/livox/scan",
            ),
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            DeclareLaunchArgument("auto_initial_pose", default_value="false"),
            DeclareLaunchArgument(
                "map_min_z",
                # Filter out the solid STL underside slab at z=-0.06m in rmuc_2027.pcd
                default_value="0.02",
            ),
            Node(
                package="backend",
                executable="backend_node",
                name="backend_node",
                output="screen",
                parameters=[
                    LaunchConfiguration("config_file"),
                    {
                        "pcd_file": LaunchConfiguration("pcd_file"),
                        "cloud_registered_topic": LaunchConfiguration("cloud_topic"),
                        "use_sim_time": ParameterValue(
                            LaunchConfiguration("use_sim_time"), value_type=bool
                        ),
                        "auto_initial_pose": ParameterValue(
                            LaunchConfiguration("auto_initial_pose"), value_type=bool
                        ),
                        "map_min_z": ParameterValue(
                            LaunchConfiguration("map_min_z"), value_type=float
                        ),
                    },
                ],
            ),
        ]
    )
