"""Interactive 18-servo calibration bringup for AntDroid (ROS 2 Jazzy)."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    use_hardware = LaunchConfiguration("use_hardware")
    mock_hardware = LaunchConfiguration("mock_hardware")
    use_rosbridge = LaunchConfiguration("use_rosbridge")
    serial_port = LaunchConfiguration("serial_port")
    board_profile = LaunchConfiguration("board_profile")

    desc_share = FindPackageShare("antdroid_description")
    bringup_share = FindPackageShare("antdroid_bringup")

    params_file = PathJoinSubstitution([bringup_share, "config", "antdroid_params.yaml"])
    xacro_file = PathJoinSubstitution([desc_share, "urdf", "antdroid.urdf.xacro"])
    robot_description = ParameterValue(
        Command([FindExecutable(name="xacro"), " ", xacro_file]),
        value_type=str,
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("use_hardware", default_value="true"),
            DeclareLaunchArgument("mock_hardware", default_value="false"),
            DeclareLaunchArgument("use_rosbridge", default_value="true"),
            DeclareLaunchArgument("serial_port", default_value="/dev/antdroid_mega"),
            DeclareLaunchArgument("board_profile", default_value="antdroid_shield"),
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                name="robot_state_publisher",
                output="screen",
                parameters=[{"robot_description": robot_description}],
            ),
            Node(
                package="antdroid_hardware_bridge",
                executable="hardware_bridge_node",
                name="antdroid_hardware_bridge_node",
                condition=IfCondition(use_hardware),
                output="screen",
                parameters=[
                    params_file,
                    {
                        "mock_hardware": ParameterValue(mock_hardware, value_type=bool),
                        "serial_port": serial_port,
                        "board_profile": board_profile,
                    },
                ],
            ),
            Node(
                package="rosbridge_server",
                executable="rosbridge_websocket",
                name="rosbridge_websocket",
                condition=IfCondition(use_rosbridge),
                output="screen",
                parameters=[{"port": 9090}],
            ),
        ]
    )
