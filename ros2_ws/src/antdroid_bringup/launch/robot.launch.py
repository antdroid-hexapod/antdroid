"""Full AntDroid robot bringup for Raspberry Pi 4 + Arduino Mega 2560 (ROS 2 Jazzy)."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    use_hardware = LaunchConfiguration("use_hardware")
    mock_hardware = LaunchConfiguration("mock_hardware")
    use_camera = LaunchConfiguration("use_camera")
    camera_type = LaunchConfiguration("camera_type")
    use_imu = LaunchConfiguration("use_imu")
    imu_type = LaunchConfiguration("imu_type")
    use_gamepad = LaunchConfiguration("use_gamepad")
    gamepad_profile = LaunchConfiguration("gamepad_profile")
    use_rosbridge = LaunchConfiguration("use_rosbridge")
    serial_port = LaunchConfiguration("serial_port")
    board_profile = LaunchConfiguration("board_profile")
    enable_imu_stabilization = LaunchConfiguration("enable_imu_stabilization")

    desc_share = FindPackageShare("antdroid_description")
    bringup_share = FindPackageShare("antdroid_bringup")
    sensors_share = FindPackageShare("antdroid_sensors")
    teleop_share = FindPackageShare("antdroid_teleop")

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
            DeclareLaunchArgument("use_camera", default_value="false"),
            DeclareLaunchArgument("camera_type", default_value="csi"),
            DeclareLaunchArgument("use_imu", default_value="false"),
            DeclareLaunchArgument("imu_type", default_value="mpu6050"),
            DeclareLaunchArgument("use_gamepad", default_value="false"),
            DeclareLaunchArgument("gamepad_profile", default_value="ps4"),
            DeclareLaunchArgument("use_rosbridge", default_value="true"),
            DeclareLaunchArgument("serial_port", default_value="/dev/antdroid_mega"),
            DeclareLaunchArgument("board_profile", default_value="antdroid_shield"),
            DeclareLaunchArgument("enable_imu_stabilization", default_value="false"),
            Node(
                package="robot_state_publisher",
                executable="robot_state_publisher",
                name="robot_state_publisher",
                output="screen",
                parameters=[{"robot_description": robot_description}],
            ),
            Node(
                package="antdroid_kinematics",
                executable="kinematics_node",
                name="antdroid_kinematics_node",
                output="screen",
                parameters=[
                    params_file,
                    {
                        "enable_imu_stabilization": ParameterValue(
                            enable_imu_stabilization, value_type=bool
                        ),
                    },
                ],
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
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution([sensors_share, "launch", "camera.launch.py"])
                ),
                condition=IfCondition(use_camera),
                launch_arguments={
                    "camera_type": camera_type,
                    "enable_stream": "true",
                }.items(),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution([sensors_share, "launch", "imu.launch.py"])
                ),
                condition=IfCondition(use_imu),
                launch_arguments={"imu_type": imu_type}.items(),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    PathJoinSubstitution([teleop_share, "launch", "joy_teleop.launch.py"])
                ),
                condition=IfCondition(use_gamepad),
                launch_arguments={"gamepad_profile": gamepad_profile}.items(),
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
