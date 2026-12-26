"""Launch file for AntDroid gamepad teleoperation (PS3 / PS4 / Xbox)."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description() -> LaunchDescription:
    gamepad_profile = LaunchConfiguration('gamepad_profile')
    device_id = LaunchConfiguration('device_id')

    profile_yaml = PathJoinSubstitution([
        FindPackageShare('antdroid_teleop'),
        'config',
        [gamepad_profile, '.yaml'],
    ])

    return LaunchDescription([
        DeclareLaunchArgument(
            'gamepad_profile',
            default_value='ps4',
            description='Gamepad config profile: ps3, ps4, or xbox',
        ),
        DeclareLaunchArgument(
            'device_id',
            default_value='0',
            description='Joystick device index for joy_node',
        ),
        Node(
            package='joy',
            executable='joy_node',
            name='joy_node',
            output='screen',
            parameters=[{
                'device_id': ParameterValue(device_id, value_type=int),
                'deadzone': 0.05,
                'autorepeat_rate': 20.0,
            }],
        ),
        Node(
            package='antdroid_teleop',
            executable='joy_teleop_node',
            name='antdroid_joy_teleop_node',
            output='screen',
            parameters=[profile_yaml],
        ),
    ])
