"""Launch file for AntDroid camera (CSI via camera_ros or USB via v4l2_camera) + MJPEG stream."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    camera_type = LaunchConfiguration('camera_type')
    enable_stream = LaunchConfiguration('enable_stream')
    stream_port = LaunchConfiguration('stream_port')
    width = LaunchConfiguration('width')
    height = LaunchConfiguration('height')
    video_device = LaunchConfiguration('video_device')

    is_csi = PythonExpression(["'", camera_type, "' == 'csi'"])
    is_usb = PythonExpression(["'", camera_type, "' == 'usb'"])

    return LaunchDescription([
        DeclareLaunchArgument(
            'camera_type',
            default_value='usb',
            description='Camera backend: csi (camera_ros) or usb (v4l2_camera)',
        ),
        DeclareLaunchArgument(
            'enable_stream',
            default_value='true',
            description='Start web_video_server MJPEG stream',
        ),
        DeclareLaunchArgument(
            'stream_port',
            default_value='8080',
            description='HTTP port for web_video_server',
        ),
        DeclareLaunchArgument(
            'width',
            default_value='640',
            description='Image width in pixels',
        ),
        DeclareLaunchArgument(
            'height',
            default_value='480',
            description='Image height in pixels',
        ),
        DeclareLaunchArgument(
            'video_device',
            default_value='/dev/video0',
            description='V4L2 device path for USB cameras',
        ),
        Node(
            package='camera_ros',
            executable='camera_node',
            name='camera_node',
            output='screen',
            condition=IfCondition(is_csi),
            parameters=[{
                'width': ParameterValue(width, value_type=int),
                'height': ParameterValue(height, value_type=int),
                'role': 'video',
            }],
            remappings=[
                ('~/image_raw', '/camera/image_raw'),
                ('~/camera_info', '/camera/camera_info'),
            ],
        ),
        Node(
            package='v4l2_camera',
            executable='v4l2_camera_node',
            name='v4l2_camera_node',
            output='screen',
            condition=IfCondition(is_usb),
            parameters=[{
                'video_device': video_device,
                'image_size': [
                    ParameterValue(width, value_type=int),
                    ParameterValue(height, value_type=int),
                ],
                'camera_frame_id': 'camera_link',
            }],
            remappings=[
                ('image_raw', '/camera/image_raw'),
                ('camera_info', '/camera/camera_info'),
            ],
        ),
        Node(
            package='web_video_server',
            executable='web_video_server',
            name='web_video_server',
            output='screen',
            condition=IfCondition(enable_stream),
            parameters=[{
                'port': ParameterValue(stream_port, value_type=int),
            }],
        ),
    ])
