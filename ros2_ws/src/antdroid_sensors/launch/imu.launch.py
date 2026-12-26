"""Launch file for AntDroid I2C IMU node (MPU6050 / BNO055 / mock)."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description() -> LaunchDescription:
    imu_type = LaunchConfiguration('imu_type')
    i2c_bus = LaunchConfiguration('i2c_bus')
    publish_rate_hz = LaunchConfiguration('publish_rate_hz')
    mock_on_missing = LaunchConfiguration('mock_on_missing')

    return LaunchDescription([
        DeclareLaunchArgument(
            'imu_type',
            default_value='mpu6050',
            description='IMU sensor type: mpu6050, bno055, mock, or none',
        ),
        DeclareLaunchArgument(
            'i2c_bus',
            default_value='1',
            description='Linux I2C bus number (RPi 4 default is 1)',
        ),
        DeclareLaunchArgument(
            'publish_rate_hz',
            default_value='50.0',
            description='IMU publication rate in Hz',
        ),
        DeclareLaunchArgument(
            'mock_on_missing',
            default_value='true',
            description='Publish level mock IMU data if I2C bus or sensor is unavailable',
        ),
        Node(
            package='antdroid_sensors',
            executable='imu_node',
            name='antdroid_imu_node',
            output='screen',
            parameters=[{
                'imu_type': imu_type,
                'i2c_bus': ParameterValue(i2c_bus, value_type=int),
                'publish_rate_hz': ParameterValue(publish_rate_hz, value_type=float),
                'mock_on_missing': ParameterValue(mock_on_missing, value_type=bool),
                'frame_id': 'imu_link',
            }],
        ),
    ])
