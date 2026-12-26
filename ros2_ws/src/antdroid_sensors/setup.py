import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'antdroid_sensors'

setup(
    name=package_name,
    version='2.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='AntDroid Contributors',
    maintainer_email='miguelangelcasanova@users.noreply.github.com',
    description='IMU and camera launch/driver package for AntDroid ROS 2 Jazzy.',
    license='GPL-3.0-only',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'imu_node = antdroid_sensors.imu_node:main',
        ],
    },
)
