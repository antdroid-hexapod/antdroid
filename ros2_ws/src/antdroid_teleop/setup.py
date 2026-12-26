import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'antdroid_teleop'

setup(
    name=package_name,
    version='2.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='AntDroid Contributors',
    maintainer_email='miguelangelcasanova@users.noreply.github.com',
    description='Gamepad and keyboard teleoperation for AntDroid.',
    license='GPL-3.0-only',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'joy_teleop_node = antdroid_teleop.joy_teleop_node:main',
            'key_teleop_node = antdroid_teleop.key_teleop_node:main',
        ],
    },
)
