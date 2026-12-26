from setuptools import find_packages, setup

package_name = 'antdroid_hardware_bridge'

setup(
    name=package_name,
    version='2.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='AntDroid Contributors',
    maintainer_email='miguelangelcasanova@users.noreply.github.com',
    description='ROS 2 Jazzy serial hardware bridge for AntDroid Arduino Mega 2560.',
    license='GPL-3.0-only',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'hardware_bridge_node = antdroid_hardware_bridge.hardware_bridge_node:main',
        ],
    },
)
