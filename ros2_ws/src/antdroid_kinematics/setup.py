from glob import glob
import os
from setuptools import find_packages, setup

package_name = "antdroid_kinematics"

setup(
    name=package_name,
    version="2.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="AntDroid Contributors",
    maintainer_email="miguelangelcasanova@users.noreply.github.com",
    description="Analytical 3-DOF IK/FK, gait engine, and body balance controller for the AntDroid hexapod.",
    license="GPL-2.0-or-later",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "kinematics_node = antdroid_kinematics.kinematics_node:main",
        ],
    },
)
