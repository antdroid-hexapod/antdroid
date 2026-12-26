from glob import glob
import os
from setuptools import find_packages, setup

package_name = "antdroid_bringup"

setup(
    name=package_name,
    version="2.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="AntDroid Contributors",
    maintainer_email="miguelangelcasanova@users.noreply.github.com",
    description="Centralized configuration and ROS 2 Jazzy launch files for AntDroid.",
    license="GPL-2.0-or-later",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [],
    },
)
