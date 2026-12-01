from glob import glob
import os
from setuptools import find_packages, setup

package_name = "armothy_bringup"

setup(
    name=package_name,
    version="0.2.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "urdf"), glob("urdf/*")),
        (os.path.join("share", package_name, "config"), glob("config/*")),
        (os.path.join("share", package_name, "launch"), glob("launch/*.py")),
        (os.path.join("share", package_name, "rviz"), glob("rviz/*")),
        (os.path.join("share", package_name, "sim"), glob("sim/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Ryan O'Boyle",
    maintainer_email="ryan@layerdynamics.local",
    description="ROS 2 description, ros2_control, Gazebo/MuJoCo simulation, and ESP32 v2 bridge for Armothy.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "esp32_ros_node = armothy_bringup.esp32_ros_node:main",
        ],
    },
)
