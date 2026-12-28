from glob import glob
import os
from setuptools import setup

package_name = "edgeagent_bringup"

setup(
    name=package_name,
    version="0.1.0",
    packages=[package_name],
    data_files=[
        ("share/ament_index/resource_index/packages", [f"resource/{package_name}"]),
        (f"share/{package_name}", ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "worlds"), glob("worlds/*.sdf")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Luke Nguyen",
    maintainer_email="lukenguyen@ucsb.edu",
    description="Gazebo warehouse world and TurtleBot3 ROS 2 bringup for EdgeAgent-Sim.",
    license="MIT",
    entry_points={
        "console_scripts": [
            "safety_watchdog = edgeagent_bringup.safety_watchdog:main",
            "ros2_bridge_node = edgeagent_bringup.ros2_bridge_node:main",
        ],
    },
)
