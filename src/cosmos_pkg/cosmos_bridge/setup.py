import os
from glob import glob

from setuptools import find_packages, setup

package_name = "cosmos_bridge"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="pran",
    maintainer_email="upadhyp1@uci.edu",
    description="ROS adapter for the Cosmos3-Edge reasoner: text target in, map goal out",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "cosmos_bridge_node = cosmos_bridge.cosmos_bridge_node:main",
            "send_goal = cosmos_bridge.send_goal:main",
            "send_goal_image = cosmos_bridge.send_goal:main_image",
        ],
    },
)
