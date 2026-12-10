import os
from glob import glob

from setuptools import find_packages, setup

package_name = "rl_supervisor"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        (os.path.join("share", package_name), ["package.xml"]),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="pran",
    maintainer_email="pranavupadhyay1202@gmail.com",
    description="Hands a goal to the RL policy, falls back to Nav2, and stops when both fail.",
    license="MIT",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "rl_supervisor_node = rl_supervisor.rl_supervisor_node:main",
        ],
    },
)
