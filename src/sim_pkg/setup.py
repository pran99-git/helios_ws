import os
from glob import glob

from setuptools import find_packages, setup

package_name = "sim_pkg"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        (os.path.join("share", package_name, "config"), glob("config/*.yaml")),
        (os.path.join("share", package_name, "urdf"), glob("urdf/*.xacro")),
        # Worlds keep their folder layout: small_house/ carries its own models.
        *[
            (
                os.path.join("share", package_name, root),
                [os.path.join(root, f) for f in files],
            )
            for root, _, files in os.walk("worlds")
            if files
        ],
        (os.path.join("share", package_name, "maps"), glob("maps/*")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="pran",
    maintainer_email="upadhyp1@uci.edu",
    description="Gazebo simulation of the Helios rover's hardware layer",
    license="Apache-2.0",
    tests_require=["pytest"],
    entry_points={
        "console_scripts": [
            "sim_driver_node = sim_pkg.sim_driver_node:main",
            "vio_sim_node = sim_pkg.vio_sim_node:main",
            "world_to_map = sim_pkg.world_map:main",
        ],
    },
)
