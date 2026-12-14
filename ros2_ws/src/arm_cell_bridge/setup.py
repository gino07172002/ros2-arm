from glob import glob
import os
from setuptools import find_packages, setup

package_name = "arm_cell_bridge"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="Arm Cell Portfolio Demo",
    maintainer_email="engineer@arm-cell.local",
    description="MoveIt 2 + ros2_control workcell orchestrator and Axiom Digital Twin bridge",
    license="MIT",
    entry_points={
        "console_scripts": [
            "bridge_node = arm_cell_bridge.bridge_node:main",
        ],
    },
)
