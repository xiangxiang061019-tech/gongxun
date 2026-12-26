from glob import glob
import os

from setuptools import find_packages, setup

package_name = "r1_ui"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/r1_ui/static/legacy", glob("r1_ui/static/legacy/*")),
        (
            "share/ament_index/resource_index/packages",
            ["resource/" + package_name],
        ),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        (
            "share/" + package_name + "/static",
            [p for p in glob("r1_ui/static/*") if os.path.isfile(p)],
        ),
    ],
    install_requires=["setuptools", "PyYAML"],
    zip_safe=True,
    maintainer="youyeetoo",
    maintainer_email="youyeetoo@r1.local",
    description="ROS2 mission, navigation, debug and vision web UI for R1",
    license="Apache-2.0",
    entry_points={
        "console_scripts": [
            "ui_bridge = r1_ui.bridge_node:main",
        ]
    },
)
