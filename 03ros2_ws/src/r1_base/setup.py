from glob import glob

from setuptools import find_packages, setup

package_name = "r1_base"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
    ],
    install_requires=["setuptools", "pyserial"],
    zip_safe=True,
    maintainer="youyeetoo",
    maintainer_email="youyeetoo@r1.local",
    description="R1 ROS2 base bridge for the 02Lower UART protocol and OPS pose",
    license="Apache-2.0",
    extras_require={"test": ["pytest"]},
    entry_points={
        "console_scripts": [
            "base_node = r1_base.base_node:main",
            "odom_replay = r1_base.odom_replay_node:main",
        ],
    },
)
