from glob import glob

from setuptools import find_packages, setup

package_name = "r1_navigation"

setup(
    name=package_name,
    version="0.1.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        ("share/" + package_name + "/launch", glob("launch/*.py")),
        ("share/" + package_name + "/config", glob("config/*.yaml")),
        ("share/" + package_name + "/config", ["config/omni_5mm.json"]),
        ("share/" + package_name + "/maps", glob("maps/*")),
        (
            "share/" + package_name + "/behavior_trees",
            glob("behavior_trees/*.xml"),
        ),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="youyeetoo",
    maintainer_email="youyeetoo@r1.local",
    description="Nav2, costmaps and startup obstacle capture",
    license="Apache-2.0",
    extras_require={"test": ["pytest"]},
    entry_points={
        "console_scripts": [
            "bench_shadow_obstacle = r1_navigation.bench_shadow_obstacle:main",
            "startup_obstacle_node = r1_navigation.startup_obstacle_node:main",
        ],
    },
)
