import platform
from setuptools import Extension, setup

flags = ["-O3", "-std=c11"]
if platform.machine().lower() in ("arm64", "aarch64"):
    flags.append("-march=armv8-a+simd")
kernels = Extension(
    "r1_mission._field",
    sources=[
        "r1_mission/field_kernel.c",
        "r1_mission/elastic.c",
        "r1_mission/reach.c",
        "r1_mission/jerk.c",
    ],
    extra_compile_args=flags,
    libraries=["m"],
)

setup(
    name="r1_mission",
    version="3.2.2",
    packages=["r1_mission"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/r1_mission"]),
        ("share/r1_mission", ["package.xml"]),
        ("share/r1_mission/config", ["config/competition_field.json"]),
        ("share/r1_mission/launch", ["launch/core.launch.py"]),
    ],
    ext_modules=[kernels],
    zip_safe=False,
    install_requires=["setuptools"],
    maintainer="youyeetoo",
    maintainer_email="youyeetoo@r1.local",
    description="Analytical planning, manipulation, commissioning and competition.",
    license="Apache-2.0",
    entry_points={"console_scripts": ["core = r1_mission.core:main"]},
)
