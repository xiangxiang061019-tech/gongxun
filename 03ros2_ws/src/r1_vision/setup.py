import platform
from setuptools import Extension, setup

flags = ["-O3", "-std=c11", "-fno-math-errno", "-ffp-contract=off"]
if platform.machine().lower() in ("arm64", "aarch64"):
    flags.append("-march=armv8-a+simd")
kernels = Extension(
    "r1_vision._vision",
    sources=[
        "r1_vision/cap_fit.c",
        "r1_vision/frst_bins.c",
        "r1_vision/top_motion_kernel.c",
        "r1_vision/lab_lut_kernel.c",
        "r1_vision/jpeg_window.c",
    ],
    extra_compile_args=flags,
    libraries=["m", "jpeg"],
)

setup(
    name="r1_vision",
    version="3.2.2",
    packages=["r1_vision"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/r1_vision"]),
        ("share/r1_vision", ["package.xml"]),
    ],
    ext_modules=[kernels],
    zip_safe=False,
    install_requires=["setuptools", "zxing-cpp"],
    maintainer="youyeetoo",
    maintainer_email="youyeetoo@r1.local",
    description="Camera acquisition and calibrated perception.",
    license="Apache-2.0",
)
