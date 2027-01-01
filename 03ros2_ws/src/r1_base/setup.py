from setuptools import setup

setup(
    name="r1_base",
    version="3.2.2",
    packages=["r1_base"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/r1_base"]),
        (
            "share/r1_base",
            ["package.xml", "../../../protocol_v2.json", "../../../r1_proto_v2.json"],
        ),
    ],
    zip_safe=False,
    install_requires=["setuptools", "pyserial"],
    maintainer="youyeetoo",
    maintainer_email="youyeetoo@r1.local",
    description="R1-LINK v2 driver and typed service endpoints.",
    license="Apache-2.0",
)
