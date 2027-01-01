from setuptools import setup

setup(
    name="r1_ui",
    version="3.2.2",
    packages=["r1_ui"],
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/r1_ui"]),
        ("share/r1_ui", ["package.xml"]),
    ],
    package_data={"r1_ui": ["static/*"]},
    zip_safe=False,
    install_requires=["setuptools"],
    maintainer="youyeetoo",
    maintainer_email="youyeetoo@r1.local",
    description="Robot console and HDMI kiosk.",
    license="Apache-2.0",
    entry_points={
        "console_scripts": ["console = r1_ui.bridge:main", "kiosk_screen = r1_ui.kiosk_screen:main"]
    },
)
