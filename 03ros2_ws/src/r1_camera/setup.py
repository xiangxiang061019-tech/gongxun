from setuptools import find_packages, setup

package_name = 'r1_camera'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='youyeetoo',
    maintainer_email='youyeetoo@r1.local',
    description='R1 相机所有者节点：独占两路 MJPEG 相机，发布 CompressedImage 与 CameraStatus',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'camera_node = r1_camera.camera_node:main',
        ],
    },
)
