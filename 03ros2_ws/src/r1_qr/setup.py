from setuptools import find_packages, setup

package_name = 'r1_qr'

setup(
    name=package_name,
    version='0.0.0',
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
    description='Traditional QR task-code recognition using zxing-cpp and OpenCV',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'qr_node = r1_qr.qr_node:main',
        ],
    },
)
