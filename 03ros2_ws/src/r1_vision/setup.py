from glob import glob

from setuptools import setup

package_name = 'r1_vision'

setup(
    name=package_name,
    version='0.1.0',
    # ★ features 是子包，必须一起声明，否则 colcon 拷贝安装时不会带上它，
    #   板上 import r1_vision.features 会直接 ModuleNotFoundError。
    packages=[package_name, package_name + '.features'],
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # 颜色标定样例（现场标定后可替换）
        ('share/' + package_name + '/config', glob('config/*.json')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='youyeetoo',
    maintainer_email='youyeetoo@r1.local',
    description='R1 六色物料视觉识别（纯识别，无机械臂/串口）',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'vision_node = r1_vision.vision_node:main',
        ],
    },
)
