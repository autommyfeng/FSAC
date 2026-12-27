from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'fsd_autonomy'

setup(
    name=package_name,
    version='0.2.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
        (os.path.join('share', package_name, 'models'), glob('models/*.pth')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Tommy',
    maintainer_email='autommyfeng@mail.scut.edu.cn',
    description='FSAC autonomous driving LiDAR perception, SLAM, planning, control, and visualization',
    license='MIT',
    entry_points={
        'console_scripts': [
            'lidar_perception_node = fsd_autonomy.lidar_perception_node:main',
            'localization_node = fsd_autonomy.localization_node:main',
            'planner_node = fsd_autonomy.planner_node:main',
            'controller_node = fsd_autonomy.controller_node:main',
            'visualizer_node = fsd_autonomy.visualizer_node:main',
        ],
    },
)
