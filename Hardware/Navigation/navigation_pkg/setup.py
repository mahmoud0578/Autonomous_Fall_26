import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'navigation_pkg'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='autonomus',
    maintainer_email='autonomus@raspberrypi.local',
    description='MCT443s Task 1 PID lane following, Task 2 sensor-triggered obstacle avoidance, and launch files',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'line_follower = navigation_pkg.line_follower:main',
            'obstacle_avoid_node = navigation_pkg.obstacle_avoid_node:main',
        ],
    },
)
