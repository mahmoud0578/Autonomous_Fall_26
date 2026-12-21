from setuptools import find_packages, setup

package_name = 'camera_pkg'

setup(
    name=package_name,
    version='1.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='autonomus',
    maintainer_email='autonomus@raspberrypi.local',
    description='MCT443s camera publisher and camera-based black-tape lane detection',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'camera_publisher = camera_pkg.camera_publisher_node:main',
            'lane_detection_node = camera_pkg.lane_detection_node:main',
        ],
    },
)
