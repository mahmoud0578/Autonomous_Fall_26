from setuptools import find_packages, setup

package_name = 'mecanum_controller_pkg'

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
    description='MCT443s differential-drive rear-wheel controller and IMU-fused wheel odometry',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'mecanum_controller_node = mecanum_controller_pkg.mecanum_controller_node:main',
            'mecanum_odometry_node = mecanum_controller_pkg.mecanum_odometry_node:main',
            'esp_serial_bridge = mecanum_controller_pkg.esp_serial_bridge_node:main',
        ],
    },
)
