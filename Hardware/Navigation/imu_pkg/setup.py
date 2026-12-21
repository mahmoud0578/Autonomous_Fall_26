from setuptools import find_packages, setup

package_name = 'imu_pkg'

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
    description='MCT443s MPU6050 IMU driver, 2D differential-drive EKF, and position PID controller',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'imu_node = imu_pkg.imu_node:main',
            'position_pid_node = imu_pkg.position_pid_node:main',
            'ekf_node = imu_pkg.ekf_node:main',
        ],
    },
)
