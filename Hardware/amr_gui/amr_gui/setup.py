from setuptools import setup

name = 'amr_gui'
setup(
    name=name,
    version='1.0.0',
    packages=[name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + name]),
        ('share/' + name, ['package.xml']),
        ('share/' + name + '/config', ['config/gui.yaml']),
        ('share/' + name + '/launch', ['launch/gui.launch.py']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='MCT443s team',
    maintainer_email='team@example.com',
    description='Operator GUI for the MCT443s AMR project',
    license='MIT',
    entry_points={'console_scripts': [
        'gui = amr_gui.main:main',
        'fake_robot = amr_gui.fake_robot:main',
    ]},
)
