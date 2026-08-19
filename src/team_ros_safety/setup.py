import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'team_ros_safety'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='changmin',
    maintainer_email='changminc@gmail.com',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'arduino_sensor_node = team_ros_safety.arduino_sensor_node:main',
            'environment_safety_monitor = team_ros_safety.environment_safety_monitor:main',
            "network_safety_monitor = team_ros_safety.network_safety_monitor:main",
            "web_heartbeat_publisher = team_ros_safety.web_heartbeat_publisher:main",
            "network_controller = team_ros_safety.network_controller:main",
        ],
    },
)
