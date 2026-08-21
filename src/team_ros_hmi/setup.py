import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'team_ros_hmi'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'sounds'), glob('sounds/*.mp3')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='changmin',
    maintainer_email='changminc@gmail.com',
    description='Team ROS HMI and Audio/LED Feedback Manager Package',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'hmi_manager = team_ros_hmi.hmi_manager:main',
            'sound_player = team_ros_hmi.sound_player:main',
            "gui_interface_manager = team_ros_hmi.gui_interface_manager:main",
        ],
    },
)
