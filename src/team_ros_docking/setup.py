import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'team_ros_docking'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob(os.path.join('launch', '*launch.[pxy][yma]*'))),
        (os.path.join('share', package_name, 'config'), glob(os.path.join('config', '*'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='changmin',
    maintainer_email='changminc@gmail.com',
    description='Docking and Parking Manager package for autonomous patrol robot',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'docking_manager = team_ros_docking.docking_manager:main',
            "charging_dock_node = team_ros_docking.charging_dock_node:main",
        ],
    },
)
