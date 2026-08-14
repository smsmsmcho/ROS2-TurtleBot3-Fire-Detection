import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'team_ros_patrol'

setup(
    name=package_name,
    version="0.0.0",
    packages=find_packages(exclude=["test"]),
    data_files=[
        ("share/ament_index/resource_index/packages", ["resource/" + package_name]),
        ("share/" + package_name, ["package.xml"]),
        # launch 파일 설치 설정
        (os.path.join("share", package_name, "launch"), glob("launch/*.launch.py")),
        # waypoints YAML 파일을 share 디렉토리로 복사하는 설정
        (os.path.join("share", package_name, "waypoints"), glob("waypoints/*.yaml")),
    ],
    install_requires=["setuptools"],
    zip_safe=True,
    maintainer="changmin",
    maintainer_email="changminc@gmail.com",
    description="TODO: Package description",
    license="TODO: License declaration",
    extras_require={
        "test": [
            "pytest",
        ],
    },
    entry_points={
        "console_scripts": [
            "patrol_manager = team_ros_patrol.patrol_manager:main",
            "patrol_task_node = team_ros_patrol.patrol_task.patrol_task_node:main",
        ],
    },
)
