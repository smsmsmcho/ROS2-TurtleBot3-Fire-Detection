import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_team_ros_docking = get_package_share_directory('team_ros_docking')
    default_config_file = os.path.join(pkg_team_ros_docking, 'config', 'docking_config.yaml')

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='시뮬레이션(Gazebo) 클록 사용 여부'
    )

    declare_config_file_cmd = DeclareLaunchArgument(
        'docking_config',
        default_value=default_config_file,
        description='도킹 설정 (docking_config.yaml) 파일 경로'
    )

    use_sim_time = LaunchConfiguration('use_sim_time')
    docking_config = LaunchConfiguration('docking_config')

    docking_node = Node(
        package='team_ros_docking',
        executable='docking_manager',
        name='docking_manager',
        output='screen',
        parameters=[
            docking_config,
            {'use_sim_time': use_sim_time}
        ]
    )

    ld = LaunchDescription()
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_config_file_cmd)
    ld.add_action(docking_node)

    return ld
