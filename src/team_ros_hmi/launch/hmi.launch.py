import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """team_ros_hmi 패키지 Launch 설명 함수"""

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='시뮬레이션 클록 사용 여부'
    )

    declare_sound_enabled_cmd = DeclareLaunchArgument(
        'sound_enabled',
        default_value='true',
        description='사운드 출력 활성화 여부'
    )

    use_sim_time = LaunchConfiguration('use_sim_time')
    sound_enabled = LaunchConfiguration('sound_enabled')

    hmi_manager_node = Node(
        package='team_ros_hmi',
        executable='hmi_manager',
        name='hmi_manager',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'sound_enabled': sound_enabled,
        }]
    )

    sound_player_node = Node(
        package='team_ros_hmi',
        executable='sound_player',
        name='sound_player',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'enable_tts': sound_enabled,
        }]
    )

    gui_interface_manager_node = Node(
        package='team_ros_hmi',
        executable='gui_interface_manager',
        name='gui_interface_manager',
        output='screen'
    )

    ld = LaunchDescription()
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_sound_enabled_cmd)
    ld.add_action(hmi_manager_node)
    ld.add_action(sound_player_node)
    ld.add_action(gui_interface_manager_node)

    return ld
