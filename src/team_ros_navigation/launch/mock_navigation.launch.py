from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    declare_use_sim_time_cmd = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation (Gazebo) clock if true'
    )

    use_sim_time = LaunchConfiguration('use_sim_time')

    mock_nav_server_node = Node(
        package='team_ros_navigation',
        executable='mock_nav_server',
        name='mock_nav_server',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}]
    )

    log_info = LogInfo(msg=['Launching Mock Navigation Action Server'])

    ld = LaunchDescription()
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(log_info)
    ld.add_action(mock_nav_server_node)

    return ld
