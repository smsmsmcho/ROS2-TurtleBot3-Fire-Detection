import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg_team_ros_navigation = get_package_share_directory('team_ros_navigation')
    default_map_file = os.path.join(pkg_team_ros_navigation, 'config', 'mod_project_map.yaml')

    # 실행 인자(Launch Arguments) 선언
    declare_use_sim_time_cmd = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='시뮬레이션(Gazebo) 클록 사용 여부'
    )

    declare_use_mock_cmd = DeclareLaunchArgument(
        'use_mock',
        default_value='false',
        description='실제 Nav2 대신 mock_nav_server 실행 여부 (기본값: false - 실제 주행)'
    )

    declare_travel_time_cmd = DeclareLaunchArgument(
        'travel_time',
        default_value='10.0',
        description='가상 내비게이션 목표 지점 이동 소요 시간 (초 단위)'
    )

    declare_map_yaml_cmd = DeclareLaunchArgument(
        'map',
        default_value=default_map_file,
        description='로딩할 지도(Map) YAML 파일의 전체 경로'
    )

    declare_autostart_cmd = DeclareLaunchArgument(
        'autostart',
        default_value='true',
        description='Nav2 스택 자동 시작 여부'
    )

    # Launch Configurations
    use_sim_time = LaunchConfiguration('use_sim_time')
    use_mock = LaunchConfiguration('use_mock')
    travel_time = LaunchConfiguration('travel_time')
    map_yaml = LaunchConfiguration('map')
    autostart = LaunchConfiguration('autostart')

    # 가짜 내비게이션 서버 노드 (use_mock이 true일 때 실행)
    mock_nav_server_node = Node(
        condition=IfCondition(use_mock),
        package='team_ros_navigation',
        executable='mock_nav_server',
        name='mock_nav_server',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'travel_time': travel_time,
        }]
    )

    # 실제 내비게이션 관리 노드 (use_mock이 false일 때 실행)
    navigation_manager_node = Node(
        condition=UnlessCondition(use_mock),
        package='team_ros_navigation',
        executable='navigation_manager',
        name='navigation_manager',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'autostart': autostart,
            'map': map_yaml,
        }]
    )

    # 실제 Nav2 Bringup Launch (use_mock이 false일 때 nav2_bringup 연동)
    # params_file 인자를 전달하지 않으면 nav2_bringup 내부 기본 공식 파라미터가 자동으로 적용됩니다.
    nav2_stack_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([FindPackageShare('nav2_bringup'), 'launch', 'bringup_launch.py'])
        ]),
        condition=UnlessCondition(use_mock),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'autostart': autostart,
            'map': map_yaml,
        }.items()
    )

    log_start = LogInfo(msg=['team_ros_navigation 실행 (use_mock: ', use_mock, ', map: ', map_yaml, ')'])

    ld = LaunchDescription()
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_use_mock_cmd)
    ld.add_action(declare_travel_time_cmd)
    ld.add_action(declare_map_yaml_cmd)
    ld.add_action(declare_autostart_cmd)

    ld.add_action(log_start)
    ld.add_action(mock_nav_server_node)
    ld.add_action(navigation_manager_node)
    ld.add_action(nav2_stack_launch)

    return ld
