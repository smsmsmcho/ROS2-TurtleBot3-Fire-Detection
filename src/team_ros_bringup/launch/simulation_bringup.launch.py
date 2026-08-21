from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    """시뮬레이션(Gazebo/Mock) 전용 team_ros_bringup Launch 생성 함수"""

    # 실행 인자 선언 (시뮬레이션 전용 기본값 설정)
    declare_route_id_cmd = DeclareLaunchArgument(
        'route_id',
        default_value='Traj1',
        description='순찰 경로 식별자(ID)'
    )

    declare_travel_time_cmd = DeclareLaunchArgument(
        'travel_time',
        default_value='15.0',
        description='가상 이동 소요 시간 (초 단위)'
    )

    route_id = LaunchConfiguration('route_id')
    travel_time = LaunchConfiguration('travel_time')

    # bringup.launch.py 포함 (use_sim_time=true, use_mock=true 고정)
    main_bringup_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([FindPackageShare('team_ros_bringup'), 'launch', 'bringup.launch.py'])
        ]),
        launch_arguments={
            'use_sim_time': 'true',
            'use_mock': 'true',
            'travel_time': travel_time,
            'route_id': route_id,
            'initial_state': 'IDLE',
        }.items()
    )

    log_start = LogInfo(msg=['=== [team_ros_bringup] 시뮬레이션 통합 모드로 시스템을 기동합니다. ==='])

    ld = LaunchDescription()
    ld.add_action(declare_route_id_cmd)
    ld.add_action(declare_travel_time_cmd)
    ld.add_action(log_start)
    ld.add_action(main_bringup_launch)

    return ld
