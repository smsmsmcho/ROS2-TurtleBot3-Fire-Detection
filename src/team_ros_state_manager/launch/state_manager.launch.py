from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """team_ros_state_manager 패키지의 Launch 설명 생성 함수"""

    # 실행 인자(Launch Arguments) 선언
    declare_use_sim_time_cmd = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='시뮬레이션(Gazebo) 클록 사용 여부'
    )

    declare_initial_state_cmd = DeclareLaunchArgument(
        'initial_state',
        default_value='IDLE',
        description='로봇의 초기 상태 (IDLE, PATROL, E_STOP 등)'
    )

    declare_route_id_cmd = DeclareLaunchArgument(
        'route_id',
        default_value='Traj1',
        description='순찰 경로 식별자(ID)'
    )

    # 실행 설정(Launch Configurations) 참조
    use_sim_time = LaunchConfiguration('use_sim_time')
    initial_state = LaunchConfiguration('initial_state')
    route_id = LaunchConfiguration('route_id')

    # robot_state_manager 노드 설정
    robot_state_manager_node = Node(
        package='team_ros_state_manager',
        executable='robot_state_manager',
        name='robot_state_manager',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'initial_state': initial_state,
            'route_id': route_id,
        }]
    )

    # 실행 시작 로그 출력
    log_info = LogInfo(msg=['team_ros_state_manager (robot_state_manager) 노드를 실행합니다. (초기 상태: ', initial_state, ', 경로: ', route_id, ')'])

    ld = LaunchDescription()
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_initial_state_cmd)
    ld.add_action(declare_route_id_cmd)

    ld.add_action(log_info)
    ld.add_action(robot_state_manager_node)

    return ld
