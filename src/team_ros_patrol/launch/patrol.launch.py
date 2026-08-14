import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """team_ros_patrol 패키지 전용 Launch 설명 생성 함수"""
    pkg_team_ros_patrol = get_package_share_directory('team_ros_patrol')
    default_waypoints_file = os.path.join(pkg_team_ros_patrol, 'waypoints', 'ros_project_waypoints.yaml')

    # 실행 인자(Launch Arguments) 선언
    declare_use_sim_time_cmd = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='시뮬레이션(Gazebo) 클록 사용 여부'
    )

    declare_route_id_cmd = DeclareLaunchArgument(
        'route_id',
        default_value='Traj1',
        description='순찰 경로 식별자(ID)'
    )

    declare_waypoints_file_cmd = DeclareLaunchArgument(
        'waypoints_file',
        default_value=default_waypoints_file,
        description='웨이포인트 YAML 설정 파일 경로'
    )

    declare_flip_camera_cmd = DeclareLaunchArgument(
        'flip_camera',
        default_value='true',
        description='카메라 이미지 180도 상하반전(flip) 적용 여부'
    )

    # 실행 설정(Launch Configurations) 참조
    use_sim_time = LaunchConfiguration('use_sim_time')
    route_id = LaunchConfiguration('route_id')
    waypoints_file = LaunchConfiguration('waypoints_file')
    flip_camera = LaunchConfiguration('flip_camera')

    # patrol_manager 노드 설정
    patrol_manager_node = Node(
        package='team_ros_patrol',
        executable='patrol_manager',
        name='patrol_manager',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'route_id': route_id,
            'waypoints_file': waypoints_file,
        }]
    )

    # patrol_task_node 노드 설정
    patrol_task_node = Node(
        package='team_ros_patrol',
        executable='patrol_task_node',
        name='patrol_task_node',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'flip_camera': flip_camera,
        }]
    )

    # 실행 시작 로그 출력
    log_info = LogInfo(msg=['team_ros_patrol (patrol_manager & patrol_task_node) 노드를 실행합니다. (경로 ID: ', route_id, ')'])

    ld = LaunchDescription()
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_route_id_cmd)
    ld.add_action(declare_waypoints_file_cmd)
    ld.add_action(declare_flip_camera_cmd)

    ld.add_action(log_info)
    ld.add_action(patrol_manager_node)
    ld.add_action(patrol_task_node)

    return ld
