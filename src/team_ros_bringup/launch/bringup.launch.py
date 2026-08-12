import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from launch_ros.actions import Node


def generate_launch_description():
    """team_ros_bringup 전체 시스템 통합 Launch 생성 함수"""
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
        description='모의(Mock) 네비게이션 서버 사용 여부 (실제 주행시 false)'
    )

    declare_travel_time_cmd = DeclareLaunchArgument(
        'travel_time',
        default_value='10.0',
        description='가상 내비게이션 목표 지점 이동 소요 시간 (초 단위)'
    )

    declare_map_yaml_cmd = DeclareLaunchArgument(
        'map',
        default_value=default_map_file,
        description='로딩할 지도(Map) YAML 파일 경로'
    )

    declare_route_id_cmd = DeclareLaunchArgument(
        'route_id',
        default_value='Traj1',
        description='순찰 경로 식별자(ID)'
    )


    declare_use_safety_serial_cmd = DeclareLaunchArgument(
        'use_safety_serial',
        default_value='true',
        description='Arduino 센서 시리얼 노드 실행 여부'
    )

    declare_sensor_port_cmd = DeclareLaunchArgument(
        'sensor_port',
        default_value='/dev/tb3_sensor',
        description='Arduino 센서 보드 시리얼 포트'
    )

    declare_sensor_baudrate_cmd = DeclareLaunchArgument(
        'sensor_baudrate',
        default_value='115200',
        description='Arduino 센서 보드 시리얼 통신 속도'
    )

    declare_initial_state_cmd = DeclareLaunchArgument(
        'initial_state',
        default_value='IDLE',
        description='로봇 상태 머신의 초기 상태 (IDLE, PATROL 등)'
    )

    # Launch Configuration 변수 참조
    use_sim_time = LaunchConfiguration('use_sim_time')
    use_mock = LaunchConfiguration('use_mock')
    travel_time = LaunchConfiguration('travel_time')
    map_yaml = LaunchConfiguration('map')
    route_id = LaunchConfiguration('route_id')
    use_safety_serial = LaunchConfiguration('use_safety_serial')
    sensor_port = LaunchConfiguration('sensor_port')
    sensor_baudrate = LaunchConfiguration('sensor_baudrate')
    initial_state = LaunchConfiguration('initial_state')

    # 1. State Manager 패키지 Launch 포함
    state_manager_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([FindPackageShare('team_ros_state_manager'), 'launch', 'state_manager.launch.py'])
        ]),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'initial_state': initial_state,
            'route_id': route_id,
        }.items()
    )

    # 2. Navigation 패키지 Launch 포함
    navigation_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([FindPackageShare('team_ros_navigation'), 'launch', 'navigation.launch.py'])
        ]),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'use_mock': use_mock,
            'travel_time': travel_time,
            'map': map_yaml,
        }.items()
    )

    # 3. Patrol 패키지 Launch 포함
    patrol_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([FindPackageShare('team_ros_patrol'), 'launch', 'patrol.launch.py'])
        ]),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'route_id': route_id,
        }.items()
    )

    # 4. HMI (Audio/LED) 패키지 Launch 포함
    hmi_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([FindPackageShare('team_ros_hmi'), 'launch', 'hmi.launch.py'])
        ]),
        launch_arguments={
            'use_sim_time': use_sim_time,
        }.items()
    )

    # 5. Safety 센서/환경 감시 패키지 Launch 포함
    safety_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([FindPackageShare('team_ros_safety'), 'launch', 'safety.launch.py'])
        ]),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'use_serial': use_safety_serial,
            'port': sensor_port,
            'baudrate': sensor_baudrate,
        }.items()
    )

    # 6. Docking 패키지 Launch 포함
    docking_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            PathJoinSubstitution([FindPackageShare('team_ros_docking'), 'launch', 'docking.launch.py'])
        ]),
        launch_arguments={
            'use_sim_time': use_sim_time,
        }.items()
    )

    # 7. 카메라 불꽃 감지 노드 포함

    fire_detection_node = Node(
        package='team_ros_perception',
        executable='fire_detection_server',
        name='fire_detection_server',
        output='screen',
        parameters=[
            {
                'image_topic': '/camera/image_raw',
                'save_directory': '/home/csm/ros_main_project_01/fire_images',
                'min_fire_area': 500.0,
                'fire_save_interval': 5.0,
            }
        ]
    )

    # 실행 시작 로그 출력
    log_start = LogInfo(
        msg=[
            '=== [team_ros_bringup] 전체 시스템 통합 실행 시작 ===\n',
            ' - use_sim_time: ', use_sim_time, '\n',
            ' - use_mock: ', use_mock, '\n',
            ' - travel_time: ', travel_time, '초\n',
            ' - map: ', map_yaml, '\n',
            ' - route_id: ', route_id, '\n',
            ' - initial_state: ', initial_state
        ]
    )

    ld = LaunchDescription()
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(declare_use_mock_cmd)
    ld.add_action(declare_travel_time_cmd)
    ld.add_action(declare_map_yaml_cmd)
    ld.add_action(declare_route_id_cmd)
    ld.add_action(declare_use_safety_serial_cmd)
    ld.add_action(declare_sensor_port_cmd)
    ld.add_action(declare_sensor_baudrate_cmd)
    ld.add_action(declare_initial_state_cmd)

    ld.add_action(log_start)
    ld.add_action(state_manager_launch)
    ld.add_action(navigation_launch)
    ld.add_action(patrol_launch)
    ld.add_action(hmi_launch)
    ld.add_action(safety_launch)
    ld.add_action(docking_launch)
    ld.add_action(fire_detection_node)

    return ld
