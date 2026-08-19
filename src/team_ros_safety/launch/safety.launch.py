from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from team_ros_safety.team_ros_safety import network_controller


def generate_launch_description():
    declare_use_sim_time = DeclareLaunchArgument(
        "use_sim_time",
        default_value="false",
        description="Use simulation clock if true",
    )
    declare_use_serial = DeclareLaunchArgument(
        "use_serial",
        default_value="true",
        description="Start the Arduino serial sensor node",
    )
    declare_port = DeclareLaunchArgument(
        "port",
        default_value="/dev/tb3_sensor",
        description="Arduino serial port",
    )
    declare_baudrate = DeclareLaunchArgument(
        "baudrate",
        default_value="115200",
        description="Arduino serial baudrate",
    )
    declare_temperature_warning = DeclareLaunchArgument(
        "temperature_warning_c",
        default_value="45.0",
        description="Temperature warning threshold in Celsius",
    )
    declare_temperature_critical = DeclareLaunchArgument(
        "temperature_critical_c",
        default_value="60.0",
        description="Temperature critical threshold in Celsius",
    )
    declare_humidity_low = DeclareLaunchArgument(
        "humidity_low_percent",
        default_value="20.0",
        description="Low humidity warning threshold",
    )
    declare_humidity_high = DeclareLaunchArgument(
        "humidity_high_percent",
        default_value="80.0",
        description="High humidity warning threshold",
    )

    use_sim_time = LaunchConfiguration("use_sim_time")
    use_serial = LaunchConfiguration("use_serial")
    port = LaunchConfiguration("port")
    baudrate = LaunchConfiguration("baudrate")
    temperature_warning_c = LaunchConfiguration("temperature_warning_c")
    temperature_critical_c = LaunchConfiguration("temperature_critical_c")
    humidity_low_percent = LaunchConfiguration("humidity_low_percent")
    humidity_high_percent = LaunchConfiguration("humidity_high_percent")

    arduino_sensor_node = Node(
        condition=IfCondition(use_serial),
        package="team_ros_safety",
        executable="arduino_sensor_node",
        name="arduino_sensor_node",
        output="screen",
        parameters=[
            {
                "use_sim_time": use_sim_time,
                "port": port,
                "baudrate": baudrate,
            }
        ],
    )

    environment_safety_monitor = Node(
        package="team_ros_safety",
        executable="environment_safety_monitor",
        name="environment_safety_monitor",
        output="screen",
        parameters=[
            {
                "use_sim_time": use_sim_time,
                "temperature_warning_c": temperature_warning_c,
                "temperature_critical_c": temperature_critical_c,
                "humidity_low_percent": humidity_low_percent,
                "humidity_high_percent": humidity_high_percent,
            }
        ],
    )

    network_safety_monitor = Node(
        package="team_ros_safety",
        executable="network_safety_monitor",
        name="network_safety_monitor",
        output="screen",
    )

    network_controller = Node(
        package="team_ros_safety",
        executable="network_controller",
        name="network_controller",
        output="screen",
    )
    ld = LaunchDescription()
    ld.add_action(declare_use_sim_time)
    ld.add_action(declare_use_serial)
    ld.add_action(declare_port)
    ld.add_action(declare_baudrate)
    ld.add_action(declare_temperature_warning)
    ld.add_action(declare_temperature_critical)
    ld.add_action(declare_humidity_low)
    ld.add_action(declare_humidity_high)
    ld.add_action(LogInfo(msg=["Launching team_ros_safety. use_serial=", use_serial]))
    ld.add_action(arduino_sensor_node)
    ld.add_action(environment_safety_monitor)
    ld.add_action(network_safety_monitor)
    ld.add_action(network_controller)
    
    return ld
