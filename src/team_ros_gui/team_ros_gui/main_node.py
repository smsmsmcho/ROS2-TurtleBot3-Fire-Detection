import sys
import rclpy
from rclpy.node import Node
from PyQt5.QtWidgets import QApplication
from PyQt5.QtCore import QTimer
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

from robot_audio_interfaces.msg import AudioCommand
from std_msgs.msg import String, Int32, Float32, Bool
from sensor_msgs.msg import Image, BatteryState
from sensor_msgs.msg import CompressedImage

from cv_bridge import CvBridge

from ros_workers.handler_status import StatusHandler
from ros_workers.handler_control import ControlHandler
from ros_workers.handler_telemetry import TelemetryHandler
from ros_workers.handler_visual import VisualHandler
from ros_workers.handler_logging import LoggingHandler

from main import MainWindow

class MainROSNode(Node):
    def __init__(self, ui_window):
        super().__init__('patrol_gui_main_node')
        self.ui = ui_window

        self.declare_parameter('marker_size', 0.10)
        self.declare_parameter('dictionary', 'DICT_4X4_50')
        self.declare_parameter('publish_debug_image', True)
        self.declare_parameter('image_topic', '/camera/image_raw/compressed')

        marker_size = self.get_parameter('marker_size').value
        dictionary_name = self.get_parameter('dictionary').value
        self.image_topic = self.get_parameter('image_topic').value

        self.bridge = CvBridge()
        self.frame_count = 0
        self.frame_skip = 2

        self.visual_handler = VisualHandler(self.ui, marker_size, dictionary_name)
        self.status_handler = StatusHandler(self.ui)
        self.telemetry_handler = TelemetryHandler(self.ui)
        self.control_handler = ControlHandler(self.ui)
        self.logging_handler = LoggingHandler(self.ui)

        self.ros_timer = QTimer()
        self.ros_timer.timeout.connect(self.spin_ros)
        self.ros_timer.start(30)

        self.connection_timer = QTimer()
        self.connection_timer.timeout.connect(self.check_connection_timeout)
        self.connection_timer.start(1000)

        self.tts_pub = self.create_publisher(AudioCommand, '/tts_cmd', 10)
        self.estop_pub = self.create_publisher(Bool, '/estop', 10)
        self.mission_pub = self.create_publisher(String, '/mission_cmd', 10)

        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        self.image_sub = self.create_subscription(
            CompressedImage,
            self.image_topic,
            self.image_callback,
            10
        )
        self.heartbeat_sub = self.create_subscription(String, '/heartbeat', self.heartbeat_callback, 10)
        self.led_sub = self.create_subscription(String, '/led_cmd', self.led_callback, 10)
        self.temp_sub = self.create_subscription(Float32, '/temp', self.temp_callback, 10)
        self.humid_sub = self.create_subscription(Float32, '/humidity', self.humid_callback, 10)
        self.progress_sub = self.create_subscription(Int32, '/patrol_progress', self.progress_callback, 10)
        self.battery_sub = self.create_subscription(BatteryState, '/battery_state', self.battery_callback, qos_profile)
        self.tts_sub = self.create_subscription(AudioCommand, '/tts_cmd', self.tts_callback, 10)
        self.status_sub = self.create_subscription(String, '/robot_status', self.robot_status_callback, 10)
        self.fire_sub = self.create_subscription(Bool, '/fire_alarm', self.fire_callback, 10)

    def spin_ros(self):
        rclpy.spin_once(self, timeout_sec=0)

    def check_connection_timeout(self):
        if hasattr(self.status_handler, 'check_heartbeat'):
            self.status_handler.check_heartbeat()

    def publish_tts_command(self, text, volume=1.0, repeat=1):
        msg = AudioCommand()
        msg.type = AudioCommand.TYPE_TTS
        msg.text = text
        msg.volume = float(volume)
        msg.repeat = int(repeat)
        self.tts_pub.publish(msg)

    def publish_estop(self, is_stop: bool):
        msg = Bool()
        msg.data = is_stop
        self.estop_pub.publish(msg)

    def publish_mission_command(self, cmd_string: str):
        msg = String()
        msg.data = cmd_string
        self.mission_pub.publish(msg)

    def image_callback(self, msg):
        self.frame_count += 1
        
        self.status_handler.receive_heartbeat()

        if self.frame_skip > 1:
            if self.frame_count % self.frame_skip != 0:
                return

        try:
            frame = self.bridge.compressed_imgmsg_to_cv2(msg, desired_encoding='bgr8')
            self.visual_handler.update_camera_frame(frame)
        except Exception as e:
            self.get_logger().error(f'cv_bridge conversion failed: {e}')
            return
            
        self.ui.lbl_sensor_health.setText("정상")
        self.ui.lbl_sensor_health.setStyleSheet("color: green; font-weight: bold;")

    def heartbeat_callback(self, msg):
        self.status_handler.receive_heartbeat()

    def led_callback(self, msg):
        self.status_handler.update_led_color(msg.data)

    def temp_callback(self, msg):
        self.current_temp = msg.data
        self.status_handler.update_temperature(msg.data)
        
        print(f"[센서 확인] 온도 데이터 수신: {msg.data:.1f} °C")
        self.status_handler.receive_heartbeat()
        self.logging_handler.append_log(f"환경 데이터 갱신 - 온도: {msg.data:.1f}°C")
        
        self.ui.lbl_sensor_health.setText("정상")
        self.ui.lbl_sensor_health.setStyleSheet("color: green; font-weight: bold;")

    def humid_callback(self, msg):
        self.current_humid = msg.data
        self.status_handler.update_humidity(msg.data)
        
        print(f"[센서 확인] 습도 데이터 수신: {msg.data:.1f} %")
        self.status_handler.receive_heartbeat()
        self.logging_handler.append_log(f"환경 데이터 갱신 - 습도: {msg.data:.1f}%")
        
        self.ui.lbl_sensor_health.setText("정상")
        self.ui.lbl_sensor_health.setStyleSheet("color: green; font-weight: bold;")

    def progress_callback(self, msg):
        self.status_handler.update_progress(msg.data)

    def battery_callback(self, msg):
        self.battery = int(msg.percentage)
        self.voltage = msg.voltage
        print(f"[배터리 확인] 퍼센트: {self.battery}%, 전압: {self.voltage}V")
        self.telemetry_handler.update_battery(self.battery)
        self.status_handler.receive_heartbeat()

    def tts_callback(self, msg):
        if msg.type == AudioCommand.TYPE_TTS:
            self.logging_handler.append_log(msg.text)

    def robot_status_callback(self, msg):
        print(f"[디버그] 상태 로그 수신됨: {msg.data}")
        self.logging_handler.append_log(f"[알림] {msg.data}")

    def fire_callback(self, msg):
        import time
        current_time = time.strftime("%Y-%m-%d %H:%M:%S")

        self.status_handler.receive_heartbeat()
        self.ui.lbl_sensor_health.setText("정상")
        self.ui.lbl_sensor_health.setStyleSheet("color: green; font-weight: bold;")

        if msg.data == True:
            self.publish_estop(True)
            self.logging_handler.append_log("[긴급] 화재 감지! 로봇 주행을 정지합니다.")
            with open("event_log.txt", "a", encoding="utf-8") as f:
                f.write(f"[{current_time}] FIRE_EVENT : 화재 발생\n")
            self.status_handler.update_led_color("red")
            self.publish_tts_command("화재발생", volume=1.0, repeat=2)
        else:
            self.publish_estop(False)
            self.logging_handler.append_log("화재 상황 종료. 안전 상태로 복귀합니다.")
            with open("event_log.txt", "a", encoding="utf-8") as f:
                f.write(f"[{current_time}] FIRE_EVENT_CLEARED : 상황 종료\n")
            self.status_handler.update_led_color("green")
            self.publish_tts_command("안전 상태입니다", volume=1.0, repeat=1)

def main(args=None):
    rclpy.init(args=args)
    app = QApplication(sys.argv)
    
    window = MainWindow()
    ros_node = MainROSNode(window)
    
    window.btn_set_initial.clicked.connect(lambda: ros_node.publish_mission_command("SET_INITIAL"))
    window.btn_start_mission.clicked.connect(lambda: ros_node.publish_mission_command("START"))
    window.btn_estop.clicked.connect(lambda: ros_node.publish_estop(True))
    window.btn_estop_release.clicked.connect(lambda: ros_node.publish_estop(False))
    
    window.show()
    exit_code = app.exec_()

    ros_node.ros_timer.stop()
    ros_node.connection_timer.stop()
    ros_node.destroy_node()
    rclpy.shutdown()
    sys.exit(exit_code)

if __name__ == '__main__':
    main()