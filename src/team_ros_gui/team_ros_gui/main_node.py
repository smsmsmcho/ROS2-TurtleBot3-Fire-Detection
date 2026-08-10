import sys
import rclpy
import time
from rclpy.node import Node
from PyQt5.QtWidgets import QApplication, QMessageBox
from PyQt5.QtCore import QTimer, QProcess
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from std_msgs.msg import Int32, Bool, Float32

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

ROBOT = "csm@192.168.250.27"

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
        self.sensor_connected_logged = False
        self.fire_alert_played = False
        self.safe_alert_played = True
        self.last_temp_time = time.time()
        self.last_fire_time = time.time()
        self.last_camera_time = time.time()
        self.last_fire_detected_time = time.time()

        self.sensor_error_logged = False
        self.camera_error_logged = False
        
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

        self.audio_pub = self.create_publisher(AudioCommand, '/audio/command', 10)
        self.estop_pub = self.create_publisher(Bool, '/estop', 10)
        self.mission_pub = self.create_publisher(String, '/mission_cmd', 10)
        self.led_pub = self.create_publisher(Int32, '/cmd/led_color', 10)
        self.sensor_watchdog = self.create_timer(1.0, self.check_sensors_alive)

        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )


        self.image_sub = self.create_subscription(CompressedImage, self.image_topic, self.image_callback, 10)
        self.heartbeat_sub = self.create_subscription(String, '/heartbeat', self.heartbeat_callback, 10)
        self.progress_sub = self.create_subscription(Int32, '/patrol_progress', self.progress_callback, 10)
        self.battery_sub = self.create_subscription(BatteryState, '/battery_state', self.battery_callback, qos_profile)
        self.status_sub = self.create_subscription(String, '/robot_status', self.robot_status_callback, 10)
        self.temp_sub = self.create_subscription(Float32, '/sensor/temperature', self.temp_callback, 10)
        self.humid_sub = self.create_subscription(Float32, '/sensor/humidity', self.humid_callback, 10)
        self.flame_sub = self.create_subscription(Bool, '/sensor/flame', self.fire_callback, 10)


        self.ui.btn_clear_fire.clicked.connect(self.handle_fire_cleared)
        self.ui.btn_set_initial.clicked.connect(self.handle_set_initial_pose)
        self.ui.btn_start_mission.clicked.connect(self.handle_start_mission)
        self.ui.btn_estop.clicked.connect(self.handle_estop)
        #self.ui.btn_estop_release.clicked.connect(self.handle_estop_release)


    def handle_set_initial_pose(self):
        """ Initial Pose 설정 버튼 클릭 시 동작 """
        self.publish_mission_command("SET_INITIAL")
        self.logging_handler.append_log("[명령] 로봇의 초기 위치(Initial Pose) 설정을 요청했습니다.")
        self.publish_tts_command("초기 위치를 설정합니다.", volume=1.0, repeat=1)

    def handle_start_mission(self):
        """ 임무 시작 버튼 클릭 시 동작 """
        mission_type = self.ui.cb_mission.currentText()
        path_type = self.ui.cb_path.currentText()
        
        if mission_type == "대기":
            self.logging_handler.append_log("[경고] 임무가 '대기' 상태입니다. 임무를 선택 후 시작해주세요.")
            return
            
        command_str = f"START:{path_type}"
        self.publish_mission_command(command_str)
        
        self.logging_handler.append_log(f"[명령] {mission_type} 시작 - 선택된 경로: {path_type}")
        self.publish_tts_command("순찰 임무를 시작합니다.", volume=1.0, repeat=1)

    def handle_estop(self):
        """ 비상 정지 버튼 클릭 시 동작 """
        self.publish_estop(True)
        self.status_handler.update_led_color("red")
        self.logging_handler.append_log("[긴급] 비상 정지(E-STOP) 버튼이 눌렸습니다. 로봇 주행을 강제 정지합니다.")
        self.publish_tts_command("비상 정지", volume=1.0, repeat=2)

    #def handle_estop_release(self):
    #    """ 비상 정지 해제 버튼 클릭 시 동작 """
    #    self.publish_estop(False)
    #    self.status_handler.update_led_color("green")
    #    self.logging_handler.append_log("[알림] 비상 정지가 해제되었습니다. 로봇이 정상 상태로 복귀합니다.")
    #    self.publish_tts_command("비상 정지 해제", volume=1.0, repeat=1)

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
        self.audio_pub.publish(msg)

    def publish_estop(self, is_stop: bool):
        msg = Bool()
        msg.data = is_stop
        self.estop_pub.publish(msg)

    def publish_mission_command(self, cmd_string: str):
        msg = String()
        msg.data = cmd_string
        self.mission_pub.publish(msg)

    def image_callback(self, msg):
        self.last_camera_time = time.time()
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

    def check_sensors_alive(self):
        current_time = time.time()
        

        sensor_disconnected = (current_time - self.last_temp_time > 2.0) or \
                              (current_time - self.last_fire_time > 2.0)
        

        camera_disconnected = (current_time - self.last_camera_time > 3.0)
        

        if sensor_disconnected:
            
            if not self.sensor_error_logged:
                
                self.logging_handler.append_log("[경고] 아두이노 센서(온습도/불꽃) 통신 단절!")
                
                self.telemetry_handler.update_sensor_health(False)
                self.status_handler.update_led_color("yellow")
                
                self.sensor_error_logged = True
        
        else:
            
            if self.sensor_error_logged:
                self.logging_handler.append_log("[안내] 아두이노 센서 통신이 복구되었습니다.")
                self.telemetry_handler.update_sensor_health(True)
                                
                self.sensor_error_logged = False

        if camera_disconnected:
            if not self.camera_error_logged:
                self.logging_handler.append_log("[경고] 카메라 영상 수신 단절!")
                self.status_handler.update_led_color("purple")
                self.camera_error_logged = True
                
        else:
            if self.camera_error_logged:
                self.logging_handler.append_log("[안내] 카메라 영상 수신이 복구되었습니다.")
                self.camera_error_logged = False

    def heartbeat_callback(self, msg):
        self.status_handler.receive_heartbeat()

    def led_callback(self, msg):
        if not self.fire_alert_played:
            self.status_handler.update_led_color(msg.data)

    def temp_callback(self, msg):
        self.last_temp_time = time.time()
        self.current_temp = msg.data
        self.status_handler.update_temperature(msg.data)
        self.status_handler.receive_heartbeat()
        print(f"[센서 확인] 온도 데이터 수신: {msg.data:.1f} °C")
    

        if not self.sensor_connected_logged:
            self.logging_handler.append_log("환경 데이터(온도/습도) 수신 시작 - 통신 정상")
            self.ui.lbl_sensor_health.setText("정상")
            self.ui.lbl_sensor_health.setStyleSheet("color: green; font-weight: bold;")
        
            self.sensor_connected_logged = True

    def humid_callback(self, msg):
        self.last_temp_time = time.time()
        self.current_humid = msg.data
        self.status_handler.update_humidity(msg.data)
        self.status_handler.receive_heartbeat()
        

        print(f"[센서 확인] 습도 데이터 수신: {msg.data:.1f} %")
        

        if not self.sensor_connected_logged:
            self.logging_handler.append_log("환경 데이터(온도/습도) 수신 시작 - 통신 정상")
            self.ui.lbl_sensor_health.setText("정상")
            self.ui.lbl_sensor_health.setStyleSheet("color: green; font-weight: bold;")
        
            self.sensor_connected_logged = True  

    def progress_callback(self, msg):
        self.status_handler.update_progress(msg.data)

    def battery_callback(self, msg):
        self.battery = int(msg.percentage)
        self.voltage = msg.voltage
        print(f"[배터리 확인] 퍼센트: {self.battery}%, 전압: {self.voltage}V")
        self.telemetry_handler.update_battery(self.battery)
        self.status_handler.receive_heartbeat()

    def play_tts(self):
        if not self.node:
            QMessageBox.warning(self, "연결 오류", "먼저 ROS 2를 연결(Connect)해 주세요.")
            return

        if not self.is_audio_running:
            self.print_log("오디오 수신 노드 최초 원격 실행 중... (잠시 대기)")
            
            self.audio_process = QProcess(self)
            cmd = "bash -ic 'source ~/turtlebot3_ws/install/setup.bash && ros2 run robot_audio_output audio_output_node'"
            self.audio_process.start("ssh", [ROBOT, cmd])
            
            self.is_audio_running = True
            
            QTimer.singleShot(3000, self.play_tts)
            return  

        text = self.input_text.toPlainText().strip()
        if not text:
            QMessageBox.warning(self, '입력 오류', '출력할 문장을 입력하세요.')
            return
        
        volume = self.get_volume() 
        repeat = self.get_repeat()

        self.node.publish_command(
            command_type=AudioCommand.TYPE_TTS, 
            text=text,
            sound_id='',  
            volume=volume,
            repeat=repeat
        )
        
        self.label_tts_status.setText("음성 출력 중...")
        self.print_log(f'[TTS 출력] "{text}"')
        
        QTimer.singleShot(2000, lambda: self.label_tts_status.setText("대기 중"))


    def robot_status_callback(self, msg):
        print(f"[디버그] 상태 로그 수신됨: {msg.data}")
        self.logging_handler.append_log(f"[알림] {msg.data}")

    def fire_callback(self, msg):
        self.last_fire_time = time.time()
        current_time = time.strftime("%Y-%m-%d %H:%M:%S")
        self.status_handler.receive_heartbeat()

        if msg.data == True: 
            if not self.fire_alert_played:
                self.publish_estop(True)
                self.logging_handler.append_log("[긴급] 화재 감지! 로봇 주행을 강제 정지합니다.")
                with open("event_log.txt", "a", encoding="utf-8") as f:
                    f.write(f"[{current_time}] FIRE_EVENT : 화재 발생\n")
                self.status_handler.update_led_color("red")
                
                self.ui.fire_dialog.show()
                
                self.fire_alert_played = True

    def handle_fire_cleared(self):
        """ 화재 확인 완료 버튼 클릭 시 실행 (상태 복구) """
        # 1. 경고창 숨기기
        self.ui.fire_dialog.hide()
        
        # 2. 시스템 정상화
        self.publish_estop(False)
        self.status_handler.update_led_color("gray")
        self.logging_handler.append_log("[안내] 화재상황 종료. 로봇 주행을 재개합니다")
        
        current_time = time.strftime("%Y-%m-%d %H:%M:%S")
        with open("event_log.txt", "a", encoding="utf-8") as f:
            f.write(f"[{current_time}] FIRE_EVENT_CLEARED : 관리자 확인 완료 및 순찰 재개\n")
        
        # 3. 깃발 초기화
        self.fire_alert_played = False

def main(args=None):
    rclpy.init(args=args)
    app = QApplication(sys.argv)
    
    window = MainWindow()
    ros_node = MainROSNode(window)
    
    
    window.show()
    exit_code = app.exec_()

    ros_node.ros_timer.stop()
    ros_node.connection_timer.stop()
    ros_node.destroy_node()
    rclpy.shutdown()
    sys.exit(exit_code)

if __name__ == '__main__':
    main()