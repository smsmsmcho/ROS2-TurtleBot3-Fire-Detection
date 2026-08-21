import sys
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from PyQt5.QtWidgets import QApplication, QMessageBox
from PyQt5.QtCore import Qt, QTimer, QProcess
from cv_bridge import CvBridge
import yaml

from std_msgs.msg import String, Int32, Bool, Float32
from sensor_msgs.msg import CompressedImage, BatteryState

from team_ros_interfaces.msg import PatrolStatus, RobotStatus
from team_ros_interfaces.srv import StartPatrol, SetInitialPose, GetWaypoints, SetRemoteControl
from std_srvs.srv import Trigger
from geometry_msgs.msg import Twist

from team_ros_gui.ros_workers.handler_visual import VisualHandler
from team_ros_gui.ros_workers.handler_status import StatusHandler
from team_ros_gui.ros_workers.handler_telemetry import TelemetryHandler
from team_ros_gui.ros_workers.handler_control import ControlHandler
from team_ros_gui.ros_workers.handler_logging import LoggingHandler
from team_ros_gui.main import MainWindow

ROBOT = "csm@192.168.250.27"

class MainROSNode(Node):
    def __init__(self, ui_window):
        super().__init__('patrol_gui_main_node')
        self.ui = ui_window

        self.declare_parameter('publish_debug_image', True)
        self.declare_parameter('image_topic', '/camera/image_raw/compressed')
        self.image_topic = self.get_parameter('image_topic').value

        self.bridge = CvBridge()
        self.frame_count = 0
        self.frame_skip = 2
        self.sensor_connected_logged = False
        self.sensor_ever_connected = False
        self.fire_alert_played = False
        self.safe_alert_played = True
        self.last_temp_time = None
        self.last_fire_time = None
        self.last_camera_time = time.time()
        self.last_fire_detected_time = time.time()
        self.last_robot_state = ""
        self.last_patrol_log = ""
        self.fire_detect_count = 0
        self.current_progress = 0


        self.sensor_error_logged = False
        self.camera_error_logged = False

        
        self.visual_handler = VisualHandler(self.ui)
        self.status_handler = StatusHandler(self.ui)
        self.telemetry_handler = TelemetryHandler(self.ui)
        self.control_handler = ControlHandler(self.ui, self)
        self.logging_handler = LoggingHandler(self.ui)

        self.ros_timer = QTimer()
        self.ros_timer.timeout.connect(self.spin_ros)
        self.ros_timer.start(30)

        self.connection_timer = QTimer()
        self.connection_timer.timeout.connect(self.check_connection_timeout)
        self.connection_timer.start(1000)

        self.estop_pub = self.create_publisher(Bool, '/estop', 10)
        self.led_pub = self.create_publisher(Int32, '/cmd/led_color', 10)
        self.cmd_vel_pub = self.create_publisher(Twist, '/gui/cmd_vel', 10)
        self.fire_detected_pub = self.create_publisher(Bool,'/fire_detected',10)
                
        self.start_patrol_client = self.create_client(StartPatrol, '/gui/start_patrol')
        self.set_initial_pose_client = self.create_client(Trigger, '/gui/init_amcl_pose')
        self.cli_get_waypoints = self.create_client(GetWaypoints, '/gui/get_waypoints')
        #self.stop_patrol_client = self.create_client(Trigger, '/gui/stop_patrol')
        self.remote_srv_client = self.create_client(SetRemoteControl, '/gui/set_remote_control')
        self.resume_patrol_client = self.create_client(Trigger, '/gui/resume_patrol')
        self.emergency_stop_client = self.create_client(Trigger, 'gui/emergency_stop')
        self.network_disconnect_client = self.create_client(Trigger, 'gui/network_disconnect')

        self.sensor_watchdog = self.create_timer(1.0, self.check_sensors_alive)
             
        self.request_waypoints()

        qos_profile = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        self.image_sub = self.create_subscription(CompressedImage, self.image_topic, self.image_callback, 10)
        self.heartbeat_sub = self.create_subscription(String, '/heartbeat', self.heartbeat_callback, 10)
        self.battery_sub = self.create_subscription(BatteryState, '/battery_state', self.battery_callback, qos_profile)
        self.status_sub = self.create_subscription(RobotStatus, '/robot_status', self.robot_status_callback, 10)
        self.temp_sub = self.create_subscription(Float32, '/sensor/temperature', self.temp_callback, 10)
        self.humid_sub = self.create_subscription(Float32, '/sensor/humidity', self.humid_callback, 10)
        self.flame_sub = self.create_subscription(Bool, '/sensor/flame', self.fire_callback, 10)
        self.sub_patrol_status = self.create_subscription(PatrolStatus, '/patrol_status', self.patrol_status_callback, 10)
        self.fire_detected_sub = self.create_subscription(Bool,'/fire_detected',self.fire_detected_callback,10)
        self.ui.btn_clear_fire.clicked.connect(self.handle_fire_cleared)

    def handle_remote_mode_toggle(self, checked):
        if checked:
            self.logging_handler.append_log("[안내] 원격 조종 모드 ON 요청 신호를 전송합니다.")
        else:
            self.logging_handler.append_log("[안내] 원격 조종 모드 OFF 요청 신호를 전송합니다.")

        self.request_remote_control(checked)

    def request_remote_control(self, enable: bool):
        if not self.remote_srv_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().error('원격 제어 서비스를 찾을 수 없습니다.')
            return

        req = SetRemoteControl.Request()
        req.enable = enable
        
        future = self.remote_srv_client.call_async(req)
        future.add_done_callback(self.remote_control_callback)

    def remote_control_callback(self, future):
        try:
            response = future.result()
            if response.success:
                self.get_logger().info(f'원격 제어 변경 성공: {response.message}')
            else:
                self.get_logger().error(f'원격 제어 변경 실패: {response.message}')
        except Exception as e:
            self.get_logger().error(f'서비스 호출 예외: {e}')

    def publish_cmd_vel(self, linear_x: float, angular_z: float):
        msg = Twist()
        msg.linear.x = float(linear_x)
        msg.angular.z = float(angular_z)
        self.cmd_vel_pub.publish(msg)

    def request_waypoints(self):
        self.get_logger().info("GUI 실행 완료! 백그라운드에서 경로 서비스 연결을 시도합니다...")
        
        self.check_timer = self.create_timer(1.0, self.check_service_and_request)

    def check_service_and_request(self):

        if self.cli_get_waypoints.service_is_ready():
            self.get_logger().info("서비스 연결 성공! 경로 데이터를 요청합니다.")
            
            req = GetWaypoints.Request()
            future = self.cli_get_waypoints.call_async(req)
            future.add_done_callback(self.get_waypoints_callback)
            

            self.check_timer.cancel()
        else:
            self.get_logger().info("경로 데이터 서비스 기다리는 중...")

    def get_waypoints_callback(self, future):
        try:
            response = future.result()
            
            if response.success:
                self.get_logger().info("경로 데이터 로드 성공!")
                
                yaml_data = yaml.safe_load(response.yaml_raw)
                
                self.control_handler.setup_routes_from_yaml(yaml_data)
                
            else:
                self.get_logger().error(f"경로 로드 실패: {response.message}")
                
        except Exception as e:
            self.get_logger().error(f"YAML 통신/파싱 중 에러 발생: {e}")

    def patrol_status_callback(self, msg):
        if msg.detail_message:
            if self.last_patrol_log != msg.detail_message:
                self.logging_handler.append_log(f"[순찰] {msg.detail_message}")
                self.last_patrol_log = msg.detail_message  


        if msg.state == 4:
            self.current_progress = 100
            self.status_handler.update_progress(100)
            self.status_handler.update_led_color("gray")
            return

        if msg.total_waypoints > 0:
            adjusted_index = msg.current_waypoint_index
            calculated_progress = int((adjusted_index / msg.total_waypoints) * 100)
            
            if calculated_progress == 0 and msg.current_waypoint_index == 0:
                self.current_progress = 0
            elif calculated_progress > self.current_progress:
                self.current_progress = calculated_progress
            
            self.status_handler.update_progress(self.current_progress)
        else:
            pass

    def handle_set_initial_pose(self):
        if not self.set_initial_pose_client.service_is_ready():
            self.logging_handler.append_log("[에러] 초기 위치 설정 서비스가 연결되지 않았습니다!")
            return

        req = Trigger.Request()
        future = self.set_initial_pose_client.call_async(req)
        future.add_done_callback(self.set_initial_pose_callback)
        
        self.logging_handler.append_log("[명령] AMCL 초기화 요청을 보냅니다...")

    def set_initial_pose_callback(self, future):
        try:
            response = future.result()
            if response.success:
                self.logging_handler.append_log("[완료] 로봇의 AMCL 초기화가 완료되었습니다.")
                
            else:
                self.logging_handler.append_log(f"[실패] 초기화 실패: {response.message}") #로봇과 통신은 되나 실패
        except Exception as e:
            self.logging_handler.append_log(f"[오류] 초기 위치 설정 실패: {str(e)}") #아예 로봇과 통신 자체가 안됌

    def handle_start_mission(self):
        path_type = self.ui.cb_path.currentText()

        if not path_type:
            self.logging_handler.append_log("[경고] 선택된 경로가 없습니다. 경로를 먼저 불러오세요.")
            return

        if not self.start_patrol_client.service_is_ready():
            self.logging_handler.append_log("[에러] 순찰 노드(Patrol Manager)가 응답하지 않습니다!")
            return
        
        req = StartPatrol.Request()
        req.route_id = path_type
                
        self.logging_handler.append_log(f"[명령] 로봇에 순찰 시작 요청 중... (경로: {path_type})")

        future = self.start_patrol_client.call_async(req)
        future.add_done_callback(self.start_mission_callback)

        self.current_progress = 0
        self.status_handler.update_progress(0)

    def start_mission_callback(self, future):
        try:
            response = future.result()

            if response.success: 
                self.logging_handler.append_log(f"[완료] 로봇이 {self.ui.cb_path.currentText()} 경로로 주행을 시작했습니다!")
                self.status_handler.update_led_color("blue")
            else:
                self.logging_handler.append_log(f"[실패] 로봇이 순찰 시작을 거부했습니다. 이유: {response.message}") # 에러 메시지도 띄워주면 좋습니다!
        except Exception as e:
            self.logging_handler.append_log(f"[오류] 순찰 시작 명령 전달 실패: {str(e)}")  

    def handle_estop(self):

        if not self.emergency_stop_client.service_is_ready():
            self.logging_handler.append_log("[에러] 비상 정지(E-STOP) 서비스가 응답하지 않습니다!")
            return

        req = Trigger.Request() 
        future = self.emergency_stop_client.call_async(req)
        future.add_done_callback(self.emergency_stop_callback)


        self.status_handler.update_led_color("red")
        self.logging_handler.append_log("[긴급] 비상 정지(E-STOP) 버튼 눌림! 순찰 강제 정지!")
        QTimer.singleShot(3000, lambda: self.status_handler.update_led_color("red"))

    def emergency_stop_callback(self, future):
        try:
            response = future.result()
            if response.success: 
                self.logging_handler.append_log("[완료] 로봇이 성공적으로 비상 정지(E-STOP) 되었습니다.")
            else:
                self.logging_handler.append_log(f"[실패] 비상 정지 실패: {response.message}")
        except Exception as e:
            self.logging_handler.append_log(f"[오류] 비상 정지 명령 전달 중 통신 에러: {str(e)}")
 
    def handle_network_disconnect(self):

        if not self.network_disconnect_client.service_is_ready():
            self.logging_handler.append_log("[에러] 네트워크 차단 서비스가 응답하지 않습니다!")
            return

        req = Trigger.Request() 
        future = self.network_disconnect_client.call_async(req)
        future.add_done_callback(self.network_disconnect_callback)

        self.status_handler.update_led_color("red")
        self.logging_handler.append_log("[긴급] 네트워크 차단 버튼 눌림! 순찰 강제 정지!")
        QTimer.singleShot(3000, lambda: self.status_handler.update_led_color("red"))

    def network_disconnect_callback(self, future):
        try:
            response = future.result()
            if response.success: 
                self.logging_handler.append_log("[완료] 로봇에 네트워크 차단이 요청 되었습니다.")
            else:
                self.logging_handler.append_log(f"[실패] 네트워크 차단 요청 실패: {response.message}")
        except Exception as e:
            self.logging_handler.append_log(f"[오류] 네트워크 차단 명령 전달 중 통신 에러: {str(e)}")
        
    def spin_ros(self):
        rclpy.spin_once(self, timeout_sec=0)

    def check_connection_timeout(self):
        if hasattr(self, 'status_handler'):
            self.status_handler.check_heartbeat()

    def publish_estop(self, is_stop: bool):
        msg = Bool()
        msg.data = is_stop
        self.estop_pub.publish(msg)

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

        # 센서 토픽 수신 상태 확인
        sensor_disconnected = (
            (current_time - self.last_temp_time > 2.0) or
            (current_time - self.last_fire_time > 2.0)
        )

        camera_disconnected = (
            current_time - self.last_camera_time > 3.0
        )

        # ==========================================================
        # 센서 상태
        # ==========================================================
        if not self.sensor_ever_connected:
            # 아직 센서 데이터를 한 번도 받지 못함
            self.telemetry_handler.update_sensor_health("disconnected")

        elif sensor_disconnected:
            # 한 번은 연결됐지만 일정 시간 동안 데이터가 안 들어옴
            if not self.sensor_error_logged:
                self.logging_handler.append_log(
                    "[경고] 아두이노 센서(온습도/불꽃) 통신 단절!"
                )

                self.telemetry_handler.update_sensor_health("error")
                self.status_handler.update_led_color("gray")

                self.sensor_error_logged = True
                self.status_handler.update_temperature(0.0)
                self.status_handler.update_humidity(0.0)

        else:
            # 센서 데이터 정상 수신
            if self.sensor_error_logged:
                self.logging_handler.append_log(
                    "[안내] 아두이노 센서 통신이 복구되었습니다."
                )

                self.sensor_error_logged = False

            self.telemetry_handler.update_sensor_health("healthy")

            if not self.fire_alert_played:
                self.status_handler.update_led_color("blue")

        # ==========================================================
        # 카메라 상태
        # ==========================================================
        if camera_disconnected:
            if not self.camera_error_logged:
                self.logging_handler.append_log(
                    "[경고] 카메라 영상 수신 단절!"
                )

                self.status_handler.update_led_color("green")
                self.camera_error_logged = True

        else:
            if self.camera_error_logged:
                self.logging_handler.append_log(
                    "[안내] 카메라 영상 수신이 복구되었습니다."
                )

                if not self.fire_alert_played:
                    self.status_handler.update_led_color("blue")

                self.camera_error_logged = False

    def heartbeat_callback(self, msg):
        self.status_handler.receive_heartbeat()

    def led_callback(self, msg):
        if not self.fire_alert_played:
            self.status_handler.update_led_color(msg.data)

    def temp_callback(self, msg):
        self.last_temp_time = time.time()
        self.sensor_ever_connected = True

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
        self.sensor_ever_connected = True

        self.current_humid = msg.data
        self.status_handler.update_humidity(msg.data)
        self.status_handler.receive_heartbeat()
        print(f"[센서 확인] 습도 데이터 수신: {msg.data:.1f} %")
        
        if not self.sensor_connected_logged:
            self.logging_handler.append_log("환경 데이터(온도/습도) 수신 시작 - 통신 정상")
            self.ui.lbl_sensor_health.setText("정상")
            self.ui.lbl_sensor_health.setStyleSheet("color: green; font-weight: bold;")
            self.sensor_connected_logged = True  

    def battery_callback(self, msg):
        self.battery = int(msg.percentage)
        self.battery = max(0, min(100, self.battery))
        self.voltage = msg.voltage
        print(f"[배터리 확인] 퍼센트: {self.battery}%, 전압: {self.voltage}V")
        self.telemetry_handler.update_battery(self.battery)
        self.status_handler.receive_heartbeat()

        if self.battery <= 35:
            self.status_handler.update_led_color("green")

    def robot_status_callback(self, msg):
        if self.last_robot_state != msg.state:
            print(f"[디버그] 상태 로그 수신됨: {msg.state}")
            self.logging_handler.append_log(f"[알림] {msg.state}")
            self.last_robot_state = msg.state

    def handle_fire_detected(self):
        if self.fire_alert_played:
            return

        current_time = time.strftime("%Y-%m-%d %H:%M:%S")     

        self.logging_handler.append_log(
            "[긴급] 화재 감지! 로봇 주행을 강제 정지합니다."
        )

        with open("event_log.txt", "a", encoding="utf-8") as f:
            f.write(
                f"[{current_time}] FIRE_EVENT : 화재 발생\n"
            )

        self.status_handler.update_led_color("red")
        self.ui.fire_dialog.show()

        self.fire_alert_played = True

    def fire_callback(self, msg):
        self.last_fire_time = time.time()
        self.sensor_ever_connected = True

        self.status_handler.receive_heartbeat()

        if msg.data:
            self.fire_detect_count += 1

            if self.fire_detect_count >= 5:
                self.handle_fire_detected()

        else:
            self.fire_detect_count = 0

    def handle_fire_cleared(self):
        self.ui.fire_dialog.hide()
        self.publish_estop(False)
        self.status_handler.update_led_color("blue")
        if not self.resume_patrol_client.wait_for_service(timeout_sec=1.0):
            self.logging_handler.append_log("[에러] 순찰 재개 서비스를 찾을 수 없습니다! (/gui/resume_patrol)")
        else:
            req = Trigger.Request()
            future = self.resume_patrol_client.call_async(req)
            future.add_done_callback(self.resume_patrol_callback)
        self.logging_handler.append_log("[안내] 화재상황 종료. 로봇 주행을 재개합니다")
        
        current_time = time.strftime("%Y-%m-%d %H:%M:%S")
        with open("event_log.txt", "a", encoding="utf-8") as f:
            f.write(f"[{current_time}] FIRE_EVENT_CLEARED : 관리자 확인 완료 및 순찰 재개\n")
        self.fire_alert_played = False
        self.fire_detect_count = 0
        
        status_msg = Bool() 
        status_msg.data = False 
        self.fire_detected_pub.publish(status_msg)


    def fire_detected_callback(self, msg: Bool):
        if msg.data:
            # 카메라에서 화재 감지 → 즉시 긴급정지
            self.handle_fire_detected()


    def resume_patrol_callback(self, future):
        try:
            response = future.result()
            
            if response.success:
                self.logging_handler.append_log(f"[완료] 로봇 순찰 재개 성공: {response.message}")
            else:
                self.logging_handler.append_log(f"[실패] 로봇 순찰 재개 거부: {response.message}")
                
        except Exception as e:
            self.logging_handler.append_log(f"[오류] 순찰 재개 명령 전달 중 통신 에러: {str(e)}")    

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