"""
patrol_task_node.py
team_ros_patrol.patrol_task - Patrol Task Execution ROS 2 Node
======================================================================
- Waypoint 도착 후 대기/촬영 등 세부 작업 요청(/execute_waypoint_task)을 받아 처리하는 전담 노드입니다.
- wp8 집중 감시/불꽃 탐지 태스크는 team_ros_perception의 FireDetectManager 노드(/detect_fire 서비스)로 전적으로 위임합니다.
"""

import time
import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup
from sensor_msgs.msg import Image
from std_msgs.msg import Bool, String, Float32
from geometry_msgs.msg import Twist
from cv_bridge import CvBridge
import cv2
import numpy as np

from team_ros_interfaces.srv import WaypointTask, DetectFire
from .waypoint_task_processor import WaypointTaskProcessor


class PatrolTaskNode(Node):
    """경유지 도착 후 세부 태스크 수행 ROS 2 노드"""

    def __init__(self):
        super().__init__("patrol_task_node")

        # 멀티스레드 콜백 그룹 설정 (병렬 처리 지원)
        self.cb_group = ReentrantCallbackGroup()
        self.bridge = CvBridge()

        # 세부 태스크 처리기 (의존성 주입)
        self.task_processor = WaypointTaskProcessor(logger_callback=self.get_logger().info)

        # ROS 2 파라미터: 카메라 상하반전(flip_camera) 설정 (기본값 True)
        self.declare_parameter("flip_camera", True)
        self.flip_camera = bool(self.get_parameter("flip_camera").value)

        # 센서 데이터 상태 관리
        self.current_temperature = 0.0
        self.current_humidity = 0.0
        self.current_flame = False
        self.latest_image_msg = None

        # 센서 구독 설정
        self.create_subscription(Bool, "/sensor/flame", self._flame_callback, 10, callback_group=self.cb_group)
        self.create_subscription(Float32, "/sensor/temperature", self._temperature_callback, 10, callback_group=self.cb_group)
        self.create_subscription(Float32, "/sensor/humidity", self._humidity_callback, 10, callback_group=self.cb_group)
        self.create_subscription(Image, "/camera/image_raw", self._image_callback, 10, callback_group=self.cb_group)

        # HMI 명령 퍼블리셔 (/hmi/command 로 TTS 도착 멘트 발송)
        self.hmi_pub = self.create_publisher(String, "/hmi/command", 10)

        # FireDetectManager 노드(/detect_fire) 서비스 클라이언트
        self.detect_fire_client = self.create_client(
            DetectFire,
            "/detect_fire",
            callback_group=self.cb_group,
        )

        # WaypointTask 서비스 서버
        self.task_service = self.create_service(
            WaypointTask,
            "/execute_waypoint_task",
            self.handle_execute_waypoint_task,
            callback_group=self.cb_group,
        )

        self.get_logger().info(f"PatrolTaskNode가 성공적으로 기동되었습니다. (flip_camera={self.flip_camera})")

    def _flame_callback(self, msg: Bool):
        self.current_flame = msg.data

    def _temperature_callback(self, msg: Float32):
        self.current_temperature = msg.data

    def _humidity_callback(self, msg: Float32):
        self.current_humidity = msg.data

    def _image_callback(self, msg: Image):
        # 이동 중 연산 자원 보호: 30FPS 실시간 변환을 지양하고 원시 메시지 참조만 가볍게 저장
        self.latest_image_msg = msg

    def _get_sensor_data(self) -> dict:
        return {
            "temperature": self.current_temperature,
            "humidity": self.current_humidity,
            "flame": self.current_flame,
        }

    def _get_latest_image(self) -> np.ndarray | None:
        """점검/촬영 필요 시점에만 온디맨드(On-Demand)로 변환 및 상하반전 처리"""
        if self.latest_image_msg is None:
            return None
        try:
            frame = self.bridge.imgmsg_to_cv2(self.latest_image_msg, desired_encoding="bgr8")
            if self.flip_camera:
                frame = cv2.flip(frame, -1)
            return frame
        except Exception as e:
            self.get_logger().error(f"온디맨드 이미지 변환 실패: {e}")
            return None

    def _call_detect_fire_service(self) -> tuple[bool, bool, str]:
        """FireDetectManager 노드의 /detect_fire 서비스를 동기식(wait) 호출"""
        if not self.detect_fire_client.wait_for_service(timeout_sec=3.0):
            self.get_logger().error("/detect_fire 서비스 서버(FireDetectManager 노드)가 응답하지 않습니다.")
            return False, False, "Service client unavailable"

        req = DetectFire.Request()
        req.enable = True

        future = self.detect_fire_client.call_async(req)
        # 서비스 완료 대기 (탐색 18초 + 조준 15초 포함 최대 60초)
        start_wait = time.time()
        while rclpy.ok() and (time.time() - start_wait) < 60.0:
            if future.done():
                try:
                    res = future.result()
                    return res.success, res.detecting, res.message
                except Exception as e:
                    self.get_logger().error(f"/detect_fire 서비스 호출 예외: {e}")
                    return False, False, str(e)
            time.sleep(0.1)

        return False, False, "Service call timeout"

    def _publish_arrival_tts(self, wp_id: str, temp: float, hum: float):
        """센서 데이터를 포함한 경유지 도착 음성 안내 TTS 명령을 /hmi/command 로 전송"""
        tts_cmd = f"TTS:{wp_id} 경유지에 도착했습니다.현재 온도는 {temp:.1f}도, 습도는 {hum:.1f}퍼센트입니다."
        self.get_logger().info(f"[PATROL_TASK] /hmi/command 로 도착 TTS 전달: '{tts_cmd}'")
        msg = String()
        msg.data = tts_cmd
        self.hmi_pub.publish(msg)

    def handle_execute_waypoint_task(self, request, response) -> WaypointTask.Response:
        wp_id = request.waypoint_id
        task_type = request.task_type

        self.get_logger().info(f"===> [TASK SERVICE] 수신: waypoint_id='{wp_id}', task_type={task_type}")

        # 센서 데이터 획득 및 경유지 도착 음성 TTS 명령 발송
        sensor_data = self._get_sensor_data()
        self._publish_arrival_tts(
            wp_id,
            sensor_data.get("temperature", 0.0),
            sensor_data.get("humidity", 0.0),
        )

        # 비즈니스 로직을 WaypointTaskProcessor로 위임
        success, message = self.task_processor.process_task(
            wp_id=wp_id,
            task_type=task_type,
            sensor_data=sensor_data,
            latest_image_supplier=self._get_latest_image,
            fire_detect_service_caller=self._call_detect_fire_service,
        )

        response.success = success
        response.message = message
        return response


def main(args=None):
    rclpy.init(args=args)
    node = PatrolTaskNode()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)

    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
