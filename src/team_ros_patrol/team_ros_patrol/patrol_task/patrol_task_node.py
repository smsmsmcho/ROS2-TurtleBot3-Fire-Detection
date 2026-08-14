"""
patrol_task_node.py
team_ros_patrol.patrol_task - Patrol Task Node (ROS 2 Adapter)
======================================================================
- 경유지 도착 후 수행할 다양한 점검/감시 작업(태스크)을 전담하는 ROS 2 노드입니다.
- 센서 토픽(/sensor/flame, /sensor/temperature, /sensor/humidity, /camera/image_raw)을 구독하여 상태를 유지하고,
  WaypointTask.srv 서비스 요청 수신 시 WaypointTaskProcessor로 위임합니다.
"""

import rclpy
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from std_msgs.msg import Bool, Float32
from sensor_msgs.msg import Image
from geometry_msgs.msg import Twist
from cv_bridge import CvBridge

from team_ros_interfaces.srv import WaypointTask
from .waypoint_task_processor import WaypointTaskProcessor


class PatrolTaskNode(Node):
    """경유지 태스크 수행 전담 ROS 2 노드 (어댑터 역할)"""

    def __init__(self):
        super().__init__("patrol_task_node")

        self.cb_group = ReentrantCallbackGroup()
        self.bridge = CvBridge()

        # 세부 태스크 처리기 (의존성 주입)
        self.task_processor = WaypointTaskProcessor(logger_callback=self.get_logger().info)

        # 센서 데이터 상태 관리
        self.current_temperature = 0.0
        self.current_humidity = 0.0
        self.current_flame = False
        self.latest_image = None

        # 센서 구독 설정 (MultiThreadedExecutor 병렬 수신을 위해 ReentrantCallbackGroup 적용)
        self.create_subscription(Bool, "/sensor/flame", self._flame_callback, 10, callback_group=self.cb_group)
        self.create_subscription(Float32, "/sensor/temperature", self._temperature_callback, 10, callback_group=self.cb_group)
        self.create_subscription(Float32, "/sensor/humidity", self._humidity_callback, 10, callback_group=self.cb_group)
        self.create_subscription(Image, "/camera/image_raw", self._image_callback, 10, callback_group=self.cb_group)

        # 로봇 조종 발행자
        self.cmd_vel_pub = self.create_publisher(Twist, "/cmd_vel", 10)

        # WaypointTask 서비스 서버
        self.task_service = self.create_service(
            WaypointTask,
            "/execute_waypoint_task",
            self.handle_execute_waypoint_task,
            callback_group=self.cb_group,
        )

        self.get_logger().info("PatrolTaskNode가 성공적으로 기동되었습니다.")

    def _flame_callback(self, msg: Bool):
        self.current_flame = msg.data

    def _temperature_callback(self, msg: Float32):
        self.current_temperature = msg.data

    def _humidity_callback(self, msg: Float32):
        self.current_humidity = msg.data

    def _image_callback(self, msg: Image):
        try:
            self.latest_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as e:
            self.get_logger().error(f"이미지 변환 실패: {e}")

    def _get_sensor_data(self) -> dict:
        return {
            "temperature": self.current_temperature,
            "humidity": self.current_humidity,
            "flame": self.current_flame,
        }

    def _get_latest_image(self):
        return self.latest_image

    def _publish_cmd_vel(self, linear_x: float, angular_z: float):
        twist = Twist()
        twist.linear.x = float(linear_x)
        twist.angular.z = float(angular_z)
        self.cmd_vel_pub.publish(twist)

    def handle_execute_waypoint_task(self, request, response) -> WaypointTask.Response:
        wp_id = request.waypoint_id
        task_type = request.task_type

        self.get_logger().info(f"===> [TASK SERVICE] 수신: waypoint_id='{wp_id}', task_type={task_type}")

        # 비즈니스 로직을 WaypointTaskProcessor로 전담 위임
        success, message = self.task_processor.process_task(
            wp_id=wp_id,
            task_type=task_type,
            sensor_data=self._get_sensor_data(),
            latest_image_supplier=self._get_latest_image,
            cmd_vel_publisher=self._publish_cmd_vel,
        )

        response.success = success
        response.message = message
        return response


def main(args=None):
    rclpy.init(args=args)
    node = PatrolTaskNode()
    executor = MultiThreadedExecutor()
    executor.add_node(node)

    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
