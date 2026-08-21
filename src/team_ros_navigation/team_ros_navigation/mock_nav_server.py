"""
mock_nav_server.py
team_ros_navigation - 가짜 내비게이션 액션 서버
======================================================================
- Nav2의 /navigate_to_pose 액션 서버를 가상으로 모사합니다.
- /set_initial_pose 서비스로 가상 AMCL 위치 설정을 수신합니다.
- travel_time 파라미터로 이동 소요 시간을 조절할 수 있습니다.
- 이동 중 취소(cancel) 요청을 즉시 처리합니다.
"""

import math
import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from nav2_msgs.action import NavigateToPose
from geometry_msgs.msg import PoseWithCovarianceStamped
from team_ros_interfaces.srv import SetInitialPose


def euler_to_quaternion(yaw, pitch=0.0, roll=0.0):
    """Yaw(라디안) 각도를 Quaternion(x,y,z,w)으로 변환"""
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)

    qw = cr * cp * cy + sr * sp * sy
    qx = sr * cp * cy - cr * sp * sy
    qy = cr * sp * cy + sr * cp * sy
    qz = cr * cp * sy - sr * sp * cy

    return qx, qy, qz, qw


class MockNavServer(Node):
    """가짜 내비게이션 액션 서버 노드"""

    def __init__(self):
        super().__init__("mock_nav_server")

        # 이동 소요 시간 파라미터 선언 (기본값: 10초)
        self.declare_parameter("travel_time", 10.0)

        # AMCL 초기 위치 발행용 Publisher 생성
        self.initial_pose_pub = self.create_publisher(
            PoseWithCovarianceStamped, "/initialpose", 10
        )

        # AMCL 초기 위치 설정 서비스 생성 (/set_initial_pose)
        self.set_initial_pose_srv = self.create_service(
            SetInitialPose, "/set_initial_pose", self.handle_set_initial_pose
        )

        self._action_server = ActionServer(
            self,
            NavigateToPose,
            "/navigate_to_pose",
            execute_callback=self.execute_callback,
            goal_callback=self.goal_callback,
            cancel_callback=self.cancel_callback,
        )

        travel_time = self.get_parameter("travel_time").value
        self.get_logger().info(
            f"MockNavServer 노드가 시작되었습니다. (이동 지연 시간: {travel_time:.1f}초, /set_initial_pose 제공)"
        )

    def handle_set_initial_pose(self, request, response) -> SetInitialPose.Response:
        """'/set_initial_pose' 서비스 콜백: AMCL로 위치 보정 메시지를 퍼블리시합니다."""
        frame_id = request.frame_id or "map"
        qx, qy, qz, qw = euler_to_quaternion(request.yaw)

        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = frame_id
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = request.x
        msg.pose.pose.position.y = request.y
        msg.pose.pose.position.z = 0.0
        msg.pose.pose.orientation.x = qx
        msg.pose.pose.orientation.y = qy
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw

        msg.pose.covariance[0] = 0.25
        msg.pose.covariance[7] = 0.25
        msg.pose.covariance[35] = 0.0685

        for _ in range(3):
            msg.header.stamp = self.get_clock().now().to_msg()
            self.initial_pose_pub.publish(msg)
            time.sleep(0.05)

        self.get_logger().info(
            f"가상 AMCL 초기 위치 설정 전송 완료: x={request.x:.3f}, y={request.y:.3f}, yaw={request.yaw:.3f}"
        )

        response.success = True
        response.message = f"Initial pose (x: {request.x}, y: {request.y}) published"
        return response

    def goal_callback(self, goal_request):
        self.get_logger().info("목표 수신: 가상 내비게이션 목표를 수락했습니다.")
        return GoalResponse.ACCEPT

    def cancel_callback(self, goal_handle):
        self.get_logger().info("취소 요청 수신: 이동 취소를 승인합니다.")
        return CancelResponse.ACCEPT

    def execute_callback(self, goal_handle):
        travel_time = self.get_parameter("travel_time").value
        pose = goal_handle.request.pose
        self.get_logger().info(
            f"가상 이동 시작 (목표: x={pose.pose.position.x:.2f}, y={pose.pose.position.y:.2f}, 소요예정: {travel_time:.1f}초)"
        )

        # 0.2초 단위 대기 루프 (취소 요청 감지 및 동기 스레드 대기)
        step_interval = 0.2
        steps = int(travel_time / step_interval)

        for step in range(steps):
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                self.get_logger().info("가상 이동 작업이 중단(취소)되었습니다.")
                return NavigateToPose.Result()
            time.sleep(step_interval)

        goal_handle.succeed()
        self.get_logger().info("가상 목표 지점에 성공적으로 도착했습니다.")
        return NavigateToPose.Result()


def main(args=None):
    rclpy.init(args=args)
    node = MockNavServer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
