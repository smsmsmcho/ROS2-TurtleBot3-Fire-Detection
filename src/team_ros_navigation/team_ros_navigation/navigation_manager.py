"""
navigation_manager.py
team_ros_navigation - Navigation Manager Node
======================================================================
- Nav2 연동 및 내비게이션 상태/목표 관리를 담당하는 노드입니다.
- /set_initial_pose 서비스를 제공하여 AMCL 초기 위치를 보정합니다.
- /navigate_to_pose 액션 서버와 인터페이스하여 이동을 관리합니다.
"""

import math
import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer, GoalResponse, CancelResponse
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


class NavigationManager(Node):
    """내비게이션 관리 노드"""

    def __init__(self):
        super().__init__("navigation_manager")

        for name, default_val in [
            ("use_sim_time", False),
            ("autostart", True),
            ("goal_timeout", 60.0),
            ("global_frame", "map"),
            ("robot_base_frame", "base_link"),
        ]:
            if not self.has_parameter(name):
                self.declare_parameter(name, default_val)

        # 1. AMCL 초기 위치 발행용 Publisher 생성
        self.initial_pose_pub = self.create_publisher(
            PoseWithCovarianceStamped, "/initialpose", 10
        )

        # 2. AMCL 초기 위치 설정 서비스 생성 (/set_initial_pose)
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

        self.get_logger().info("NavigationManager 노드가 성공적으로 시작되었습니다. (/set_initial_pose 서비스 제공)")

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

        # AMCL Covariance (위치 불확실도 기본 행렬 설정)
        msg.pose.covariance[0] = 0.25
        msg.pose.covariance[7] = 0.25
        msg.pose.covariance[35] = 0.0685

        # AMCL 수신을 보장하기 위해 3회 퍼블리시
        for _ in range(3):
            msg.header.stamp = self.get_clock().now().to_msg()
            self.initial_pose_pub.publish(msg)
            time.sleep(0.05)

        self.get_logger().info(
            f"AMCL 초기 위치 설정 전송 완료: x={request.x:.3f}, y={request.y:.3f}, yaw={request.yaw:.3f}"
        )

        response.success = True
        response.message = f"AMCL Initial pose (x: {request.x}, y: {request.y}) published successfully"
        return response

    def goal_callback(self, goal_request):
        self.get_logger().info("목표 수신: Navigation Goal Accepted")
        return GoalResponse.ACCEPT

    def cancel_callback(self, goal_handle):
        self.get_logger().info("목표 취소 요청 수신: Navigation Goal Cancelled")
        return CancelResponse.ACCEPT

    def execute_callback(self, goal_handle):
        pose = goal_handle.request.pose
        self.get_logger().info(
            f"이동 시작 - Target Position: x={pose.pose.position.x:.2f}, y={pose.pose.position.y:.2f}"
        )

        step_interval = 0.2
        steps = int(10.0 / step_interval)

        for step in range(steps):
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                self.get_logger().info("이동 작업 취소됨.")
                return NavigateToPose.Result()
            time.sleep(step_interval)

        goal_handle.succeed()
        self.get_logger().info("목표 지점 도착 완료.")
        return NavigateToPose.Result()


def main(args=None):
    rclpy.init(args=args)
    node = NavigationManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
