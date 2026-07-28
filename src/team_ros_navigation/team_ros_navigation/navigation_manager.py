"""
navigation_manager.py
team_ros_navigation - Navigation Manager Node
======================================================================
- 하위 Nav2 내비게이션 스택을 완벽하게 추상화(Encapsulation)하여 제공하는 노드입니다.
- AMCL 초기 위치 설정 서비스(/set_initial_pose)를 제공합니다.
- 웨이포인트 자율주행 서비스(/navigate_to_waypoint)를 제공하며,
  Nav2 ActionServer (/navigate_to_pose)와의 통신 및 쿼터니언 변환을 전담 처리합니다.
"""

import math
import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSReliabilityPolicy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose

from team_ros_interfaces.srv import SetInitialPose, NavigateToWaypoint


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


from rclpy.callback_groups import ReentrantCallbackGroup

# AMCL /initialpose 전용 QoS 설정 (TRANSIENT_LOCAL + RELIABLE - AMCL 수신 조건 호환)
initial_pose_qos = QoSProfile(
    depth=10,
    reliability=QoSReliabilityPolicy.RELIABLE,
    durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
)


class NavigationManager(Node):
    """Nav2 하위 스택 추상화 전담 관리 노드"""

    def __init__(self):
        super().__init__("navigation_manager")

        # 동시 콜백 실행을 허용하는 ReentrantCallbackGroup 생성
        self.cb_group = ReentrantCallbackGroup()

        for name, default_val in [
            ("use_sim_time", False),
            ("autostart", True),
            ("global_frame", "map"),
            ("robot_base_frame", "base_link"),
        ]:
            if not self.has_parameter(name):
                self.declare_parameter(name, default_val)

        # 1. AMCL 초기 위치 발행용 Publisher 생성
        self.initial_pose_pub = self.create_publisher(
            PoseWithCovarianceStamped, "/initialpose", initial_pose_qos
        )

        # 2. Nav2 ActionClient 연결 설정 (ReentrantCallbackGroup 적용)
        self.nav_client = ActionClient(
            self, NavigateToPose, "/navigate_to_pose", callback_group=self.cb_group
        )

        # 3. 서비스 프로바이더 생성 (ReentrantCallbackGroup 적용)
        self.set_initial_pose_srv = self.create_service(
            SetInitialPose, "/set_initial_pose", self.handle_set_initial_pose, callback_group=self.cb_group
        )
        self.navigate_to_wp_srv = self.create_service(
            NavigateToWaypoint, "/navigate_to_waypoint", self.handle_navigate_to_waypoint, callback_group=self.cb_group
        )

        self.get_logger().info(
            "NavigationManager 노드가 성공적으로 시작되었습니다. (/set_initial_pose, /navigate_to_waypoint 서비스 제공 중)"
        )

    def handle_set_initial_pose(self, request, response) -> SetInitialPose.Response:
        """'/set_initial_pose' 서비스 콜백: AMCL로 위치 보정 메시지를 퍼블리시합니다."""
        self.get_logger().info(f"[NAVIGATION_MANAGER] /set_initial_pose 서비스 요청 수신 (x={request.x:.3f}, y={request.y:.3f})")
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

        # AMCL Covariance 기본 행렬 설정
        msg.pose.covariance[0] = 0.25
        msg.pose.covariance[7] = 0.25
        msg.pose.covariance[35] = 0.0685

        # AMCL 수신을 보장하기 위해 5회 퍼블리시
        for _ in range(5):
            self.initial_pose_pub.publish(msg)
            time.sleep(0.05)

        self.get_logger().info("[NAVIGATION_MANAGER] AMCL /initialpose 토픽 퍼블리시 완료!")

        response.success = True
        response.message = f"AMCL Initial pose (x: {request.x}, y: {request.y}) published successfully"
        return response

    def handle_navigate_to_waypoint(self, request, response) -> NavigateToWaypoint.Response:
        """'/navigate_to_waypoint' 서비스 콜백: Nav2 ActionServer로 목표 전송 및 주행 수행"""
        self.get_logger().info(
            f"[NAVIGATION_MANAGER] 주행 요청 수신: (x={request.x:.2f}, y={request.y:.2f}, yaw={request.yaw:.2f})"
        )

        if not self.nav_client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error("Nav2 ActionServer (/navigate_to_pose) 연결 실패.")
            response.success = False
            response.message = "Nav2 ActionServer 연결 실패"
            return response

        frame_id = request.frame_id or "map"
        qx, qy, qz, qw = euler_to_quaternion(request.yaw)

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.frame_id = frame_id
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = request.x
        goal_msg.pose.pose.position.y = request.y
        goal_msg.pose.pose.position.z = 0.0
        goal_msg.pose.pose.orientation.x = qx
        goal_msg.pose.pose.orientation.y = qy
        goal_msg.pose.pose.orientation.z = qz
        goal_msg.pose.pose.orientation.w = qw

        # Nav2에 목표 전송 (Nav2 라이프사이클 활성화 시간을 고려하여 최대 5회 재시도)
        goal_handle = None
        for attempt in range(5):
            self.get_logger().info(f"Nav2 목표 발송 (시도 {attempt + 1}/5)...")
            send_goal_fut = self.nav_client.send_goal_async(goal_msg)
            while not send_goal_fut.done():
                time.sleep(0.05)

            goal_handle = send_goal_fut.result()
            if goal_handle and goal_handle.accepted:
                break

            self.get_logger().warn("Nav2 라이프사이클 노드 활성화 대기 중... 1초 후 재시도합니다.")
            time.sleep(1.0)

        if not goal_handle or not goal_handle.accepted:
            self.get_logger().error("Nav2 목표가 최종 거부되었습니다.")
            response.success = False
            response.message = "Nav2 목표 거부됨"
            return response

        self.get_logger().info("Nav2 목표 수락됨. 자율주행 진행 중...")
        result_fut = goal_handle.get_result_async()
        while not result_fut.done():
            time.sleep(0.05)

        result = result_fut.result()
        if result.status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info("Nav2 자율주행 도착 성공!")
            response.success = True
            response.message = "주행 성공 완료"
        else:
            self.get_logger().warn(f"Nav2 주행 실패 (상태: {result.status})")
            response.success = False
            response.message = f"Nav2 주행 실패 (상태: {result.status})"

        return response


def main(args=None):
    rclpy.init(args=args)
    node = NavigationManager()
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
