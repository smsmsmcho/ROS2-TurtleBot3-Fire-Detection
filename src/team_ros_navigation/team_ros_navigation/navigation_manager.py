"""
navigation_manager.py
team_ros_navigation - Navigation Manager Node
======================================================================
- Nav2 내비게이션 스택 연동 및 주행 관련 서비스 제공을 전담합니다.
- /navigate_to_waypoint: 지정된 좌표로 이동 (블로킹 서비스)
- /set_initial_pose: AMCL 초기 위치 설정
- /cancel_navigation: 현재 진행 중인 주행 즉시 취소
"""

import math
import time
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.action.client import ClientGoalHandle, GoalStatus

from nav2_msgs.action import NavigateToPose
from std_srvs.srv import Trigger
from team_ros_interfaces.srv import NavigateToWaypoint, SetInitialPose
from geometry_msgs.msg import PoseWithCovarianceStamped, PoseStamped


def euler_to_quaternion(yaw, pitch=0.0, roll=0.0):
    """Yaw(라디안) 각도를 Quaternion(x,y,z,w)으로 변환 (외부 라이브러리 의존 없음)"""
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
    """Nav2 스택 연동 및 내비게이션 서비스 제공 노드"""

    def __init__(self):
        super().__init__('navigation_manager')
        # 여러 서비스/액션 콜백 동시 처리를 위한 ReentrantCallbackGroup
        self.cb_group = ReentrantCallbackGroup()

        # Nav2 액션 클라이언트
        self._nav_action_client = ActionClient(self, NavigateToPose, 'navigate_to_pose', callback_group=self.cb_group)

        # AMCL 초기 위치 발행기 (절대 경로 '/initialpose' 사용)
        self._initial_pose_pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)

        # 현재 진행 중인 Nav2 목표 핸들
        self._goal_handle: ClientGoalHandle | None = None

        # 시작 지점 좌표 관련 노드 파라미터 선언 (기본값 설정)
        self.declare_parameter('start_x', 0.0)
        self.declare_parameter('start_y', 0.0)
        self.declare_parameter('start_yaw', 0.0)
        self.declare_parameter('start_frame_id', 'map')

        # 서비스 서버 생성
        self.create_service(
            NavigateToWaypoint, '/navigate_to_waypoint', self.handle_navigate_to_waypoint, callback_group=self.cb_group
        )
        self.create_service(
            SetInitialPose, '/set_initial_pose', self.handle_set_initial_pose, callback_group=self.cb_group
        )
        # <<< 핵심: 주행 취소 서비스 >>>
        self.create_service(
            Trigger, '/cancel_navigation', self.handle_cancel_navigation, callback_group=self.cb_group
        )

        # 시작 지점 이동 서비스 추가
        self.create_service(
            Trigger, '/navigate_to_start', self.handle_navigate_to_start, callback_group=self.cb_group
        )

        self.get_logger().info("NavigationManager 노드가 시작되었습니다.")

    def handle_set_initial_pose(self, request: SetInitialPose.Request, response: SetInitialPose.Response):
        """/set_initial_pose 서비스 핸들러: AMCL 초기 위치 설정"""
        req_x = float(request.x)
        req_y = float(request.y)
        req_yaw = float(request.yaw)

        # 요청 좌표가 (0,0,0)인 경우 노드 인자/파라미터(YAML 기반 기본 시작 위치) 사용
        if req_x == 0.0 and req_y == 0.0 and req_yaw == 0.0:
            req_x = float(self.get_parameter('start_x').value)
            req_y = float(self.get_parameter('start_y').value)
            req_yaw = float(self.get_parameter('start_yaw').value)

        frame_id = request.frame_id or str(self.get_parameter('start_frame_id').value) or "map"
        qx, qy, qz, qw = euler_to_quaternion(req_yaw)

        self.get_logger().info(
            f"초기 위치 설정 요청 수신: (x={req_x:.3f}, y={req_y:.3f}, yaw={req_yaw:.3f}, frame_id='{frame_id}')"
        )

        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = frame_id
        msg.pose.pose.position.x = req_x
        msg.pose.pose.position.y = req_y
        msg.pose.pose.position.z = 0.0
        msg.pose.pose.orientation.x = qx
        msg.pose.pose.orientation.y = qy
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw

        msg.pose.covariance[0] = 0.25
        msg.pose.covariance[7] = 0.25
        msg.pose.covariance[35] = 0.0685

        # AMCL 수신을 확실히 보장하기 위해 5회 퍼블리시
        for _ in range(5):
            msg.header.stamp = self.get_clock().now().to_msg()
            self._initial_pose_pub.publish(msg)
            time.sleep(0.05)

        response.success = True
        response.message = f"AMCL 초기 위치(x:{req_x:.3f}, y:{req_y:.3f}) 발행 완료"
        return response

    def _send_nav_goal(self, x: float, y: float, yaw: float, frame_id: str = "map") -> tuple[bool, str]:
        """Nav2 Action Server로 목표 좌표를 전달하고 결과를 대기하는 공통 헬퍼 메서드"""
        if not self._nav_action_client.wait_for_server(timeout_sec=5.0):
            self.get_logger().error("Nav2 액션 서버('navigate_to_pose')를 찾을 수 없습니다.")
            return False, "Nav2 action server not available"

        target_frame = frame_id or "map"
        qx, qy, qz, qw = euler_to_quaternion(yaw)

        goal_pose = PoseStamped()
        goal_pose.header.frame_id = target_frame
        goal_pose.header.stamp = self.get_clock().now().to_msg()
        goal_pose.pose.position.x = float(x)
        goal_pose.pose.position.y = float(y)
        goal_pose.pose.position.z = 0.0
        goal_pose.pose.orientation.x = qx
        goal_pose.pose.orientation.y = qy
        goal_pose.pose.orientation.z = qz
        goal_pose.pose.orientation.w = qw

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose = goal_pose

        self._goal_handle = None
        for attempt in range(5):
            self.get_logger().info(f"Nav2 목표 발송 (시도 {attempt + 1}/5): (x={x:.2f}, y={y:.2f})")
            send_goal_future = self._nav_action_client.send_goal_async(goal_msg)

            while not send_goal_future.done():
                time.sleep(0.05)

            goal_handle = send_goal_future.result()
            if goal_handle and goal_handle.accepted:
                self._goal_handle = goal_handle
                break

            self.get_logger().warn(f"Nav2 라이프사이클 노드 활성화 대기 중... (시도 {attempt + 1}/5 거절됨, 1초 후 재시도)")
            time.sleep(1.0)

        if not self._goal_handle or not self._goal_handle.accepted:
            self.get_logger().error("Nav2 목표가 최종 거부되었습니다.")
            self._goal_handle = None
            return False, "Goal rejected by Nav2"

        self.get_logger().info("Nav2 목표가 수락되었습니다. 주행 완료 및 결과 대기 중...")
        get_result_future = self._goal_handle.get_result_async()
        while not get_result_future.done():
            time.sleep(0.05)

        status = get_result_future.result().status

        self._goal_handle = None

        if status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info("목표 지점 도착 성공!")
            return True, "Goal reached successfully"
        elif status == GoalStatus.STATUS_CANCELED:
            self.get_logger().info("외부 요청에 의해 주행이 취소되었습니다.")
            return False, "Navigation was canceled"
        else:
            self.get_logger().warn(f"목표 지점 이동 실패 (상태: {status})")
            return False, f"Navigation failed with status: {status}"

    def handle_navigate_to_waypoint(self, request: NavigateToWaypoint.Request, response: NavigateToWaypoint.Response):
        """/navigate_to_waypoint 서비스 핸들러: Nav2로 목표 지점 전송 및 결과 대기"""
        success, message = self._send_nav_goal(request.x, request.y, request.yaw, request.frame_id)
        response.success = success
        response.message = message
        return response

    def handle_navigate_to_start(self, request: Trigger.Request, response: Trigger.Response):
        """/navigate_to_start 서비스 핸들러: 노드 파라미터로 설정된 시작 지점으로 복귀 주행"""
        self.get_logger().info("시작 지점으로 자율주행 복귀 시작")
        
        start_x = float(self.get_parameter('start_x').value)
        start_y = float(self.get_parameter('start_y').value)
        start_yaw = float(self.get_parameter('start_yaw').value)
        start_frame = str(self.get_parameter('start_frame_id').value or "map")

        self.get_logger().info(f"시작 위치 좌표: x={start_x}, y={start_y}, yaw={start_yaw}, frame_id={start_frame}")
        success, message = self._send_nav_goal(start_x, start_y, start_yaw, start_frame)
        
        response.success = success
        response.message = message
        return response

    def handle_cancel_navigation(self, request: Trigger.Request, response: Trigger.Response):
        """/cancel_navigation 서비스 핸들러: 현재 진행 중인 Nav2 목표 취소"""
        if self._goal_handle:
            self.get_logger().info("현재 진행 중인 Nav2 목표를 취소합니다...")
            self._goal_handle.cancel_goal_async()
            response.success = True
            response.message = "Nav2 goal cancellation requested."
        else:
            self.get_logger().warn("취소할 수 있는 활성화된 Nav2 목표가 없습니다.")
            response.success = False
            response.message = "No active navigation goal to cancel."

        return response


def main(args=None):
    rclpy.init(args=args)
    node = NavigationManager()
    # 주행 중 취소 요청을 동시에 처리하려면 MultiThreadedExecutor가 필수입니다.
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
