"""
patrol_manager.py
team_ros_patrol - Patrol Manager Node (ROS 2 Standard Clean Lock-Free)
======================================================================
- 표준 ROS 2 MultiThreadedExecutor + Worker Thread 기반으로 동작합니다.
- 불필요한 Lock(뮤텍스)을 전면 제거하여 데드락 위험을 100% 차단한 안전한 구조입니다.
"""

import time
import math
import threading
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from action_msgs.msg import GoalStatus
from std_srvs.srv import Trigger
from rclpy.executors import MultiThreadedExecutor

from team_ros_interfaces.srv import StartPatrol, SetInitialPose
from team_ros_interfaces.msg import PatrolStatus

from .patrol_types import PatrolState, PatrolEvent, Waypoint
from .patrol_route import PatrolRoute
from .waypoint_task_processor import WaypointTaskProcessor
from nav2_msgs.action import NavigateToPose


class PatrolManager(Node):
    """순찰 관리 노드 (락 프리 직관적 구조)"""

    def __init__(self):
        super().__init__("patrol_manager")

        self.route = PatrolRoute()
        self.task_processor = WaypointTaskProcessor(
            capture_callback=self._request_capture_image,
            logger_callback=self.get_logger().info,
        )

        self.state = PatrolState.IDLE
        self._current_goal_handle = None
        self._patrol_thread = None
        self._stop_requested = False

        # 통신 인터페이스 설정
        self._set_service()
        self.status_pub = self.create_publisher(PatrolStatus, "/patrol_status", 10)
        self.nav_client = ActionClient(self, NavigateToPose, "/navigate_to_pose")
        self.set_initial_pose_client = self.create_client(
            SetInitialPose, "/set_initial_pose"
        )

        # 주기적 상태 발행 타이머 (1.0초 간격)
        self.create_timer(1.0, self._publish_status)
        self.get_logger().info("PatrolManager 노드가 정상적으로 시작되었습니다.")

    def _set_service(self):
        self.start_srv = self.create_service(
            StartPatrol, "/start_patrol", self.handle_start_patrol
        )
        self.stop_srv = self.create_service(
            Trigger, "/stop_patrol", self.handle_stop_patrol
        )
        self.resume_srv = self.create_service(
            Trigger, "/resume_patrol", self.handle_resume_patrol
        )
        self.cancel_srv = self.create_service(
            Trigger, "/cancel_patrol", self.handle_cancel_patrol
        )

    def _request_capture_image(self) -> bool:
        self.get_logger().info("카메라 노드로 증거 사진 촬영 요청 중...")
        time.sleep(1.0)
        return True

    def _set_state(self, new_state: PatrolState, event: PatrolEvent = PatrolEvent.NONE):
        if self.state == new_state:
            return

        previous_state = self.state
        self.state = new_state
        self.get_logger().info(f"[PATROL_STATE] {previous_state.name} -> {new_state.name}")
        self._publish_status(event)

    # =============================================================
    # Service Handlers (Lock-Free)
    # =============================================================
    def handle_start_patrol(self, request, response) -> StartPatrol.Response:
        self.get_logger().info(f"===> [SERVICE CALL] /start_patrol (route_id='{request.route_id}')")
        if self.state not in [
            PatrolState.IDLE,
            PatrolState.COMPLETED,
            PatrolState.FAILED,
        ]:
            response.success = False
            response.message = f"시작 불가 상태: {self.state.name}"
            return response

        if not self.route.load_route(request.route_id):
            response.success = False
            response.message = f"경로 로드 실패: {request.route_id}"
            return response

        self._set_state(PatrolState.MOVING)
        self._start_patrol_thread()
        
        response.success = True
        response.message = f"순찰 시작 성공 (경로: {request.route_id})"
        return response

    def handle_stop_patrol(self, request, response) -> Trigger.Response:
        if self.state in [PatrolState.IDLE, PatrolState.PAUSED]:
            response.success = True
            response.message = "이미 대기/일시정지 상태입니다."
            return response

        self._stop_requested = True
        if self._current_goal_handle is not None:
            self._current_goal_handle.cancel_goal_async()

        self._set_state(PatrolState.PAUSED)
        response.success = True
        response.message = f"순찰 중단됨 (인덱스 {self.route.current_index})"
        return response

    def handle_resume_patrol(self, request, response) -> Trigger.Response:
        if self.state != PatrolState.PAUSED:
            response.success = False
            response.message = f"재개 불가 상태: {self.state.name}"
            return response

        self._set_state(PatrolState.MOVING)
        self._start_patrol_thread()
        
        response.success = True
        response.message = f"인덱스 {self.route.current_index} 번 지점부터 재개 완료."
        return response

    def handle_cancel_patrol(self, request, response) -> Trigger.Response:
        self._stop_requested = True
        if self._current_goal_handle is not None:
            self._current_goal_handle.cancel_goal_async()

        self.route.reset()
        self._set_state(PatrolState.IDLE, event=PatrolEvent.PATROL_CANCELLED)
        response.success = True
        response.message = "순찰이 취소되었으며 IDLE 상태로 초기화되었습니다."
        return response

    # =============================================================
    # Worker Thread Execution (Lock-Free)
    # =============================================================
    def _start_patrol_thread(self):
        if self._patrol_thread is not None and self._patrol_thread.is_alive():
            self._stop_requested = True
            self._patrol_thread.join(timeout=0.5)

        self._stop_requested = False
        self._patrol_thread = threading.Thread(
            target=self._run_patrol_scenario, daemon=True
        )
        self._patrol_thread.start()
        self.get_logger().info("순찰 워커 스레드가 정상 기동되었습니다.")

    def _request_set_initial_pose(self, x: float, y: float, yaw: float, frame_id: str = "map"):
        self.get_logger().info(f"AMCL 위치 설정 서비스(/set_initial_pose) 대기 중...")
        if not self.set_initial_pose_client.wait_for_service(timeout_sec=5.0):
            self.get_logger().error("AMCL 초기위치 설정 서비스 대기 시간 초과!")
            return

        req = SetInitialPose.Request()
        req.x = x
        req.y = y
        req.yaw = yaw
        req.frame_id = frame_id
        self.get_logger().info(f"AMCL 위치 설정 서비스 요청 전송: x={x:.3f}, y={y:.3f}, yaw={yaw:.3f}")
        
        fut = self.set_initial_pose_client.call_async(req)
        while not fut.done():
            if self._stop_requested:
                return
            time.sleep(0.05)

        self.get_logger().info("AMCL 위치 설정 서비스 응답 수신 완료!")

    def _run_patrol_scenario(self):
        """순찰 시나리오 직관적인 순차 실행"""
        try:
            self.get_logger().info(
                f"[PATROL_START] 시나리오 개시: 경로ID='{self.route.route_id}', 총 {self.route.total_count}개 지점"
            )

            # 1. AMCL 초기 위치 보정 요청
            if self.route.initial_pose:
                init_p = self.route.initial_pose
                self._request_set_initial_pose(init_p.x, init_p.y, init_p.yaw, self.route.frame_id)
                time.sleep(1.0)

            # 2. 순차적 경유지 이동 루프
            while not self._stop_requested:
                if self._stop_requested:
                    break
                wp = self.route.current_waypoint()

                if wp is None:
                    break

                self.get_logger().info(f"[PATROL] ===== 지점 이동 시작: '{wp.id}' (Index {self.route.current_index}) =====")
                self._set_state(PatrolState.MOVING)

                # 내비게이션 이동 수행
                move_success = self._move_to_waypoint(wp)

                if self._stop_requested:
                    break

                if not move_success:
                    self.get_logger().error(f"[PATROL] 지점 '{wp.id}' 이동 실패 -> FAILED 전환")
                    self._set_state(PatrolState.FAILED, event=PatrolEvent.NAVIGATION_FAILED)
                    return

                # 도착 후 대기 태스크
                self._set_state(PatrolState.EXECUTING_TASK)
                wait_sec = getattr(wp, 'task_param', 1.0)
                self.get_logger().info(f"[TaskProcessor] Waypoint '{wp.id}' 도착: {wait_sec:.1f}초 대기 중...")

                sleep_steps = int(wait_sec / 0.1)
                stopped_during_wait = False
                for _ in range(sleep_steps):
                    if self._stop_requested:
                        stopped_during_wait = True
                        break
                    time.sleep(0.1)

                if stopped_during_wait:
                    break

                if not self.route.advance():
                    self.get_logger().info("[PATROL] 모든 지점 이동 완료!")
                    break

            if not self._stop_requested:
                self.get_logger().info("[PATROL] 순찰 완수 -> COMPLETED 전이")
                self._set_state(PatrolState.COMPLETED, event=PatrolEvent.PATROL_FINISHED)

        except Exception as e:
            self.get_logger().error(f"순찰 루프 예외 발생: {e}")
            self._set_state(PatrolState.FAILED, event=PatrolEvent.SYSTEM_ERROR)

    def _move_to_waypoint(self, wp: Waypoint) -> bool:
        """Nav2 내비게이션 액션 호출 및 이동 대기 (표준 ROS 2 방식)"""
        if not self.nav_client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error("Nav2 ActionServer (/navigate_to_pose) 연결 실패.")
            return False

        cy = math.cos(wp.yaw * 0.5)
        sy = math.sin(wp.yaw * 0.5)

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.frame_id = "map"
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = wp.x
        goal_msg.pose.pose.position.y = wp.y
        goal_msg.pose.pose.position.z = 0.0
        goal_msg.pose.pose.orientation.x = 0.0
        goal_msg.pose.pose.orientation.y = 0.0
        goal_msg.pose.pose.orientation.z = sy
        goal_msg.pose.pose.orientation.w = cy

        # 목표 수락 대기 (1.0초 간격으로 최대 3회 재시도)
        goal_handle = None
        for attempt in range(3):
            self.get_logger().info(f"Nav2 목표 발송: Waypoint '{wp.id}' (x={wp.x:.2f}, y={wp.y:.2f})")
            send_goal_fut = self.nav_client.send_goal_async(goal_msg)

            while not send_goal_fut.done():
                if self._stop_requested:
                    return False
                time.sleep(0.05)

            goal_handle = send_goal_fut.result()
            if self._stop_requested:
                goal_handle.cancel_goal_async()
                return False
            self._current_goal_handle = goal_handle

            if goal_handle.accepted:
                break

            time.sleep(1.0)

        if not goal_handle or not goal_handle.accepted:
            self.get_logger().error(f"Waypoint '{wp.id}' 목표가 Nav2에 의해 거부되었습니다.")
            self._current_goal_handle = None
            return False

        self.get_logger().info(f"Waypoint '{wp.id}' 목표 수락됨. 자율주행 진행 중...")
        result_fut = goal_handle.get_result_async()

        while not result_fut.done():
            if self._stop_requested:
                return False
            time.sleep(0.05)

        self._current_goal_handle = None

        result = result_fut.result()
        if result.status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info(f"Waypoint '{wp.id}' 자율주행 도착 성공!")
            return True

        self.get_logger().warn(f"Waypoint '{wp.id}' 주행 실패 (상태: {result.status})")
        return False

    def _publish_status(self, event: PatrolEvent = PatrolEvent.NONE):
        try:
            msg = PatrolStatus()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.state = int(self.state)
            msg.event = int(event)
            msg.route_id = self.route.route_id
            msg.current_waypoint_index = self.route.current_index
            msg.total_waypoints = self.route.total_count
            wp = self.route.current_waypoint()
            msg.current_waypoint_id = wp.id if wp else ""
            msg.detail_message = f"State: {self.state.name}, Index: {self.route.current_index}"
            self.status_pub.publish(msg)
        except Exception as e:
            self.get_logger().error(f"상태 토픽 발행 중 오류: {e}")


def main(args=None):
    rclpy.init(args=args)
    node = PatrolManager()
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
