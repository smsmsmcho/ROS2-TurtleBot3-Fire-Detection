"""
patrol_manager.py
team_ros_patrol - Patrol Manager Node (ROS 2 Standard Multi-Threaded)
======================================================================
- 표준 ROS 2 MultiThreadedExecutor + Worker Thread 기반으로 동작합니다.
- 복잡한 asyncio 스레드 없이 직관적이고 안정적으로 순찰 시나리오를 전담 관리합니다.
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

from team_ros_interfaces.srv import StartPatrol, DebugPatrol, SetInitialPose
from team_ros_interfaces.msg import PatrolStatus

from .patrol_types import PatrolState, PatrolEvent, Waypoint
from .patrol_route import PatrolRoute
from .waypoint_task_processor import WaypointTaskProcessor
from nav2_msgs.action import NavigateToPose


class PatrolManager(Node):
    """순찰 관리 노드 (표준 멀티스레드 구조)"""

    def __init__(self):
        super().__init__("patrol_manager")

        # 스레드 동기화를 위한 Re-entrant Lock
        self._lock = threading.RLock()

        # 1. 도메인 및 보조 객체 생성
        self.route = PatrolRoute()
        self.task_processor = WaypointTaskProcessor(
            capture_callback=self._request_capture_image,
            logger_callback=self.get_logger().info,
        )

        self.state = PatrolState.IDLE
        self._current_goal_handle = None
        self._patrol_thread = None
        self._stop_requested = False

        # 2. 통신 인터페이스 설정
        self._set_service()
        self.status_pub = self.create_publisher(PatrolStatus, "/patrol_status", 10)
        self.nav_client = ActionClient(self, NavigateToPose, "/navigate_to_pose")
        self.set_initial_pose_client = self.create_client(
            SetInitialPose, "/set_initial_pose"
        )

        # 3. 주기적 상태 발행 타이머 (1.0초 간격)
        self.create_timer(1.0, self._publish_status)
        self.get_logger().info("PatrolManager 노드가 성공적으로 시작되었습니다.")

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
        """사진 촬영 요청 콜백"""
        self.get_logger().info("카메라 노드로 증거 사진 촬영 요청 중...")
        time.sleep(1.0)
        return True

    def _set_state(self, new_state: PatrolState, event: PatrolEvent = PatrolEvent.NONE):
        """PatrolManager의 내부 상태 변경 및 상태 메세지 발행"""
        if self.state == new_state:
            return

        previous_state = self.state
        self.state = new_state
        self.get_logger().info(f"[PATROL_STATE] {previous_state.name} -> {new_state.name}")
        self._publish_status(event)

    # =============================================================
    # Service Handlers
    # =============================================================
    def handle_start_patrol(self, request, response) -> StartPatrol.Response:
        """'/start_patrol' 서비스 콜백: 즉시 response 반환 후 워커 스레드 기동"""
        self.get_logger().info(f"===> [SERVICE CALL] /start_patrol received (route_id='{request.route_id}')")
        with self._lock:
            if self.state not in [
                PatrolState.IDLE,
                PatrolState.COMPLETED,
                PatrolState.FAILED,
            ]:
                response.success = False
                response.message = f"시작 불가 상태: {self.state.name}"
                self.get_logger().warn(f"===> [SERVICE CALL] 시작 거부됨: {response.message}")
                return response

            if not self.route.load_route(request.route_id):
                response.success = False
                self.get_logger().error(f"경로 로드 실패: {request.route_id}")
                response.message = f"경로 로드 실패: {request.route_id}"
                return response

            self._start_patrol_thread()
            response.success = True
            response.message = f"순찰 시작 성공 (경로: {request.route_id})"
            self.get_logger().info(f"===> [SERVICE CALL] /start_patrol 응답 완료: {response.message}")
        return response

    def handle_stop_patrol(self, request, response) -> Trigger.Response:
        """'/stop_patrol' 서비스 콜백"""
        with self._lock:
            if self.state in [PatrolState.IDLE, PatrolState.PAUSED]:
                response.success = True
                response.message = "이미 대기/일시정지 상태입니다."
                return response

            self._stop_requested = True
            if self._current_goal_handle is not None:
                self._current_goal_handle.cancel_goal_async()

            self._set_state(PatrolState.PAUSED)
            response.success = True
            response.message = f"순찰이 인덱스 {self.route.current_index} 번에서 중단되었습니다."
        return response

    def handle_resume_patrol(self, request, response) -> Trigger.Response:
        """'/resume_patrol' 서비스 콜백"""
        with self._lock:
            if self.state != PatrolState.PAUSED:
                response.success = False
                response.message = f"재개 불가 상태: {self.state.name}"
                return response

            self._start_patrol_thread()
            response.success = True
            response.message = f"인덱스 {self.route.current_index} 번 지점부터 재개 완료."
        return response

    def handle_cancel_patrol(self, request, response) -> Trigger.Response:
        """'/cancel_patrol' 서비스 콜백"""
        with self._lock:
            self._stop_requested = True
            if self._current_goal_handle is not None:
                self._current_goal_handle.cancel_goal_async()

            self.route.reset()
            self._set_state(PatrolState.IDLE)
            response.success = True
            response.message = "순찰이 취소되었으며 대기(IDLE) 상태로 초기화되었습니다."
        return response

    # =============================================================
    # Worker Thread Execution
    # =============================================================
    def _start_patrol_thread(self):
        """별도 워커 스레드에서 순찰 시나리오 시작"""
        # 참고: 이 함수는 항상 self._lock이 잠긴 상태에서 호출됩니다.
        self._stop_requested = False
        if self._patrol_thread is None or not self._patrol_thread.is_alive():
            self._patrol_thread = threading.Thread(
                target=self._run_patrol_scenario, daemon=True
            )
            self._patrol_thread.start()

    def _request_set_initial_pose(self, x: float, y: float, yaw: float, frame_id: str = "map"):
        """navigation_manager로 AMCL 초기 위치 설정 서비스 요청"""
        if not self.set_initial_pose_client.service_is_ready():
            self.get_logger().warn("navigation_manager /set_initial_pose 서비스 대기 중...")
            if not self.set_initial_pose_client.wait_for_service(timeout_sec=1.0):
                self.get_logger().warn("AMCL 초기위치 설정을 스킵합니다.")
                return

        req = SetInitialPose.Request()
        req.x = x
        req.y = y
        req.yaw = yaw
        req.frame_id = frame_id
        self.get_logger().info(f"AMCL 초기 위치 설정 요청 전송: x={x:.3f}, y={y:.3f}, yaw={yaw:.3f}")
        self.set_initial_pose_client.call_async(req)

    def _run_patrol_scenario(self):
        """독립 스레드에서 실행되는 순찰 시나리오 메인 루프"""
        try:
            # 1. 초기 위치 보정 요청
            if self.route.initial_pose:
                init_p = self.route.initial_pose
                self._request_set_initial_pose(init_p.x, init_p.y, init_p.yaw, self.route.frame_id)

            # 2. 순차적 경유지 이동 루프
            while not self._stop_requested:
                with self._lock:
                    # 루프 시작 시 중단 요청 확인
                    if self._stop_requested:
                        break
                    wp = self.route.current_waypoint()

                if wp is None:
                    # 더 이상 경유지가 없으면 루프 종료
                    break

                # 내비게이션 주행
                with self._lock:
                    self._set_state(PatrolState.MOVING)

                # --- Lock 해제 상태에서 장시간 소요 작업 수행 ---
                move_success = self._move_to_waypoint(wp)
                # --- 장시간 소요 작업 완료 ---

                # 이동 결과 처리
                with self._lock:
                    if self._stop_requested:
                        break  # 중단 요청 시 루프 종료

                    if not move_success:
                        self._set_state(PatrolState.FAILED, event=PatrolEvent.NAVIGATION_FAILED)
                        return  # 시나리오 전체 실패로 종료

                # 도착 후 대기 태스크
                with self._lock:
                    self._set_state(PatrolState.EXECUTING_TASK)

                wait_sec = getattr(wp, 'task_param', 1.0)
                self.get_logger().info(f"[TaskProcessor] Waypoint '{wp.id}' 도착: {wait_sec:.1f}초 대기 중...")

                # --- Lock 해제 상태에서 장시간 소요 작업 수행 ---
                # 대기 중 취소 요청 체크
                sleep_steps = int(wait_sec / 0.1)
                stopped_during_wait = False
                for _ in range(sleep_steps):
                    with self._lock:
                        if self._stop_requested:
                            stopped_during_wait = True
                            break
                    time.sleep(0.1)

                if stopped_during_wait:
                    break # 중단 요청 시 루프 종료
                # --- 장시간 소요 작업 완료 ---

                # 다음 포인트 진행
                with self._lock:
                    if not self.route.advance():
                        break # 마지막 경유지였으면 루프 종료

            # 순찰 루프 정상 종료 후
            with self._lock:
                if not self._stop_requested:
                    self._set_state(PatrolState.COMPLETED, event=PatrolEvent.PATROL_FINISHED)

        except Exception as e:
            self.get_logger().error(f"순찰 루프 예외 발생: {e}")
            with self._lock:
                self._set_state(PatrolState.FAILED, event=PatrolEvent.SYSTEM_ERROR)

    def _move_to_waypoint(self, wp: Waypoint) -> bool:
        """독립 워커 스레드에서 Nav2 액션을 요청하고 도착 결과를 수신"""
        if not self.nav_client.server_is_ready():
            self.get_logger().warn("Nav2 ActionServer (/navigate_to_pose) 대기 중...")
            for _ in range(30):
                if self.nav_client.server_is_ready() or self._stop_requested:
                    break
                time.sleep(0.1)

            if not self.nav_client.server_is_ready() or self._stop_requested:
                self.get_logger().error("Nav2 ActionServer 연결 실패.")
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

        self.get_logger().info(f"Nav2 목표 발송: Waypoint '{wp.id}' (x={wp.x:.2f}, y={wp.y:.2f})")
        send_goal_fut = self.nav_client.send_goal_async(goal_msg)

        # Worker Thread에서 rclpy Future 수신 대기 (스레드가 분리되어 있어 완전 안전)
        while not send_goal_fut.done():
            with self._lock:
                if self._stop_requested:
                    return False
            time.sleep(0.05)

        goal_handle = send_goal_fut.result()
        with self._lock:
            if self._stop_requested:
                goal_handle.cancel_goal_async()
                return False
            self._current_goal_handle = goal_handle

        if not goal_handle.accepted:
            self.get_logger().error(f"Waypoint '{wp.id}' 목표가 Nav2에 의해 거부되었습니다.")
            with self._lock:
                self._current_goal_handle = None
            return False

        self.get_logger().info(f"Waypoint '{wp.id}' 목표 수락됨. 자율주행 진행 중...")
        result_fut = goal_handle.get_result_async()

        while not result_fut.done():
            with self._lock:
                if self._stop_requested:
                    # 서비스 핸들러가 이미 cancel_goal_async()를 호출했으므로,
                    # 여기서는 스레드를 안전하게 종료하기만 하면 됩니다.
                    return False
            time.sleep(0.05)

        with self._lock:
            self._current_goal_handle = None

        result = result_fut.result()
        if result.status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info(f"Waypoint '{wp.id}' 자율주행 도착 성공!")
            return True

        self.get_logger().warn(f"Waypoint '{wp.id}' 주행 실패 (상태: {result.status})")
        return False

    def _publish_status(self, event: PatrolEvent = PatrolEvent.NONE):
        """PatrolStatus 주기적 토픽 퍼블리시"""
        with self._lock:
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
