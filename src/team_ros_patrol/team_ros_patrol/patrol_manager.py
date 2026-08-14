"""
patrol_manager.py
team_ros_patrol - Patrol Manager Node
======================================================================
- 순찰 시나리오(경유지 순서 제어, 상태 관리)를 전담 관리하는 상위 오케스트레이션 노드입니다.
- Nav2 내비게이션 주행은 navigation_manager, 지점 태스크 수행은 patrol_task_node로 위임하여
  완벽한 3계층 단일 책임 원칙(SRP)을 준수합니다.
"""

import time
import threading
import rclpy
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from std_srvs.srv import Trigger
from std_msgs.msg import String

from team_ros_interfaces.srv import (
    StartPatrol,
    SetInitialPose,
    NavigateToWaypoint,
    WaypointTask,
    DetectFire,
)
from team_ros_interfaces.msg import PatrolStatus, RobotStatus

from .patrol_types import PatrolState, PatrolEvent, Waypoint
from .patrol_route import PatrolRoute


class PatrolManager(Node):
    """순찰 시나리오 오케스트레이션 전담 노드"""

    def __init__(self):
        super().__init__("patrol_manager")

        self.cb_group = ReentrantCallbackGroup()
        self.route = PatrolRoute()

        self.state = PatrolState.IDLE
        self._patrol_thread = None
        self._stop_requested = False
        self._initial_pose_needed = True

        # 통신 인터페이스 설정 (navigation_manager 및 patrol_task_node 서비스 클라이언트 활용)
        self._set_service()
        self.status_pub = self.create_publisher(PatrolStatus, "/patrol_status", 10)
        self.create_subscription(RobotStatus, "/robot_status", self._robot_status_callback, 10)
        self.tts_pub = self.create_publisher(String, "/tts/text", 10)

        self.set_initial_pose_client = self.create_client(
            SetInitialPose, "/set_initial_pose", callback_group=self.cb_group
        )

        self.nav_client = self.create_client(
            NavigateToWaypoint, "/navigate_to_waypoint", callback_group=self.cb_group
        )
        self.cancel_nav_client = self.create_client(
            Trigger, "/cancel_navigation", callback_group=self.cb_group
        )
        self.fire_detection_client = self.create_client(
            DetectFire, "/detect_fire", callback_group=self.cb_group
        )
        self.task_client = self.create_client(
            WaypointTask, "/execute_waypoint_task", callback_group=self.cb_group
        )

        # 주기적 상태 발행 타이머 (1.0초 간격)
        self.create_timer(1.0, self._publish_status)
        self.get_logger().info("PatrolManager 노드가 정상적으로 시작되었습니다.")

    def _set_service(self):
        self.start_srv = self.create_service(
            StartPatrol, "/start_patrol", self.handle_start_patrol, callback_group=self.cb_group
        )
        self.stop_srv = self.create_service(
            Trigger, "/stop_patrol", self.handle_stop_patrol, callback_group=self.cb_group
        )
        self.resume_srv = self.create_service(
            Trigger, "/resume_patrol", self.handle_resume_patrol, callback_group=self.cb_group
        )
        self.cancel_srv = self.create_service(
            Trigger, "/cancel_patrol", self.handle_cancel_patrol, callback_group=self.cb_group
        )

    def _set_state(self, new_state: PatrolState, event: PatrolEvent = PatrolEvent.NONE):
        if self.state == new_state:
            return

        previous_state = self.state
        self.state = new_state
        self.get_logger().info(f"[PATROL_STATE] {previous_state.name} -> {new_state.name}")
        self._publish_status(event)

    def _robot_status_callback(self, msg: RobotStatus):
        """전역 로봇 상태(/robot_status) 변화 감지 시 하이브리드 이벤트 처리"""
        new_robot_state = msg.state
        if hasattr(self, "_prev_global_robot_state") and self._prev_global_robot_state == new_robot_state:
            return

        prev_global_state = getattr(self, "_prev_global_robot_state", None)
        self._prev_global_robot_state = new_robot_state

        # 1. 순찰 주행/대기/실패 중(IDLE, COMPLETED 제외) REMOTE_CONTROL 전이 감지 시 -> 순찰 자율 일시정지 (PAUSED)
        if new_robot_state == "REMOTE_CONTROL" and self.state not in [PatrolState.IDLE, PatrolState.COMPLETED]:
            self.get_logger().info("🤖 [HYBRID EVENT] 전역 로봇 상태 REMOTE_CONTROL 감지: 순찰 일시정지(PAUSED)")
            self._stop_requested = True
            if self.cancel_nav_client.wait_for_service(timeout_sec=0.2):
                self.cancel_nav_client.call_async(Trigger.Request())
            self._set_state(PatrolState.PAUSED)

        # 2. REMOTE_CONTROL 종료 후 다시 PATROL 복귀 감지 시 -> 순찰 자율 이어서 재개 (MOVING)
        elif prev_global_state == "REMOTE_CONTROL" and new_robot_state == "PATROL" and self.state == PatrolState.PAUSED:
            self.get_logger().info("🤖 [HYBRID EVENT] 전역 로봇 상태 PATROL 복귀 감지: 순찰 이어서 재개(MOVING)")
            self._set_state(PatrolState.MOVING)
            self._start_patrol_thread()

    # =============================================================
    # Service Handlers
    # =============================================================
    def handle_start_patrol(self, request, response) -> StartPatrol.Response:
        self.get_logger().info(f"===> [SERVICE CALL] /start_patrol (route_id='{request.route_id}')")
        if self.state not in [
            PatrolState.IDLE,
            PatrolState.COMPLETED,
            PatrolState.FAILED,
        ]:
            response.success = False
            response.message = f"시작 불가 상태: 현재 로봇이 주행/활동 중입니다 (상태: {self.state.name})"
            self.get_logger().warn(response.message)
            return response

        if not self.route.load_route(request.route_id):
            response.success = False
            response.message = f"경로 로드 실패: '{request.route_id}' (등록된 경로: Traj1, Traj2 등)"
            self.get_logger().error(response.message)
            return response

        self._set_state(PatrolState.MOVING)
        self._start_patrol_thread()

        response.success = True
        response.message = f"순찰 시작 성공 (경로: {request.route_id})"
        return response

    def _cancel_current_navigation(self):
        if self.cancel_nav_client.wait_for_service(timeout_sec=0.5):
            self.get_logger().info("NavigationManager에 현재 진행 중인 주행 취소(/cancel_navigation) 요청 전송...")
            self.cancel_nav_client.call_async(Trigger.Request())

    def handle_stop_patrol(self, request, response) -> Trigger.Response:
        if self.state in [PatrolState.IDLE, PatrolState.PAUSED]:
            response.success = True
            response.message = "이미 대기/일시정지 상태입니다."
            return response

        self._stop_requested = True
        self._cancel_current_navigation()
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
        self.get_logger().info("===> [SERVICE CALL] /cancel_patrol 수신")

        if self.state == PatrolState.IDLE:
            response.success = True
            response.message = "이미 IDLE 상태이므로 취소 처리를 스킵합니다."
            self.get_logger().info(response.message)
            return response

        self._stop_requested = True
        self._cancel_current_navigation()
        if self._patrol_thread is not None and self._patrol_thread.is_alive():
            self._patrol_thread.join(timeout=1.0)
        self._stop_requested = False
        self.route.reset()
        self._set_state(PatrolState.IDLE, event=PatrolEvent.PATROL_CANCELLED)
        response.success = True
        response.message = "순찰이 취소되었으며 IDLE 상태로 초기화되었습니다."
        return response

    # =============================================================
    # Worker Thread Execution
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

    def _request_set_initial_pose(self, x: float, y: float, yaw: float, frame_id: str = "map") -> bool:
        self.get_logger().info("AMCL 위치 설정 서비스(/set_initial_pose) 대기 중...")
        if not self.set_initial_pose_client.wait_for_service(timeout_sec=5.0):
            self.get_logger().error("AMCL 초기위치 설정 서비스 대기 시간 초과!")
            return False

        req = SetInitialPose.Request()
        req.x = float(x)
        req.y = float(y)
        req.yaw = float(yaw)
        req.frame_id = str(frame_id or "map")
        self.get_logger().info(f"AMCL 위치 설정 서비스 요청 전송: x={x:.3f}, y={y:.3f}, yaw={yaw:.3f}")

        fut = self.set_initial_pose_client.call_async(req)
        while not fut.done():
            if self._stop_requested:
                return False
            time.sleep(0.05)

        res = fut.result()
        if res and res.success:
            self.get_logger().info("AMCL 위치 설정 서비스 응답 수신 완료!")
            return True
        else:
            msg = res.message if res else "응답 없음"
            self.get_logger().warn(f"AMCL 위치 설정 실패: {msg}")
            return False

    def _run_patrol_scenario(self):
        """순찰 시나리오 직관적인 순차 실행"""
        try:
            self.get_logger().info(
                f"[PATROL_START] 시나리오 개시: 경로ID='{self.route.route_id}', 총 {self.route.total_count}개 지점"
            )

            # 1. AMCL 초기 위치 보정 요청 (신규 순찰 시작 시 1회만 실행)
            if self._initial_pose_needed and self.route.initial_pose:
                init_p = self.route.initial_pose
                self.get_logger().info(f"신규 순찰 개시: AMCL 초기 위치 설정 중... (x={init_p.x}, y={init_p.y})")
                if self._request_set_initial_pose(init_p.x, init_p.y, init_p.yaw, self.route.frame_id):
                    self._initial_pose_needed = False
                    self.get_logger().info("✅ AMCL 초기 위치 설정 성공 -> 완료 플래그(_initial_pose_needed=False) 확정")
                else:
                    self.get_logger().warn("⚠️ AMCL 초기 위치 설정 실패 -> 재시도용 플래그 유지")
                time.sleep(1.0)
            else:
                self.get_logger().info(f"순찰 개시/재개 (지점 Index {self.route.current_index}): 현재 AMCL 위치 유지하며 계속 주행")

            # 2. 순차적 경유지 이동 및 태스크 위임 루프
            while not self._stop_requested:
                if self._stop_requested:
                    break
                wp = self.route.current_waypoint()

                if wp is None:
                    break

                self.get_logger().info(f"[PATROL] ===== 지점 이동 시작: '{wp.id}' (Index {self.route.current_index}) =====")
                self._set_state(PatrolState.MOVING)

                # navigation_manager 노드를 통해 주행 수행 (계층 분리)
                move_success = self._move_to_waypoint(wp)

                if self._stop_requested:
                    break

                if not move_success:
                    self.get_logger().error(f"[PATROL] 지점 '{wp.id}' 이동 실패 -> PAUSED 전환 및 NAVIGATION_FAILED 이벤트 발생")
                    self._set_state(PatrolState.PAUSED, event=PatrolEvent.NAVIGATION_FAILED)
                    return

                # 도착 후 대기/감시 태스크 수행 (PatrolTaskNode에 위임)
                self._set_state(PatrolState.EXECUTING_TASK)
                task_success = self._execute_waypoint_task(wp)

                # 태스크 종료 직후 항상 다음 경유지로 인덱스를 사전 전진!
                has_next = self.route.advance()

                if self._stop_requested or not task_success:
                    if not task_success:
                        self.get_logger().warn(f"[PATROL] 지점 '{wp.id}' 화재 감지/비상 중단 -> 순찰 일시정지(PAUSED) 및 원격제어 대기 (HAZARD_DETECTED)")
                        self._stop_requested = True
                        self._set_state(PatrolState.PAUSED, event=PatrolEvent.HAZARD_DETECTED)
                    break

                if not has_next:
                    self.get_logger().info("[PATROL] 모든 지점 이동 완료!")
                    break

            if not self._stop_requested and self.state != PatrolState.PAUSED:
                self.get_logger().info("[PATROL] 순찰 완수 -> COMPLETED 전이")
                self._set_state(PatrolState.COMPLETED, event=PatrolEvent.PATROL_FINISHED)
                time.sleep(1.0)
                self.route.reset()
                self._set_state(PatrolState.IDLE, event=PatrolEvent.NONE)
                self.get_logger().info("✅ [PATROL] 완수 후 자율 IDLE 초기화 완료")

        except Exception as e:
            self.get_logger().error(f"순찰 루프 예외 발생: {e}")
            self._set_state(PatrolState.FAILED, event=PatrolEvent.TASK_FAILED)
        finally:
            if fire_detection_started:
                self._stop_fire_detection()

            self.get_logger().info("🔥 Fire Detection 정리 완료")

    def _move_to_waypoint(self, wp: Waypoint) -> bool:
        """navigation_manager 서비스(/navigate_to_waypoint)를 통한 내비게이션 위임 호출"""
        if not self.nav_client.wait_for_service(timeout_sec=10.0):
            self.get_logger().error("NavigationManager 서비스 (/navigate_to_waypoint) 연결 실패.")
            return False

        req = NavigateToWaypoint.Request()
        req.x = wp.x
        req.y = wp.y
        req.yaw = wp.yaw
        req.frame_id = self.route.frame_id or "map"

        self.get_logger().info(f"NavigationManager로 이동 요청 전송: Waypoint '{wp.id}' (x={wp.x:.2f}, y={wp.y:.2f})")
        fut = self.nav_client.call_async(req)

        while not fut.done():
            time.sleep(0.05)

        res = fut.result()
        if res and res.success:
            self.get_logger().info(f"Waypoint '{wp.id}' 도착 완료!")
            return True

        msg = res.message if res else "응답 없음"
        self.get_logger().warn(f"Waypoint '{wp.id}' 이동 실패: {msg}")
        return False

    def _execute_waypoint_task(self, wp: Waypoint) -> bool:
        """PatrolTaskNode에 /execute_waypoint_task 서비스 위임 호출"""
        if not self.task_client.wait_for_service(timeout_sec=3.0):
            self.get_logger().warn("PatrolTaskNode 서비스 (/execute_waypoint_task) 연결 실패 -> 기본 대기 스킵 처리")
            time.sleep(getattr(wp, "task_param", 1.0))
            return True

        req = WaypointTask.Request()
        req.waypoint_id = str(wp.id)
        req.task_type = int(getattr(wp, "task_type", 1))

        self.get_logger().info(f"PatrolTaskNode로 태스크 요청 전송: Waypoint '{wp.id}' (Type={req.task_type})")
        fut = self.task_client.call_async(req)

        while not fut.done():
            if self._stop_requested:
                return False
            time.sleep(0.05)

        res = fut.result()
        if res and res.success:
            self.get_logger().info(f"Waypoint '{wp.id}' 태스크 성공: {res.message}")
            return True

        msg = res.message if res else "응답 없음"
        self.get_logger().warn(f"Waypoint '{wp.id}' 태스크 실패: {msg}")
        return False

    def _start_fire_detection(self) -> bool:
        if not self.fire_detection_client.wait_for_service(timeout_sec=2.0):
            self.get_logger().warn("/detect_fire service is not available")
            return False

        request = DetectFire.Request()
        request.enable = True

        self.get_logger().info("🔥 Fire Detection 시작 요청")
        future = self.fire_detection_client.call_async(request)

        while not future.done():
            if self._stop_requested:
                self.get_logger().warn("순찰 중지 요청으로 Fire Detection 시작 요청 취소")
                return False
            time.sleep(0.05)

        response = future.result()
        if response is None:
            self.get_logger().error("Fire Detection Service 응답 없음")
            return False

        if response.success:
            self.get_logger().info(f"🔥 {response.message}")
            return True

        self.get_logger().warn(f"Fire Detection 시작 실패: {response.message}")
        return False

    def _stop_fire_detection(self) -> bool:
        if not self.fire_detection_client.wait_for_service(timeout_sec=2.0):
            self.get_logger().warn("/detect_fire service is not available")
            return False

        request = DetectFire.Request()
        request.enable = False

        self.get_logger().info("🛑 Fire Detection 종료 요청")
        future = self.fire_detection_client.call_async(request)

        while not future.done():
            time.sleep(0.05)

        response = future.result()
        if response is None:
            self.get_logger().error("Fire Detection Service 응답 없음")
            return False

        if response.success:
            self.get_logger().info(f"🛑 {response.message}")
            return True

        self.get_logger().warn(f"Fire Detection 종료 실패: {response.message}")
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
            msg.temperature = 0.0
            msg.humidity = 0.0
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
