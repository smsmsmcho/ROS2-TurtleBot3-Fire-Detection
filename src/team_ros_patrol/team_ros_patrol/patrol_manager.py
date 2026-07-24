"""
patrol_manager_node.py
순찰 관리 노드 (PatrolManager)
==================================================
- ROS 2 인터페이스(Service, Topic, Action) 관리
- PatrolRoute 및 WaypointTaskProcessor를 조합하여 비동기 순찰 시나리오 지휘
"""

import asyncio
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from std_srvs.srv import Trigger
from nav2_msgs.action import NavigateToPose

from team_ros_interfaces.srv import StartPatrol
from team_ros_interfaces.msg import PatrolStatus

from .patrol_types import PatrolState, PatrolEvent, Waypoint
from .patrol_route import PatrolRoute
from .waypoint_task_processor import WaypointTaskProcessor


class PatrolManager(Node):
    """순찰 관리 노드"""

    def __init__(self):
        super().__init__("patrol_manager")

        # ---------------------------------------------------------
        # 1. 도메인 및 보조 객체 생성 (Node 주입 X -> 콜백 주입 O)
        # ---------------------------------------------------------
        self.route = PatrolRoute()

        # Node 전체 대신 Node의 logger 함수와 서비스 호출 메서드만 콜백으로 연결
        self.task_processor = WaypointTaskProcessor(
            capture_callback=self._request_capture_image,
            logger_callback=self.get_logger().info,
        )

        self.state = PatrolState.IDLE
        self._patrol_task = None
        self._current_goal_handle = None

        # ---------------------------------------------------------
        # 2. ROS 2 Interfaces
        # ---------------------------------------------------------
        self.start_srv = self.create_service(
            StartPatrol, "/start_patrol", self.handle_start_patrol
        )
        self.stop_srv = self.create_service(
            Trigger, "/stop_patrol", self.handle_stop_patrol
        )
        self.resume_srv = self.create_service(
            Trigger, "/resume_patrol", self.handle_resume_patrol
        )

        self.status_pub = self.create_publisher(PatrolStatus, "/patrol_status", 10)
        self.nav_client = ActionClient(self, NavigateToPose, "/navigation/move_to_pose")

        self.create_timer(1.0, self._publish_status)
        self.get_logger().info("PatrolManager 노드가 성공적으로 시작되었습니다.")

    # =============================================================
    # Task Processor용 콜백 메서드
    # =============================================================
    async def _request_capture_image(self) -> bool:
        """EvidenceRecorder 노드 등으로 사진 촬영 요청 서비스 연동 코루틴"""
        self.get_logger().info("카메라 노드로 증거 사진 촬영 요청 중...")
        # await self.save_evidence_client.call_async(...)
        await asyncio.sleep(1.0)  # 서비스 호출 모의 대기
        return True

    # =============================================================
    # Service Handlers
    # =============================================================
    def handle_start_patrol(self, request, response):
        if self.state not in [
            PatrolState.IDLE,
            PatrolState.COMPLETED,
            PatrolState.FAILED,
        ]:
            response.success = False
            response.message = f"시작 불가 상태: {self.state.name}"
            return response

        # PatrolRoute 경로 로드
        if not self.route.load_route(request.route_id):
            response.success = False
            response.message = f"경로 로드 실패: {request.route_id}"
            return response

        self._start_patrol_loop()
        response.success = True
        response.message = f"순찰 시작 성공 (경로: {request.route_id})"
        return response

    def handle_stop_patrol(self, request, response):
        if self.state in [PatrolState.IDLE, PatrolState.PAUSED]:
            response.success = True
            response.message = "이미 대기/일시정지 상태입니다."
            return response

        if self._current_goal_handle is not None:
            self._current_goal_handle.cancel_goal_async()

        if self._patrol_task is not None and not self._patrol_task.done():
            self._patrol_task.cancel()

        self.state = PatrolState.PAUSED
        self._publish_status()

        response.success = True
        response.message = (
            f"순찰이 인덱스 {self.route.current_index} 번에서 중단되었습니다."
        )
        return response

    def handle_resume_patrol(self, request, response):
        if self.state != PatrolState.PAUSED:
            response.success = False
            response.message = f"재개 불가 상태: {self.state.name}"
            return response

        self._start_patrol_loop()
        response.success = True
        response.message = f"인덱스 {self.route.current_index} 번 지점부터 재개 완료."
        return response

    # =============================================================
    # Core Scenario Loop
    # =============================================================
    def _start_patrol_loop(self):
        if self._patrol_task is not None and not self._patrol_task.done():
            self._patrol_task.cancel()

        self._patrol_task = asyncio.create_task(self._run_patrol_scenario())

    async def _run_patrol_scenario(self):
        """가독성 높은 순찰 시나리오 제어 메인 코루틴"""
        try:
            while True:
                wp = self.route.current_waypoint()
                if wp is None:
                    break

                # 1. Navigation 이동
                self.state = PatrolState.MOVING
                self._publish_status()

                if not await self._move_to_waypoint(wp):
                    self.state = PatrolState.FAILED
                    self._publish_status(event=PatrolEvent.NAVIGATION_FAILED)
                    return

                # 2. Waypoint 태스크 처리 (WaypointTaskProcessor 사용)
                self.state = PatrolState.EXECUTING_TASK
                self._publish_status()

                if not await self.task_processor.process(wp):
                    self.state = PatrolState.FAILED
                    self._publish_status(event=PatrolEvent.TASK_FAILED)
                    return

                # 다음 지점으로 이동
                if not self.route.has_next():
                    break
                self.route.advance()

            self.state = PatrolState.COMPLETED
            self._publish_status(event=PatrolEvent.PATROL_FINISHED)

        except asyncio.CancelledError:
            self.get_logger().info("순찰 시나리오 태스크가 정상적으로 중단되었습니다.")

    async def _move_to_waypoint(self, wp: Waypoint) -> bool:
        if not self.nav_client.wait_for_server(timeout_sec=3.0):
            return False

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.frame_id = "map"
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = wp.x
        goal_msg.pose.pose.position.y = wp.y

        send_goal_future = await self.nav_client.send_goal_async(goal_msg)
        self._current_goal_handle = send_goal_future

        if not send_goal_future.accepted:
            return False

        result_future = await send_goal_future.get_result_async()
        self._current_goal_handle = None
        return result_future.status == 4

    def _publish_status(self, event: PatrolEvent = PatrolEvent.NONE):
        msg = PatrolStatus()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.state = int(self.state)
        msg.event = int(event)
        msg.route_id = self.route.route_id
        msg.current_waypoint_index = self.route.current_index
        msg.total_waypoints = self.route.total_count

        wp = self.route.current_waypoint()
        msg.current_waypoint_id = wp.id if wp else 0
        msg.detail_message = (
            f"State: {self.state.name}, Index: {self.route.current_index}"
        )

        self.status_pub.publish(msg)



def main(args=None):
    rclpy.init(args=args)

    node = PatrolManager()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
