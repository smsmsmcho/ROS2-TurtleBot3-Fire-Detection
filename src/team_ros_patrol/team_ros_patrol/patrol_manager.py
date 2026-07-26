"""
patrol_manager.py
순찰 시나리오 관리 노드 (PatrolManager)
======================================================================
- state_manager로부터 순찰 시작/중지/재개 명령을 Service로 수신합니다.
- PatrolRoute를 통해 순찰 경로(waypoints)를 관리합니다.
- navigation_manager(가칭)에 Action으로 이동을 지시합니다.
- WaypointTaskProcessor를 통해 각 지점 도착 후 작업을 수행합니다.
- 순찰 진행 상태와 결과를 /patrol_status 토픽으로 state_manager에 보고합니다.
- ROS 콜백과 순찰 시나리오가 서로를 차단하지 않도록 Multi-threading과 asyncio를 함께 사용합니다.

Architecture:
----------------------------------------------------------------------
        Service (from state_manager)
/start_patrol, /stop_patrol, /resume_patrol
        │
        ▼
+--------------------------------+
|         PatrolManager          |  <- patrol_manager.py (ROS Node)
|--------------------------------|
|  - ROS Services & Publisher    |
|  - Navigation Action Client    |
|  - PatrolRoute (Data)          |
|  - WaypointTaskProcessor (Task)|
|  - asyncio Patrol Loop (Async) |
+--------------------------------+
        │
        ├─ Action ───────────────► navigation_manager (/navigate_to_pose)
        │
        └─ Topic ────────────────► state_manager (/patrol_status)
"""

import asyncio
import threading
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from action_msgs.msg import GoalStatus
from std_srvs.srv import Trigger
from rclpy.executors import MultiThreadedExecutor

# TODO: team_ros_interfaces에 NavigateToWaypoint.action 정의 후 아래 주석 해제
# from team_ros_interfaces.action import NavigateToWaypoint
from team_ros_interfaces.srv import StartPatrol, DebugPatrol
from team_ros_interfaces.msg import PatrolStatus

from .patrol_types import PatrolState, PatrolEvent, Waypoint
from .patrol_route import PatrolRoute
from .waypoint_task_processor import WaypointTaskProcessor

# 임시로 Nav2의 액션을 사용합니다. 향후 navigation_manager가 구현되면
# team_ros_interfaces에 정의된 자체 액션으로 교체해야 합니다.
from nav2_msgs.action import NavigateToPose as NavigateToWaypoint


class PatrolManager(Node):
    """순찰 관리 노드"""

    def __init__(self):
        super().__init__("patrol_manager")

        # ---------------------------------------------------------
        # 1. 도메인 및 보조 객체 생성
        # ---------------------------------------------------------
        self.loop = asyncio.get_event_loop()
        self.route = PatrolRoute()

        # Node 전체 대신 Node의 logger 함수와 서비스 호출 메서드만 콜백으로 연결
        self.task_processor = WaypointTaskProcessor(
            capture_callback=self._request_capture_image,
            logger_callback=self.get_logger().info,
        )

        self.state = PatrolState.IDLE
        self._patrol_task = None
        self._current_goal_handle = None


        self._set_service()

        self.status_pub = self.create_publisher(PatrolStatus, "/patrol_status", 10)

        # TODO: navigation_manager가 제공할 액션 서버 이름으로 변경해야 합니다.
        # 예: "/navigation/navigate_to_waypoint"
        self.nav_client = ActionClient(self, NavigateToWaypoint, "/navigate_to_pose")

        # self.debug_srv = self.create_service(
        #     DebugPatrol, "/debug/patrol", self.handle_debug_patrol
        # )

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

    # =============================================================
    # Task Processor용 콜백 메서드
    # =============================================================
    async def _request_capture_image(self) -> bool:
        """EvidenceRecorder 노드 등으로 사진 촬영 요청 서비스 연동 코루틴"""
        self.get_logger().info("카메라 노드로 증거 사진 촬영 요청 중...")
        # await self.save_evidence_client.call_async(...)
        await asyncio.sleep(1.0)  # 서비스 호출 모의 대기
        return True

    def _set_state(self, new_state: PatrolState, event: PatrolEvent = PatrolEvent.NONE):
        """
        PatrolManager의 내부 상태를 변경하고, 상태 전이 로그를 출력하며,
        외부로 상태 메시지를 발행합니다.
        """
        if self.state == new_state:
            return  # 상태 변경이 없으면 아무것도 하지 않음

        previous_state = self.state
        self.state = new_state
        self.get_logger().info(f"[PATROL_STATE] {previous_state.name} -> {new_state.name}")
        self._publish_status(event)

    # =============================================================
    # Service Handlers
    # =============================================================
    def handle_start_patrol(self, request, response) -> StartPatrol.Response:
        """'/start_patrol' 서비스 콜백.

        이 함수는 MultiThreadedExecutor의 스레드에서 실행되므로, 오래 걸리는 작업을 수행하면 안 됩니다.
        순찰 시나리오는 asyncio 루프에 작업을 위임하고 즉시 반환합니다."""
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
            self.get_logger().error(f"경로 로드 실패: {request.route_id}")
            response.message = f"경로 로드 실패: {request.route_id}"
            return response

        self._start_patrol_loop()
        response.success = True
        response.message = f"순찰 시작 성공 (경로: {request.route_id})"
        return response

    def handle_stop_patrol(self, request, response) -> Trigger.Response:
        """'/stop_patrol' 서비스 콜백.

        진행 중인 내비게이션 액션을 취소하고, asyncio 태스크를 취소하여 순찰을 중단시킵니다.
        """
        if self.state in [PatrolState.IDLE, PatrolState.PAUSED]:
            response.success = True
            response.message = "이미 대기/일시정지 상태입니다."
            return response

        if self._current_goal_handle is not None:
            self._current_goal_handle.cancel_goal_async()

        if self._patrol_task is not None and not self._patrol_task.done():
            self._patrol_task.cancel()

        self._set_state(PatrolState.PAUSED)

        response.success = True
        response.message = (
            f"순찰이 인덱스 {self.route.current_index} 번에서 중단되었습니다."
        )
        return response

    def handle_resume_patrol(self, request, response) -> Trigger.Response:
        """'/resume_patrol' 서비스 콜백.

        PAUSED 상태에서 순찰을 재개합니다.
        중단되었던 지점부터 다시 시나리오 루프를 시작합니다.
        """
        if self.state != PatrolState.PAUSED:
            response.success = False
            response.message = f"재개 불가 상태: {self.state.name}"
            return response

        self._start_patrol_loop()
        response.success = True
        response.message = f"인덱스 {self.route.current_index} 번 지점부터 재개 완료."
        return response

    # def handle_debug_patrol(self, request, response) -> DebugPatrol.Response:
    #     self.get_logger().info(
    #         f"Debug command received: {request.command} with index {request.index}"
    #     )
    #     # TODO: Implement debug commands
    #     # if request.command == "skip_waypoint":
    #     #     ...
    #
    #     response.success = True
    #     response.message = "Debug command received (not yet implemented)."
    #     return response

    # =============================================================
    # Core Scenario Loop
    # =============================================================
    def _start_patrol_loop(self):
        """순찰 시나리오 태스크를 asyncio 이벤트 루프에서 실행하도록 요청합니다.

        ROS 서비스 콜백(Executor 스레드)에서 직접 `await`를 호출할 수 없으므로,
        별도의 `asyncio` 스레드에서 코루틴을 실행시키기 위해 `run_coroutine_threadsafe`를 사용합니다.
        """
        if self._patrol_task is None or self._patrol_task.done():
            self.get_logger().info("Starting new patrol scenario task.")
            self._patrol_task = asyncio.run_coroutine_threadsafe(
                self._run_patrol_scenario(), self.loop
            )

    async def _run_patrol_scenario(self):
        """순찰 시나리오의 메인 로직을 담고 있는 코루틴.

        이 코루틴은 `main` 함수에서 생성된 별도의 asyncio 스레드에서 실행됩니다.
        `await`를 통해 I/O 작업(이동, 태스크 처리) 동안 제어권을 이벤트 루프에 양보하여
        다른 비동기 작업이 실행될 수 있도록 합니다. (현재는 다른 작업이 없지만 확장 가능)
        """
        try:
            while True:
                wp = self.route.current_waypoint()
                if wp is None:
                    break

                # 1. Navigation 이동
                self._set_state(PatrolState.MOVING)

                if not await self._move_to_waypoint(wp):
                    self._set_state(PatrolState.FAILED, event=PatrolEvent.NAVIGATION_FAILED)
                    return

                # 2. Waypoint 태스크 처리 (WaypointTaskProcessor 사용)
                self._set_state(PatrolState.EXECUTING_TASK)

                if not await self.task_processor.process(wp):
                    self._set_state(PatrolState.FAILED, event=PatrolEvent.TASK_FAILED)
                    return

                # 다음 지점으로 이동
                if not self.route.advance():
                    break # 마지막 지점이었으면 루프 종료

            self._set_state(PatrolState.COMPLETED, event=PatrolEvent.PATROL_FINISHED)

        except asyncio.CancelledError:
            self.get_logger().info("순찰 시나리오 태스크가 정상적으로 중단되었습니다.")

    async def _move_to_waypoint(self, wp: Waypoint) -> bool:
        """지정된 Waypoint로 이동하기 위해 내비게이션 액션을 호출하고 결과를 기다립니다.

        :return: 이동 성공 시 True, 실패 또는 취소 시 False
        """
        if not self.nav_client.wait_for_server(timeout_sec=3.0):
            self.get_logger().error("Navigation action server is not available.")
            return False

        goal_msg = NavigateToWaypoint.Goal()
        # TODO: team_ros_interfaces.action.NavigateToWaypoint의 필드에 맞게 수정
        goal_msg.pose.header.frame_id = "map" # 'pose'는 예시 필드명
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = wp.x
        goal_msg.pose.pose.position.y = wp.y
        # yaw 값을 quaternion으로 변환하는 로직이 필요할 수 있습니다.

        self.get_logger().info(f"Sending navigation goal for Waypoint {wp.id}")
        goal_handle = await self.nav_client.send_goal_async(goal_msg)
        self._current_goal_handle = goal_handle

        if not goal_handle.accepted:
            self.get_logger().error(f"Goal for Waypoint {wp.id} was rejected.")
            self._current_goal_handle = None
            return False

        self.get_logger().info("Goal accepted. Waiting for result...")
        result = await goal_handle.get_result_async()
        self._current_goal_handle = None

        if result.status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info(f"Successfully navigated to Waypoint {wp.id}.")
            return True

        self.get_logger().warn(f"Navigation to Waypoint {wp.id} failed with status: {result.status}")
        return False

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

    # 1. ROS 2 콜백 처리를 위한 MultiThreadedExecutor 생성
    # MultiThreadedExecutor는 여러 스레드를 사용하여 들어오는 메시지, 서비스, 액션 요청을
    # 병렬로 처리합니다. 이를 통해 하나의 콜백이 오래 걸리더라도 다른 콜백이 응답할 수 있습니다.
    executor = MultiThreadedExecutor()
    executor.add_node(node)

    # 2. asyncio 이벤트 루프를 위한 별도 스레드 생성 및 실행
    # 순찰 시나리오(_run_patrol_scenario)와 같은 오래 걸리는 비동기 작업을
    # ROS 2 Executor의 스레드와 분리하여 실행하기 위함입니다.
    # 이렇게 하지 않으면, 긴 순찰 작업이 ROS 콜백 스레드를 점유하여
    # /stop_patrol과 같은 다른 요청에 노드가 응답하지 못하는 '먹통' 상태가 됩니다.
    loop = node.loop
    thread = threading.Thread(target=loop.run_forever)
    thread.daemon = True
    thread.start()

    try:
        # 3. ROS 2 Executor 실행 (메인 스레드)
        # 메인 스레드는 ROS 2의 이벤트 처리를 담당합니다.
        # 이 함수는 rclpy.shutdown()이 호출될 때까지 블로킹됩니다.
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        # 4. 안전한 종료 처리
        # asyncio 이벤트 루프에 종료를 요청합니다.
        # 다른 스레드에서 루프를 조작하므로, 스레드에 안전한(thread-safe) 함수를 사용합니다.
        loop.call_soon_threadsafe(loop.stop)
        # asyncio 스레드가 완전히 종료될 때까지 기다립니다.
        thread.join()
        # ROS 노드를 소멸시키고 rclpy를 종료합니다.
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
