
import rclpy
from rclpy.node import Node
from .states import RobotState
from .state_machine import RobotStateMachine
from .events import Event
from .state_priority import STATE_PRIORITY

from team_ros_interfaces.srv import (
    StartPatrol, DebugEvent
)
from team_ros_interfaces.msg import PatrolStatus
from std_msgs.msg import String

from rclpy.qos import QoSProfile, DurabilityPolicy
"""
robot_state_manager/
├── robot_state_manager.py      # ROS2 Node (오케스트레이터)
├── state_machine.py            # 상태 머신
├── transition_table.py         # 상태 전이 정의
├── states.py                   # RobotState
└── events.py                   # Event

                    Topic(Event)

battery_monitor
anomaly_monitor
patrol_manager
admin_request_manager
system_monitor
        │
        ▼
+--------------------------------+
|     robot_state_manager         |
|--------------------------------|
| RobotStateMachine              |
| TransitionTable                |
| StatePriority                  |
| Subscribers                    |
| Service / Action Clients        |
+--------------------------------+
        │
        ├──────── Service ───────► patrol_manager
        ├──────── Service ───────► audio_led_manager
        ├──────── Service ───────► evidence_recorder
        ├──────── Service ───────► report_generator
        ├──────── Service ───────► remote_control_bridge
        └──────── Action ─────────► navigation_manager
"""

class RobotStateManager(Node):
    def __init__(self):

        super().__init__("robot_state_manager")

        if not self.has_parameter("route_id"):
            self.declare_parameter("route_id", "Traj1")
        if not self.has_parameter("use_sim_time"):
            self.declare_parameter("use_sim_time", False)

        # FSM
        self.fsm = RobotStateMachine()

        self._set_clients()
        self._set_publisher()
        self._set_subcriptions()

        # 부팅 완료 이벤트 자동으로 발생시켜 STANDBY 상태로 진입
        self._boot_timer = self.create_timer(0.5, self._on_boot_completed)

    def _on_boot_completed(self):
        if hasattr(self, '_boot_timer') and self._boot_timer:
            self._boot_timer.cancel()
            self._boot_timer = None
        if self.fsm.state.name == "STARTUP":
            self.get_logger().info("시스템 초기화 완료: STARTUP -> STANDBY 전환")
            self._dispatch_event(Event.BOOT_COMPLETED)


    def _set_clients(self):

        """
        /start_patrol	순찰 시작
        /stop_patrol	순찰 중지
        /start_greeting	인사와 안내 실행
        /save_evidence	사진 또는 영상 저장
        /request_admin_decision	관리자 판단 요청
        /set_robot_state	로봇 상태 변경 요청
        /cancel_current_task	현재 임무 취소
        /return_home	홈 위치 복귀
        /clear_emergency	비상정지 상태 복구
        /generate_report	순찰 또는 임무 보고서 생성
        """
        self.start_patrol_client = self.create_client(StartPatrol, "/start_patrol")


        # self.remote_control_client = ...

        # self.record_client = ...

        # self.audio_client = ...

        # self.return_home_client = ...


    def _set_publisher(self):

            qos = QoSProfile(depth=1)
            qos.durability = DurabilityPolicy.TRANSIENT_LOCAL

            self.state_pub = self.create_publisher(
                String,
                "/mission/state",
                qos
            )

    def _set_subcriptions(self):

        # test
        self.create_service(
            DebugEvent,
            "/debug/send_event",
            self._on_debug_event,
        )

        # patrol_manager의 진행 상태 수신
        self.create_subscription(
            PatrolStatus,
            "/patrol_status",
            self._on_patrol_status,
            10,
        )

    def _on_patrol_status(self, msg: PatrolStatus):
        if self.fsm.state == RobotState.PATROL:
            # STATE_COMPLETED (4) 또는 EVENT_PATROL_FINISHED (1)
            if msg.state == 4 or msg.event == 1:
                self.get_logger().info("순찰 완수 상태 수신: FSM 전이 진행")
                self._dispatch_event(Event.PATROL_FINISHED)
            # STATE_FAILED (5) 또는 EVENT_NAVIGATION_FAILED (2) / TASK_FAILED (3)
            elif msg.state == 5 or msg.event in [2, 3]:
                self.get_logger().warn("순찰 실패 상태 수신: ANOMALY_CHECK 전이")
                self._dispatch_event(Event.NAVIGATION_FAILED)
            # EVENT_PATROL_CANCELLED (4) - 취소(Cancel) 처리 시에만 STANDBY 상태로 되돌아옴
            elif msg.event == 4:
                self.get_logger().info("순찰 취소 이벤트 수신: FSM 상태를 STANDBY로 복구")
                self._dispatch_event(Event.CANCEL_PATROL)

        # self.create_subscription(
        #     BatteryEvent,
        #     "/battery/event",
        #     self.on_battery_event,
        #     10,
        # )

        # self.create_subscription(
        #     AnomalyEvent,
        #     "/anomaly/event",
        #     self.on_anomaly_event,
        #     10,
        # )

        # self.create_subscription(
        #     AdminEvent,
        #     "/admin/event",
        #     self.on_admin_event,
        #     10,
        # )


    def _on_debug_event(self, request, response):

        event = Event[request.event_name]

        self._dispatch_event(event)

        response.success = True
        response.message = "OK"

        return response

    def on_anomaly_event(self, msg):

        self._receive_event(Event.ANOMALY_DETECTED)


    def on_patrol_event(self, msg):

        self._receive_event(msg.event)


    def on_battery_event(self, msg):

        if msg.low:
            self._receive_event(Event.BATTERY_LOW)


    def _receive_event(self, event: Event):

        # 현재 처리 중인 이벤트가 없으면 바로 처리
        if self.current_event is None:
            self.current_event = event
            self._dispatch_event(event)
            return

        # 더 높은 우선순위 이벤트인가?
        if STATE_PRIORITY[event] < STATE_PRIORITY[self.current_event]:

            self.get_logger().warn(
                f"Interrupt {self.current_event.name} -> {event.name}"
            )

            self._cancel_current_task()

            self.current_event = event

            self._dispatch_event(event)

        else:
            self.get_logger().info(
                f"Ignore {event.name}"
            )

    def _dispatch_event(self, event: Event):

        self.get_logger().info(f"[EVENT] {event.name}")
        # 다음 상태 조회
        next_state = self.fsm.get_next_state(event)

        if next_state is None:
            self.get_logger().warn(
                f"Invalid transition: {self.fsm.state.name} --({event.name})--> ?"
            )
            return

        # 상태 전이
        previous, current = self.fsm.dispatch(event)

        self.get_logger().info(f"[STATE] {previous.name} -> {current.name}")

        self._publish_state()

        self.on_enter_state(current)

    def _publish_state(self):

        msg = String()
        msg.data = self.fsm.state.name

        self.state_pub.publish(msg)


    def on_enter_state(self, state):

        self.get_logger().info(
            f"[ENTER] {state.name}"
        )

        match state:
            case RobotState.PATROL:
                self.call_start_patrol()

            # case RobotState.RETURN_HOME:
            #     self.call_return_home()

            # case RobotState.REMOTE_CONTROL:
            #     self.call_enable_remote()

            # case RobotState.ANOMALY_CHECK:
            #     self.call_start_record()

            # case RobotState.CHARGING:
            #     self.call_charging_effect()

    def call_start_patrol(self):

        self.get_logger().info("Calling /start_patrol service...")

        if not self.start_patrol_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().warn("/start_patrol not available")
            return

        req = StartPatrol.Request()
        route_id = self.get_parameter("route_id").value or "Traj1"
        req.route_id = str(route_id)
        self.get_logger().info(f"Calling /start_patrol (route_id: {req.route_id})...")

        future = self.start_patrol_client.call_async(req)

        future.add_done_callback(self._start_patrol_response)

    def _start_patrol_response(self, future):

        try:
            response = future.result()

            self.get_logger().info(f"/start_patrol response = {response.success}")

        except Exception as e:
            self.get_logger().error(str(e))

    # def call_enable_remote(self):

    #     req = EnableRemote.Request()

    #     self.remote_control_client.call_async(req)


    # def call_start_record(self):

    #     req = StartEvidenceRecord.Request()

    #     self.record_client.call_async(req)


    def _cancel_current_task(self):
        pass



def main(args=None):
    rclpy.init(args=args)

    node = RobotStateManager()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()


