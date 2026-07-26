
import rclpy
from rclpy.node import Node
from .states import RobotState
from .state_machine import RobotStateMachine
from .events import Event
from .state_priority import STATE_PRIORITY

from team_ros_interfaces.srv import (
    StartPatrol, DebugEvent
)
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

        # FSM
        self.fsm = RobotStateMachine()

        self._set_clients()
        self._set_publisher()
        self._set_subcriptions()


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


        # self.create_subscription(
        #     PatrolEvent,
        #     "/patrol/event",
        #     self.on_patrol_event,
        #     10,
        # )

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

        # self.start_patrol_client.call_async(req)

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


