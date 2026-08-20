import subprocess
import time
import rclpy
from rclpy.node import Node
from .states import RobotState
from .state_machine import RobotStateMachine
from .events import Event
from .state_priority import STATE_PRIORITY
from .robot_state_publisher import RobotStatePublisher

from std_srvs.srv import Trigger
from team_ros_interfaces.srv import (
    StartPatrol, DispatchEvent, SetInitialPose
)
from team_ros_interfaces.msg import PatrolStatus
from sensor_msgs.msg import BatteryState
from std_msgs.msg import String, Bool, Empty

from rclpy.qos import QoSProfile, DurabilityPolicy
from geometry_msgs.msg import Twist
from .robot_health_checker import RobotHealthChecker

"""
robot_state_manager/
├── robot_state_manager.py      # ROS2 Node (오케스트레이터)
├── robot_state_publisher.py    # 헬스 체크 & 상태 퍼블리셔 모듈
├── state_machine.py            # 상태 머신
├── transition_table.py         # 상태 전이 정의
├── states.py                   # RobotState
└── events.py                   # Event
"""

class RobotStateManager(Node):
    def __init__(self):

        super().__init__("robot_state_manager")

        if not self.has_parameter("route_id"):
            self.declare_parameter("route_id", "Traj1")
        if not self.has_parameter("use_sim_time"):
            self.declare_parameter("use_sim_time", False)
        if not self.has_parameter("low_battery_threshold"):
            self.declare_parameter("low_battery_threshold", 35.0)

        # FSM
        self.fsm = RobotStateMachine()

        self.current_route_id = "Traj1"
        self.current_event = None
        self._battery_low_triggered = False
        self._amcl_auto_initialized = False

        self._set_clients()
        self._set_publisher()
        self._set_subcriptions()

        self.health_checker = RobotHealthChecker(self)
        self._startup_timer = self.create_timer(
            0.5,
            self._check_startup_ready
        )

        # Emergency Stop 서비스
        self.create_service(
            Trigger,
            "/emergency_stop",
            self._on_emergency_stop,
        )

        # 긴급 정지 속도 제어 퍼블리셔 (/cmd_vel)
        self.cmd_vel_pub = self.create_publisher(Twist, "/cmd_vel", 10)


    def _check_startup_ready(self):

        if self.fsm.state != RobotState.STARTUP:
            return

        if not self.health_checker.is_ready():
            status = self.health_checker.get_status()
            missing = [k for k, v in status.items() if not v]
            self.get_logger().info(
                f"⏳ [STARTUP 대기 중] 하드웨어/토픽 미수신 대기 중 (미수신: {', '.join(missing)})",
                throttle_duration_sec=3.0
            )
            return

        if not self.set_initial_pose_client.service_is_ready():
            self.get_logger().info(
                "⏳ [STARTUP 대기 중] Navigation (/set_initial_pose) 서비스 준비 대기 중...",
                throttle_duration_sec=3.0
            )
            return

        self._startup_timer.cancel()

        self.get_logger().info("시스템 및 모든 노드 초기화 완료: STARTUP -> STANDBY 전환")
        self._dispatch_event(Event.BOOT_COMPLETED)

    def _set_clients(self):
        self.start_patrol_client = self.create_client(StartPatrol, "/start_patrol")
        self.cancel_patrol_client = self.create_client(Trigger, "/cancel_patrol")
        self.start_docking_client = self.create_client(Trigger, "/start_docking")
        self.cancel_docking_client = self.create_client(Trigger, "/cancel_docking")

        # 시작점 이동 서비스 클라이언트 등록
        self.nav_to_start_client = self.create_client(Trigger, "/navigate_to_start")
        # AMCL 초기 위치 설정 클라이언트 등록
        self.set_initial_pose_client = self.create_client(SetInitialPose, "/set_initial_pose")

    def _set_publisher(self):
        # robot_state_publisher 모듈 인스턴스화 (상태 및 하드웨어 헬스 체크 퍼블리시)
        self.state_publisher = RobotStatePublisher(self)

    def _set_subcriptions(self):
        # debug & reset service
        self.create_service(
            DispatchEvent,
            "/dispatch_event",
            self._on_dispatch_event
        )

        self.create_service(
            Trigger,
            "/reset_to_standby",
            self._on_reset_to_standby,
        )

        # patrol_manager 진행 상태 수신
        self.create_subscription(
            PatrolStatus,
            "/patrol_status",
            self._on_patrol_status,
            10,
        )

        # docking_manager 도킹 완료 상태 수신
        self.create_subscription(
            Bool,
            "/charging_dock/docked",
            self._on_docked_status,
            10,
        )



    def _on_emergency_stop(self, request, response):
        self.get_logger().error("🚨 [EMERGENCY STOP] 비상 정지 요청 수신! 정지 및 시스템 종료를 진행합니다.")

        # 0. 상세 사유 갱신 및 안내
        self.state_publisher.update_detailed_reason("EMERGENCY_STOP: System Shutting Down")

        # 1. FSM 상태 강제 리셋 (EMERGENCY_STOP) 및 모든 작업 취소 (테이블 조회 없이 즉시 집행)
        self.fsm.reset(RobotState.EMERGENCY_STOP)
        self._publish_state()
        self._cancel_current_task()

        # 2. 속도 0 퍼블리시 (/cmd_vel)
        self._stop_robot()

        # 3. 서비스 응답 생성
        response.success = True
        response.message = "Emergency stop executed. System will shutdown shortly."

        # 4. 1.0초 후 시스템 종료 타이머 실행 (응답 전달을 위한 약간의 지연)
        self.create_timer(5.0, self._execute_system_shutdown)

        return response

    def _stop_robot(self):
        """로봇 속도를 0으로 강제 정지"""
        for _ in range(5):
            self.cmd_vel_pub.publish(Twist())

    def _execute_system_shutdown(self):
        """sudo shutdown -h now 명령 실행 및 상세 실패 원인 로깅"""
        self.get_logger().error("⚠️ [SHUTDOWN] Executing 'sudo -n shutdown -h now'...")
        try:
            result = subprocess.run(
                ["sudo", "-n", "shutdown", "-h", "now"],
                capture_output=True,
                text=True,
                timeout=5.0
            )
            if result.returncode != 0:
                stderr_msg = result.stderr.strip() or result.stdout.strip() or "Unknown error"
                self.get_logger().error(
                    f"❌ [SHUTDOWN FAILED] returncode={result.returncode}, error: '{stderr_msg}'"
                )
                if "password" in stderr_msg.lower() or result.returncode == 1:
                    self.get_logger().error(
                        "💡 [TIP] sudo 비밀번호 권한이 필요합니다. 터틀봇 계정에 NOPASSWD 권한을 설정하세요. (/etc/sudoers.d/ros_shutdown)"
                    )
            else:
                self.get_logger().info("✅ [SHUTDOWN] System shutdown command issued successfully.")
        except Exception as e:
            self.get_logger().error(f"❌ [SHUTDOWN EXCEPTION] Failed to execute shutdown command: {e}")


    def _on_reset_to_standby(self, request, response):
        self.get_logger().warn("⚠️ [FORCE RESET] 로봇 상태를 STANDBY로 강제 초기화합니다.")
        self._cancel_current_task()
        self.fsm.reset(RobotState.STANDBY)
        self.current_event = None
        self._publish_state()
        response.success = True
        response.message = "로봇 상태가 STANDBY로 강제 초기화되었습니다."
        return response

    def _on_docked_status(self, msg: Bool):
        if self.fsm.state == RobotState.RETURN_HOME and msg.data:
            self.get_logger().info("도킹 완료 메시지 수신: FSM HOME_ARRIVED 전이 진행")
            self._dispatch_event(Event.HOME_ARRIVED)

    def _on_patrol_status(self, msg: PatrolStatus):
        self.state_publisher.update_patrol_info(msg)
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

    def _on_dispatch_event(self, request, response):
        try:
            event = Event[request.event_name]

            # 동반된 파라미터(request.parameters)가 있는 경우 순찰 경로(route_id) 갱신
            if hasattr(request, 'parameters') and request.parameters:
                for param in request.parameters:
                    if param.name == 'route_id':
                        route_val = getattr(param.value, 'string_value', None) or str(getattr(param, 'value', ''))
                        if route_val and route_val.strip():
                            self.current_route_id = route_val.strip()
                            self.get_logger().info(f"⚡ DispatchEvent 순찰 경로 적용: route_id='{self.current_route_id}'")

            # FSM 상태 전이가 유효한지 확인
            next_state = self.fsm.get_next_state(event)
            if next_state is None:
                err_msg = f"Invalid transition from {self.fsm.state.name} with event {event.name}"
                self.get_logger().warn(err_msg)
                response.success = False
                response.message = err_msg
                return response

            # 유효하면 이벤트 처리
            self._receive_event(event)
            response.success = True
            response.message = f"FSM Event {event.name} dispatched successfully"
        except KeyError:
            err_msg = f"Unknown event name: '{request.event_name}'"
            self.get_logger().error(err_msg)
            response.success = False
            response.message = err_msg
        except Exception as e:
            self.get_logger().error(f"Error dispatching event: {e}")
            response.success = False
            response.message = str(e)
        return response

    def on_anomaly_event(self, msg):
        self._receive_event(Event.ANOMALY_DETECTED)

    def on_patrol_event(self, msg):
        self._receive_event(msg.event)

    def _on_battery_state(self, percentage: float):
        low_threshold = float(self.get_parameter("low_battery_threshold").value)

        # 복구 히스테리시스 (임계값 + 5% 초과 시 리셋)
        if percentage > (low_threshold + 5.0):
            self._battery_low_triggered = False

        # 배터리 저전량 조건 판단 (퍼센트 기준)
        is_low = (0.0 < percentage <= low_threshold)

        if is_low and not self._battery_low_triggered:
            self._battery_low_triggered = True

            if self.fsm.state == RobotState.PATROL:
                # 1) 순찰 중인 경우: FSM BATTERY_LOW 전이 발동 (RETURN_HOME 전이 -> 순찰 취소 및 도킹 수행)
                self.get_logger().warn(
                    f"⚠️ [BATTERY LOW DETECTED] 순찰 중 배터리 부족({percentage:.1f}%) 감지! "
                    f"순찰 취소 및 RETURN_HOME 전이를 실행합니다."
                )
                self._dispatch_event(Event.BATTERY_LOW)
            else:
                self.get_logger().warn(
                    f"⚠️ [BATTERY LOW DETECTED] 배터리 부족({percentage:.1f}%) 감지 (상태: {self.fsm.state.name})"
                )

    def _determine_post_remote_state(self, previous_entry_state: RobotState) -> RobotState:
        """
        원격 제어 종료(REMOTE_FINISHED) 후 진입할 차기 상태 결정 핸들러
        1. 패트롤 중(PATROL) 또는 관리자 대기(WAIT_ADMIN)에서 원격 제어 진입 -> 원격 종료 시 순찰 재개(PATROL)
        2. 그 외의 상태 -> STANDBY로 전환
        """
        match previous_entry_state:
            case RobotState.PATROL | RobotState.WAIT_ADMIN:
                return RobotState.PATROL
            case _:
                return RobotState.STANDBY

    def _receive_event(self, event: Event):
        self._dispatch_event(event)

    def _dispatch_event(self, event: Event):
        self.get_logger().info(f"[EVENT] {event.name}")

        # BATTERY_LOW 이벤트 발동 시 _battery_low_triggered 플래그 동기화 (외부 테스트 CLI / 디버그 서비스 호출 대응)
        if event == Event.BATTERY_LOW:
            self._battery_low_triggered = True

        # 원격 제어 진입 시 진입 전 상태 기록
        if event == Event.ADMIN_REMOTE and self.fsm.state != RobotState.REMOTE_CONTROL:
            self.remote_entry_previous_state = self.fsm.state
            self.get_logger().info(f"원격 제어 진입 전 상태 기록: {self.remote_entry_previous_state.name}")

        # 원격 제어 종료 시 진입 전 상태에 따라 차기 상태 분기
        if event == Event.REMOTE_FINISHED and self.fsm.state == RobotState.REMOTE_CONTROL:
            entry_prev = getattr(self, 'remote_entry_previous_state', RobotState.STANDBY)
            target_state = self._determine_post_remote_state(entry_prev)
            self.get_logger().info(f"원격 제어 종료: 진입전 상태={entry_prev.name} -> 전환 상태={target_state.name}")
            previous = self.fsm.state
            self.fsm.state = target_state
            current = target_state
            self.on_enter_state(current, previous)
            self._publish_state()
            return

        next_state = self.fsm.get_next_state(event)

        if next_state is None:
            self.get_logger().warn(
                f"Invalid transition: {self.fsm.state.name} --({event.name})--> ?"
            )
            return

        previous, current = self.fsm.dispatch(event)
        self.get_logger().info(f"[STATE] {previous.name} -> {current.name}")
        self.on_enter_state(current, previous)
        self._publish_state()

    def _publish_state(self):
        self.state_publisher.publish_status()

    def on_enter_state(self, state, previous_state=None):
        self.get_logger().info(f"[ENTER] {state.name} (from {previous_state.name if previous_state else 'NONE'})")

        match state:
            case RobotState.STANDBY:
                if previous_state == RobotState.STARTUP and not self._amcl_auto_initialized:
                    self._amcl_auto_initialized = True
                    self._trigger_auto_initial_pose()

            case RobotState.PATROL:
                if previous_state == RobotState.CHARGING:
                    self._cancel_docking_task()
                # REMOTE_CONTROL에서 돌아온 경우 patrol_manager가 하이브리드 이벤트로 이어서 재개하므로 /start_patrol 재호출 생략
                if previous_state != RobotState.REMOTE_CONTROL:
                    self.call_start_patrol(self.current_route_id)

            case RobotState.REMOTE_CONTROL:
                if previous_state == RobotState.CHARGING:
                    self._cancel_docking_task()

            case RobotState.RETURN_HOME:
                self.get_logger().info("RETURN_HOME 상태 진입: 순찰 취소 완료 후 충전/도킹 서비스 순차 호출")
                if previous_state == RobotState.PATROL and self._battery_low_triggered:
                    self.state_publisher.update_detailed_reason("BATTERY_LOW_RETURN")
                elif previous_state == RobotState.PATROL:
                    self.state_publisher.update_detailed_reason("PATROL_COMPLETED_RETURN")
                else:
                    self.state_publisher.update_detailed_reason("ADMIN_RETURN_HOME")

                self._cancel_patrol_and_start_docking()

            case RobotState.EMERGENCY_STOP:
                self._cancel_current_task()
                self._stop_robot()

            case RobotState.RETURN_START:
                self._cancel_current_task_and_return_start()

    def _trigger_auto_initial_pose(self):
        self.get_logger().info("📍 [AUTO-AMCL] 브링업 완료 및 모든 노드 준비 완료 -> 최초 1회 AMCL 초기 위치 자동 설정 진행")
        if not self.set_initial_pose_client.service_is_ready():
            self.get_logger().warn("AMCL 자동 위치 설정 실패: /set_initial_pose 서비스 준비 안됨")
            return

        req = SetInitialPose.Request()
        req.x = 0.0
        req.y = 0.0
        req.yaw = 0.0
        req.frame_id = "map"

        future = self.set_initial_pose_client.call_async(req)
        future.add_done_callback(self._on_auto_initial_pose_response)

    def _on_auto_initial_pose_response(self, future):
        try:
            res = future.result()
            if res and res.success:
                self.get_logger().info(f"✅ [AUTO-AMCL] AMCL 초기 위치 자동 설정 성공: {res.message}")
            else:
                msg = res.message if res else "No response"
                self.get_logger().warn(f"⚠️ [AUTO-AMCL] AMCL 초기 위치 자동 설정 실패: {msg}")
        except Exception as e:
            self.get_logger().error(f"❌ [AUTO-AMCL] AMCL 초기 위치 자동 설정 예외 발생: {e}")

    def call_start_patrol(self, route_id=None):
        self.get_logger().info("Calling /start_patrol service...")
        if not self.start_patrol_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().warn("/start_patrol not available")
            return

        target_route = route_id or self.current_route_id or "Traj1"
        req = StartPatrol.Request()
        req.route_id = str(target_route)
        self.get_logger().info(f"Calling /start_patrol (route_id: {req.route_id})...")

        future = self.start_patrol_client.call_async(req)
        future.add_done_callback(self._start_patrol_response)

    def _start_patrol_response(self, future):
        try:
            response = future.result()
            self.get_logger().info(f"/start_patrol response = {response.success}")
        except Exception as e:
            self.get_logger().error(str(e))

    def call_start_docking(self):
        self.get_logger().info("Calling /start_docking service...")
        if not self.start_docking_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().warn("/start_docking not available")
            return

        req = Trigger.Request()
        future = self.start_docking_client.call_async(req)
        future.add_done_callback(self._start_docking_response)

    def _start_docking_response(self, future):
        try:
            response = future.result()
            self.get_logger().info(f"/start_docking response = {response.success}, {response.message}")
        except Exception as e:
            self.get_logger().error(str(e))

    def _cancel_current_task(self):
        self.get_logger().info("Calling cancellation services to stop active tasks...")
        if self.cancel_patrol_client.wait_for_service(timeout_sec=0.5):
            req = Trigger.Request()
            self.cancel_patrol_client.call_async(req)
        if self.cancel_docking_client.wait_for_service(timeout_sec=0.5):
            req = Trigger.Request()
            self.cancel_docking_client.call_async(req)

    def _cancel_docking_task(self):
        if self.cancel_docking_client.wait_for_service(timeout_sec=0.5):
            req = Trigger.Request()
            self.cancel_docking_client.call_async(req)

    def _cancel_patrol_and_start_docking(self):
        """순찰 작업 취소 완료를 비동기로 기다린 후 충전/도킹 서비스(/start_docking)를 순차적으로 개시"""
        self.get_logger().info("순찰 작업 취소 완료 후 도킹(/start_docking) 순차 진행...")
        if self.cancel_patrol_client.wait_for_service(timeout_sec=0.5):
            req = Trigger.Request()
            fut = self.cancel_patrol_client.call_async(req)

            def _on_cancel_done(f):
                self.get_logger().info("✅ Patrol cancel 완료 -> 도킹(/start_docking) 서비스 개시")
                self.call_start_docking()

            fut.add_done_callback(_on_cancel_done)
        else:
            self.call_start_docking()

    def _cancel_current_task_and_return_start(self):
        """순찰 작업 취소 완료를 비동기로 기다린 후 시작점 자율주행 복귀를 순차적으로 개시"""
        self.get_logger().info("순찰 작업 취소 완료 후 시작점 자율주행 복귀 순차 진행...")
        if self.cancel_patrol_client.wait_for_service(timeout_sec=0.5):
            req = Trigger.Request()
            fut = self.cancel_patrol_client.call_async(req)

            def _on_cancel_done(f):
                self.get_logger().info("✅ Patrol cancel 완료 -> 시작점 자율주행 복귀(/navigate_to_start) 개시")
                self.call_return_start()

            fut.add_done_callback(_on_cancel_done)
        else:
            self.call_return_start()

    def call_return_start(self):
        """navigation_manager에 시작점 자율주행 복귀 요청"""
        self.get_logger().info("시작점으로 자율주행 복귀를 요청합니다...")
        if not self.nav_to_start_client.wait_for_service(timeout_sec=1.5):
            self.get_logger().warn("⚠️ /navigate_to_start 서비스 미제공 환경: 즉시 STANDBY 상태로 복구합니다.")
            self._dispatch_event(Event.START_ARRIVED)
            return
        req = Trigger.Request()
        fut = self.nav_to_start_client.call_async(req)
        fut.add_done_callback(self._return_start_response)

    def _return_start_response(self, future):
        try:
            response = future.result()
            if response and response.success:
                self.get_logger().info("✅ 시작점 도착 완료! FSM 전이(START_ARRIVED -> STANDBY) 진행")
            else:
                msg = response.message if response else "응답 없음"
                self.get_logger().warn(f"❌ 시작점 복귀 실패 ({msg}): FSM 상태를 STANDBY로 복구합니다.")
        except Exception as e:
            self.get_logger().error(f"❌ 시작점 복귀 예외 발생 ({e}): FSM 상태를 STANDBY로 복구합니다.")
        finally:
            self._dispatch_event(Event.START_ARRIVED)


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
