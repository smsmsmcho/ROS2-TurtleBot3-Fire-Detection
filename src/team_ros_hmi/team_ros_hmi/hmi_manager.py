"""
hmi_manager.py
team_ros_hmi - Human-Machine Interface (HMI) Manager Node
======================================================================
- 로봇의 시청각 표현(시각 LED, 청각 Audio/TTS) 및 인간 인터랙션을 전담 관리합니다.
- 외부 TTS/오디오 출력 노드(robot_audio_output)와 /audio/command (AudioCommand) 토픽으로 연동됩니다.
- ROS 2 프로세스 캡슐화 원칙에 따라 노드 내부의 모든 메서드와 멤버 변수는 Private(_)으로 은닉됩니다.
"""

import subprocess
import rclpy
from rclpy.node import Node
from std_msgs.msg import String

from team_ros_interfaces.msg import PatrolStatus, AudioCommand, RobotStatus


class HmiManager(Node):
    """로봇 시청각 피드백 및 HMI 인터페이스 전담 노드 (완전 캡슐화)"""

    def __init__(self):
        super().__init__("hmi_manager")

        # Private 멤버 변수 설정
        self.declare_parameter("sound_enabled", True)
        self._sound_enabled = self.get_parameter("sound_enabled").value
        self._last_state = -1
        self._last_patrol_event = 0
        self._last_robot_state = ""
        self._last_dock_state = ""
        self._last_waypoint_id = ""
        self._nav_failed = False
        self._wait_admin_announced = False
        self._battery_low_announced = False

        # Private Publisher 생성
        self._led_pub = self.create_publisher(String, "/actuator/led", 10)
        self._audio_pub = self.create_publisher(AudioCommand, "/audio/command", 10)

        # Private Subscription 생성
        self.create_subscription(
            PatrolStatus, "/patrol_status", self._on_patrol_status, 10
        )
        self.create_subscription(
            RobotStatus, "/robot_status", self._on_robot_status, 10
        )
        self.create_subscription(
            String, "/charging_dock/state", self._on_dock_state, 10
        )
        self.create_subscription(
            String, "/hmi/command", self._on_hmi_command, 10
        )

        self.get_logger().info("HmiManager 노드가 성공적으로 시작되었습니다. (/audio/command 및 /charging_dock/state 연동 완료)")

    # =============================================================
    # Private Helper & Callback Methods (완전 캡슐화)
    # =============================================================
    def _publish_audio(
        self, text: str = "", sound_id: str = "", audio_type: int = AudioCommand.TYPE_TTS
    ):
        """Private Helper: AudioCommand 토픽 발행 전용 함수"""
        if not self._sound_enabled:
            return

        self.get_logger().info(
            f"[HMI_AUDIO] 음성/사운드 전송 (type={audio_type}, sound_id='{sound_id}', text='{text}')"
        )

        cmd = AudioCommand()
        cmd.type = audio_type
        cmd.text = text
        cmd.sound_id = sound_id
        cmd.volume = 1.0
        cmd.repeat = 1

        self._audio_pub.publish(cmd)
        self._play_fallback_sound(sound_id)

    def _speak(self, text: str):
        """Private Helper: 단순 TTS 읽기"""
        self._publish_audio(text=text, sound_id="", audio_type=AudioCommand.TYPE_TTS)

    def _play_effect(self, sound_id: str):
        """Private Helper: 단순 효과음 재생"""
        self._publish_audio(text="", sound_id=sound_id, audio_type=AudioCommand.TYPE_EFFECT)

    def _speak_with_effect(self, text: str, sound_id: str):
        """Private Helper: 효과음 + TTS 조합 동시 재생"""
        self._publish_audio(
            text=text, sound_id=sound_id, audio_type=AudioCommand.TYPE_TTS_AND_EFFECT
        )

    def _set_led_color(self, color_name: str):
        """Private Helper: LED 색상 제어"""
        self.get_logger().info(f"[HMI_LED] LED 색상 변경: '{color_name}'")
        msg = String()
        msg.data = color_name
        self._led_pub.publish(msg)

    def _play_fallback_sound(self, sound_id: str):
        """Private Helper: OS 내장 사운드 Fallback 재생 (시스템 로컬 테스트용)"""
        try:
            if sound_id in ["waypoint", "ARRIVED"]:
                subprocess.Popen(["canberra-gtk-play", "--id=message-new-instant"], stderr=subprocess.DEVNULL)
            elif sound_id in ["goal", "FINISHED"]:
                subprocess.Popen(["canberra-gtk-play", "--id=complete-media"], stderr=subprocess.DEVNULL)
            elif sound_id in ["warning", "error", "FIRE"]:
                subprocess.Popen(["canberra-gtk-play", "--id=dialog-warning"], stderr=subprocess.DEVNULL)
        except Exception:
            pass

    def _check_and_play_wait_admin_feedback(self, msg_reason: str = ""):
        """Private Helper: WAIT_ADMIN 상태 진입 시 원인(주행 실패 여부)에 따른 시청각 피드백"""
        if self._wait_admin_announced or self._last_robot_state != "WAIT_ADMIN":
            return

        is_nav_failed = (
            self._nav_failed or
            self._last_patrol_event == getattr(PatrolStatus, 'EVENT_NAVIGATION_FAILED', 2) or
            self._last_state == getattr(PatrolStatus, 'STATE_FAILED', 5) or
            "NAVIGATION" in msg_reason.upper() or
            "FAILED" in msg_reason.upper()
        )

        if is_nav_failed:
            self.get_logger().warn("[HMI] 순찰 주행 실패로 인한 관리자 제어 대기(WAIT_ADMIN) 피드백 작동!")
            self._set_led_color("RED_BLINK")
            self._speak_with_effect(
                text="주행에 실패했습니다. 관리자 제어를 요청합니다.", sound_id="error"
            )
        else:
            self.get_logger().warn("[HMI] 관리자 제어 대기(WAIT_ADMIN) 피드백 작동!")
            self._set_led_color("RED_BLINK")
            self._speak_with_effect(
                text="관리자 제어를 요청합니다.", sound_id="warning"
            )

        self._wait_admin_announced = True

    def _on_patrol_status(self, msg: PatrolStatus):
        """Private Callback: 순찰 상태 변화 이벤트 수신"""
        current_state = msg.state
        current_wp = msg.current_waypoint_id
        self._last_patrol_event = msg.event

        # 0. EVENT_PATROL_CANCELLED (4): 순찰 취소 이벤트가 전달된 경우 (충전/귀환 이동 중이 아닐 때만 멘트 출력)
        if msg.event == 4 or msg.event == getattr(PatrolStatus, 'EVENT_PATROL_CANCELLED', 4):
            if self._last_robot_state not in ["RETURN_HOME", "CHARGING"]:
                self.get_logger().info("[HMI] 순찰 취소 피드백 작동!")
                self._set_led_color("YELLOW_ON")
                self._speak_with_effect(
                    text="순찰이 취소되었습니다.", sound_id="pause"
                )
            self._last_state = current_state
            return

        # STATE_IDLE (0): 순찰 대기 중 (STANDBY) 1회 발동 (복귀 주행 중이 아닐 때만)
        if current_state == PatrolStatus.STATE_IDLE and self._last_state != PatrolStatus.STATE_IDLE and self._last_robot_state not in ["RETURN_START", "RETURN_HOME", "PATROL"]:
            self.get_logger().info("[HMI] 순찰 대기(STANDBY) 상태 피드백 작동!")
            self._set_led_color("BLUE_ON")
            self._speak_with_effect(
                text="순찰 대기 상태입니다.", sound_id="standby"
            )

        # STATE_MOVING (1): 순찰 시작, 재개, 또는 다음 경유지 이동
        elif current_state == PatrolStatus.STATE_MOVING and self._last_state != PatrolStatus.STATE_MOVING:
            self._set_led_color("BLUE_FLASH")
            if self._last_state == PatrolStatus.STATE_PAUSED:
                # 순찰 재개
                self.get_logger().info("[HMI] 순찰 재개 피드백 작동!")
                self._speak_with_effect(
                    text="순찰을 재개합니다.", sound_id="resume"
                )
            elif self._last_state == PatrolStatus.STATE_EXECUTING_TASK:
                # 경유지 태스크 완료 후 다음 경유지로 계속 이동하는 경우 (음성 멘트 생략)
                self.get_logger().info("[HMI] 다음 경유지로 이동 중 (음성 멘트 생략)")
            else:  # IDLE, COMPLETED, FAILED 등 순찰 최초 시작하는 경우
                # 순찰 시작
                route_info = msg.route_id or "지정된 경로"
                self.get_logger().info(f"[HMI] 순찰 시작 피드백 작동! (경로: {route_info})")
                self._speak_with_effect(
                    text=f"{route_info} 순찰을 시작합니다.", sound_id="start"
                )

        # STATE_EXECUTING_TASK (2): 경유지 도착 태스크 수행 중
        elif current_state == PatrolStatus.STATE_EXECUTING_TASK:
            if self._last_state != PatrolStatus.STATE_EXECUTING_TASK or self._last_waypoint_id != current_wp:
                wp_name = current_wp or f"{msg.current_waypoint_index + 1}번"
                self.get_logger().info(f"[HMI] 경유지 '{wp_name}' 도착 피드백 작동 (PatrolTaskNode TTS 연동)")
                self._set_led_color("GREEN_FLASH")
                self._last_waypoint_id = current_wp

        # STATE_PAUSED (3): 순찰 일시정지
        elif current_state == PatrolStatus.STATE_PAUSED and self._last_state != PatrolStatus.STATE_PAUSED:
            self.get_logger().info("[HMI] 순찰 일시정지 피드백 작동!")
            self._set_led_color("YELLOW_ON")
            self._speak_with_effect(
                text="순찰이 일시정지되었습니다.", sound_id="pause"
            )

        # STATE_COMPLETED (4): 순찰 완수
        elif current_state == PatrolStatus.STATE_COMPLETED and self._last_state != PatrolStatus.STATE_COMPLETED:
            self.get_logger().info("[HMI] 순찰 완수 축하 피드백 작동!")
            self._set_led_color("BLUE_RAINBOW")
            self._speak_with_effect(
                text="모든 순찰 구역 탐색을 완수하였습니다.", sound_id="goal"
            )

        # STATE_FAILED (5): 순찰 이상 발생
        elif current_state == PatrolStatus.STATE_FAILED and self._last_state != PatrolStatus.STATE_FAILED:
            if msg.event == getattr(PatrolStatus, 'EVENT_NAVIGATION_FAILED', 2):
                self.get_logger().warn("[HMI] 순찰 주행 실패 감지! (WAIT_ADMIN 피드백 연동)")
                self._nav_failed = True
                if self._last_robot_state == "WAIT_ADMIN":
                    self._check_and_play_wait_admin_feedback()
            else:
                self.get_logger().warn("[HMI] 순찰 이상/실패 피드백 작동!")
                self._set_led_color("RED_BLINK")
                self._speak_with_effect(
                    text="경고! 순찰 중 이상 상태가 발생했습니다.", sound_id="error"
                )

        self._last_state = current_state

    def _on_robot_status(self, msg: RobotStatus):
        """Private Callback: 로봇 전역 FSM 상태 변화 및 텔레메트리 수신"""
        current_state = msg.state

        # 비순찰 상태(STANDBY 등) 배터리 부족 음성 안내 (StateManager의 is_battery_low 상태 플래그 관찰)
        is_low = getattr(msg, "is_battery_low", False)
        if is_low and current_state not in ["RETURN_HOME", "CHARGING", "EMERGENCY_STOP"]:
            if not self._battery_low_announced:
                self._battery_low_announced = True
                self.get_logger().warn(f"[HMI] StateManager 배터리 부족 상태(is_battery_low=True) 감지: 음성 알림 출력")
                self._set_led_color("YELLOW_BLINK")
                self._speak_with_effect(text="배터리가 부족합니다. 충전이 필요합니다.", sound_id="warning")
        elif not is_low or current_state in ["CHARGING", "RETURN_HOME"]:
            self._battery_low_announced = False

        if current_state == self._last_robot_state:
            return

        self.get_logger().info(f"[HMI] 전역 로봇 상태 변경 감지: {self._last_robot_state} -> {current_state}")

        if current_state != "WAIT_ADMIN":
            self._wait_admin_announced = False
            if current_state not in ["PATROL", "WAIT_ADMIN"]:
                self._nav_failed = False

        if current_state == "WAIT_ADMIN":
            self._last_robot_state = current_state
            self._check_and_play_wait_admin_feedback(msg.detailed_reason)

        elif current_state == "REMOTE_CONTROL":
            self.get_logger().info("[HMI] 원격 제어(REMOTE_CONTROL) 피드백 작동!")
            self._set_led_color("CYAN_BLINK")
            self._speak(text="원격 제어 모드가 시작되었습니다.")

        elif current_state != "REMOTE_CONTROL" and self._last_robot_state == "REMOTE_CONTROL":
            self.get_logger().info("[HMI] 원격 제어 종료 피드백 작동!")
            self._set_led_color("BLUE_FLASH")
            self._speak(text="원격 제어가 종료되었습니다.")

        elif current_state == "RETURN_START":
            self.get_logger().info("[HMI] 시작점 복귀(RETURN_START) 피드백 작동!")
            self._set_led_color("YELLOW_BLINK")
            self._speak("시작 지점으로 복귀합니다.")

        elif current_state == "RETURN_HOME":
            self.get_logger().info(f"[HMI] 충전 지점 이동(RETURN_HOME) 피드백 작동! (사유: {msg.detailed_reason})")
            self._set_led_color("YELLOW_BLINK")
            if msg.detailed_reason == "BATTERY_LOW_RETURN":
                self._speak("배터리가 부족하여 순찰을 취소하고 충전 지점으로 이동합니다.")
            else:
                self._speak("충전 지점으로 이동합니다.")

        self._last_robot_state = current_state

    def _on_dock_state(self, msg: String):
        """Private Callback: /charging_dock/state 정밀 도킹 미시 상태 수신"""
        dock_state = msg.data
        if dock_state == self._last_dock_state:
            return

        self.get_logger().info(f"[HMI] 도킹 상태 변경 감지: '{self._last_dock_state}' -> '{dock_state}'")

        # 도킹 지점 도착 & 정밀 도킹 시작 (SEARCH_MARKER 또는 빠르게 넘어가는 APPROACH_PRE_DOCK 단계 포함)
        if dock_state in ["SEARCH_MARKER", "APPROACH_PRE_DOCK"] and self._last_dock_state in ["IDLE", "NAVIGATE_TO_WAIT_POINT", ""]:
            self.get_logger().info("[HMI] 도킹 지점 도착 & 정밀 도킹 시작 피드백 작동!")
            self._set_led_color("GREEN_FLASH")
            self._speak("도킹 대기 지점에 도착했습니다. 도킹을 시작합니다.")

        elif dock_state == "DOCKED" and self._last_dock_state != "DOCKED":
            self.get_logger().info("[HMI] 도킹 완수 피드백 작동!")
            self._set_led_color("BLUE_RAINBOW")
            self._speak("도킹이 완료되었습니다. 충전이 시작됩니다.")

        self._last_dock_state = dock_state

    def _on_hmi_command(self, msg: String):
        """Private Callback: /hmi/command 직접 명령 수신"""
        raw_cmd = msg.data.strip()
        cmd = raw_cmd.upper()
        self.get_logger().info(f"[HMI] 직접 명령어 수신: '{raw_cmd}'")

        if raw_cmd.startswith("TTS:"):
            tts_text = raw_cmd[4:].strip()
            self.get_logger().info(f"[HMI] TTS 직접 재생 요청 수신: '{tts_text}'")
            self._set_led_color("GREEN_FLASH")
            self._speak_with_effect(text=tts_text, sound_id="waypoint")
        elif cmd in ["AMCL_INITIALIZED", "INIT_POSE_SUCCESS"]:
            self.get_logger().info("[HMI] AMCL 초기 위치 설정 성공 피드백 작동!")
            self._set_led_color("GREEN_FLASH")
            # self._speak_with_effect(text="AMCL 초기 위치 설정이 완료되었습니다.", sound_id="standby")
        elif cmd == "ARRIVED":
            self._set_led_color("GREEN_FLASH")
        elif cmd == "FIRE_SEARCH_START":
            self._set_led_color("YELLOW_BLINK")
            self._speak_with_effect(text="화재 감시를 시작합니다.", sound_id="standby")
        elif cmd == "FIRE":
            self._set_led_color("RED_BLINK")
            self._speak_with_effect(text="화재가 감지되었습니다! 비상상태!",sound_id="warning")
        elif cmd == "TEMP_HIGH":
            self._set_led_color("YELLOW_BLINK")
            self._speak_with_effect(
                text="온도가 높습니다. 주변 환경을 확인해 주세요.", sound_id="warning"
            )
        elif cmd == "HUMIDITY_HIGH":
            self._set_led_color("YELLOW_BLINK")
            self._speak_with_effect(
                text="습도가 높습니다. 주변 환경을 확인해 주세요.", sound_id="warning"
            )
        elif cmd == "HUMIDITY_LOW":
            self._set_led_color("YELLOW_BLINK")
            self._speak_with_effect(
                text="습도가 낮습니다. 주변 환경을 확인해 주세요.", sound_id="warning"
            )
        elif cmd == "SENSOR_TIMEOUT":
            self._set_led_color("YELLOW_BLINK")
            self._speak_with_effect(
                text="센서 데이터 수신이 지연되고 있습니다.", sound_id="warning"
            )
        elif cmd == "EMERGENCY":
            self._set_led_color("RED_BLINK")
            self._speak_with_effect(
                text="비상 버튼이 눌렸습니다.", sound_id="warning"
            )
        elif cmd in ["CONNECTION_LOST", "NETWORK_LOST"]:
            self._set_led_color("RED_BLINK")
            self._speak_with_effect(
                text="경고! 네트워크 연결이 유실되었습니다. 시작점으로 복귀합니다.", sound_id="warning"
            )
        elif cmd == "NETWORK_NORMAL":
            self._set_led_color("BLUE_ON")
            self._speak_with_effect(
                text="네트워크 연결이 정상 복구되었습니다.", sound_id="standby"
            )
        elif cmd == "NORMAL":
            self._set_led_color("BLUE_ON")


def main(args=None):
    rclpy.init(args=args)
    node = HmiManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
