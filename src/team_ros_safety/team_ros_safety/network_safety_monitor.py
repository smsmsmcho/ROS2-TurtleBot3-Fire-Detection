import socket
import struct
import subprocess
import rclpy
from rclpy.node import Node
from std_msgs.msg import Empty, String, Int32
from team_ros_interfaces.srv import DispatchEvent


def get_default_gateway_ip() -> str | None:
    """리눅스 OS 라우팅 테이블에서 현재 연결된 Default Gateway IP를 자동으로 추출 (하드코딩 0%)"""
    try:
        with open("/proc/net/route", "r") as fh:
            for line in fh:
                fields = line.strip().split()
                if len(fields) >= 4 and fields[1] == "00000000" and int(fields[3], 16) & 2:
                    return socket.inet_ntoa(struct.pack("<L", int(fields[2], 16)))
    except Exception:
        pass
    return None


class NetworkSafetyMonitor(Node):
    def __init__(self):
        super().__init__("network_safety_monitor")

        # 노드 파라미터
        self.declare_parameter("use_heartbeat_check", False)
        self.declare_parameter("target_host", "")
        self.declare_parameter("timeout_count", 3)
        self.declare_parameter("check_interval_sec", 1.0)
        self.declare_parameter("heartbeat_timeout_sec", 3.0)

        # State Manager에 이벤트 전송할 서비스 클라이언트
        self.event_client = self.create_client(DispatchEvent, "/dispatch_event")

        # 시청각(HMI / LED) 피드백 퍼블리셔
        self.hmi_pub = self.create_publisher(String, "/hmi/command", 10)
        self.led_pub = self.create_publisher(String, "/actuator/led", 10)
        self.arduino_led_pub = self.create_publisher(Int32, "/cmd/led_color", 10)

        # 하트비트 타임스탬프 및 수신자
        self.last_heartbeat_time = None
        self.create_subscription(Empty, "/web_heartbeat", self._on_heartbeat, 10)
        self.heartbeat_timeout = float(self.get_parameter("heartbeat_timeout_sec").value or 3.0)

        # 연속 실패 카운터, 상태 플래그 및 시작 초기 유예 시간
        self.fail_count = 0
        self.max_fail = int(self.get_parameter("timeout_count").value or 3)
        self._is_disconnected = False
        self.start_time = self.get_clock().now()
        self.startup_grace_period_sec = 5.0  # 부팅/초기화 시 무조건 유예 5초

        check_interval = float(self.get_parameter("check_interval_sec").value or 1.0)
        self.timer = self.create_timer(check_interval, self._on_check_network)

        self.get_logger().info("NetworkSafetyMonitor 모니터 노드가 시작되었습니다. (초기 유예시간 5초)")

    def _on_heartbeat(self, msg: Empty):
        """외부에서 /web_heartbeat 토픽이 오면 타임스탬프 갱신"""
        self.last_heartbeat_time = self.get_clock().now()
        # 이전이 disconnected 상태였으면 복구 처리
        if self._is_disconnected:
            self._is_disconnected = False
            self.fail_count = 0
            self.get_logger().info("네트워크 연결이 /web_heartbeat 수신으로 복구되었습니다.")
            self._publish_hmi_and_led("NETWORK_NORMAL", "BLUE_ON", 1)

    def _on_check_network(self):
        # 노드 시작 후 초기 유예 시간 체크 (Wi-Fi 연결 지연 방지)
        uptime = (self.get_clock().now() - self.start_time).nanoseconds / 1e9
        in_grace_period = uptime < self.startup_grace_period_sec

        use_heartbeat_check = self.get_parameter("use_heartbeat_check").value

        if use_heartbeat_check:
            # 1) 하트비트 기반 모니터링 (핑 실행 안함!)
            if self.last_heartbeat_time is None:
                if not in_grace_period:
                    self.fail_count += 1
                    self.get_logger().warn(f"웹 하트비트 미수신 상태 (연속 실패 {self.fail_count}/{self.max_fail})")
            else:
                elapsed = (self.get_clock().now() - self.last_heartbeat_time).nanoseconds / 1e9
                if elapsed > self.heartbeat_timeout:
                    self.fail_count += 1
                    self.get_logger().warn(
                        f"⚠️ 하트비트 타임아웃! ({elapsed:.1f}초 동안 /web_heartbeat 무응답, 연속 실패 {self.fail_count}/{self.max_fail})"
                    )
                else:
                    self.fail_count = 0
                    if self._is_disconnected:
                        self._is_disconnected = False
                        self.get_logger().info("네트워크 하트비트 정상 수신 복구")
                        self._publish_hmi_and_led("NETWORK_NORMAL", "BLUE_ON", 1)
        else:
            # 2) PING 기반 모니터링
            target = str(self.get_parameter("target_host").value or "")
            if not target:
                target = get_default_gateway_ip()

            if not target:
                if not in_grace_period:
                    self.fail_count += 1
                    self.get_logger().warn(f"네트워크 게이트웨이 탐지 불가 (연속 실패 {self.fail_count}/{self.max_fail})")
            else:
                try:
                    res = subprocess.run(
                        ["ping", "-c", "2", "-W", "2", target],
                        stdout=subprocess.PIPE,
                        stderr=subprocess.PIPE,
                        text=True,
                    )
                    if res.returncode == 0:
                        self.fail_count = 0
                        if self._is_disconnected:
                            self._is_disconnected = False
                            self.get_logger().info(f"네트워크 핑 정상 복구 (IP: {target})")
                            self._publish_hmi_and_led("NETWORK_NORMAL", "BLUE_ON", 1)
                    else:
                        if not in_grace_period:
                            self.fail_count += 1
                            err_detail = res.stderr.strip() if res.stderr else "응답 없음"
                            self.get_logger().warn(f"핑 실패 ({target}: {err_detail}) (연속 실패 {self.fail_count}/{self.max_fail})")
                except Exception as e:
                    if not in_grace_period:
                        self.fail_count += 1
                        self.get_logger().error(f"핑 전송 예외 발생: {e}")

        # 유예 기간 중에는 실패 카운트 리셋
        if in_grace_period:
            self.fail_count = 0

        # 3) 연속 실패 시 CONNECTION_LOST 이벤트 발급 (1회만 발급)
        if self.fail_count >= self.max_fail and not self._is_disconnected:
            self._is_disconnected = True
            self.get_logger().warn(
                f"🚨 네트워크 연결 유실 감지! (연속 {self.fail_count}회 실패) -> DispatchEvent(CONNECTION_LOST) 발급"
            )
            self._publish_hmi_and_led("CONNECTION_LOST", "RED_BLINK", 5)
            self._send_connection_lost_event()

    def _publish_hmi_and_led(self, hmi_cmd: str, led_color: str, arduino_code: int):
        """HMI 음성 명령 및 LED 색상 피드백 퍼블리시"""
        hmi_msg = String()
        hmi_msg.data = hmi_cmd
        self.hmi_pub.publish(hmi_msg)

        led_msg = String()
        led_msg.data = led_color
        self.led_pub.publish(led_msg)

        ard_msg = Int32()
        ard_msg.data = arduino_code
        self.arduino_led_pub.publish(ard_msg)

    def _send_connection_lost_event(self):
        if not self.event_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().error("❌ /dispatch_event 서비스를 찾을 수 없습니다.")
            return

        req = DispatchEvent.Request()
        req.event_name = "CONNECTION_LOST"
        self.event_client.call_async(req)


def main(args=None):
    rclpy.init(args=args)
    node = NetworkSafetyMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
