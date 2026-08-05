import socket
import struct
import subprocess
import rclpy
from rclpy.node import Node
from std_msgs.msg import Empty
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

        # 노드 파라미터 (지정 IP가 없으면 현재 연결된 Wi-Fi Gateway IP 자동 탐지)
        self.declare_parameter("target_host", "")
        self.declare_parameter("timeout_count", 3)
        self.declare_parameter("check_interval_sec", 1.0)

        # State Manager에 이벤트 전송할 서비스 클라이언트
        self.event_client = self.create_client(DispatchEvent, "/dispatch_event")

        # 연속 실패 카운터 및 상태 플래그
        self.fail_count = 0
        self.max_fail = int(self.get_parameter("timeout_count").value or 3)
        self._is_disconnected = False

        # optional heartbeat subscription (웹/HMI 토픽 수신 시 핑 카운터 리셋)
        self.create_subscription(Empty, "/web_heartbeat", self._on_heartbeat, 10)

        check_interval = float(self.get_parameter("check_interval_sec").value or 1.0)
        self.timer = self.create_timer(check_interval, self._on_check_network)

        self.get_logger().info("NetworkSafetyMonitor (자동 Gateway 감지 모니터) 노드가 시작되었습니다.")

    def _on_heartbeat(self, msg):
        """외부에서 토픽 하트비트가 오면 실패 카운트 리셋 및 연결 복구 상태 판정"""
        self.fail_count = 0
        if self._is_disconnected:
            self._is_disconnected = False
            self.get_logger().info("네트워크 연결이 수동/토픽으로 복구되었습니다.")

    def _on_check_network(self):
        target = str(self.get_parameter("target_host").value or "")

        # 지정된 target_host가 없으면 현재 Wi-Fi AP / Gateway IP 자동 탐지
        if not target:
            target = get_default_gateway_ip()

        if not target:
            # IP 자체를 아예 얻지 못함 -> Wi-Fi 연결 차단 상태
            self.fail_count += 1
            self.get_logger().warn(f"네트워크 게이트웨이 탐지 불가 (연속 실패 {self.fail_count}/{self.max_fail})")
        else:
            # 해당 Gateway/Target IP로 핑 1회 전송 (대기 1초)
            try:
                res = subprocess.run(
                    ["ping", "-c", "1", "-W", "1", target],
                    stdout=subprocess.DEVNULL,
                    stderr=subprocess.DEVNULL,
                )
                if res.returncode == 0:
                    self.fail_count = 0
                    if self._is_disconnected:
                        self._is_disconnected = False
                        self.get_logger().info(f"네트워크 핑 통신 정상 복구됨 (IP: {target})")
                else:
                    self.fail_count += 1
                    self.get_logger().warn(f"핑 응답 없음: {target} (연속 실패 {self.fail_count}/{self.max_fail})")
            except Exception as e:
                self.fail_count += 1
                self.get_logger().error(f"핑 전송 예외 발생: {e}")

        # 연속 N회 실패 시 CONNECTION_LOST 이벤트 발급 (1회만 발급)
        if self.fail_count >= self.max_fail and not self._is_disconnected:
            self._is_disconnected = True
            self.get_logger().warn(
                f"⚠️ 네트워크 연결 유실 감지! (연속 {self.fail_count}회 실패) -> DispatchEvent(CONNECTION_LOST) 발급"
            )
            self._send_connection_lost_event()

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
