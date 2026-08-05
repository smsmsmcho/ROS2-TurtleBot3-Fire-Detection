import rclpy
from rclpy.node import Node
from enum import Enum, auto
from time import monotonic
from std_msgs.msg import Empty
from team_ros_interfaces.srv import DispatchEvent

# ==========================================
# 1. 퓨어 파이썬 헬퍼 클래스 (NetworkMonitor)
# ==========================================
class NetworkState(Enum):
    CONNECTED = auto()
    DISCONNECTED = auto()

class NetworkMonitor:
    def __init__(self, timeout_sec: float = 3.0):
        self._timeout = timeout_sec
        self._last_heartbeat = monotonic()
        self._state = NetworkState.CONNECTED

    def feed(self) -> None:
        self._last_heartbeat = monotonic()
        if self._state == NetworkState.DISCONNECTED:
            self._state = NetworkState.CONNECTED

    def check_timeout(self) -> bool:
        if self._state == NetworkState.DISCONNECTED:
            return False
        elapsed = monotonic() - self._last_heartbeat
        if elapsed >= self._timeout:
            self._state = NetworkState.DISCONNECTED
            return True
        return False

# ==========================================
# 2. ROS 2 Safety Monitor Node
# ==========================================
class NetworkSafetyMonitor(Node):
    def __init__(self):
        super().__init__("network_safety_monitor")
        
        self.monitor = NetworkMonitor(timeout_sec=3.0)

        # Heartbeat 구독
        self.create_subscription(Empty, "/web_heartbeat", self._on_heartbeat, 10)
        
        # State Manager에 이벤트 전송할 서비스 클라이언트
        self.event_client = self.create_client(DispatchEvent, "/dispatch_event")
        
        # 주기적 네트워크 상태 검사 타이머
        self.timer = self.create_timer(0.5, self._on_check_timer)

    def _on_heartbeat(self, msg):
        self.monitor.feed()

    def _on_check_timer(self):
        if self.monitor.check_timeout():
            self.get_logger().warn("⚠️ 네트워크 연결 유실 감지! DispatchEvent(CONNECTION_LOST) 발급")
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
