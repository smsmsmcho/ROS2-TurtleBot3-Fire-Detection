import rclpy
from rclpy.node import Node
from std_msgs.msg import Empty


class WebHeartbeatPublisher(Node):
    """
    테스트/개발용 Web Heartbeat Publisher 노드
    1초마다 /web_heartbeat 토픽을 발행하여 네트워크 정상 상태를 알립니다.
    Ctrl+C로 노드를 종료하면 하트비트가 중단되어 NetworkSafetyMonitor가 유실을 감지합니다.
    """

    def __init__(self):
        super().__init__("web_heartbeat_publisher")
        self.pub = self.create_publisher(Empty, "/web_heartbeat", 10)
        self.timer = self.create_timer(1.0, self._publish_heartbeat)
        self.get_logger().info("WebHeartbeatPublisher가 시작되었습니다. (1초마다 /web_heartbeat 발행 중...)")
        self.get_logger().info("💡 [테스트 안내] 이 노드를 Ctrl+C로 종료하면 네트워크 유실 상황을 테스트할 수 있습니다.")

    def _publish_heartbeat(self):
        self.pub.publish(Empty())


def main(args=None):
    rclpy.init(args=args)
    node = WebHeartbeatPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
