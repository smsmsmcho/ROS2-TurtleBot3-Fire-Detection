"""
network_controller.py

Network Controller
======================================================================

실제 TurtleBot3 Linux 네트워크 인터페이스를 제어하는
OS Adapter 역할을 수행한다.

책임:
- 네트워크 차단 요청 수신
- test_network_cut.sh 실행
- FSM에는 관여하지 않음
- CONNECTION_LOST 이벤트를 발생시키지 않음

현재 TurtleBot3 환경:
- NetworkManager 미사용
- systemd-networkd + wpa_supplicant 사용
- Wi-Fi interface: wlan0

ROS Service:
    /network/disconnect
"""

import os
import subprocess

import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger


class NetworkController(Node):

    NETWORK_TEST_SCRIPT = "/home/hope/network_disconnect_test.sh"

    def __init__(self):
        super().__init__("network_controller")

        self.disconnect_service = self.create_service(
            Trigger,
            "/network/disconnect",
            self._disconnect_handler,
        )

        self.get_logger().info(
            f"NetworkController 시작 "
            f"(/network/disconnect, script={self.NETWORK_TEST_SCRIPT})"
        )

    # ==========================================================
    # Service
    # ==========================================================

    def _disconnect_handler(self, request, response):

        self.get_logger().warn(
            "⚠️ 네트워크 차단 테스트 요청 수신"
        )

        if not self._validate_script():
            response.success = False
            response.message = (
                f"네트워크 테스트 스크립트를 찾을 수 없습니다: "
                f"{self.NETWORK_TEST_SCRIPT}"
            )
            self.get_logger().error(response.message)
            return response

        if self._start_network_test_script():

            response.success = True
            response.message = (
                "네트워크 차단 테스트를 시작했습니다. "
                "wlan0 차단 후 스크립트의 자동 복구가 실행됩니다."
            )

            self.get_logger().warn(
                "🚨 network_disconnect_test.sh 실행 완료. "
                "NetworkSafetyMonitor의 CONNECTION_LOST 감지를 기다립니다."
            )

        else:

            response.success = False
            response.message = (
                "네트워크 차단 테스트 스크립트 실행에 실패했습니다."
            )

        return response

    # ==========================================================
    # Script
    # ==========================================================

    def _validate_script(self) -> bool:
        """
        네트워크 테스트 스크립트 존재 및 실행 권한 확인.
        """

        if not os.path.isfile(self.NETWORK_TEST_SCRIPT):
            return False

        if not os.access(self.NETWORK_TEST_SCRIPT, os.X_OK):
            self.get_logger().error(
                f"스크립트 실행 권한이 없습니다: "
                f"{self.NETWORK_TEST_SCRIPT}"
            )
            return False

        return True

    def _start_network_test_script(self) -> bool:
        """
        network_disconnect_test.sh를 현재 ROS 프로세스와 분리하여 실행한다.

        중요:
        - wlan0 down 이후 SSH/네트워크 연결이 끊어질 수 있으므로
          부모 프로세스에 종속되지 않도록 start_new_session=True 사용
        - 스크립트 내부의 wlan0 자동 복구 로직은 그대로 사용
        """

        try:
            process = subprocess.Popen(
                ["/bin/bash", self.NETWORK_TEST_SCRIPT],
                stdin=subprocess.DEVNULL,
                stdout=subprocess.DEVNULL,
                stderr=subprocess.DEVNULL,
                start_new_session=True,
                close_fds=True,
            )

            self.get_logger().warn(
                f"🚨 네트워크 차단 테스트 스크립트 시작: "
                f"pid={process.pid}"
            )

            return True

        except Exception as e:

            self.get_logger().error(
                f"네트워크 테스트 스크립트 실행 실패: {e}"
            )

            return False


def main(args=None):

    rclpy.init(args=args)

    node = NetworkController()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()