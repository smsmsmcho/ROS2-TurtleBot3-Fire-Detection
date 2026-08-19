"""
network_controller.py

Network Controller
======================================================================

실제 TurtleBot3 Linux 네트워크 인터페이스를 제어하는
OS Adapter 역할을 수행한다.

책임:
- 네트워크 차단 요청 수신
- 현재 Wi-Fi 인터페이스 확인
- systemd-networkd 환경에서 Wi-Fi 인터페이스 DOWN
- FSM에는 관여하지 않음
- CONNECTION_LOST 이벤트를 발생시키지 않음

현재 TurtleBot3 환경:
- NetworkManager 미사용
- nmcli 미사용
- systemd-networkd + wpa_supplicant 사용
- Wi-Fi interface: wlan0

ROS Service:
    /network/disconnect
"""

import subprocess

import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger


class NetworkController(Node):

    def __init__(self):
        super().__init__("network_controller")

        self.disconnect_service = self.create_service(
            Trigger,
            "/network/disconnect",
            self._disconnect_handler,
        )

        self.get_logger().info(
            "NetworkController 시작 "
            "(/network/disconnect)"
        )

    # ==========================================================
    # Service
    # ==========================================================

    def _disconnect_handler(self, request, response):

        self.get_logger().warn(
            "⚠️ 네트워크 차단 요청 수신"
        )

        interface = self._get_wifi_interface()

        if not interface:
            response.success = False
            response.message = (
                "활성 Wi-Fi 인터페이스를 찾을 수 없습니다."
            )
            self.get_logger().error(response.message)
            return response

        self.get_logger().warn(
            f"🚨 Wi-Fi 인터페이스 차단 시작: {interface}"
        )

        if self._set_interface_down(interface):

            response.success = True
            response.message = (
                f"네트워크 차단 완료: {interface}"
            )

            self.get_logger().warn(
                "🚨 네트워크 차단 완료. "
                "NetworkSafetyMonitor의 CONNECTION_LOST 감지를 기다립니다."
            )

        else:

            response.success = False
            response.message = (
                f"네트워크 차단 실패: {interface}"
            )

        return response

    # ==========================================================
    # Interface
    # ==========================================================

    def _get_wifi_interface(self) -> str | None:

        import os

        try:
            for interface in os.listdir("/sys/class/net"):

                wireless_path = (
                    f"/sys/class/net/{interface}/wireless"
                )

                if os.path.isdir(wireless_path):
                    return interface

        except Exception as e:
            self.get_logger().error(
                f"Wi-Fi 인터페이스 탐색 실패: {e}"
            )

        return None

    # ==========================================================
    # Linux Network Control
    # ==========================================================

    def _set_interface_down(self, interface: str) -> bool:
        """
        Linux 네트워크 인터페이스를 DOWN 상태로 만든다.

        실제 실행:
            sudo -n ip link set wlan0 down
        """

        try:
            # sudo -n (비대화형 sudo, NOPASSWD 권한 활용)
            cmd = ["sudo", "-n", "ip", "link", "set", interface, "down"]
            result = subprocess.run(
                cmd,
                capture_output=True,
                text=True,
                timeout=5.0,
                check=False,
            )

            if result.returncode == 0:

                self.get_logger().warn(
                    f"✅ 네트워크 인터페이스 DOWN 성공: {interface}"
                )

                return True

            self.get_logger().error(
                f"❌ 네트워크 인터페이스 DOWN 실패 "
                f"(returncode={result.returncode})"
            )

            if result.stderr:
                self.get_logger().error(
                    result.stderr.strip()
                )

            return False

        except subprocess.TimeoutExpired:

            self.get_logger().error(
                "ip link 명령 timeout"
            )

            return False

        except Exception as e:

            self.get_logger().error(
                f"네트워크 차단 예외: {e}"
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