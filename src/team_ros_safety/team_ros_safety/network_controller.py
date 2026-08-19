"""
network_controller.py

Network Controller
======================================================================

실제 TurtleBot3의 Linux 네트워크 인터페이스를 제어하는
OS Adapter 역할을 수행한다.

책임:
- 네트워크 차단 요청 수신
- 현재 Wi-Fi 인터페이스 확인
- NetworkManager를 통한 Wi-Fi 차단
- 네트워크 복구/상태 FSM에는 관여하지 않음

중요:
- 이 노드는 FSM을 알지 못한다.
- CONNECTION_LOST 이벤트를 발생시키지 않는다.
- RETURN_START 등의 상태 전이를 수행하지 않는다.
- 네트워크 차단 이후에도 프로세스 자체는 계속 실행된다.

ROS Service:
    /network/disconnect
"""

import subprocess

import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger


class NetworkController(Node):
    """Linux NetworkManager 기반 네트워크 제어 노드"""

    def __init__(self):
        super().__init__("network_controller")

        self.disconnect_service = self.create_service(
            Trigger,
            "/network/disconnect",
            self._disconnect_handler,
        )

        self.get_logger().info(
            "NetworkController가 시작되었습니다. "
            "(/network/disconnect)"
        )

    # ==========================================================
    # Service Handler
    # ==========================================================

    def _disconnect_handler(self, request, response):
        """
        네트워크 차단 요청 처리.

        현재 프로젝트에서는 복구 기능을 제공하지 않는다.
        시연 종료 후 TurtleBot3를 재부팅하여 네트워크를 복구한다.
        """

        self.get_logger().warn(
            "⚠️ 네트워크 장애 시뮬레이션 요청 수신"
        )

        # 현재 Wi-Fi 인터페이스 확인
        interface = self._get_wifi_interface()

        if not interface:
            response.success = False
            response.message = (
                "활성 Wi-Fi 인터페이스를 찾을 수 없습니다."
            )

            self.get_logger().error(response.message)
            return response

        self.get_logger().warn(
            f"네트워크 차단 시작: interface={interface}"
        )

        if self._disconnect_network(interface):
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

            self.get_logger().error(response.message)

        return response

    # ==========================================================
    # Network
    # ==========================================================

    def _get_wifi_interface(self) -> str | None:
        """
        현재 활성화된 Wi-Fi 인터페이스를 찾는다.

        nmcli를 사용하기 때문에 wlan0를 하드코딩하지 않는다.
        """

        try:
            result = subprocess.run(
                [
                    "nmcli",
                    "-t",
                    "-f",
                    "DEVICE,TYPE,STATE",
                    "device",
                ],
                capture_output=True,
                text=True,
                timeout=3.0,
                check=False,
            )

            if result.returncode != 0:
                self.get_logger().error(
                    f"nmcli device 조회 실패: {result.stderr.strip()}"
                )
                return None

            for line in result.stdout.splitlines():
                if not line.strip():
                    continue

                fields = line.split(":")

                if len(fields) < 3:
                    continue

                device = fields[0]
                device_type = fields[1]
                state = fields[2]

                if device_type == "wifi" and state == "connected":
                    return device

        except subprocess.TimeoutExpired:
            self.get_logger().error(
                "nmcli device 조회 timeout"
            )

        except Exception as e:
            self.get_logger().error(
                f"Wi-Fi 인터페이스 조회 예외: {e}"
            )

        return None

    def _disconnect_network(self, interface: str) -> bool:
        """
        지정된 Wi-Fi 인터페이스의 연결을 차단한다.

        'radio wifi off'가 아니라 해당 인터페이스 자체를
        disconnect하는 방식으로 처리한다.

        장점:
        - 다른 네트워크 인터페이스까지 건드리지 않음
        - Ethernet 등이 존재하더라도 Wi-Fi만 차단
        """

        try:
            result = subprocess.run(
                [
                    "nmcli",
                    "device",
                    "disconnect",
                    interface,
                ],
                capture_output=True,
                text=True,
                timeout=5.0,
                check=False,
            )

            stdout = result.stdout.strip()
            stderr = result.stderr.strip()

            if result.returncode == 0:
                self.get_logger().warn(
                    f"Wi-Fi disconnect 성공: {interface}"
                )

                if stdout:
                    self.get_logger().info(
                        f"nmcli: {stdout}"
                    )

                return True

            self.get_logger().error(
                f"Wi-Fi disconnect 실패 "
                f"(returncode={result.returncode})"
            )

            if stderr:
                self.get_logger().error(
                    f"nmcli stderr: {stderr}"
                )

            return False

        except subprocess.TimeoutExpired:
            self.get_logger().error(
                "Wi-Fi disconnect 명령 timeout"
            )
            return False

        except Exception as e:
            self.get_logger().error(
                f"Wi-Fi disconnect 예외: {e}"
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
