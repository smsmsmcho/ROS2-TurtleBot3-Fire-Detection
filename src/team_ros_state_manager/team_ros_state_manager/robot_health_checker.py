from __future__ import annotations

from typing import Optional

import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

from sensor_msgs.msg import LaserScan, BatteryState
from nav_msgs.msg import Odometry

from tf2_ros import Buffer
from tf2_ros import TransformListener
from tf2_ros import TransformException


class RobotHealthChecker:
    """
    TurtleBot3 하드웨어 준비 상태 확인

    확인 항목
    ----------
    - /scan
    - /odom
    - /battery_state
    - TF (odom -> base_link)

    모든 항목이 일정 시간 내 정상 수신되면
    Robot Ready 로 판단한다.
    """

    # timeout(sec)
    SCAN_TIMEOUT = 1.0
    ODOM_TIMEOUT = 1.0
    BATTERY_TIMEOUT = 2.0

    def __init__(self, node: Node):

        self.node = node

        now = self.node.get_clock().now()

        self._last_scan = now
        self._last_odom = now
        self._last_battery = now

        # 아직 한번도 받은 적이 없는지 여부
        self._scan_received = False
        self._odom_received = False
        self._battery_received = False

        # TF
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(
            self.tf_buffer,
            self.node,
            spin_thread=False,
        )

        # subscriptions
        self.node.create_subscription(
            LaserScan,
            "/scan",
            self._on_scan,
            qos_profile_sensor_data,
        )

        self.node.create_subscription(
            Odometry,
            "/odom",
            self._on_odom,
            10,
        )

        self.node.create_subscription(
            BatteryState,
            "/battery_state",
            self._on_battery,
            10,
        )

    ####################################################
    # callbacks
    ####################################################

    def _on_scan(self, msg: LaserScan):

        self._scan_received = True
        self._last_scan = self.node.get_clock().now()

    def _on_odom(self, msg: Odometry):

        self._odom_received = True
        self._last_odom = self.node.get_clock().now()

    def _on_battery(self, msg: BatteryState):

        self._battery_received = True
        self._last_battery = self.node.get_clock().now()

    ####################################################
    # check
    ####################################################

    def is_ready(self) -> bool:

        return (
            self._is_scan_alive()
            and self._is_odom_alive()
            and self._is_battery_alive()
            and self._is_tf_ready()
        )

    ####################################################

    def _is_scan_alive(self) -> bool:

        if not self._scan_received:
            return False

        elapsed = (
            self.node.get_clock().now() - self._last_scan
        ).nanoseconds / 1e9

        return elapsed < self.SCAN_TIMEOUT

    ####################################################

    def _is_odom_alive(self) -> bool:

        if not self._odom_received:
            return False

        elapsed = (
            self.node.get_clock().now() - self._last_odom
        ).nanoseconds / 1e9

        return elapsed < self.ODOM_TIMEOUT

    ####################################################

    def _is_battery_alive(self) -> bool:

        if not self._battery_received:
            return False

        elapsed = (
            self.node.get_clock().now() - self._last_battery
        ).nanoseconds / 1e9

        return elapsed < self.BATTERY_TIMEOUT

    ####################################################

    def _is_tf_ready(self) -> bool:

        try:

            return self.tf_buffer.can_transform(
                "odom",
                "base_link",
                rclpy.time.Time(),
            )

        except TransformException:
            return False

    ####################################################

    def get_status(self) -> dict:

        return {
            "scan": self._is_scan_alive(),
            "odom": self._is_odom_alive(),
            "battery": self._is_battery_alive(),
            "tf": self._is_tf_ready(),
        }