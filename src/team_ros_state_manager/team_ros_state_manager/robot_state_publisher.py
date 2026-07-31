#!/usr/bin/env python3
"""
robot_state_publisher.py
team_ros_state_manager - Robot State Publisher Module
======================================================================
- FSM 메인 상태, 상세 사유, 순찰 진행 정보 및 배터리 정보를 종합하여
  /robot_status 토픽으로 퍼블리시하는 전담 모듈입니다.
"""

from rclpy.node import Node
from sensor_msgs.msg import BatteryState

from team_ros_interfaces.msg import RobotStatus, PatrolStatus
from .states import RobotState


class RobotStatePublisher:
    """
    로봇 통합 상태 퍼블리시 전담 클래스
    """

    def __init__(self, node: Node) -> None:
        self.node = node

        # 상세 사유 및 미션 상태 내부 변수
        self.detailed_reason: str = "System Initialized"
        self.route_id: str = "Traj1"
        self.current_waypoint_index: int = 0
        self.total_waypoints: int = 0

        # 배터리 변수
        self.battery_percentage: float = 100.0

        # ----------------------------------------------------------------------
        # 1. 퍼블리셔 설정 (/robot_status)
        # ----------------------------------------------------------------------
        self.robot_status_pub = self.node.create_publisher(RobotStatus, "/robot_status", 10)

        # ----------------------------------------------------------------------
        # 2. 서브스크립션 설정 (/battery_state)
        # ----------------------------------------------------------------------
        self.node.create_subscription(
            BatteryState,
            "/battery_state",
            self._on_battery_received,
            10
        )

        # 1.0초 주기 상태 통합 퍼블리시 타이머
        self.timer = self.node.create_timer(1.0, self.publish_status)

    def _on_battery_received(self, msg: BatteryState) -> None:
        """배터리 상세 데이터 갱신"""
        if msg.percentage > 0.0:
            self.battery_percentage = float(msg.percentage)

    def update_detailed_reason(self, reason: str) -> None:
        self.detailed_reason = reason

    def update_patrol_info(self, patrol_status: PatrolStatus) -> None:
        if patrol_status.route_id:
            self.route_id = patrol_status.route_id
        self.current_waypoint_index = patrol_status.current_waypoint_index
        self.total_waypoints = patrol_status.total_waypoints
        if patrol_status.detail_message:
            self.detailed_reason = patrol_status.detail_message

    def publish_status(self) -> None:
        """현재 FSM 상태 및 배터리/순찰 정보를 통합 퍼블리시"""
        current_state_name = "IDLE"
        if hasattr(self.node, "fsm") and self.node.fsm is not None:
            current_state_name = self.node.fsm.state.name

        # RobotStatus 메시지 생성 및 퍼블리시
        status_msg = RobotStatus()
        status_msg.header.stamp = self.node.get_clock().now().to_msg()
        status_msg.state = current_state_name
        status_msg.detailed_reason = self.detailed_reason

        status_msg.route_id = self.route_id
        status_msg.current_waypoint_index = self.current_waypoint_index
        status_msg.total_waypoints = self.total_waypoints

        status_msg.battery_percentage = float(self.battery_percentage)
        status_msg.is_error = (current_state_name == RobotState.ERROR.name)

        self.robot_status_pub.publish(status_msg)