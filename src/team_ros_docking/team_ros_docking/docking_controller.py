#!/usr/bin/env python3
"""
docking_controller.py
team_ros_docking - Docking Motion Controller Module
======================================================================
- 도킹 각 단계별 로봇 조향/속도 계산 및 비례제어(P-Control) 연산을 전담하는 제어기 모듈입니다.
- ROS 2 노드 통신과 제어 알고리즘 계산을 분리합니다.
"""

from typing import Tuple
from .aruco_detector import ArucoObservation


class DockingController:
    """
    도킹 접근 및 정렬을 위한 제어 법칙(Control Laws) 전담 제어기
    """

    def __init__(
        self,
        k_z: float = 0.45,
        k_bearing: float = 1.80,
        k_lateral: float = 1.40,
        k_final_bearing: float = 1.20,
        k_final_lateral: float = 0.90,
        max_approach_speed_mps: float = 0.070,
        min_approach_speed_mps: float = 0.018,
        final_approach_speed_mps: float = 0.025,
        contact_push_speed_mps: float = 0.010,
        max_angular_speed_rps: float = 0.80,
        max_reverse_speed_mps: float = 0.040,
        search_angular_speed_rps: float = 0.28,
    ) -> None:
        self.k_z = k_z
        self.k_bearing = k_bearing
        self.k_lateral = k_lateral
        self.k_final_bearing = k_final_bearing
        self.k_final_lateral = k_final_lateral

        self.max_approach_speed_mps = max_approach_speed_mps
        self.min_approach_speed_mps = min_approach_speed_mps
        self.final_approach_speed_mps = final_approach_speed_mps
        self.contact_push_speed_mps = contact_push_speed_mps
        self.max_angular_speed_rps = max_angular_speed_rps
        self.max_reverse_speed_mps = max_reverse_speed_mps
        self.search_angular_speed_rps = search_angular_speed_rps

    def compute_search_cmd(self, elapsed_sec: float, last_angular_z: float) -> Tuple[float, float]:
        """SEARCH_MARKER: 탐색 스캔 회전 속도 연산"""
        initial_direction = -1.0 if last_angular_z > 0.0 else 1.0

        if elapsed_sec < 2.0:
            direction = initial_direction
        else:
            search_phase = int((elapsed_sec - 2.0) / 3.0)
            direction = -initial_direction if search_phase % 2 == 0 else initial_direction

        angular_z = direction * min(self.search_angular_speed_rps, 0.12)
        return 0.0, angular_z

    def compute_pre_dock_cmd(
        self,
        obs: ArucoObservation,
        pre_dock_distance_m: float,
    ) -> Tuple[float, float]:
        """APPROACH_PRE_DOCK: 1차 접근 선속도 및 각속도 연산"""
        distance_error = obs.z_m - pre_dock_distance_m
        linear_x = self.k_z * distance_error

        if linear_x > 0.0:
            linear_x = max(self.min_approach_speed_mps, linear_x)

        linear_x = self.clamp(linear_x, -self.max_reverse_speed_mps, self.max_approach_speed_mps)
        angular_z = self.compute_approach_angular(obs.bearing_rad)

        return linear_x, angular_z

    def compute_align_cmd(self, obs: ArucoObservation) -> Tuple[float, float]:
        """ALIGN_DOCK_AXIS: 축 정렬을 위한 미세 선속도 및 조향각속도 연산"""
        angular_z = self.compute_approach_angular(obs.bearing_rad)
        angular_z = self.clamp(angular_z, -0.08, 0.08)

        # 방위각 오차가 클 경우 제자리 회전 우선, 오차가 적으면 천천히 전진
        linear_x = 0.0 if abs(obs.bearing_rad) > 0.12 else 0.012

        return linear_x, angular_z

    def compute_final_approach_cmd(self, obs: ArucoObservation) -> Tuple[float, float]:
        """FINAL_APPROACH: 2차 정밀 저속 접근 속도 연산"""
        angular_z = -self.k_final_bearing * obs.bearing_rad - self.k_final_lateral * obs.x_m
        angular_z = self.clamp(
            angular_z,
            -self.max_angular_speed_rps * 0.5,
            self.max_angular_speed_rps * 0.5,
        )

        return self.final_approach_speed_mps, angular_z

    def compute_approach_angular(self, bearing_rad: float) -> float:
        """마커 방위각 오차 기반 P-제어 조향 각속도 연산"""
        angular_z = -self.k_bearing * bearing_rad
        return self.clamp(angular_z, -self.max_angular_speed_rps, self.max_angular_speed_rps)

    def clamp(self, value: float, low: float, high: float) -> float:
        """수치 범주 제한 클램핑"""
        return max(low, min(high, value))
