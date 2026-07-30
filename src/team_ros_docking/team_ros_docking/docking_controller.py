#!/usr/bin/env python3
"""
docking_controller.py
team_ros_docking - Docking Motion Controller Module
======================================================================
- 실물 터틀봇(Physical Robot)의 바퀴 모터 정지 마찰력(Friction Deadband)을 고려한 실용 속도 제어기 모듈입니다.
"""

from typing import Tuple
from .aruco_detector import ArucoObservation


class DockingController:
    """
    도킹 접근 및 정렬을 위한 제어 법칙(Control Laws) 전담 제어기
    """

    def __init__(
        self,
        k_z: float = 0.50,
        k_bearing: float = 1.80,
        k_lateral: float = 1.40,
        k_final_bearing: float = 1.20,
        k_final_lateral: float = 0.90,
        max_approach_speed_mps: float = 0.100,
        min_approach_speed_mps: float = 0.040,
        final_approach_speed_mps: float = 0.050,
        contact_push_speed_mps: float = 0.040,
        max_angular_speed_rps: float = 0.80,
        max_reverse_speed_mps: float = 0.050,
        search_angular_speed_rps: float = 0.35,
        approach_angular_clamp_rps: float = 0.20,
        align_angular_clamp_rps: float = 0.08,
        align_bearing_threshold_rad: float = 0.12,
        align_forward_speed_mps: float = 0.012,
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

        # 추가된 파라미터들
        self.approach_angular_clamp_rps = approach_angular_clamp_rps
        self.align_angular_clamp_rps = align_angular_clamp_rps
        self.align_bearing_threshold_rad = align_bearing_threshold_rad
        self.align_forward_speed_mps = align_forward_speed_mps

    def compute_search_cmd(self, elapsed_sec: float, last_angular_z: float) -> Tuple[float, float]:
        """SEARCH_MARKER: 360도 연속 파노라마 스캔 회전 속도 연산"""
        # 좌우 왕복 흔들림을 없애고 360도 한 방향 연속 회전으로 마커를 확실하게 획득
        direction = -1.0 if last_angular_z < 0.0 else 1.0
        angular_z = direction * self.search_angular_speed_rps
        angular_z = self.clamp(angular_z, -self.max_angular_speed_rps, self.max_angular_speed_rps)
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
        """ALIGN_DOCK_AXIS: 축 정렬을 위한 선속도 및 조향각속도 연산"""
        angular_z = self.compute_approach_angular(obs.bearing_rad)
        # 축 정렬 시에는 매우 부드럽게 회전하도록 각속도를 낮게 제한합니다.
        angular_z = self.clamp(angular_z, -self.align_angular_clamp_rps, self.align_angular_clamp_rps)

        # 방위각 오차가 클 경우 제자리 회전 우선, 오차가 적으면 전진(0.04 m/s)
        if abs(obs.bearing_rad) > self.align_bearing_threshold_rad:
            linear_x = 0.0
        else:
            linear_x = self.align_forward_speed_mps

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
        """마커 방위각 오차 기반 P-제어 조향 각속도 연산 (부드러운 조향 캡 적용)"""
        angular_z = -self.k_bearing * bearing_rad
        # 직진 접근 주행 중 팽이 회전을 방지하고 전진 주동력을 유지하기 위해 조향 각속도를 0.20 rad/s 이하로 제한
        return self.clamp(angular_z, -self.approach_angular_clamp_rps, self.approach_angular_clamp_rps)

    def clamp(self, value: float, low: float, high: float) -> float:
        """수치 범주 제한 클램핑"""
        return max(low, min(high, value))
