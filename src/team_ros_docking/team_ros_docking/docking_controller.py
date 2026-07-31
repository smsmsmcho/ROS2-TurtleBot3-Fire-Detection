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
        k_normal_yaw: float = 0.20,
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
        yaw_control_min_area: float = 375.0,
    ) -> None:
        self.k_z = k_z
        self.k_bearing = k_bearing
        self.k_lateral = k_lateral
        self.k_final_bearing = k_final_bearing
        self.k_final_lateral = k_final_lateral
        self.k_normal_yaw = k_normal_yaw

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
        self.yaw_control_min_area = yaw_control_min_area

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
        """APPROACH_PRE_DOCK: 1차 접근 선속도 및 조향각속도 연산 (마커 카메라 중앙 유지 접근)"""
        distance_error = obs.z_m - pre_dock_distance_m
        linear_x = self.k_z * distance_error

        if linear_x > 0.0:
            linear_x = max(self.min_approach_speed_mps, linear_x)

        linear_x = self.clamp(linear_x, -self.max_reverse_speed_mps, self.max_approach_speed_mps)

        # [핵심 개선] 대각선 위치에서 마커 방위각 오차가 0.04 rad(~2.3도) 이상이면 제자리 회전(Spot Turn) 수행
        is_spot_turn = abs(obs.bearing_rad) > 0.04

        if is_spot_turn:
            linear_x = 0.0
            # 마커를 프레임 중앙(Center)으로 당겨오기 위한 회전각속도 계산 (게인 1.5배)
            angular_z = -self.k_bearing * 1.5 * obs.bearing_rad
            # 실물 터틀봇 바퀴 마찰력을 뚫기 위한 최소 제자리 회전 속도(0.15 rad/s) 강제 보장
            if abs(angular_z) < 0.15:
                angular_z = 0.15 if angular_z > 0 else -0.15
            # 제자리 회전 시 한도 캡을 0.40 rad/s로 확보하여 확실한 중앙 정렬 수행
            angular_z = self.clamp(angular_z, -0.40, 0.40)
        else:
            # 방위각이 중앙 영역에 들어왔을 때 전진하면서 미세 커브 정렬
            if obs.area >= self.yaw_control_min_area:
                angular_z = (
                    -self.k_bearing * obs.bearing_rad
                    -self.k_lateral * obs.x_m
                    -self.k_normal_yaw * obs.marker_normal_yaw_rad
                )
            else:
                angular_z = -self.k_bearing * obs.bearing_rad - self.k_lateral * obs.x_m

            angular_z = self.clamp(angular_z, -self.approach_angular_clamp_rps, self.approach_angular_clamp_rps)

        return linear_x, angular_z

    def compute_align_cmd(self, obs: ArucoObservation) -> Tuple[float, float]:
        """ALIGN_DOCK_AXIS: 0.50m 대기점 도달 후 마커 벽면 수직(90도 직각) 정밀 정렬 연산"""
        angular_z = (
            -self.k_bearing * obs.bearing_rad
            -self.k_lateral * obs.x_m
            -self.k_normal_yaw * obs.marker_normal_yaw_rad
        )

        # 방위각 오차 또는 마커 법선 각도 오차가 큰 경우 전진을 멈추고 제자리 회전 정렬 우선
        if abs(obs.bearing_rad) > self.align_bearing_threshold_rad or abs(obs.marker_normal_yaw_rad) > 0.10:
            linear_x = 0.0
            if abs(angular_z) < 0.12:
                angular_z = 0.12 if angular_z > 0 else -0.12
            angular_z = self.clamp(angular_z, -0.30, 0.30)
        elif abs(obs.x_m) > 0.04:
            linear_x = 0.012
            angular_z = self.clamp(angular_z, -self.align_angular_clamp_rps, self.align_angular_clamp_rps)
        else:
            linear_x = self.align_forward_speed_mps
            angular_z = self.clamp(angular_z, -self.align_angular_clamp_rps, self.align_angular_clamp_rps)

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
