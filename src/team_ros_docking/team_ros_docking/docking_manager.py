#!/usr/bin/env python3
"""
docking_manager.py
team_ros_docking - Docking / Return Home Manager Node
======================================================================
- ArUco 마커 기반 정밀 시각 도킹(Visual Docking) 및 파킹 동작 제어 노드입니다.
- FSM 기반 9단계 도킹 메커니즘을 적용하여 마커 탐색부터 최종 단자 밀착/충전 확인까지 수행합니다.
"""

import math
from dataclasses import dataclass
from enum import Enum
from typing import Optional, Union, Tuple

import cv2
import numpy as np

import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    HistoryPolicy,
    DurabilityPolicy,
)

from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import Twist
from sensor_msgs.msg import BatteryState, CameraInfo, Image, CompressedImage
from std_msgs.msg import Bool, String


# ==============================================================================
# 도킹 FSM 세부 상태 정의
# ==============================================================================
class DockState(Enum):
    """
    ArUco 마커 기반 정밀 도킹 상태 제어 Enum
    --------------------------------------------------------------------------
    SEARCH_MARKER      : 타겟 ArUco 마커를 탐색하기 위해 제자리 제어 회전 수행
    APPROACH_PRE_DOCK  : 마커 감지 후, 도킹 1차 목표 지점(pre_dock_distance)까지接近
    ALIGN_DOCK_AXIS    : 정면 정렬을 위해 횡방향 오차(x_m) 및 방위각(bearing) 미세 정렬
    FINAL_APPROACH     : 2차 정밀 저속 접근 (final_dock_distance까지 접근)
    CONTACT_PUSH       : 충전 단자 확실한 결합을 위한 일정 시간 저속 밀어붙이기
    CHARGE_VERIFY      : 정지 상태에서 배터리 전류 수신 및 충전 상태 최종 검증
    DOCKED             : 도킹 및 충전 결합 성공 (최종 완료 상태)
    RECOVERY_BACKUP    : 도킹 실패/마커 상실 시 일정 거리 후진 후 재시도
    FAILED             : 최대 재시도 횟수 초과 또는 타임아웃으로 인한 도킹 실패
    """
    SEARCH_MARKER = 'SEARCH_MARKER'
    APPROACH_PRE_DOCK = 'APPROACH_PRE_DOCK'
    ALIGN_DOCK_AXIS = 'ALIGN_DOCK_AXIS'
    FINAL_APPROACH = 'FINAL_APPROACH'
    CONTACT_PUSH = 'CONTACT_PUSH'
    CHARGE_VERIFY = 'CHARGE_VERIFY'
    DOCKED = 'DOCKED'
    RECOVERY_BACKUP = 'RECOVERY_BACKUP'
    FAILED = 'FAILED'


# ==============================================================================
# ArUco 마커 관측 데이터 클래스
# ==============================================================================
@dataclass
class ArucoObservation:
    """
    카메라 세션에서 감지된 ArUco 마커의 3차원 위치 및 방위각 관측 정보
    --------------------------------------------------------------------------
    marker_id             : 감지된 ArUco 마커 ID
    x_m                   : 카메라 렌즈 중심 대비 마커의 횡방향 오차 (m, 오른쪽: +, 왼쪽: -)
    y_m                   : 카메라 렌즈 중심 대비 마커의 수직 오차 (m)
    z_m                   : 카메라 렌즈 기준 마커까지의 정면 거리 (m)
    bearing_rad           : 카메라 시선 중앙과 마커 사이의 방위각 (rad)
    marker_normal_yaw_rad : 마커 법선 벡터의 Yaw 각도 (마커 기울어짐 정도)
    center_x, center_y    : 2D 이미지 픽셀 내 마커 중심 좌표
    image_width, height   : 입력 이미지 너비 및 높이
    area                  : 2D 이미지 내 마커 픽셀 면적
    """
    marker_id: int
    x_m: float
    y_m: float
    z_m: float
    bearing_rad: float
    marker_normal_yaw_rad: float
    center_x: float
    center_y: float
    image_width: int
    image_height: int
    area: float


# ==============================================================================
# DockingManager 클래스 정의
# ==============================================================================
class DockingManager(Node):
    """
    정밀 시각 도킹 및 파킹 제어 전담 노드
    """

    def __init__(self) -> None:
        super().__init__('docking_manager')

        # ----------------------------------------------------------------------
        # 1. ROS 2 Parameter 선언 (토픽명, 마커설정, 제어 게인, 타임아웃 등)
        # ----------------------------------------------------------------------
        # (1) 토픽 설정
        self.declare_parameter('image_topic', '/camera/image_raw/compressed')
        self.declare_parameter('camera_info_topic', '/camera/camera_info')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('battery_topic', '/battery_state')
        self.declare_parameter('debug_image_topic', '/charging_dock/debug_image/compressed')
        self.declare_parameter('state_topic', '/charging_dock/state')
        self.declare_parameter('docked_topic', '/charging_dock/docked')

        # (2) ArUco 마커 설정
        self.declare_parameter('aruco_dictionary', 'DICT_4X4_50')
        self.declare_parameter('target_marker_id', 0)
        self.declare_parameter('marker_size_m', 0.10)

        # (3) 거리 및 이격 허용 오차 (Threshold)
        self.declare_parameter('pre_dock_distance_m', 0.70)       # 1차 대기 목표 거리 (70cm)
        self.declare_parameter('pre_dock_tolerance_m', 0.06)      # 1차 목표 허용 오차 (6cm)
        self.declare_parameter('final_dock_distance_m', 0.18)     # 최종 정밀 접근 정지 거리 (18cm)
        self.declare_parameter('lateral_tolerance_m', 0.035)      # 1차 횡방향 오차 (3.5cm)
        self.declare_parameter('bearing_tolerance_rad', 0.060)     # 1차 방위 각도 오차 (~3.4도)
        self.declare_parameter('final_lateral_limit_m', 0.060)     # 최종 진입 허용 최대 횡오차 (6cm)
        self.declare_parameter('final_bearing_limit_rad', 0.100)  # 최종 진입 허용 최대 각도 오차 (~5.7도)

        # (4) 속도 제어 파라미터 (m/s, rad/s)
        self.declare_parameter('control_rate_hz', 10.0)
        self.declare_parameter('max_approach_speed_mps', 0.070)
        self.declare_parameter('min_approach_speed_mps', 0.018)
        self.declare_parameter('final_approach_speed_mps', 0.025)
        self.declare_parameter('contact_push_speed_mps', 0.010)
        self.declare_parameter('max_angular_speed_rps', 0.80)
        self.declare_parameter('max_reverse_speed_mps', 0.040)

        # (5) 비례 제어 (P-Gain) 파라미터
        self.declare_parameter('k_z', 0.45)             # 전진 거리 오차 비례 게인
        self.declare_parameter('k_bearing', 1.80)       # 조향 각도 오차 비례 게인
        self.declare_parameter('k_lateral', 1.40)       # 횡방향 오차 비례 게인
        self.declare_parameter('k_final_bearing', 1.20) # 최종 접근 각도 게인
        self.declare_parameter('k_final_lateral', 0.90) # 최종 접근 횡방향 게인
        self.declare_parameter('k_normal_yaw', 0.30)    # 마커 기울어짐 게인

        # (6) 탐색/재시도/타임아웃 파라미터
        self.declare_parameter('search_angular_speed_rps', 0.28)
        self.declare_parameter('marker_lost_timeout_sec', 0.70)
        self.declare_parameter('stale_stop_timeout_sec', 0.20)
        self.declare_parameter('contact_push_time_sec', 1.20)
        self.declare_parameter('charge_verify_timeout_sec', 6.0)
        self.declare_parameter('recovery_backup_time_sec', 1.20)
        self.declare_parameter('max_retry_count', 3)
        self.declare_parameter('max_docking_time_sec', 90.0)

        # (7) 배터리 검증 설정
        self.declare_parameter('use_battery_verify', False)
        self.declare_parameter('charge_current_threshold_a', 0.05)
        self.declare_parameter('battery_timeout_sec', 2.0)

        # (8) 디버그 파라미터
        self.declare_parameter('enable_debug_image', True)
        self.declare_parameter('log_throttle_sec', 1.0)

        # ----------------------------------------------------------------------
        # 2. 파라미터 멤버 변수 할당
        # ----------------------------------------------------------------------
        self.image_topic = self.get_parameter('image_topic').value
        self.camera_info_topic = self.get_parameter('camera_info_topic').value
        self.cmd_vel_topic = self.get_parameter('cmd_vel_topic').value
        self.battery_topic = self.get_parameter('battery_topic').value
        self.debug_image_topic = self.get_parameter('debug_image_topic').value
        self.state_topic = self.get_parameter('state_topic').value
        self.docked_topic = self.get_parameter('docked_topic').value

        self.aruco_dictionary_name = self.get_parameter('aruco_dictionary').value
        self.target_marker_id = int(self.get_parameter('target_marker_id').value)
        self.marker_size_m = float(self.get_parameter('marker_size_m').value)
        self.pre_dock_distance_m = float(self.get_parameter('pre_dock_distance_m').value)
        self.pre_dock_tolerance_m = float(self.get_parameter('pre_dock_tolerance_m').value)
        self.final_dock_distance_m = float(self.get_parameter('final_dock_distance_m').value)
        self.lateral_tolerance_m = float(self.get_parameter('lateral_tolerance_m').value)
        self.bearing_tolerance_rad = float(self.get_parameter('bearing_tolerance_rad').value)
        self.final_lateral_limit_m = float(self.get_parameter('final_lateral_limit_m').value)
        self.final_bearing_limit_rad = float(self.get_parameter('final_bearing_limit_rad').value)
        self.control_rate_hz = float(self.get_parameter('control_rate_hz').value)
        self.max_approach_speed_mps = float(self.get_parameter('max_approach_speed_mps').value)
        self.min_approach_speed_mps = float(self.get_parameter('min_approach_speed_mps').value)
        self.final_approach_speed_mps = float(self.get_parameter('final_approach_speed_mps').value)
        self.contact_push_speed_mps = float(self.get_parameter('contact_push_speed_mps').value)
        self.max_angular_speed_rps = float(self.get_parameter('max_angular_speed_rps').value)
        self.max_reverse_speed_mps = float(self.get_parameter('max_reverse_speed_mps').value)

        self.k_z = float(self.get_parameter('k_z').value)
        self.k_bearing = float(self.get_parameter('k_bearing').value)
        self.k_lateral = float(self.get_parameter('k_lateral').value)
        self.k_final_bearing = float(self.get_parameter('k_final_bearing').value)
        self.k_final_lateral = float(self.get_parameter('k_final_lateral').value)
        self.k_normal_yaw = float(self.get_parameter('k_normal_yaw').value)

        self.search_angular_speed_rps = float(self.get_parameter('search_angular_speed_rps').value)
        self.marker_lost_timeout_sec = float(self.get_parameter('marker_lost_timeout_sec').value)
        self.stale_stop_timeout_sec = float(self.get_parameter('stale_stop_timeout_sec').value)
        self.contact_push_time_sec = float(self.get_parameter('contact_push_time_sec').value)
        self.charge_verify_timeout_sec = float(self.get_parameter('charge_verify_timeout_sec').value)
        self.recovery_backup_time_sec = float(self.get_parameter('recovery_backup_time_sec').value)
        self.max_retry_count = int(self.get_parameter('max_retry_count').value)
        self.max_docking_time_sec = float(self.get_parameter('max_docking_time_sec').value)
        self.use_battery_verify = self._get_bool_parameter('use_battery_verify')
        self.charge_current_threshold_a = float(self.get_parameter('charge_current_threshold_a').value)
        self.battery_timeout_sec = float(self.get_parameter('battery_timeout_sec').value)
        self.enable_debug_image = self._get_bool_parameter('enable_debug_image')
        self.log_throttle_sec = float(self.get_parameter('log_throttle_sec').value)

        # ----------------------------------------------------------------------
        # 3. 내부 상태 관리 변수 및 객체 초기화
        # ----------------------------------------------------------------------
        self.bridge = CvBridge()

        # 카메라 캘리브레이션 행렬 (CameraInfo 메시지 수신 시 업데이터됨)
        self.camera_matrix: Optional[np.ndarray] = None
        self.dist_coeffs: Optional[np.ndarray] = None

        # 관측 데이터 및 배터리 수신 상태
        self.latest_observation: Optional[ArucoObservation] = None
        self.last_marker_time = self.get_clock().now() - Duration(seconds=999.0)
        self.latest_battery: Optional[BatteryState] = None
        self.last_battery_time = self.get_clock().now() - Duration(seconds=999.0)

        # FSM 초기 상태
        self.state = DockState.SEARCH_MARKER
        self.state_enter_time = self.get_clock().now()
        self.docking_start_time = self.get_clock().now()
        self.last_log_time = self.get_clock().now() - Duration(seconds=999.0)
        self.retry_count = 0

        self.last_tracking_angular_z = 0.0

        # OpenCV ArUco 검출기 생성
        self.aruco_dict, self.aruco_params, self.aruco_detector = self._create_aruco_detector(
            self.aruco_dictionary_name
        )

        # ----------------------------------------------------------------------
        # 4. ROS 2 퍼블리셔 / 서브스크라이버 설정
        # ----------------------------------------------------------------------
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.image_sub = self.create_subscription(
            CompressedImage,
            self.image_topic,
            self.image_callback,
            sensor_qos,
        )

        self.camera_info_sub = self.create_subscription(
            CameraInfo,
            self.camera_info_topic,
            self.camera_info_callback,
            sensor_qos,
        )

        self.battery_sub = self.create_subscription(
            BatteryState,
            self.battery_topic,
            self.battery_callback,
            10,
        )

        self.cmd_pub = self.create_publisher(Twist, self.cmd_vel_topic, 10)
        self.debug_pub = self.create_publisher(CompressedImage, self.debug_image_topic, sensor_qos)
        self.state_pub = self.create_publisher(String, self.state_topic, 10)
        self.docked_pub = self.create_publisher(Bool, self.docked_topic, 10)

        # 제어 루프 타이머 설정
        timer_period = 1.0 / max(self.control_rate_hz, 0.5)
        self.control_timer = self.create_timer(timer_period, self.control_loop)

        self.get_logger().info(
            f'DockingManager 노드가 성공적으로 시작되었습니다. '
            f'image={self.image_topic}, cmd_vel={self.cmd_vel_topic}, marker_id={self.target_marker_id}'
        )

    # ==========================================================================
    # 헬퍼 및 유틸리티 메서드
    # ==========================================================================
    def get_tracking_observation(self, lost_reason: str) -> Optional[ArucoObservation]:
        """
        현재 추적 중인 ArUco 마커 관측 정보를 검증하고, 유실 타임아웃 판단 수행
        """
        if self.latest_observation is None:
            self.publish_stop()
            self.start_recovery(lost_reason)
            return None

        observation_age = self._elapsed(self.last_marker_time)

        # 완전 유실 타임아웃 초과 시 복구(Recovery) 모드로 전환
        if observation_age > self.marker_lost_timeout_sec:
            self.publish_stop()
            self.start_recovery(lost_reason)
            return None

        # 짧은 순간 수신 프레임 딜레이 시 안전 정지 후 재수신 대기
        if observation_age > self.stale_stop_timeout_sec:
            self.publish_stop()
            self._throttled_info(
                f'마커 재수신 대기 중 (프레임 딜레이 age={observation_age:.2f}s)'
            )
            return None

        return self.latest_observation

    def _get_bool_parameter(self, name: str) -> bool:
        """문자열/불리언 파라미터 값을 bool 타입으로 동적 변환"""
        value = self.get_parameter(name).value
        if isinstance(value, bool):
            return value
        if isinstance(value, str):
            return value.lower() in ['true', '1', 'yes', 'on']
        return bool(value)

    def _create_aruco_detector(self, dictionary_name: str) -> Tuple:
        """OpenCV 버전 호환성을 고려한 ArUco Detector 객체 생성"""
        if not hasattr(cv2, 'aruco'):
            raise RuntimeError('cv2.aruco 모듈이 존재하지 않습니다. opencv-contrib-python 설치 상태를 확인하세요.')

        if not hasattr(cv2.aruco, dictionary_name):
            valid_names = [name for name in dir(cv2.aruco) if name.startswith('DICT_')]
            raise RuntimeError(
                f'지원하지 않는 ArUco dictionary: {dictionary_name}. 사용 예: {valid_names[:5]}'
            )

        aruco_dict = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dictionary_name))

        if hasattr(cv2.aruco, 'DetectorParameters'):
            aruco_params = cv2.aruco.DetectorParameters()
        else:
            aruco_params = cv2.aruco.DetectorParameters_create()

        aruco_detector = None
        if hasattr(cv2.aruco, 'ArucoDetector'):
            aruco_detector = cv2.aruco.ArucoDetector(aruco_dict, aruco_params)

        return aruco_dict, aruco_params, aruco_detector

    # ==========================================================================
    # ROS 2 Callback 함수
    # ==========================================================================
    def camera_info_callback(self, msg: CameraInfo) -> None:
        """카메라 내부 파라미터 (Camera Matrix & Distortion Coeffs) 수신 콜백"""
        if self.camera_matrix is None:
            self.camera_matrix = np.array(msg.k, dtype=np.float64).reshape(3, 3)
            self.dist_coeffs = np.array(msg.d, dtype=np.float64)
            self.get_logger().info('CameraInfo 수신 완료: ArUco Pose Estimation 활성화됨.')

    def battery_callback(self, msg: BatteryState) -> None:
        """배터리 상태 메시지 수신 콜백"""
        self.latest_battery = msg
        self.last_battery_time = self.get_clock().now()

    def image_callback(self, msg: CompressedImage) -> None:
        """카메라 압축 이미지 수신 및 ArUco 마커 검출, 위치 추정 콜백"""
        try:
            frame = self.bridge.compressed_imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except CvBridgeError as exc:
            self.get_logger().warn(f'cv_bridge 압축 이미지 변환 실패: {exc}')
            return

        # 카메라 거치 방향에 따른 180도 반전 (필요에 따라 파라미터화 가능)
        frame = cv2.flip(frame, -1)

        image_height, image_width = frame.shape[:2]
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

        # ArUco 마커 인식
        if self.aruco_detector is not None:
            corners, ids, _ = self.aruco_detector.detectMarkers(gray)
        else:
            corners, ids, _ = cv2.aruco.detectMarkers(
                gray, self.aruco_dict, parameters=self.aruco_params
            )

        selected_index = None
        observation = None

        if ids is not None and len(ids) > 0:
            ids_flat = ids.flatten().astype(int)
            selected_index = self._select_marker_index(ids_flat, corners)

            if selected_index is not None:
                observation = self._make_observation(
                    ids_flat, corners, selected_index, image_width, image_height
                )

                if observation is not None:
                    self.latest_observation = observation
                    self.last_marker_time = self.get_clock().now()

        # 디버그 이미지 발행
        if self.enable_debug_image:
            debug_frame = self._draw_debug_image(
                frame, corners, ids, observation, selected_index
            )

            try:
                debugout_msg = self.bridge.cv2_to_compressed_imgmsg(debug_frame, dst_format='jpg')
                debugout_msg.header = msg.header
                self.debug_pub.publish(debugout_msg)
            except CvBridgeError as exc:
                self.get_logger().warn(f'디버그 이미지 퍼블리시 실패: {exc}')

    def _select_marker_index(self, ids_flat: np.ndarray, corners) -> Optional[int]:
        """목표 target_marker_id와 일치하는 마커 인덱스 선택"""
        target_indices = np.where(ids_flat == self.target_marker_id)[0]
        if len(target_indices) > 0:
            return int(target_indices[0])

        # target_marker_id가 음수일 경우 가장 면적이 큰 마커를 선택
        if self.target_marker_id < 0:
            areas = [
                abs(cv2.contourArea(corner.reshape(4, 2).astype(np.float32)))
                for corner in corners
            ]
            return int(np.argmax(areas))

        return None

    def _make_observation(
        self,
        ids_flat: np.ndarray,
        corners,
        selected_index: int,
        image_width: int,
        image_height: int,
    ) -> Optional[ArucoObservation]:
        """ArUco 마커 3D Pose Estimation 및 관측 데이터 구조체 생성"""
        if self.camera_matrix is None or self.dist_coeffs is None:
            self._throttled_warn('CameraInfo가 준비되지 않아 마커 3D 포즈 추정을 대기합니다.')
            return None

        try:
            rvecs, tvecs, _ = cv2.aruco.estimatePoseSingleMarkers(
                [corners[selected_index]],
                self.marker_size_m,
                self.camera_matrix,
                self.dist_coeffs,
            )
        except Exception as exc:
            self._throttled_warn(f'ArUco pose estimation 연산 오류: {exc}')
            return None

        corner = corners[selected_index].reshape(4, 2)
        center = corner.mean(axis=0)
        area = abs(cv2.contourArea(corner.astype(np.float32)))

        tvec = tvecs[0][0]
        rvec = rvecs[0][0]

        x_m = float(tvec[0])
        y_m = float(tvec[1])
        z_m = float(tvec[2])

        bearing_rad = math.atan2(x_m, max(z_m, 1e-6))

        # Rodrigues 변환으로 마커 법선 벡터 계산
        rotation_matrix, _ = cv2.Rodrigues(rvec)
        marker_normal = rotation_matrix[:, 2].astype(np.float64)

        if marker_normal[2] > 0.0:
            marker_normal = -marker_normal

        marker_normal_yaw_rad = math.atan2(
            float(marker_normal[0]),
            float(-marker_normal[2]),
        )
        marker_normal_yaw_rad = self._normalize_angle(marker_normal_yaw_rad)

        return ArucoObservation(
            marker_id=int(ids_flat[selected_index]),
            x_m=x_m,
            y_m=y_m,
            z_m=z_m,
            bearing_rad=bearing_rad,
            marker_normal_yaw_rad=marker_normal_yaw_rad,
            center_x=float(center[0]),
            center_y=float(center[1]),
            image_width=image_width,
            image_height=image_height,
            area=float(area),
        )

    # ==========================================================================
    # 메인 제어 루프 및 FSM Handler
    # ==========================================================================
    def control_loop(self) -> None:
        """주기적(control_rate_hz)으로 실행되는 메인 FSM 제어 루프"""
        self.publish_state()

        # 전체 제한시간 초과 시 실패 처리
        if self._elapsed(self.docking_start_time) > self.max_docking_time_sec:
            if self.state not in [DockState.DOCKED, DockState.FAILED]:
                self.transition_to(DockState.FAILED, '최대 도킹 허용 시간 초과')

        if self.state == DockState.DOCKED:
            self.publish_stop()
            self.publish_docked(True)
            return

        if self.state == DockState.FAILED:
            self.publish_stop()
            self.publish_docked(False)
            return

        # 제어 도중 충전 전원 수신 확인 시 즉시 도킹 완료 처리
        if self.is_charging():
            self.transition_to(DockState.DOCKED, '충전 전류 감지됨')
            self.publish_stop()
            self.publish_docked(True)
            return

        # FSM 상태별 핸들러 호출
        if self.state == DockState.SEARCH_MARKER:
            self.handle_search_marker()
        elif self.state == DockState.APPROACH_PRE_DOCK:
            self.handle_approach_pre_dock()
        elif self.state == DockState.ALIGN_DOCK_AXIS:
            self.handle_align_dock_axis()
        elif self.state == DockState.FINAL_APPROACH:
            self.handle_final_approach()
        elif self.state == DockState.CONTACT_PUSH:
            self.handle_contact_push()
        elif self.state == DockState.CHARGE_VERIFY:
            self.handle_charge_verify()
        elif self.state == DockState.RECOVERY_BACKUP:
            self.handle_recovery_backup()

    def handle_search_marker(self) -> None:
        """SEARCH_MARKER: 타겟 ArUco 마커 감지를 위해 스캔 회전 수행"""
        obs = self.get_valid_observation()
        if obs is not None:
            self.transition_to(DockState.APPROACH_PRE_DOCK, '마커 획득 완료')
            return

        elapsed = self._elapsed(self.state_enter_time)

        if self.last_tracking_angular_z > 0.0:
            initial_direction = -1.0
        elif self.last_tracking_angular_z < 0.0:
            initial_direction = 1.0
        else:
            initial_direction = 1.0

        if elapsed < 2.0:
            direction = initial_direction
        else:
            search_phase = int((elapsed - 2.0) / 3.0)
            direction = -initial_direction if search_phase % 2 == 0 else initial_direction

        angular_z = direction * min(self.search_angular_speed_rps, 0.12)
        self.publish_cmd(0.0, angular_z)

        self._throttled_info(
            f'SEARCH_MARKER: 회전 방향={direction:+.0f}, angular_z={angular_z:+.3f}'
        )

    def handle_approach_pre_dock(self) -> None:
        """APPROACH_PRE_DOCK: 도킹 1차 목표 지점(pre_dock_distance_m)까지 주행"""
        obs = self.get_tracking_observation('1차 접근 중 마커 유실')
        if obs is None:
            return

        distance_error = obs.z_m - self.pre_dock_distance_m

        if abs(distance_error) <= self.pre_dock_tolerance_m:
            self.transition_to(DockState.ALIGN_DOCK_AXIS, '1차 도킹 목표 거리 도달')
            self.publish_stop()
            return

        linear_x = self.k_z * distance_error
        if linear_x > 0.0:
            linear_x = max(self.min_approach_speed_mps, linear_x)

        linear_x = self._clamp(
            linear_x,
            -self.max_reverse_speed_mps,
            self.max_approach_speed_mps,
        )

        angular_z = self.compute_approach_angular(obs)
        self.publish_cmd(linear_x, angular_z)

        self._throttled_info(
            f'APPROACH_PRE_DOCK: z={obs.z_m:.3f}, x={obs.x_m:.3f}, '
            f'bearing={obs.bearing_rad:.3f}, cmd=({linear_x:.3f}, {angular_z:.3f})'
        )

    def handle_align_dock_axis(self) -> None:
        """ALIGN_DOCK_AXIS: 2차 정밀 접근 전 중심 축 및 각도 정렬"""
        obs = self.get_tracking_observation('축 정렬 중 마커 유실')
        if obs is None:
            return

        aligned = (
            abs(obs.x_m) <= self.final_lateral_limit_m
            and abs(obs.bearing_rad) <= self.final_bearing_limit_rad
        )

        if aligned:
            self.publish_stop()
            self.transition_to(DockState.FINAL_APPROACH, '도킹 정면 축 정렬 완료')
            return

        angular_z = self.compute_approach_angular(obs)
        angular_z = self._clamp(angular_z, -0.08, 0.08)

        # 방위각 오차가 크면 제자리 회전, 적으면 아주 천천히 접근
        if abs(obs.bearing_rad) > 0.12:
            linear_x = 0.0
        else:
            linear_x = 0.012

        self.publish_cmd(linear_x, angular_z)

    def handle_final_approach(self) -> None:
        """FINAL_APPROACH: 충전 단자 부근(final_dock_distance_m)까지 저속 정밀 직진 접근"""
        obs = self.get_tracking_observation('최종 접근 중 마커 유실')
        if obs is None:
            return

        if abs(obs.x_m) > self.final_lateral_limit_m:
            self.transition_to(DockState.ALIGN_DOCK_AXIS, '최종 진입 중 횡방향 오차 초과')
            self.publish_stop()
            return

        if abs(obs.bearing_rad) > self.final_bearing_limit_rad:
            self.transition_to(DockState.ALIGN_DOCK_AXIS, '최종 진입 중 방위각 오차 초과')
            self.publish_stop()
            return

        if obs.z_m <= self.final_dock_distance_m:
            self.transition_to(DockState.CONTACT_PUSH, '최종 목표 거리 도달, 단자 밀착 단계 진입')
            self.publish_stop()
            return

        angular_z = (
            -self.k_final_bearing * obs.bearing_rad
            -self.k_final_lateral * obs.x_m
        )

        angular_z = self._clamp(
            angular_z,
            -self.max_angular_speed_rps * 0.5,
            self.max_angular_speed_rps * 0.5,
        )

        self.publish_cmd(self.final_approach_speed_mps, angular_z)

        self._throttled_info(
            f'FINAL_APPROACH: z={obs.z_m:.3f}, x={obs.x_m:.3f}, '
            f'bearing={obs.bearing_rad:.3f}, cmd=({self.final_approach_speed_mps:.3f}, {angular_z:.3f})'
        )

    def handle_contact_push(self) -> None:
        """CONTACT_PUSH: 충전 단자가 확실하게 물리 접속되도록 미세한 정방향 저속 밀어붙이기"""
        if self.is_charging():
            self.transition_to(DockState.DOCKED, '단자 밀착 중 충전 접속 확인됨')
            self.publish_stop()
            self.publish_docked(True)
            return

        elapsed = self._elapsed(self.state_enter_time)

        if elapsed < self.contact_push_time_sec:
            self.publish_cmd(self.contact_push_speed_mps, 0.0)
            self._throttled_info(
                f'CONTACT_PUSH: 충전 단자 밀착 진행 중 ({elapsed:.2f}s/{self.contact_push_time_sec:.2f}s)'
            )
            return

        self.publish_stop()
        self.transition_to(DockState.CHARGE_VERIFY, '단자 밀착 단계 완료')

    def handle_charge_verify(self) -> None:
        """CHARGE_VERIFY: 정지 상태에서 실제 충전 전류 수신 및 최종 도킹 성공 여부 판정"""
        self.publish_stop()

        if not self.use_battery_verify:
            self.transition_to(DockState.DOCKED, '배터리 충전 검증 비활성화 상태 (자동 성공 처리)')
            self.publish_docked(True)
            return

        if self.is_charging():
            self.transition_to(DockState.DOCKED, '배터리 충전 상태 검증 성공')
            self.publish_docked(True)
            return

        elapsed = self._elapsed(self.state_enter_time)

        if elapsed > self.charge_verify_timeout_sec:
            self.start_recovery('충전 신호 수신 검증 타임아웃')
            return

        self._throttled_info(
            f'CHARGE_VERIFY: 충전 신호 대기 중 ({elapsed:.2f}s/{self.charge_verify_timeout_sec:.2f}s)'
        )

    def handle_recovery_backup(self) -> None:
        """RECOVERY_BACKUP: 마커 유실 또는 도킹 실패 시 일정 시간 후진 후 재시도"""
        elapsed = self._elapsed(self.state_enter_time)

        if elapsed < self.recovery_backup_time_sec:
            self.publish_cmd(-self.max_reverse_speed_mps, 0.0)
            self._throttled_info(
                f'RECOVERY_BACKUP: 복구 후진 중 (시도 횟수: {self.retry_count}/{self.max_retry_count})'
            )
            return

        if self.retry_count >= self.max_retry_count:
            self.transition_to(DockState.FAILED, '최대 복구 재시도 횟수 초과')
            self.publish_stop()
            return

        self.transition_to(DockState.SEARCH_MARKER, '복구 후진 완료 -> 마커 다시 탐색')

    def compute_approach_angular(self, obs: ArucoObservation) -> float:
        """마커 방위각 오차 기반 조향 각속도(angular_z) 계산"""
        angular_z = -self.k_bearing * obs.bearing_rad
        return self._clamp(
            angular_z,
            -self.max_angular_speed_rps,
            self.max_angular_speed_rps,
        )

    def start_recovery(self, reason: str) -> None:
        """도킹 복구 시도 시작"""
        self.retry_count += 1
        self.transition_to(DockState.RECOVERY_BACKUP, reason)

    def transition_to(self, new_state: DockState, reason: str = '') -> None:
        """FSM 상태 전이 처리 및 로그 출력"""
        if self.state == new_state:
            return

        old_state = self.state
        self.state = new_state
        self.state_enter_time = self.get_clock().now()

        self.get_logger().info(
            f'[DOCK_STATE] {old_state.value} -> {new_state.value}. 사유: {reason}'
        )

    def get_valid_observation(self) -> Optional[ArucoObservation]:
        """타임아웃을 초과하지 않은 유효한 최근 관측 정보 반환"""
        if self.latest_observation is None:
            return None

        if self._elapsed(self.last_marker_time) > self.marker_lost_timeout_sec:
            return None

        return self.latest_observation

    def is_charging(self) -> bool:
        """배터리 토픽 기반 충전 상태 검증"""
        if not self.use_battery_verify:
            return False

        if self.latest_battery is None:
            return False

        if self._elapsed(self.last_battery_time) > self.battery_timeout_sec:
            return False

        if self.latest_battery.power_supply_status == BatteryState.POWER_SUPPLY_STATUS_CHARGING:
            return True

        current = self.latest_battery.current
        if not math.isnan(current) and current > self.charge_current_threshold_a:
            return True

        return False

    def publish_cmd(self, linear_x: float, angular_z: float) -> None:
        """속도 제한 범위(_clamp) 적용 후 cmd_vel 메시지 퍼블리시"""
        cmd = Twist()

        cmd.linear.x = self._clamp(
            linear_x,
            -self.max_reverse_speed_mps,
            self.max_approach_speed_mps,
        )

        cmd.angular.z = self._clamp(
            angular_z,
            -self.max_angular_speed_rps,
            self.max_angular_speed_rps,
        )

        if (
            self.state in [
                DockState.APPROACH_PRE_DOCK,
                DockState.ALIGN_DOCK_AXIS,
                DockState.FINAL_APPROACH,
            ]
            and abs(cmd.angular.z) > 0.01
        ):
            self.last_tracking_angular_z = cmd.angular.z

        self.cmd_pub.publish(cmd)

    def publish_stop(self) -> None:
        """로봇 정지 명령 (cmd_vel 0 퍼블리시)"""
        self.cmd_pub.publish(Twist())

    def publish_state(self) -> None:
        """현재 도킹 FSM 상태 퍼블리시"""
        msg = String()
        msg.data = self.state.value
        self.state_pub.publish(msg)

    def publish_docked(self, docked: bool) -> None:
        """도킹 완료 여부 퍼블리시"""
        msg = Bool()
        msg.data = docked
        self.docked_pub.publish(msg)

    # ==========================================================================
    # 디버그 시각화 및 로깅 헬퍼
    # ==========================================================================
    def _draw_debug_image(
        self,
        frame,
        corners,
        ids,
        observation: Optional[ArucoObservation],
        selected_index: Optional[int],
    ):
        """디버그 영상 생성 (마커 영역, 상태 텍스트, 3D 좌표축 시각화)"""
        debug = frame.copy()

        if ids is not None and len(ids) > 0:
            cv2.aruco.drawDetectedMarkers(debug, corners, ids)

        h, w = debug.shape[:2]
        cv2.line(debug, (w // 2, 0), (w // 2, h), (255, 255, 255), 1)

        state_text = f'state={self.state.value}'
        cv2.putText(
            debug,
            state_text,
            (10, 25),
            cv2.FONT_HERSHEY_SIMPLEX,
            0.60,
            (255, 255, 0),
            2,
            cv2.LINE_AA,
        )

        if observation is not None:
            cx = int(observation.center_x)
            cy = int(observation.center_y)
            cv2.circle(debug, (cx, cy), 5, (0, 0, 255), -1)

            info_1 = (
                f'id={observation.marker_id} '
                f'z={observation.z_m:.2f}m '
                f'x={observation.x_m:.2f}m'
            )
            info_2 = (
                f'bearing={observation.bearing_rad:.2f} '
                f'retry={self.retry_count}/{self.max_retry_count}'
            )

            cv2.putText(debug, info_1, (10, 55), cv2.FONT_HERSHEY_SIMPLEX, 0.60, (0, 255, 0), 2, cv2.LINE_AA)
            cv2.putText(debug, info_2, (10, 85), cv2.FONT_HERSHEY_SIMPLEX, 0.60, (0, 255, 0), 2, cv2.LINE_AA)

            if (
                selected_index is not None
                and self.camera_matrix is not None
                and self.dist_coeffs is not None
            ):
                try:
                    rvecs, tvecs, _ = cv2.aruco.estimatePoseSingleMarkers(
                        [corners[selected_index]],
                        self.marker_size_m,
                        self.camera_matrix,
                        self.dist_coeffs,
                    )
                    cv2.drawFrameAxes(
                        debug,
                        self.camera_matrix,
                        self.dist_coeffs,
                        rvecs[0],
                        tvecs[0],
                        self.marker_size_m * 0.5,
                    )
                except Exception:
                    pass
        else:
            cv2.putText(
                debug,
                'target marker not found',
                (10, 55),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.60,
                (0, 0, 255),
                2,
                cv2.LINE_AA,
            )

        return debug

    def _elapsed(self, start_time) -> float:
        """경과 시간 계산 (초 단위)"""
        return (self.get_clock().now() - start_time).nanoseconds * 1e-9

    def _throttled_info(self, msg: str) -> None:
        """주기적(log_throttle_sec) 로깅 헬퍼"""
        if self._elapsed(self.last_log_time) >= self.log_throttle_sec:
            self.get_logger().info(msg)
            self.last_log_time = self.get_clock().now()

    def _throttled_warn(self, msg: str) -> None:
        """주기적(log_throttle_sec) 경고 로깅 헬퍼"""
        if self._elapsed(self.last_log_time) >= self.log_throttle_sec:
            self.get_logger().warn(msg)
            self.last_log_time = self.get_clock().now()

    @staticmethod
    def _normalize_angle(angle: float) -> float:
        """각도를 [-pi, pi] 범위로 정규화"""
        return math.atan2(math.sin(angle), math.cos(angle))

    @staticmethod
    def _clamp(value: float, low: float, high: float) -> float:
        """최대/최소 수치 범주 제한 클램핑 함수"""
        return max(low, min(high, value))

    def destroy_node(self):
        """노드 종료 시 안전하게 로봇 정지 명령 전송"""
        for _ in range(5):
            self.publish_stop()
        return super().destroy_node()


# ==============================================================================
# main 실행 함수
# ==============================================================================
def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = DockingManager()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
