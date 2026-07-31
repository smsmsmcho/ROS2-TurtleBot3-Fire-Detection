#!/usr/bin/env python3
"""
docking_manager.py
team_ros_docking - Docking / Return Home Manager Node
======================================================================
- /start_docking 서비스 수신 시 도킹 대기점까지 Nav2 자율주행 후, ArUco 정밀 시각 도킹을 수행하는 전담 노드입니다.
"""

import math
from typing import Optional

import cv2
import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.qos import (
    QoSProfile,
    ReliabilityPolicy,
    HistoryPolicy,
    DurabilityPolicy,
)

from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import Twist
from sensor_msgs.msg import BatteryState, CameraInfo, CompressedImage
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger

from team_ros_interfaces.srv import NavigateToWaypoint
from .aruco_detector import ArucoVisualDetector, ArucoObservation
from .docking_types import DockState
from .docking_controller import DockingController


# ==============================================================================
# DockingManager 클래스 정의
# ==============================================================================
class DockingManager(Node):
    """
    정밀 시각 도킹 및 파킹 제어 전담 노드
    """

    def __init__(self) -> None:
        super().__init__('docking_manager')

        self.cb_group = ReentrantCallbackGroup()

        # ----------------------------------------------------------------------
        # 1. ROS 2 Parameter 선언 및 로딩
        # ----------------------------------------------------------------------
        self._init_parameters()

        # ----------------------------------------------------------------------
        # 2. 비전 검출 모듈 및 모션 제어기 객체 생성
        # ----------------------------------------------------------------------
        self.bridge = CvBridge()
        self.detector = ArucoVisualDetector(
            aruco_dictionary_name=self.aruco_dictionary_name,
            target_marker_id=self.target_marker_id,
            marker_size_m=self.marker_size_m,
            flip_image=self.flip_image,
        )

        self.controller = DockingController(
            k_z=self.k_z,
            k_bearing=self.k_bearing,
            k_lateral=self.k_lateral,
            k_final_bearing=self.k_final_bearing,
            k_final_lateral=self.k_final_lateral,
            k_normal_yaw=self.k_normal_yaw,
            max_approach_speed_mps=self.max_approach_speed_mps,
            min_approach_speed_mps=self.min_approach_speed_mps,
            final_approach_speed_mps=self.final_approach_speed_mps,
            contact_push_speed_mps=self.contact_push_speed_mps,
            max_angular_speed_rps=self.max_angular_speed_rps,
            max_reverse_speed_mps=self.max_reverse_speed_mps,
            search_angular_speed_rps=self.search_angular_speed_rps,
            approach_angular_clamp_rps=self.approach_angular_clamp_rps,
            align_angular_clamp_rps=self.align_angular_clamp_rps,
            align_bearing_threshold_rad=self.align_bearing_threshold_rad,
            align_forward_speed_mps=self.align_forward_speed_mps,
            yaw_control_min_area=self.yaw_control_min_area,
        )

        # ----------------------------------------------------------------------
        # 3. 내부 상태 관리 변수 초기화 (초기 상태: IDLE)
        # ----------------------------------------------------------------------
        self.latest_observation: Optional[ArucoObservation] = None
        self.last_marker_time = self.get_clock().now() - Duration(seconds=999.0)
        self.latest_battery: Optional[BatteryState] = None
        self.last_battery_time = self.get_clock().now() - Duration(seconds=999.0)

        self.state = DockState.IDLE
        self.state_enter_time = self.get_clock().now()
        self.docking_start_time = self.get_clock().now()
        self.last_log_time = self.get_clock().now() - Duration(seconds=999.0)
        self.retry_count = 0
        self.last_tracking_angular_z = 0.0

        # ----------------------------------------------------------------------
        # 4. ROS 2 서비스, 퍼블리셔 및 클라이언트 설정
        # ----------------------------------------------------------------------
        # (1) 서비스 서버
        self.start_dock_srv = self.create_service(
            Trigger, '/start_docking', self.handle_start_docking, callback_group=self.cb_group
        )
        self.start_visual_dock_srv = self.create_service(
            Trigger, '/start_visual_docking', self.handle_start_visual_docking, callback_group=self.cb_group
        )
        self.cancel_dock_srv = self.create_service(
            Trigger, '/cancel_docking', self.handle_cancel_docking, callback_group=self.cb_group
        )

        # (2) navigation_manager 클라이언트
        self.nav_client = self.create_client(
            NavigateToWaypoint, '/navigate_to_waypoint', callback_group=self.cb_group
        )

        # (3) 센서 서브스크라이버 & 퍼블리셔
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        self.image_sub = None  # 순찰 중 DDS 대역폭 0% 보장을 위해 초기 IDLE 상태에서는 카메라 미구독
        self.camera_info_sub = self.create_subscription(
            CameraInfo, self.camera_info_topic, self.camera_info_callback, sensor_qos
        )
        self.battery_sub = self.create_subscription(
            BatteryState, self.battery_topic, self.battery_callback, 10
        )

        self.cmd_pub = self.create_publisher(Twist, self.cmd_vel_topic, 10)
        self.debug_pub = self.create_publisher(CompressedImage, self.debug_image_topic, sensor_qos)
        self.state_pub = self.create_publisher(String, self.state_topic, 10)
        self.docked_pub = self.create_publisher(Bool, self.docked_topic, 10)

        timer_period = 1.0 / max(self.control_rate_hz, 0.5)
        self.control_timer = self.create_timer(timer_period, self.control_loop)

        self.get_logger().info(
            f'DockingManager 노드가 시작되었습니다. (/start_docking 서비스 대기 중, target_marker_id={self.target_marker_id})'
        )

    # ==========================================================================
    # Service Handlers
    # ==========================================================================
    def handle_start_docking(self, request, response) -> Trigger.Response:
        """'/start_docking' 서비스 수신 시 전체 도킹 시나리오 (1단계 Nav2 주행 + 2단계 시각 도킹) 개시"""
        self.get_logger().info("===> [SERVICE CALL] /start_docking 수신 (전체 시나리오)")

        if self.state not in [DockState.IDLE, DockState.DOCKED, DockState.FAILED]:
            response.success = False
            response.message = f"도킹 시작 불가 상태: {self.state.value}"
            return response

        self.retry_count = 0
        self.docking_start_time = self.get_clock().now()
        self.transition_to(DockState.NAVIGATE_TO_WAIT_POINT, '도킹 명령 수신')

        # 1단계: 도킹 대기점 자율주행 실행
        self._navigate_to_dock_wait_point()

        response.success = True
        response.message = "도킹 복귀 시나리오가 시작되었습니다."
        return response

    def handle_start_visual_docking(self, request, response) -> Trigger.Response:
        """'/start_visual_docking' 서비스 수신 시 Nav2/AMCL 이동 없이 곧바로 ArUco 시각 정밀 도킹 시작"""
        self.get_logger().info("===> [SERVICE CALL] /start_visual_docking 수신 (Nav2 생략, 시각 도킹 단독 직행)")

        if self.state not in [DockState.IDLE, DockState.DOCKED, DockState.FAILED]:
            response.success = False
            response.message = f"도킹 시작 불가 상태: {self.state.value}"
            return response

        self.retry_count = 0
        self.docking_start_time = self.get_clock().now()
        self.transition_to(DockState.SEARCH_MARKER, '시각 도킹 단독 실행 수신')

        response.success = True
        response.message = "Nav2 생략: ArUco 시각 정밀 도킹이 즉시 시작되었습니다."
        return response

    def handle_cancel_docking(self, request, response) -> Trigger.Response:
        """'/cancel_docking' 서비스 수신 시 도킹 시나리오 즉시 취소"""
        self.get_logger().info("===> [SERVICE CALL] /cancel_docking 수신")
        self.publish_stop()
        self.transition_to(DockState.IDLE, '도킹 취소 요청 수신')

        response.success = True
        response.message = "도킹 작업이 취소되고 IDLE 상태로 복구되었습니다."
        return response

    def _navigate_to_dock_wait_point(self) -> None:
        """1단계: navigation_manager를 이용해 도킹 대기점 좌표까지 자율주행 호출"""
        self.get_logger().info("1단계: 도킹 대기점으로 자율주행을 시작합니다...")

        if not self.nav_client.wait_for_service(timeout_sec=5.0):
            self.get_logger().error("❌ /navigate_to_waypoint 서비스(navigation_manager)를 찾을 수 없습니다.")
            self.transition_to(DockState.FAILED, '/navigate_to_waypoint 서비스 미가용')
            return

        req = NavigateToWaypoint.Request()
        # docking_config.yaml에서 로딩된 대기점 좌표 할당
        req.x = self.docking_wait_x
        req.y = self.docking_wait_y
        req.yaw = self.docking_wait_yaw
        req.frame_id = self.docking_wait_frame_id

        self.get_logger().info(
            f"도킹 대기점 주행 요청 (마커 ID {self.target_marker_id}번): "
            f"x={req.x:.3f}, y={req.y:.3f}, yaw={req.yaw:.3f}, frame_id={req.frame_id}"
        )
        future = self.nav_client.call_async(req)
        future.add_done_callback(self._on_nav_wait_point_done)

    def _on_nav_wait_point_done(self, future) -> None:
        """도킹 대기점 자율주행 완료 콜백"""
        try:
            res = future.result()
            if res and res.success:
                self.get_logger().info("✅ 도킹 대기점 도착 완료! 2단계: ArUco 정밀 시각 도킹 단계 진입")
                self.transition_to(DockState.SEARCH_MARKER, '도킹 대기점 도착 완료')
            else:
                msg = res.message if res else '응답 없음'
                self.get_logger().warn(f"❌ 도킹 대기점 이동 실패: {msg}")
                self.transition_to(DockState.FAILED, '도킹 대기점 이동 실패')
        except Exception as exc:
            self.get_logger().error(f"도킹 대기점 주행 연동 중 예외 발생: {exc}")
            self.transition_to(DockState.FAILED, str(exc))

    # ==========================================================================
    # ROS 2 Callback 함수
    # ==========================================================================
    def camera_info_callback(self, msg: CameraInfo) -> None:
        """카메라 파라미터를 비전 검출 모듈로 전달"""
        if not self.detector.is_camera_info_ready():
            camera_matrix = self._parse_camera_matrix(msg.k)
            dist_coeffs = self._parse_dist_coeffs(msg.d)
            self.detector.set_camera_info(camera_matrix, dist_coeffs)
            self.get_logger().info('CameraInfo 수신 완료: ArucoVisualDetector 포즈 추정 활성화')

    def battery_callback(self, msg: BatteryState) -> None:
        self.latest_battery = msg
        self.last_battery_time = self.get_clock().now()

    def image_callback(self, msg: CompressedImage) -> None:
        """이미지 수신 시 비전 검출 모듈로 처리를 위임하고 관측 결과만 수신"""
        # IDLE 또는 대기점 주행 중에는 비전 추적 연산 생략
        if self.state in [DockState.IDLE, DockState.NAVIGATE_TO_WAIT_POINT]:
            return

        try:
            frame = self.bridge.compressed_imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except CvBridgeError as exc:
            self.get_logger().warn(f'cv_bridge 이미지 변환 실패: {exc}')
            return

        # [이미지 수신 입구 사전 보정] 비전 검출 모듈 진입 전 무조건 정방향 이미지로 선행 처리
        if self.flip_image:
            frame = cv2.flip(frame, -1)

        observation, corners, selected_index = self.detector.process_frame(frame)

        if observation is not None:
            self.latest_observation = observation
            self.last_marker_time = self.get_clock().now()

        if self.enable_debug_image:
            debug_frame = self.detector.draw_debug_image(
                frame,
                corners,
                observation,
                selected_index,
                self.state.value,
                self.retry_count,
                self.max_retry_count,
            )
            try:
                debugout_msg = self.bridge.cv2_to_compressed_imgmsg(debug_frame, dst_format='jpg')
                debugout_msg.header = msg.header
                self.debug_pub.publish(debugout_msg)
            except CvBridgeError as exc:
                self.get_logger().warn(f'디버그 이미지 퍼블리시 실패: {exc}')

    # ==========================================================================
    # 메인 제어 루프 및 FSM Handler
    # ==========================================================================
    def control_loop(self) -> None:
        self.publish_state()

        if self.state in [DockState.IDLE, DockState.NAVIGATE_TO_WAIT_POINT]:
            # IDLE 또는 Nav2 대기점 주행 중에는 /cmd_vel 토픽을 퍼블리시하지 않음 (Nav2 및 순찰 주행 간섭 완전 방지)
            return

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

        if self.is_charging():
            self.transition_to(DockState.DOCKED, '충전 전류 감지됨')
            self.publish_stop()
            self.publish_docked(True)
            return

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
        obs = self.get_valid_observation()
        if obs is not None:
            self.transition_to(DockState.APPROACH_PRE_DOCK, '마커 획득 완료')
            return

        elapsed = self._elapsed(self.state_enter_time)
        linear_x, angular_z = self.controller.compute_search_cmd(elapsed, self.last_tracking_angular_z)
        self.publish_cmd(linear_x, angular_z)
        self._throttled_info(f'SEARCH_MARKER: 회전 스캔 제어 angular_z={angular_z:+.3f}')

    def handle_approach_pre_dock(self) -> None:
        if self.latest_observation is not None and self.latest_observation.z_m <= 0.50:
            observation_age = self._elapsed(self.last_marker_time)
            if observation_age > 0.30:
                self.get_logger().info('📌 1차 접근 중 근접 마커 화각 이탈 감지: 도킹 밀착 단계로 직행합니다.')
                self.transition_to(DockState.CONTACT_PUSH, '1차 접근 근접 화각 이탈로 단자 밀착 직행')
                self.publish_stop()
                return

        obs = self.get_tracking_observation('1차 접근 중 마커 유실')
        if obs is None:
            return

        distance_error = obs.z_m - self.pre_dock_distance_m
        if abs(distance_error) <= self.pre_dock_tolerance_m or obs.z_m <= self.pre_dock_distance_m:
            self.transition_to(DockState.ALIGN_DOCK_AXIS, '1차 도킹 목표 거리 도달')
            self.publish_stop()
            return

        linear_x, angular_z = self.controller.compute_pre_dock_cmd(obs, self.pre_dock_distance_m)
        self.publish_cmd(linear_x, angular_z)
        self._throttled_info(
            f'APPROACH_PRE_DOCK: z={obs.z_m:.3f}, x={obs.x_m:.3f}, '
            f'bearing={obs.bearing_rad:.3f}, cmd=({linear_x:.3f}, {angular_z:.3f})'
        )

    def handle_align_dock_axis(self) -> None:
        if self.latest_observation is not None and self.latest_observation.z_m <= 0.50:
            observation_age = self._elapsed(self.last_marker_time)
            if observation_age > 0.30:
                self.get_logger().info('📌 축 정렬 중 근접 마커 화각 이탈 감지: 도킹 밀착 단계로 직행합니다.')
                self.transition_to(DockState.CONTACT_PUSH, '축 정렬 근접 화각 이탈로 단자 밀착 직행')
                self.publish_stop()
                return

        obs = self.get_tracking_observation('축 정렬 중 마커 유실')
        if obs is None:
            return

        # 마커 방위각(bearing)과 횡방향 오차(x_m)가 중앙 영역에 유효하게 들어왔는지 검사
        aligned = (
            abs(obs.x_m) <= max(self.lateral_tolerance_m, 0.050)
            and abs(obs.bearing_rad) <= max(self.bearing_tolerance_rad, 0.080)
        )

        elapsed_in_align = self._elapsed(self.state_enter_time)
        # aligned 조건 충족 시 또는 정렬 진입 후 1.5초 이상 방위각 중앙 유휴 시 FINAL_APPROACH로 직행하여 Oscillation 완벽 방지
        if aligned or (elapsed_in_align >= 1.5 and abs(obs.bearing_rad) <= 0.08 and abs(obs.x_m) <= 0.06):
            self.publish_stop()
            self.transition_to(DockState.FINAL_APPROACH, '도킹 정면 축 정렬 완료 (최종 접근 진입)')
            return

        linear_x, angular_z = self.controller.compute_align_cmd(obs)
        self.publish_cmd(linear_x, angular_z)

    def handle_final_approach(self) -> None:
        # 최근 관측 데이터가 존재하고, 마커와의 마지막 거리가 45cm 이내였던 경우
        if self.latest_observation is not None and self.latest_observation.z_m <= 0.45:
            # 근접 접근 중 마커 테두리가 카메라 화각 밖으로 잘려서 obs가 None이 되더라도
            # 후진(RECOVERY_BACKUP)으로 빠지지 않고 벽면 15cm 안전 유격 밀착(CONTACT_PUSH)으로 직행!
            observation_age = self._elapsed(self.last_marker_time)
            if observation_age > 0.30:
                self.get_logger().info('📌 근접 마커 화각 이탈 감지: 최종 벽면 15cm 유격을 유지하며 도킹 밀착 단계로 직행합니다.')
                self.transition_to(DockState.CONTACT_PUSH, '근접 화각 이탈로 단자 밀착 직행')
                self.publish_stop()
                return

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

        linear_x, angular_z = self.controller.compute_final_approach_cmd(obs)
        self.publish_cmd(linear_x, angular_z)
        self._throttled_info(
            f'FINAL_APPROACH: z={obs.z_m:.3f}, x={obs.x_m:.3f}, '
            f'bearing={obs.bearing_rad:.3f}, cmd=({linear_x:.3f}, {angular_z:.3f})'
        )

    def handle_contact_push(self) -> None:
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

    # ==========================================================================
    # 유틸리티 및 헬퍼 메서드
    # ==========================================================================
    def get_tracking_observation(self, lost_reason: str) -> Optional[ArucoObservation]:
        if self.latest_observation is None:
            self.publish_stop()
            self.start_recovery(lost_reason)
            return None

        observation_age = self._elapsed(self.last_marker_time)
        if observation_age > self.marker_lost_timeout_sec:
            self.publish_stop()
            self.start_recovery(lost_reason)
            return None

        if observation_age > self.stale_stop_timeout_sec:
            self.publish_stop()
            self._throttled_info(f'마커 재수신 대기 중 (프레임 딜레이 age={observation_age:.2f}s)')
            return None

        return self.latest_observation

    def start_recovery(self, reason: str) -> None:
        self.retry_count += 1
        self.transition_to(DockState.RECOVERY_BACKUP, reason)

    def _subscribe_camera(self) -> None:
        """시각 도킹 시작 시 카메라 토픽 동적 서브스크라이브"""
        if self.image_sub is None:
            sensor_qos = QoSProfile(
                reliability=ReliabilityPolicy.BEST_EFFORT,
                durability=DurabilityPolicy.VOLATILE,
                history=HistoryPolicy.KEEP_LAST,
                depth=1,
            )
            self.image_sub = self.create_subscription(
                CompressedImage, self.image_topic, self.image_callback, sensor_qos
            )
            self.get_logger().info('📷 [DYNAMIC DOCKING] 시각 도킹용 카메라 구독 활성화 (DDS 대역폭 소모 시작)')

    def _unsubscribe_camera(self) -> None:
        """순찰/대기 중 카메라 구독 해제 (Nav2 TF 지연 0.00ms 보장)"""
        if self.image_sub is not None:
            self.destroy_subscription(self.image_sub)
            self.image_sub = None
            self.get_logger().info('🛑 [DYNAMIC DOCKING] 카메라 구독 해제 완료 (Nav2 주행 전용 0% 부하 보장)')

    def transition_to(self, new_state: DockState, reason: str = '') -> None:
        if self.state == new_state:
            return
        old_state = self.state
        self.state = new_state
        self.state_enter_time = self.get_clock().now()

        # 대기/종료/Nav2 주행 상태 전이 시 속도 제어 멈춤 및 카메라 서브스크립션 해제 (Nav2 부하 0% 보장)
        if new_state in [DockState.IDLE, DockState.NAVIGATE_TO_WAIT_POINT, DockState.DOCKED, DockState.FAILED]:
            self.publish_stop()
            self._unsubscribe_camera()
        elif new_state == DockState.SEARCH_MARKER:
            self._subscribe_camera()

        self.get_logger().info(f'[DOCK_STATE] {old_state.value} -> {new_state.value}. 사유: {reason}')

    def get_valid_observation(self) -> Optional[ArucoObservation]:
        if self.latest_observation is None:
            return None
        if self._elapsed(self.last_marker_time) > self.marker_lost_timeout_sec:
            return None
        return self.latest_observation

    def is_charging(self) -> bool:
        if not self.use_battery_verify or self.latest_battery is None:
            return False
        if self._elapsed(self.last_battery_time) > self.battery_timeout_sec:
            return False
        if self.latest_battery.power_supply_status == BatteryState.POWER_SUPPLY_STATUS_CHARGING:
            return True
        current = self.latest_battery.current
        return not math.isnan(current) and current > self.charge_current_threshold_a

    def publish_cmd(self, linear_x: float, angular_z: float) -> None:
        cmd = Twist()
        cmd.linear.x = self.controller.clamp(linear_x, -self.max_reverse_speed_mps, self.max_approach_speed_mps)

        # 최대 각속도 제한
        final_angular_z = self.controller.clamp(angular_z, -self.max_angular_speed_rps, self.max_angular_speed_rps)

        # 모터 데드밴드(정지마찰력) 극복을 위한 최소 회전 속도 강제
        if 0 < abs(final_angular_z) < self.min_active_angular_speed_rps:
            final_angular_z = self.min_active_angular_speed_rps * np.sign(final_angular_z)

        cmd.angular.z = final_angular_z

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
        self.cmd_pub.publish(Twist())

    def publish_state(self) -> None:
        msg = String()
        msg.data = self.state.value
        self.state_pub.publish(msg)

    def publish_docked(self, docked: bool) -> None:
        msg = Bool()
        msg.data = docked
        self.docked_pub.publish(msg)

    def _init_parameters(self) -> None:
        """ROS 2 파라미터 선언 및 인스턴스 변수 로딩 헬퍼 함수"""
        self.declare_parameter('image_topic', '/camera/image_raw/compressed')
        self.declare_parameter('camera_info_topic', '/camera/camera_info')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('battery_topic', '/battery_state')
        self.declare_parameter('debug_image_topic', '/charging_dock/debug_image/compressed')
        self.declare_parameter('state_topic', '/charging_dock/state')
        self.declare_parameter('docked_topic', '/charging_dock/docked')

        self.declare_parameter('aruco_dictionary', 'DICT_4X4_50')
        self.declare_parameter('target_marker_id', 18)
        self.declare_parameter('marker_size_m', 0.10)
        self.declare_parameter('flip_image', True)

        self.declare_parameter('pre_dock_distance_m', 0.50)
        self.declare_parameter('pre_dock_tolerance_m', 0.06)
        self.declare_parameter('final_dock_distance_m', 0.18)
        self.declare_parameter('lateral_tolerance_m', 0.035)
        self.declare_parameter('bearing_tolerance_rad', 0.060)
        self.declare_parameter('final_lateral_limit_m', 0.060)
        self.declare_parameter('final_bearing_limit_rad', 0.100)

        self.declare_parameter('control_rate_hz', 10.0)
        self.declare_parameter('max_approach_speed_mps', 0.100)
        self.declare_parameter('min_approach_speed_mps', 0.040)
        self.declare_parameter('final_approach_speed_mps', 0.050)
        self.declare_parameter('contact_push_speed_mps', 0.030)
        self.declare_parameter('max_angular_speed_rps', 0.80)
        self.declare_parameter('max_reverse_speed_mps', 0.050)

        self.declare_parameter('k_z', 0.45)
        self.declare_parameter('k_bearing', 1.80)
        self.declare_parameter('k_lateral', 1.40)
        self.declare_parameter('k_final_bearing', 1.20)
        self.declare_parameter('k_final_lateral', 0.90)
        self.declare_parameter('k_normal_yaw', 0.20)

        # 정렬 단계 미세 조정을 위한 파라미터 (안정적인 제어를 위해 기본값을 낮게 설정)
        self.declare_parameter('approach_angular_clamp_rps', 0.20)
        self.declare_parameter('align_angular_clamp_rps', 0.08)
        self.declare_parameter('align_bearing_threshold_rad', 0.12)
        self.declare_parameter('align_forward_speed_mps', 0.012)
        self.declare_parameter('yaw_control_min_area', 375.0)

        self.declare_parameter('min_active_angular_speed_rps', 0.12)
        self.declare_parameter('search_angular_speed_rps', 0.35)
        self.declare_parameter('marker_lost_timeout_sec', 0.70)
        self.declare_parameter('stale_stop_timeout_sec', 0.20)
        self.declare_parameter('contact_push_time_sec', 1.20)
        self.declare_parameter('charge_verify_timeout_sec', 6.0)
        self.declare_parameter('recovery_backup_time_sec', 1.20)
        self.declare_parameter('max_retry_count', 3)
        self.declare_parameter('max_docking_time_sec', 90.0)

        self.declare_parameter('use_battery_verify', False)
        self.declare_parameter('charge_current_threshold_a', 0.05)
        self.declare_parameter('battery_timeout_sec', 2.0)
        self.declare_parameter('enable_debug_image', True)
        self.declare_parameter('log_throttle_sec', 1.0)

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
        self.flip_image = self._get_bool_parameter('flip_image')

        # (3) 도킹 대기점 좌표 설정 (docking_config.yaml 호환)
        station_prefix = f'docking_stations.station_{self.target_marker_id}'
        self.declare_parameter(f'{station_prefix}.x', 0.538)
        self.declare_parameter(f'{station_prefix}.y', 0.569)
        self.declare_parameter(f'{station_prefix}.yaw', -0.009)
        self.declare_parameter(f'{station_prefix}.frame_id', 'map')

        self.docking_wait_x = float(self.get_parameter(f'{station_prefix}.x').value)
        self.docking_wait_y = float(self.get_parameter(f'{station_prefix}.y').value)
        self.docking_wait_yaw = float(self.get_parameter(f'{station_prefix}.yaw').value)
        self.docking_wait_frame_id = str(self.get_parameter(f'{station_prefix}.frame_id').value)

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

        self.approach_angular_clamp_rps = float(self.get_parameter('approach_angular_clamp_rps').value)
        self.align_angular_clamp_rps = float(self.get_parameter('align_angular_clamp_rps').value)
        self.align_bearing_threshold_rad = float(self.get_parameter('align_bearing_threshold_rad').value)
        self.align_forward_speed_mps = float(self.get_parameter('align_forward_speed_mps').value)
        self.yaw_control_min_area = float(self.get_parameter('yaw_control_min_area').value)

        self.min_active_angular_speed_rps = float(self.get_parameter('min_active_angular_speed_rps').value)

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

    def _get_bool_parameter(self, name: str) -> bool:
        value = self.get_parameter(name).value
        if isinstance(value, bool):
            return value
        if isinstance(value, str):
            return value.lower() in ['true', '1', 'yes', 'on']
        return bool(value)

    @staticmethod
    def _parse_camera_matrix(k_list) -> np.ndarray:
        return np.array(k_list, dtype=np.float64).reshape(3, 3)

    @staticmethod
    def _parse_dist_coeffs(d_list) -> np.ndarray:
        return np.array(d_list, dtype=np.float64)

    def _elapsed(self, start_time) -> float:
        return (self.get_clock().now() - start_time).nanoseconds * 1e-9

    def _throttled_info(self, msg: str) -> None:
        if self._elapsed(self.last_log_time) >= self.log_throttle_sec:
            self.get_logger().info(msg)
            self.last_log_time = self.get_clock().now()

    def destroy_node(self):
        for _ in range(5):
            self.publish_stop()
        return super().destroy_node()


# ==============================================================================
# main 실행 함수
# ==============================================================================
from rclpy.executors import MultiThreadedExecutor


def main(args=None) -> None:
    rclpy.init(args=args)
    node = None
    try:
        node = DockingManager()
        executor = MultiThreadedExecutor()
        executor.add_node(node)
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
