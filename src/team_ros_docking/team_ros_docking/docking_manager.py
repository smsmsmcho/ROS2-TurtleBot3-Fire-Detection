#!/usr/bin/env python3
"""
docking_manager.py
team_ros_docking - Docking / Return Home Manager Node
======================================================================
- ArUco 마커 정밀 시각 도킹 및 파킹 동작 제어 전담 노드입니다.
- 비전 검출 모듈(ArucoVisualDetector)을 통해 관측 결과(ArucoObservation)만 전달받아 FSM 제어를 수행합니다.
"""

import math
from enum import Enum
from typing import Optional

import cv2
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
from sensor_msgs.msg import BatteryState, CameraInfo, CompressedImage
from std_msgs.msg import Bool, String

from .aruco_detector import ArucoVisualDetector, ArucoObservation


# ==============================================================================
# 도킹 FSM 세부 상태 정의
# ==============================================================================
class DockState(Enum):
    """
    ArUco 마커 기반 정밀 도킹 상태 제어 Enum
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
# DockingManager 클래스 정의
# ==============================================================================
class DockingManager(Node):
    """
    정밀 시각 도킹 및 파킹 제어 전담 노드
    """

    def __init__(self) -> None:
        super().__init__('docking_manager')

        # ----------------------------------------------------------------------
        # 1. ROS 2 Parameter 선언
        # ----------------------------------------------------------------------
        self.declare_parameter('image_topic', '/camera/image_raw/compressed')
        self.declare_parameter('camera_info_topic', '/camera/camera_info')
        self.declare_parameter('cmd_vel_topic', '/cmd_vel')
        self.declare_parameter('battery_topic', '/battery_state')
        self.declare_parameter('debug_image_topic', '/charging_dock/debug_image/compressed')
        self.declare_parameter('state_topic', '/charging_dock/state')
        self.declare_parameter('docked_topic', '/charging_dock/docked')

        self.declare_parameter('aruco_dictionary', 'DICT_4X4_50')
        self.declare_parameter('target_marker_id', 16)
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
        self.declare_parameter('max_approach_speed_mps', 0.070)
        self.declare_parameter('min_approach_speed_mps', 0.018)
        self.declare_parameter('final_approach_speed_mps', 0.025)
        self.declare_parameter('contact_push_speed_mps', 0.010)
        self.declare_parameter('max_angular_speed_rps', 0.80)
        self.declare_parameter('max_reverse_speed_mps', 0.040)

        self.declare_parameter('k_z', 0.45)
        self.declare_parameter('k_bearing', 1.80)
        self.declare_parameter('k_lateral', 1.40)
        self.declare_parameter('k_final_bearing', 1.20)
        self.declare_parameter('k_final_lateral', 0.90)

        self.declare_parameter('search_angular_speed_rps', 0.28)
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

        # ----------------------------------------------------------------------
        # 2. 파라미터 값 로딩 및 비전 검출기 객체 생성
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
        self.flip_image = self._get_bool_parameter('flip_image')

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
        # 3. 비전 검출 모듈 및 내부 상태 관리 변수
        # ----------------------------------------------------------------------
        self.bridge = CvBridge()
        self.detector = ArucoVisualDetector(
            aruco_dictionary_name=self.aruco_dictionary_name,
            target_marker_id=self.target_marker_id,
            marker_size_m=self.marker_size_m,
            flip_image=self.flip_image,
        )

        self.latest_observation: Optional[ArucoObservation] = None
        self.last_marker_time = self.get_clock().now() - Duration(seconds=999.0)
        self.latest_battery: Optional[BatteryState] = None
        self.last_battery_time = self.get_clock().now() - Duration(seconds=999.0)

        self.state = DockState.SEARCH_MARKER
        self.state_enter_time = self.get_clock().now()
        self.docking_start_time = self.get_clock().now()
        self.last_log_time = self.get_clock().now() - Duration(seconds=999.0)
        self.retry_count = 0
        self.last_tracking_angular_z = 0.0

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
            CompressedImage, self.image_topic, self.image_callback, sensor_qos
        )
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
            f'DockingManager 노드가 시작되었습니다. (ArucoDetector 분리 적용됨, marker_id={self.target_marker_id})'
        )

    # ==========================================================================
    # ROS 2 Callback 함수 및 이미지 처리 연동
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
        """이미지 수신 시 ArucoVisualDetector로 처리를 위임하고 관측 결과만 수신"""
        try:
            frame = self.bridge.compressed_imgmsg_to_cv2(msg, desired_encoding='bgr8')
        except CvBridgeError as exc:
            self.get_logger().warn(f'cv_bridge 이미지 변환 실패: {exc}')
            return

        # 비전 전담 모듈에서 마커 인식 및 포즈 추정 수행
        observation, corners, selected_index = self.detector.process_frame(frame)

        if observation is not None:
            self.latest_observation = observation
            self.last_marker_time = self.get_clock().now()

        # 디버그 이미지 렌더링 요청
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
        initial_direction = -1.0 if self.last_tracking_angular_z > 0.0 else 1.0

        if elapsed < 2.0:
            direction = initial_direction
        else:
            search_phase = int((elapsed - 2.0) / 3.0)
            direction = -initial_direction if search_phase % 2 == 0 else initial_direction

        angular_z = direction * min(self.search_angular_speed_rps, 0.12)
        self.publish_cmd(0.0, angular_z)
        self._throttled_info(f'SEARCH_MARKER: 회전 방향={direction:+.0f}, angular_z={angular_z:+.3f}')

    def handle_approach_pre_dock(self) -> None:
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

        linear_x = self._clamp(linear_x, -self.max_reverse_speed_mps, self.max_approach_speed_mps)
        angular_z = self.compute_approach_angular(obs)
        self.publish_cmd(linear_x, angular_z)

        self._throttled_info(
            f'APPROACH_PRE_DOCK: z={obs.z_m:.3f}, x={obs.x_m:.3f}, '
            f'bearing={obs.bearing_rad:.3f}, cmd=({linear_x:.3f}, {angular_z:.3f})'
        )

    def handle_align_dock_axis(self) -> None:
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
        linear_x = 0.0 if abs(obs.bearing_rad) > 0.12 else 0.012

        self.publish_cmd(linear_x, angular_z)

    def handle_final_approach(self) -> None:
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

        angular_z = -self.k_final_bearing * obs.bearing_rad - self.k_final_lateral * obs.x_m
        angular_z = self._clamp(
            angular_z, -self.max_angular_speed_rps * 0.5, self.max_angular_speed_rps * 0.5
        )

        self.publish_cmd(self.final_approach_speed_mps, angular_z)
        self._throttled_info(
            f'FINAL_APPROACH: z={obs.z_m:.3f}, x={obs.x_m:.3f}, '
            f'bearing={obs.bearing_rad:.3f}, cmd=({self.final_approach_speed_mps:.3f}, {angular_z:.3f})'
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

    def compute_approach_angular(self, obs: ArucoObservation) -> float:
        angular_z = -self.k_bearing * obs.bearing_rad
        return self._clamp(angular_z, -self.max_angular_speed_rps, self.max_angular_speed_rps)

    def start_recovery(self, reason: str) -> None:
        self.retry_count += 1
        self.transition_to(DockState.RECOVERY_BACKUP, reason)

    def transition_to(self, new_state: DockState, reason: str = '') -> None:
        if self.state == new_state:
            return
        old_state = self.state
        self.state = new_state
        self.state_enter_time = self.get_clock().now()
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
        cmd.linear.x = self._clamp(linear_x, -self.max_reverse_speed_mps, self.max_approach_speed_mps)
        cmd.angular.z = self._clamp(angular_z, -self.max_angular_speed_rps, self.max_angular_speed_rps)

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

    @staticmethod
    def _clamp(value: float, low: float, high: float) -> float:
        return max(low, min(high, value))

    def destroy_node(self):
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
