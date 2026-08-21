"""
fire_detect_manager.py
team_ros_perception - Fire Detection & Visual Alignment Manager Node
======================================================================
- /camera/image_raw 구독 및 /perception/debug_image 디버그 영상 발행
- /cmd_vel 발행자 보유 (YoloDetector + FireAlignmentController 모듈 활용)
- /detect_fire (DetectFire.srv) 서비스 서버 제공
- 비전 탐지부터 P제어 중앙 정렬 및 사진 캡처/정지까지 노드 내부에서 전담 완수
- 스레드 동기화 락(threading.Lock)을 적용하여 C++ 메모리 경합(malloc_consolidate crash) 완전 해결
- 온디맨드(On-Demand) 동적 활성화 적용: 서비스 미요청 시 추론을 중단하여 자원 절약
"""

import time
import cv2
import threading
import numpy as np
from pathlib import Path
from datetime import datetime

import rclpy
from rclpy.node import Node
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor

from std_msgs.msg import Bool, String
from sensor_msgs.msg import Image
from geometry_msgs.msg import Twist
from cv_bridge import CvBridge

from team_ros_interfaces.srv import DetectFire
from .yolo_detector import YoloDetector
from .debug_viewer import DebugViewer
from .fire_alignment_controller import FireAlignmentController


class FireDetectManager(Node):
    """YOLO 불꽃 탐지 및 비전 정렬 제어 전담 ROS 2 매니저 노드 (스레드 세이프)"""

    def __init__(self):
        super().__init__("fire_detect_manager")

        self.cb_group = ReentrantCallbackGroup()
        self.bridge = CvBridge()
        self.lock = threading.Lock()  # C++ 메모리 경합 차단용 스레드 락

        # 도메인 하위 모듈 인스턴스화
        self.detector = YoloDetector()
        self.viewer = DebugViewer()
        self.controller = FireAlignmentController(
            kp=0.005,
            tolerance_px=30.0,
            max_rot_speed=0.40,
            min_rot_speed=0.15,
        )

        # ROS 2 파라미터: 카메라 상하반전(flip_camera) 설정 (기본값 True)
        self.declare_parameter("flip_camera", True)
        self.flip_camera = bool(self.get_parameter("flip_camera").value)

        self.latest_frame = None
        self.is_enabled = False

        self.image_save_dir = Path("inspection_logs/images")
        self.image_save_dir.mkdir(parents=True, exist_ok=True)

        # 카메라 서브스크라이버
        self.create_subscription(
            Image,
            "/camera/image_raw",
            self._image_callback,
            10,
            callback_group=self.cb_group,
        )

        # 디버그 영상, 상태 퍼블리셔, HMI, 모터 조종 퍼블리셔
        self.debug_image_pub = self.create_publisher(Image, "/perception/debug_image", 10)
        self.fire_detected_pub = self.create_publisher(Bool, "/fire_detected", 10)
        self.hmi_pub = self.create_publisher(String, "/hmi/command", 10)
        self.cmd_vel_pub = self.create_publisher(Twist, "/cmd_vel", 10)

        # DetectFire 서비스 서버 (/detect_fire)
        self.detect_service = self.create_service(
            DetectFire,
            "/detect_fire",
            self.handle_detect_fire,
            callback_group=self.cb_group,
        )

        self.get_logger().info(f"FireDetectManager 노드가 준비되었습니다. (flip_camera={self.flip_camera}, is_enabled={self.is_enabled})")

    def _safe_detect(self, frame: np.ndarray):
        """OpenCV 메모리 락을 보장하는 스레드 세이프 탐지 메인 함수"""
        if frame is None:
            return False, 0.0, 0.0, 0.0, (0, 0, 0, 0), ""
        with self.lock:
            return self.detector.detect(frame)

    def _get_latest_frame_copy(self) -> np.ndarray:
        """스레드 세이프 프레임 복사본 취득"""
        with self.lock:
            if self.latest_frame is None:
                return None
            return self.latest_frame.copy()

    def _image_callback(self, msg: Image):
        try:
            frame = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
            if self.flip_camera:
                frame = cv2.flip(frame, -1)

            # 최신 프레임 안전 업데이트
            with self.lock:
                self.latest_frame = frame

        except Exception as e:
            self.get_logger().error(f"이미지 콜백 처리 에러: {e}")

    def _publish_cmd_vel(self, linear_x: float, angular_z: float):
        twist = self.controller.create_twist_msg(linear_x, angular_z)
        self.cmd_vel_pub.publish(twist)

    def _publish_hmi(self, command: str):
        msg = String()
        msg.data = str(command)
        self.hmi_pub.publish(msg)

    def handle_detect_fire(self, request, response) -> DetectFire.Response:
        self.get_logger().info(f"===> [FIRE DETECT MANAGER] /detect_fire 서비스 요청 수신 (enable={request.enable})")

        if not request.enable:
            self.is_enabled = False
            self._publish_cmd_vel(0.0, 0.0)
            response.success = True
            response.detecting = False
            response.message = "FireDetectManager 탐지 비활성화됨 (CPU 보존)"
            return response

        # 온디맨드 추론 활성화
        self.is_enabled = True
        time.sleep(0.1)

        curr_frame = self._get_latest_frame_copy()
        if curr_frame is None:
            self.is_enabled = False
            response.success = False
            response.detecting = False
            response.message = "수신된 카메라 프레임 없음"
            return response

        # HMI 안내
        self._publish_hmi("FIRE_SEARCH_START")

        # 1단계: 360도~400도 회전 탐색 (실제 로봇 마찰/슬립 고려 24.0초 넉넉하게 부여)
        search_start_time = time.time()
        rot_speed = 0.35
        # 실제 물리 터틀봇 바퀴 마찰로 회전속도가 ~0.28rad/s 수준이 되므로 24초 부여 (360도 완주 보장)
        timeout_search = 24.0
        detected_target = False
        last_known_err_x = 0.0

        while (time.time() - search_start_time) < timeout_search:
            curr_frame = self._get_latest_frame_copy()
            if curr_frame is None:
                time.sleep(0.05)
                continue

            detected, cx, cy, conf, bbox, label = self._safe_detect(curr_frame)
            if detected:
                detected_target = True
                w = curr_frame.shape[1]
                last_known_err_x = (w / 2.0) - cx
                self.get_logger().info(f"🔥 [FireDetectManager] 불꽃 포착 완료! (cx: {cx:.1f}px) -> 정밀 P제어 조준 전환")
                break

            self._publish_cmd_vel(0.0, rot_speed)
            time.sleep(0.05)

        # 2단계: 불꽃 포착 시 정밀 P제어 정렬 전담 루프 (최대 15초)
        aligned = False
        if detected_target:
            # 포착 즉시 제자리 정지
            self._publish_cmd_vel(0.0, 0.0)
            time.sleep(0.15)

            align_start_time = time.time()
            while (time.time() - align_start_time) < 15.0:
                curr_frame = self._get_latest_frame_copy()
                if curr_frame is None:
                    time.sleep(0.05)
                    continue

                detected, cx, cy, conf, bbox, label = self._safe_detect(curr_frame)
                w = curr_frame.shape[1]

                if detected:
                    is_aligned, lin_x, ang_z, err_x = self.controller.compute_alignment_cmd(cx, w)
                    last_known_err_x = err_x
                    self.get_logger().info(f"🎯 [조준 진행] cx={cx:.1f}px, err_x={err_x:.1f}px -> 회전속도 ang_z={ang_z:.2f} rad/s")

                    if is_aligned:
                        self._publish_cmd_vel(0.0, 0.0)
                        aligned = True
                        self.get_logger().info(f"🎯 [FireDetectManager] 정중앙 정밀 조준 완수! (err_x: {err_x:.1f}px)")
                        break
                    else:
                        self._publish_cmd_vel(lin_x, ang_z)
                else:
                    # 복귀 회전 탐색
                    recovery_speed = 0.15 if last_known_err_x > 0 else -0.15
                    self._publish_cmd_vel(0.0, recovery_speed)

                time.sleep(0.05)

        # 정지 보장
        self._publish_cmd_vel(0.0, 0.0)
        time.sleep(0.4)

        if detected_target:
            # 100% 정방향 디버그 이미지 캡처 저장
            curr_frame = self._get_latest_frame_copy()
            if curr_frame is not None:
                det, cx, cy, conf, bbox, label = self._safe_detect(curr_frame)
                debug_frame = self.viewer.draw_debug_frame(curr_frame, det, cx, cy, conf, bbox, label)
                save_frame = debug_frame if debug_frame is not None else curr_frame
                
                filename = f"fire_wp8_{datetime.now():%Y%m%d_%H%M%S}.jpg"
                filepath = self.image_save_dir / filename
                cv2.imwrite(str(filepath), save_frame)

            # HMI 비상 경보 발동
            self._publish_hmi("FIRE")

            # 안전 퍼블리싱
            status_msg = Bool()
            status_msg.data = True
            self.fire_detected_pub.publish(status_msg)

        # 작업 완수 후 컴퓨팅 자원 보존을 위해 다시 비활성화(OFF)
        self.is_enabled = False

        response.success = True
        response.detecting = detected_target
        if aligned:
            response.message = "Fire target successfully aligned and captured"
        elif detected_target:
            response.message = "Fire target detected but alignment timed out"
        else:
            response.message = "No fire target detected during search rotation"

        self.get_logger().info(f"<=== [FIRE DETECT MANAGER] 작업 종료: {response.message} (YOLO 추론 OFF 전환 완료)")
        return response


def main(args=None):
    rclpy.init(args=args)
    node = FireDetectManager()
    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(node)

    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
