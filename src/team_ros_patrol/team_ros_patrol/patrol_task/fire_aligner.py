"""
fire_aligner.py
team_ros_patrol.patrol_task - Fire Detection & Alignment Helper
======================================================================
OpenCV 기반 불꽃 탐지 및 프레임 중앙 정렬 제어계산을 담당하는 모듈입니다.
"""

import cv2
import numpy as np


class FireAligner:
    """불꽃 비전 탐지 및 프레임 중앙 정렬 제어 클래스"""

    def __init__(self, kp: float = 0.002, tolerance_px: float = 25.0, max_rot_speed: float = 0.4):
        self.kp = kp
        self.tolerance_px = tolerance_px
        self.max_rot_speed = max_rot_speed

    def detect_fire_center(self, frame: np.ndarray) -> tuple[bool, float, float]:
        """
        카메라 프레임에서 불꽃(HSV 범위) 탐지 및 중심 X, Y 좌표 반환
        :return: (is_detected, cx, cy)
        """
        if frame is None:
            return False, 0.0, 0.0

        hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
        lower_fire = np.array([0, 120, 150], dtype=np.uint8)
        upper_fire = np.array([40, 255, 255], dtype=np.uint8)
        mask = cv2.inRange(hsv, lower_fire, upper_fire)

        kernel = np.ones((5, 5), np.uint8)
        mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
        mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)

        contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        if not contours:
            return False, 0.0, 0.0

        largest_contour = max(contours, key=cv2.contourArea)
        if cv2.contourArea(largest_contour) < 300.0:  # 최소 면적 조건
            return False, 0.0, 0.0

        M = cv2.moments(largest_contour)
        if M["m00"] != 0:
            cx = float(M["m10"] / M["m00"])
            cy = float(M["m01"] / M["m00"])
            return True, cx, cy

        return False, 0.0, 0.0

    def compute_alignment_control(self, cx: float, img_width: float) -> tuple[bool, float, float]:
        """
        프레임 중앙과 불꽃 중심 X좌표(cx)의 오차를 기반으로 P제어 회전 속도 계산
        :return: (is_aligned, angular_z, err_x)
        """
        center_x = img_width / 2.0
        err_x = center_x - cx  # (+)면 불꽃이 왼쪽에 있으므로 좌회전, (-)면 우회전

        if abs(err_x) <= self.tolerance_px:
            return True, 0.0, err_x

        angular_z = max(min(self.kp * err_x, self.max_rot_speed), -self.max_rot_speed)
        return False, angular_z, err_x
