#!/usr/bin/env python3
"""
aruco_detector.py
team_ros_docking - ArUco Visual Detector Module
======================================================================
- OpenCV 기반 ArUco 마커 검출 및 3D Pose Estimation 전담 비전 모듈입니다.
- DockingManager의 FSM 제어 로직과 비전 처리 코드를 분리하여 단일 책임 원칙(SRP)을 준수합니다.
"""

import math
from dataclasses import dataclass
from typing import Optional, Tuple, List

import cv2
import numpy as np
from cv_bridge import CvBridge, CvBridgeError
from sensor_msgs.msg import CompressedImage, CameraInfo


@dataclass
class ArucoObservation:
    """
    카메라 세션에서 감지된 ArUco 마커의 3차원 위치 및 방위각 관측 정보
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


class ArucoVisualDetector:
    """
    ArUco 마커 검출 및 디버그 이미지 렌더링 전담 클래스
    """

    def __init__(
        self,
        aruco_dictionary_name: str = 'DICT_4X4_50',
        target_marker_id: int = 16,
        marker_size_m: float = 0.10,
        flip_image: bool = True,
    ) -> None:
        self.aruco_dictionary_name = aruco_dictionary_name
        self.target_marker_id = target_marker_id
        self.marker_size_m = marker_size_m
        self.flip_image = flip_image

        self.camera_matrix: Optional[np.ndarray] = None
        self.dist_coeffs: Optional[np.ndarray] = None

        self.aruco_dict, self.aruco_params, self.aruco_detector = self._create_aruco_detector(
            self.aruco_dictionary_name
        )

    def set_camera_info(self, camera_matrix: np.ndarray, dist_coeffs: np.ndarray) -> None:
        """카메라 내장 행렬 및 왜곡 계수 설정"""
        self.camera_matrix = camera_matrix
        self.dist_coeffs = dist_coeffs

    def is_camera_info_ready(self) -> bool:
        """CameraInfo 준비 여부 확인"""
        return self.camera_matrix is not None and self.dist_coeffs is not None

    def process_frame(
        self,
        frame: np.ndarray,
    ) -> Tuple[Optional[ArucoObservation], Optional[np.ndarray], Optional[int]]:
        """
        OpenCV 이미지를 입력받아 마커를 검출하고 관측 정보를 반환
        Returns:
            (observation, corners, selected_index)
        """
        if self.flip_image:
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

        if ids is None or len(ids) == 0:
            return None, corners, None

        ids_flat = ids.flatten().astype(int)
        selected_index = self._select_marker_index(ids_flat, corners)

        if selected_index is None:
            return None, corners, None

        observation = self._make_observation(
            ids_flat, corners, selected_index, image_width, image_height
        )

        return observation, corners, selected_index

    def draw_debug_image(
        self,
        frame: np.ndarray,
        corners,
        observation: Optional[ArucoObservation],
        selected_index: Optional[int],
        state_name: str,
        retry_count: int,
        max_retry_count: int,
    ) -> np.ndarray:
        """디버그 시각화 레이어 렌더링"""
        debug = frame.copy()
        if self.flip_image:
            debug = cv2.flip(debug, -1)

        h, w = debug.shape[:2]
        cv2.line(debug, (w // 2, 0), (w // 2, h), (255, 255, 255), 1)

        state_text = f'state={state_name}'
        cv2.putText(
            debug, state_text, (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.60, (255, 255, 0), 2, cv2.LINE_AA
        )

        if observation is not None:
            cx = int(observation.center_x)
            cy = int(observation.center_y)
            cv2.circle(debug, (cx, cy), 5, (0, 0, 255), -1)

            info_1 = f'id={observation.marker_id} z={observation.z_m:.2f}m x={observation.x_m:.2f}m'
            info_2 = f'bearing={observation.bearing_rad:.2f} retry={retry_count}/{max_retry_count}'

            cv2.putText(debug, info_1, (10, 55), cv2.FONT_HERSHEY_SIMPLEX, 0.60, (0, 255, 0), 2, cv2.LINE_AA)
            cv2.putText(debug, info_2, (10, 85), cv2.FONT_HERSHEY_SIMPLEX, 0.60, (0, 255, 0), 2, cv2.LINE_AA)

            if (
                selected_index is not None
                and self.is_camera_info_ready()
                and corners is not None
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
                f'target marker({self.target_marker_id}) not found',
                (10, 55),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.60,
                (0, 0, 255),
                2,
                cv2.LINE_AA,
            )

        return debug

    def _select_marker_index(self, ids_flat: np.ndarray, corners) -> Optional[int]:
        """target_marker_id와 엄격하게 일치하는 마커 인덱스만 선택"""
        target_indices = np.where(ids_flat == self.target_marker_id)[0]
        if len(target_indices) > 0:
            return int(target_indices[0])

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
        """3D Pose Estimation 계산 및 관측 데이터 생성"""
        if not self.is_camera_info_ready():
            return None

        try:
            rvecs, tvecs, _ = cv2.aruco.estimatePoseSingleMarkers(
                [corners[selected_index]],
                self.marker_size_m,
                self.camera_matrix,
                self.dist_coeffs,
            )
        except Exception:
            return None

        corner = corners[selected_index].reshape(4, 2)
        center = corner.mean(axis=0)
        area = abs(cv2.contourArea(corner.astype(np.float32)))

        tvec = tvecs[0][0]
        rvec = rvecs[0][0]

        z_m = max(float(tvec[2]), 1e-3)
        y_m = float(tvec[1])

        # 2D 이미지 센터 기반 방위각 계산 (카메라 프레임 중앙 정렬 시 100% 완전 직진 보장)
        pixel_dx = float(center[0] - image_width / 2.0)
        focal_px = float(self.camera_matrix[0, 0]) if self.is_camera_info_ready() else float(image_width * 0.8)
        bearing_rad = math.atan2(pixel_dx, focal_px)
        x_m = z_m * math.tan(bearing_rad)

        rotation_matrix, _ = cv2.Rodrigues(rvec)
        marker_normal = rotation_matrix[:, 2].astype(np.float64)

        if marker_normal[2] > 0.0:
            marker_normal = -marker_normal

        marker_normal_yaw_rad = math.atan2(
            float(marker_normal[0]),
            float(-marker_normal[2]),
        )
        marker_normal_yaw_rad = math.atan2(math.sin(marker_normal_yaw_rad), math.cos(marker_normal_yaw_rad))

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

    def _create_aruco_detector(self, dictionary_name: str) -> Tuple:
        """OpenCV ArUco Detector 생성"""
        if not hasattr(cv2, 'aruco'):
            raise RuntimeError('cv2.aruco 모듈이 존재하지 않습니다.')

        if not hasattr(cv2.aruco, dictionary_name):
            raise RuntimeError(f'지원하지 않는 ArUco dictionary: {dictionary_name}')

        aruco_dict = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, dictionary_name))

        if hasattr(cv2.aruco, 'DetectorParameters'):
            aruco_params = cv2.aruco.DetectorParameters()
        else:
            aruco_params = cv2.aruco.DetectorParameters_create()

        aruco_detector = None
        if hasattr(cv2.aruco, 'ArucoDetector'):
            aruco_detector = cv2.aruco.ArucoDetector(aruco_dict, aruco_params)

        return aruco_dict, aruco_params, aruco_detector
