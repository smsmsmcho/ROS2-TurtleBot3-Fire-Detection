"""
debug_viewer.py
team_ros_perception - Perception Debug Visualizer
======================================================================
탐지된 Bounding Box, 조준 십자선(Crosshair), 신뢰도 텍스트 오버레이 렌더링 모듈입니다.
"""

import cv2
import numpy as np


class DebugViewer:
    """비전 탐지 결과 시각화 오버레이 렌더러"""

    def draw_debug_frame(
        self,
        frame: np.ndarray,
        is_detected: bool,
        center_x: float,
        center_y: float,
        confidence: float,
        bbox: tuple,
        label: str = "fire",
    ) -> np.ndarray:
        """
        원본 카메라 프레임 상에 디버그 오버레이 렌더링
        """
        if frame is None:
            return None

        debug_img = frame.copy()
        h, w = debug_img.shape[:2]

        # 1. 화면 중앙 가이드라인 십자선 (초록색)
        center_frame_x = int(w / 2)
        center_frame_y = int(h / 2)
        cv2.line(debug_img, (center_frame_x, 0), (center_frame_x, h), (0, 255, 0), 1)
        cv2.line(debug_img, (0, center_frame_y), (w, center_frame_y), (0, 255, 0), 1)

        if is_detected:
            x1, y1, x2, y2 = bbox
            cx, cy = int(center_x), int(center_y)

            # 2. 탐지 Bounding Box (빨간색)
            cv2.rectangle(debug_img, (x1, y1), (x2, y2), (0, 0, 255), 2)

            # 3. 탐지 객체 중심 십자 표시 (노란색)
            cv2.drawMarker(
                debug_img,
                (cx, cy),
                (0, 255, 255),
                markerType=cv2.MARKER_CROSS,
                markerSize=15,
                thickness=2,
            )

            # 4. 신뢰도 & 클래스 라벨 텍스트
            text = f"{label} ({confidence * 100:.1f}%)"
            cv2.putText(
                debug_img,
                text,
                (x1, max(y1 - 10, 20)),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.6,
                (0, 0, 255),
                2,
            )

            # 5. 중앙 정렬 오차 선 (파란색)
            cv2.line(debug_img, (center_frame_x, cy), (cx, cy), (255, 0, 0), 2)

        return debug_img
