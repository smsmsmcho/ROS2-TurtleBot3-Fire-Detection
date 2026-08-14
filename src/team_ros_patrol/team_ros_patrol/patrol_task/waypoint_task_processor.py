"""
waypoint_task_processor.py
team_ros_patrol.patrol_task - Waypoint Task Processor
======================================================================
- 경유지 도착 후 수행하는 세부 작업(기본 점검/센서수집, 집중 감시/불 정렬 등)의
  실제 구체적인 로직을 전담하여 처리하는 프로세서 클래스입니다.
"""

import time
import cv2
import numpy as np
from pathlib import Path
from datetime import datetime
from typing import Callable

from ..patrol_types import WaypointTaskType
from .inspection_logger import InspectionLogger
from .fire_aligner import FireAligner


class WaypointTaskProcessor:
    """경유지 세부 태스크 구체 로직 수행기"""

    def __init__(self, logger_callback: Callable[[str], None] | None = None):
        self._log = logger_callback if logger_callback else print
        self.inspection_logger = InspectionLogger()
        self.fire_aligner = FireAligner()
        self.image_save_dir = Path("inspection_logs/images")
        self.image_save_dir.mkdir(parents=True, exist_ok=True)

    def process_task(
        self,
        wp_id: str,
        task_type: int,
        sensor_data: dict,
        latest_image_supplier: Callable[[], np.ndarray | None],
        cmd_vel_publisher: Callable[[float, float], None],
    ) -> tuple[bool, str]:
        """
        요청받은 태스크 유형(task_type)에 따라 알맞은 작업 핸들러로 분기 실행
        :param wp_id: 경유지 식별자
        :param task_type: WaypointTaskType 값
        :param sensor_data: {'temperature': float, 'humidity': float, 'flame': bool}
        :param latest_image_supplier: 최신 카메라 프레임을 반환하는 함수
        :param cmd_vel_publisher: (linear_x, angular_z)를 조종하는 함수
        """
        self._log(f"[TaskProcessor] 태스크 처리 개시 (Waypoint: '{wp_id}', Type: {task_type})")

        if task_type == WaypointTaskType.FIRE_SEARCH_AND_ALIGN:
            return self.execute_fire_search_and_align(wp_id, sensor_data, latest_image_supplier, cmd_vel_publisher)
        elif task_type == WaypointTaskType.DEFAULT_TASK:
            return self.execute_default_task(wp_id, sensor_data, latest_image_supplier)
        else:
            return self.execute_default_task(wp_id, sensor_data, latest_image_supplier)

    def execute_default_task(
        self,
        wp_id: str,
        sensor_data: dict,
        latest_image_supplier: Callable[[], np.ndarray | None],
        wait_sec: float = 5.0,
    ) -> tuple[bool, str]:
        """기본 점검: 센서 데이터 수집 + 이미지 저장 + 소리 알림/TTS 안내 완료 대기 + 로깅"""
        self._log(f"[DEFAULT_TASK] 경유지 '{wp_id}' 기본 점검 수행 및 소리 알림/대기 진행 중 (총 {wait_sec:.1f}초)...")

        # 1. 캡처 및 센서 데이터 기록
        latest_image = latest_image_supplier()
        image_path = self.save_inspection_record(wp_id, sensor_data, latest_image)

        # 2. 소리 알림/TTS 방송 및 점검 작업이 여유있게 완료될 수 있도록 대기
        time.sleep(wait_sec)

        msg = f"경유지 '{wp_id}' 기본 점검 및 소리 알림 완료 (사진 저장: {image_path}, {wait_sec:.1f}초 대기 완료)"
        self._log(f"✅ {msg}")
        return True, msg

    def execute_fire_search_and_align(
        self,
        wp_id: str,
        sensor_data: dict,
        latest_image_supplier: Callable[[], np.ndarray | None],
        cmd_vel_publisher: Callable[[float, float], None],
        timeout_sec: float = 30.0,
    ) -> tuple[bool, str]:
        """집중 감시: 로봇 회전 -> 불 탐지 -> 프레임 중앙 정렬(P제어) -> 캡처 및 로그 저장"""
        self._log(f"🔥 [FIRE_SEARCH] 경유지 '{wp_id}' 집중 감시 시작 (회전 탐지 및 정렬)")

        start_time = time.time()
        aligned = False

        while (time.time() - start_time) < timeout_sec:
            frame = latest_image_supplier()
            if frame is None:
                time.sleep(0.1)
                continue

            detected, cx, _ = self.fire_aligner.detect_fire_center(frame)

            if not detected:
                # 불꽃 미탐지 시 slow rotation
                cmd_vel_publisher(0.0, 0.3)
            else:
                img_width = frame.shape[1]
                is_aligned, rot_speed, err_x = self.fire_aligner.compute_alignment_control(cx, img_width)

                if is_aligned:
                    cmd_vel_publisher(0.0, 0.0)  # 정지
                    aligned = True
                    self._log(f"🎯 불꽃 탐지 및 중앙 정렬 완료! (err_x: {err_x:.1f}px)")
                    break
                else:
                    cmd_vel_publisher(0.0, rot_speed)

            time.sleep(0.05)

        # 회전 정지 보장
        cmd_vel_publisher(0.0, 0.0)

        # 결과 기록
        latest_image = latest_image_supplier()
        image_path = self.save_inspection_record(wp_id, sensor_data, latest_image)

        if aligned:
            msg = f"경유지 '{wp_id}' 집중 감시 완료: 불꽃 포착 및 중앙 정렬 성공 (저장: {image_path})"
            self._log(f"✅ {msg}")
            return True, msg
        else:
            msg = f"경유지 '{wp_id}' 집중 감시 종료: 타임아웃({timeout_sec}s) 내 불꽃 미정렬 (저장: {image_path})"
            self._log(f"⚠️ {msg}")
            return True, msg

    def save_inspection_record(self, wp_id: str, sensor_data: dict, frame: np.ndarray | None) -> str:
        """현재 센서 데이터 및 이미지를 InspectionLogger로 기록"""
        filepath_str = ""
        if frame is not None:
            filename = f"{wp_id}_{datetime.now():%Y%m%d_%H%M%S}.jpg"
            filepath = self.image_save_dir / filename
            flipped_image = cv2.flip(frame, -1)
            if cv2.imwrite(str(filepath), flipped_image):
                filepath_str = str(filepath)

        try:
            self.inspection_logger.save(
                waypoint=wp_id,
                temperature=round(sensor_data.get("temperature", 0.0), 1),
                humidity=round(sensor_data.get("humidity", 0.0), 1),
                flame=sensor_data.get("flame", False),
                image=filepath_str,
            )
        except Exception as e:
            self._log(f"InspectionLogger 저장 예외 (스킵): {e}")

        return filepath_str
