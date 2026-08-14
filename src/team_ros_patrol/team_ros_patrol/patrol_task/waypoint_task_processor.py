"""
waypoint_task_processor.py
team_ros_patrol.patrol_task - Waypoint Task Processor
======================================================================
- 경유지 도착 후 수행하는 세부 작업(기본 점검/센서수집, wp8 집중 감시 등)의
  구체적인 로직을 전담하여 처리하는 프로세서 클래스입니다.
- wp8 집중 감시/불꽃 탐지 및 비전 조준은 team_ros_perception의 FireDetectManager
  노드(/detect_fire 서비스)로 전적으로 위임 처리합니다.
"""

import time
import cv2
import numpy as np
from pathlib import Path
from datetime import datetime
from typing import Callable

from ..patrol_types import WaypointTaskType
from .inspection_logger import InspectionLogger


class WaypointTaskProcessor:
    """경유지 세부 태스크 구체 로직 수행기"""

    def __init__(self, logger_callback: Callable[[str], None] | None = None):
        self._log = logger_callback if logger_callback else print
        self.inspection_logger = InspectionLogger()
        self.image_save_dir = Path("inspection_logs/images")
        self.image_save_dir.mkdir(parents=True, exist_ok=True)

    def process_task(
        self,
        wp_id: str,
        task_type: int,
        sensor_data: dict,
        latest_image_supplier: Callable[[], np.ndarray | None],
        fire_detect_service_caller: Callable[[], tuple[bool, bool, str]] | None = None,
    ) -> tuple[bool, str]:
        """
        요청받은 태스크 유형(task_type)에 따라 알맞은 작업 핸들러로 분기 실행
        """
        self._log(f"[TaskProcessor] 태스크 처리 개시 (Waypoint: '{wp_id}', Type: {task_type})")

        if task_type == WaypointTaskType.FIRE_SEARCH_AND_ALIGN:
            return self.execute_fire_search_and_align(
                wp_id=wp_id,
                sensor_data=sensor_data,
                latest_image_supplier=latest_image_supplier,
                fire_detect_service_caller=fire_detect_service_caller,
            )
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
        """기본 점검: 센서 데이터 수집 + 이미지 저장 + 대기 + 로깅"""
        self._log(f"[DEFAULT_TASK] 경유지 '{wp_id}' 기본 점검 수행 및 대기 진행 중 (총 {wait_sec:.1f}초)...")

        # 1. 캡처 및 센서 데이터 기록
        latest_image = latest_image_supplier()
        image_path = self.save_inspection_record(wp_id, sensor_data, latest_image)

        # 2. 대기
        time.sleep(wait_sec)

        msg = f"경유지 '{wp_id}' 기본 점검 완료 (사진 저장: {image_path}, {wait_sec:.1f}초 대기 완료)"
        self._log(f"✅ {msg}")
        return True, msg

    def execute_fire_search_and_align(
        self,
        wp_id: str,
        sensor_data: dict,
        latest_image_supplier: Callable[[], np.ndarray | None],
        fire_detect_service_caller: Callable[[], tuple[bool, bool, str]] | None = None,
    ) -> tuple[bool, str]:
        """
        wp8 집중감시구역:
        - 공통 동작: 도착 직후 1차 온습도 및 캡처 저장
        - 위임 처리: team_ros_perception의 FireDetectManager 노드(/detect_fire 서비스)로 전적으로 작업 위임
        - 서비스 리턴값(detecting=True/False)을 분석하여 불꽃 감지 시 비상 대기(success=False), 미감지 시 이동(success=True) 반환
        """
        self._log(f"🔥 [FIRE_SEARCH] 경유지 '{wp_id}' 집중 감시 시작 -> FireDetectManager 노드(/detect_fire)로 작업 전적으로 위임")

        # 공통 동작: 도착 직후 1차 온습도 및 캡처 저장
        initial_frame = latest_image_supplier()
        common_image_path = self.save_inspection_record(wp_id, sensor_data, initial_frame)

        # FireDetectManager 노드에 /detect_fire 서비스 호출 위임
        if fire_detect_service_caller is not None:
            srv_success, fire_detected, srv_msg = fire_detect_service_caller()
            self._log(f"🔥 [FIRE_SEARCH] /detect_fire 서비스 응답 수신: srv_success={srv_success}, fire_detected={fire_detected}, msg='{srv_msg}'")

            if fire_detected:
                msg = f"🚨 경유지 '{wp_id}' FireDetectManager 불꽃 감지 완수 -> 비상 경보(FIRE) 발동 및 원격제어 대기 전환"
                self._log(msg)
                return False, msg
            else:
                msg = f"경유지 '{wp_id}' FireDetectManager 점검 완료 (불꽃 미검출) -> 즉시 다음 경유지 이동 개시 (사진 저장: {common_image_path})"
                self._log(f"✅ {msg}")
                return True, msg
        else:
            msg = f"FireDetectManager 서비스 클라이언트 미연결: 기본 점검으로 대체 완료 ({common_image_path})"
            self._log(f"⚠️ {msg}")
            return True, msg

    def save_inspection_record(self, wp_id: str, sensor_data: dict, frame: np.ndarray | None) -> str:
        """현재 센서 데이터 및 이미지를 InspectionLogger로 기록"""
        filepath_str = ""
        if frame is not None:
            filename = f"{wp_id}_{datetime.now():%Y%m%d_%H%M%S}.jpg"
            filepath = self.image_save_dir / filename
            if cv2.imwrite(str(filepath), frame):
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
