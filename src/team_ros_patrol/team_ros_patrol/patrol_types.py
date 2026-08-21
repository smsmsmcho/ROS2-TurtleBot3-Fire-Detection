"""
patrol_types.py

PatrolManager에서 사용하는 내부 전용 타입, Enum, Data Class 정의 모듈.
시스템 전체 FSM(RobotState)과 별개로 순찰 시나리오 진행을 위한 상태를 관리합니다.
"""

from enum import IntEnum
from dataclasses import dataclass


class PatrolState(IntEnum):
    """
    PatrolManager 내부 진행 상태
    """

    IDLE = 0  # 순찰 대기 중 (시작 전 또는 완전히 종료된 상태)
    MOVING = 1  # 특정 Waypoint를 향해 이동 중 (Nav2 Action 실행 중)
    EXECUTING_TASK = 2  # Waypoint 도착 후 정지 태스크(대기, 촬영 등) 수행 중
    PAUSED = 3  # 이상 감지 / 관리자 요청 등으로 임시 중단된 상태 (인덱스 유지)
    COMPLETED = 4  # 경로 내 모든 Waypoint 순찰 완료
    FAILED = 5  # 이동 실패 또는 지점 태스크 실패로 순찰 중단됨


class PatrolEvent(IntEnum):
    """
    RobotStateManager로 전달할 FSM 이벤트
    /patrol_status 토픽의 event 필드에 담겨 전달됩니다.
    """

    NONE = 0  # 특이 이벤트 없음 (일반 주기적 상태 보고용)
    PATROL_FINISHED = 1  # 모든 순찰 지점 완수 완료
    NAVIGATION_FAILED = 2  # Waypoint 이동 중 실패 발생
    TASK_FAILED = 3  # 지점 태스크(사진 촬영 등) 수행 중 실패 발생
    PATROL_CANCELLED = 4  # 사용자 취소에 의해 순찰 중단됨
    HAZARD_DETECTED = 5  # 불꽃/위험 요인 감지로 인한 비상 안전 일시정지 (PAUSED 전이)


class WaypointTaskType(IntEnum):
    """
    순찰 지점 도착 후 로봇이 수행할 작업 유형
    """
    NONE = 0
    DEFAULT_TASK = 1            # 일반 지점: 센서 기록 + 사진 촬영 + 대기
    FIRE_SEARCH_AND_ALIGN = 2   # 집중 감시 구역: 회전 + YOLO 불 탐지 + 프레임 중앙 정렬 + 캡처

@dataclass
class Waypoint:
    """
    개별 순찰 지점 데이터 구조

    Attributes:
        id (int): 지점 고유 ID (DB/지도 연동용)
        x (float): Map 프레임 기준 X 좌표
        y (float): Map 프레임 기준 Y 좌표
        yaw (float): Target Orientation (Yaw angle in radians)
        task_type (WaypointTaskType): 도착 후 수행할 작업 종류
        task_param (float): 작업 파라미터 (예: WAIT_DURATION의 경우 대기 초)
    """

    id: str
    x: float
    y: float
    yaw: float
    task_type: WaypointTaskType = WaypointTaskType.DEFAULT_TASK
    task_param: float = 4.0
