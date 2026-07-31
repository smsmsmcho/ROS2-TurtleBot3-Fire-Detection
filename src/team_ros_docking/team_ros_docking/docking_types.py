#!/usr/bin/env python3
"""
docking_types.py
team_ros_docking - Docking Types and Enums
======================================================================
- 정밀 도킹 시스템에서 사용되는 FSM 상태 Enum 및 공통 데이터 타입을 정의합니다.
"""

from enum import Enum


class DockState(Enum):
    """
    ArUco 마커 기반 정밀 도킹 FSM 상태 Enum
    --------------------------------------------------------------------------
    SEARCH_MARKER      : 타겟 ArUco 마커를 탐색하기 위해 제자리 제어 회전 수행
    APPROACH_PRE_DOCK  : 마커 감지 후, 도킹 1차 목표 지점(pre_dock_distance)까지 접근
    ALIGN_DOCK_AXIS    : 정면 정렬을 위해 횡방향 오차(x_m) 및 방위각(bearing) 미세 정렬
    FINAL_APPROACH     : 2차 정밀 저속 접근 (final_dock_distance까지 접근)
    CONTACT_PUSH       : 충전 단자 확실한 결합을 위한 일정 시간 저속 밀어붙이기
    CHARGE_VERIFY      : 정지 상태에서 배터리 전류 수신 및 충전 상태 최종 검증
    DOCKED             : 도킹 및 충전 결합 성공 (최종 완료 상태)
    RECOVERY_BACKUP    : 도킹 실패/마커 상실 시 일정 거리 후진 후 재시도
    FAILED             : 최대 재시도 횟수 초과 또는 타임아웃으로 인한 도킹 실패
    """
    IDLE = 'IDLE'
    NAVIGATE_TO_WAIT_POINT = 'NAVIGATE_TO_WAIT_POINT'
    SEARCH_MARKER = 'SEARCH_MARKER'
    APPROACH_PRE_DOCK = 'APPROACH_PRE_DOCK'
    ALIGN_DOCK_AXIS = 'ALIGN_DOCK_AXIS'
    FINAL_APPROACH = 'FINAL_APPROACH'
    CONTACT_PUSH = 'CONTACT_PUSH'
    CHARGE_VERIFY = 'CHARGE_VERIFY'
    DOCKED = 'DOCKED'
    RECOVERY_BACKUP = 'RECOVERY_BACKUP'
    FAILED = 'FAILED'
