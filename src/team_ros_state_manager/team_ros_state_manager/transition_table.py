"""
robot_state_manager/transition_table.py

Robot State Transition Table
============================

RobotStateMachine에서 사용하는 상태 전이 규칙이다.

Key
    (현재 상태, Event)

Value
    다음 상태(RobotState)

※ 상태(State)만 정의한다.
※ 실제 동작(Service / Action 호출)은 robot_state_manager에서 수행한다.
"""

from .states import RobotState
from .events import Event

GLOBAL_TRANSITIONS = {
    # 어떤 상태(ANY)에서든 해당 이벤트 발생 시 전이되는 공통 전이 규칙
    Event.CONNECTION_LOST: RobotState.RETURN_START,
    Event.BATTERY_LOW: RobotState.RETURN_HOME,
    Event.EMERGENCY: RobotState.EMERGENCY_STOP,
    Event.SYSTEM_ERROR: RobotState.ERROR,
}

TRANSITIONS = {
    # ==========================================================
    # STARTUP
    #
    # STARTUP
    #   │ 시스템 초기화 완료
    #   ▼
    # STANDBY
    # ==========================================================
    (
        RobotState.STARTUP,
        Event.BOOT_COMPLETED,
    ): RobotState.STANDBY,
    # ==========================================================
    # STANDBY
    #
    # STANDBY
    #   ├─ 순찰 시작
    #   │      ↓
    #   │ PATROL
    #   │
    #   ├─ 배터리 부족
    #   │      ↓
    #   │ RETURN_HOME
    #   │
    #   └─ 시스템 오류
    #          ↓
    #        ERROR
    # ==========================================================
    (
        RobotState.STANDBY,
        Event.START_PATROL,
    ): RobotState.PATROL,
    (
        RobotState.STANDBY,
        Event.BATTERY_LOW,
    ): RobotState.RETURN_HOME,
    (
        RobotState.STANDBY,
        Event.ADMIN_RETURN_HOME,
    ): RobotState.RETURN_HOME,
    (
        RobotState.STANDBY,
        Event.SYSTEM_ERROR,
    ): RobotState.ERROR,
    (
        RobotState.STANDBY,
        Event.ADMIN_REMOTE,
    ): RobotState.REMOTE_CONTROL,
    # ==========================================================
    # PATROL
    #
    # PATROL
    #   ├─ 이상 없음
    #   │      ↓
    #   │ (PatrolManager가 다음 Waypoint 이동)
    #   │
    #   ├─ 순찰 완료
    #   │      ↓
    #   │ RETURN_HOME
    #   │
    #   ├─ 이상 감지
    #   │      ↓
    #   │ ANOMALY_CHECK
    #   │
    #   ├─ 이동 실패
    #   │      ↓
    #   │ ANOMALY_CHECK
    #   │
    #   ├─ 배터리 부족
    #   │      ↓
    #   │ RETURN_HOME
    #   │
    #   └─ 비상 상황
    #          ↓
    #   EMERGENCY_STOP
    # ==========================================================
    (
        RobotState.PATROL,
        Event.PATROL_FINISHED,
    ): RobotState.RETURN_HOME,
    (
        RobotState.PATROL,
        Event.ANOMALY_DETECTED,
    ): RobotState.ANOMALY_CHECK,
    (
        RobotState.PATROL,
        Event.NAVIGATION_FAILED,
    ): RobotState.ANOMALY_CHECK,
    (
        RobotState.PATROL,
        Event.BATTERY_LOW,
    ): RobotState.RETURN_HOME,
    (
        RobotState.PATROL,
        Event.ADMIN_RETURN_HOME,
    ): RobotState.RETURN_HOME,
    # 순찰 취소 시 시작점 복귀 상태로 전이
    (
        RobotState.PATROL,
        Event.CANCEL_PATROL,
    ): RobotState.RETURN_START,
    # 시작점 복귀 완료 시 STANDBY로 전이
    (
        RobotState.RETURN_START,
        Event.START_ARRIVED,
    ): RobotState.STANDBY,
    # 원격 제어 요청 시 원격 제어 상태로 전이
    (
        RobotState.PATROL,
        Event.ADMIN_REMOTE,
    ): RobotState.REMOTE_CONTROL,
    # ==========================================================
    # ANOMALY_CHECK
    #
    # ANOMALY_CHECK
    #   ├─ 오검출
    #   │      ↓
    #   │ PATROL
    #   │
    #   ├─ 이상 확정
    #   │      ↓
    #   │ WAIT_ADMIN
    #   │
    #   └─ 위험 상황
    #          ↓
    #   EMERGENCY_STOP
    # ==========================================================
    (
        RobotState.ANOMALY_CHECK,
        Event.FALSE_ALARM,
    ): RobotState.PATROL,
    (
        RobotState.ANOMALY_CHECK,
        Event.ANOMALY_CONFIRMED,
    ): RobotState.WAIT_ADMIN,
    # ==========================================================
    # WAIT_ADMIN
    #
    # WAIT_ADMIN
    #   ├─ 정상 처리
    #   │      ↓
    #   │ PATROL
    #   │
    #   ├─ 현장 대기
    #   │      ↓
    #   │ WAIT_ADMIN
    #   │
    #   ├─ 원격 제어 요청
    #   │      ↓
    #   │ REMOTE_CONTROL
    #   │
    #   ├─ 홈 복귀 요청
    #   │      ↓
    #   │ RETURN_HOME
    #   │
    #   └─ 비상정지 요청
    #          ↓
    #   EMERGENCY_STOP
    # ==========================================================
    (
        RobotState.WAIT_ADMIN,
        Event.ADMIN_RESUME,
    ): RobotState.PATROL,
    (
        RobotState.WAIT_ADMIN,
        Event.ADMIN_REMOTE,
    ): RobotState.REMOTE_CONTROL,
    (
        RobotState.WAIT_ADMIN,
        Event.ADMIN_RETURN_HOME,
    ): RobotState.RETURN_HOME,
    # ==========================================================
    # REMOTE_CONTROL
    #
    # REMOTE_CONTROL
    #   ├─ 원격 제어 종료
    #   │      ↓
    #   │ STANDBY
    #   │
    #   ├─ 홈 복귀 요청
    #   │      ↓
    #   │ RETURN_HOME
    #   │
    #   ├─ 통신 단절
    #   │      ↓
    #   │ EMERGENCY_STOP
    #   │
    #   └─ 비상 상황
    #          ↓
    #   EMERGENCY_STOP
    # ==========================================================
    (
        RobotState.REMOTE_CONTROL,
        Event.REMOTE_FINISHED,
    ): RobotState.STANDBY,
    (
        RobotState.REMOTE_CONTROL,
        Event.ADMIN_RETURN_HOME,
    ): RobotState.RETURN_HOME,
    (
        RobotState.REMOTE_CONTROL,
        Event.CONNECTION_LOST,
    ): RobotState.EMERGENCY_STOP,
    # 원격 제어 종료 후 순찰 복귀
    (
        RobotState.REMOTE_CONTROL,
        Event.ADMIN_RESUME,
    ): RobotState.PATROL,
    # ==========================================================
    # RETURN_HOME
    #
    # RETURN_HOME
    #   │ 홈 위치 도착
    #   ▼
    # CHARGING
    # ==========================================================
    (
        RobotState.RETURN_HOME,
        Event.HOME_ARRIVED,
    ): RobotState.CHARGING,
    # ==========================================================
    # CHARGING
    #
    # CHARGING
    #   │ 충전 완료
    #   ▼
    # STANDBY
    # ==========================================================
    (
        RobotState.CHARGING,
        Event.CHARGING_COMPLETED,
    ): RobotState.STANDBY,
    (
        RobotState.CHARGING,
        Event.START_PATROL,
    ): RobotState.PATROL,
    (
        RobotState.CHARGING,
        Event.ADMIN_REMOTE,
    ): RobotState.REMOTE_CONTROL,
    # ==========================================================
    # ERROR
    #
    # ERROR
    #   │ 오류 복구
    #   ▼
    # STANDBY
    # ==========================================================
    (
        RobotState.ERROR,
        Event.RECOVER,
    ): RobotState.STANDBY,
    # ==========================================================
    # EMERGENCY_STOP
    #
    # EMERGENCY_STOP
    #   │ 관리자 해제
    #   ▼
    # STANDBY
    # ==========================================================
    (
        RobotState.EMERGENCY_STOP,
        Event.RECOVER,
    ): RobotState.STANDBY,
}
