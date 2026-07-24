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
    #   ├─ 야간 순찰 시작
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
        Event.SYSTEM_ERROR,
    ): RobotState.ERROR,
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
        Event.EMERGENCY,
    ): RobotState.EMERGENCY_STOP,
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
    #   ├─ 재촬영
    #   │      ↓
    #   │ ANOMALY_CHECK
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
    (
        RobotState.ANOMALY_CHECK,
        Event.RECHECK_REQUIRED,
    ): RobotState.ANOMALY_CHECK,
    (
        RobotState.ANOMALY_CHECK,
        Event.EMERGENCY,
    ): RobotState.EMERGENCY_STOP,
    # ==========================================================
    # WAIT_ADMIN
    #
    # WAIT_ADMIN
    #   ├─ 정상 처리
    #   │      ↓
    #   │ PATROL
    #   │
    #   ├─ 재확인 요청
    #   │      ↓
    #   │ ANOMALY_CHECK
    #   │
    #   ├─ 경고 방송
    #   │      ↓
    #   │ PATROL
    #   │ (경고 방송은 robot_state_manager에서 실행)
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
        Event.ADMIN_RECHECK,
    ): RobotState.ANOMALY_CHECK,
    (
        RobotState.WAIT_ADMIN,
        Event.ADMIN_WARNING,
    ): RobotState.PATROL,
    (
        RobotState.WAIT_ADMIN,
        Event.ADMIN_WAIT,
    ): RobotState.WAIT_ADMIN,
    (
        RobotState.WAIT_ADMIN,
        Event.ADMIN_REMOTE,
    ): RobotState.REMOTE_CONTROL,
    (
        RobotState.WAIT_ADMIN,
        Event.ADMIN_RETURN_HOME,
    ): RobotState.RETURN_HOME,
    (
        RobotState.WAIT_ADMIN,
        Event.EMERGENCY,
    ): RobotState.EMERGENCY_STOP,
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
    (
        RobotState.REMOTE_CONTROL,
        Event.EMERGENCY,
    ): RobotState.EMERGENCY_STOP,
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
