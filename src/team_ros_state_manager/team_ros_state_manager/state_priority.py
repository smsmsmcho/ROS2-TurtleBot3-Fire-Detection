
from .states import RobotState


from .events import Event

# 숫자가 작을수록 우선순위가 높음
STATE_PRIORITY = {
    # ==========================
    # 최우선 (안전)
    # ==========================
    Event.EMERGENCY: 1,
    # ==========================
    # 시스템 치명 오류
    # ==========================
    Event.SYSTEM_ERROR: 2,
    Event.CONNECTION_LOST: 2,
    # ==========================
    # 임무 즉시 중단
    # ==========================
    Event.BATTERY_LOW: 3,
    # ==========================
    # 순찰 중 이상 상황
    # ==========================
    Event.ANOMALY_DETECTED: 4,
    Event.NAVIGATION_FAILED: 4,
    # ==========================
    # 이상 판단 결과
    # ==========================
    Event.ANOMALY_CONFIRMED: 5,
    Event.FALSE_ALARM: 5,
    # ==========================
    # 관리자 명령
    # ==========================
    Event.ADMIN_RETURN_HOME: 6,
    Event.ADMIN_REMOTE: 6,
    Event.ADMIN_RESUME: 6,
    # ==========================
    # 순찰 이벤트
    # ==========================
    Event.PATROL_FINISHED: 7,
    Event.START_PATROL: 7,
    # ==========================
    # 시스템 이벤트
    # ==========================
    Event.BOOT_COMPLETED: 8,
    Event.HOME_ARRIVED: 8,
    Event.CHARGING_COMPLETED: 8,
    Event.REMOTE_FINISHED: 8,
    Event.RECOVER: 8,
}
