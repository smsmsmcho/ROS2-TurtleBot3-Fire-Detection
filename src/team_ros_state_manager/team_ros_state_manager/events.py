from enum import Enum, auto

class Event(Enum):
    # ===========================
    # STARTUP → STANDBY
    # 시스템 초기화 완료
    # ===========================
    BOOT_COMPLETED = auto()

    # ===========================
    # STANDBY → PATROL
    # 예약된 순찰 시작
    # ===========================
    START_PATROL = auto()

    # ===========================
    # PATROL → STANDBY / IDLE
    # 순찰 취소
    # ===========================
    CANCEL_PATROL = auto()

    # ===========================
    # PATROL -> PATROL_FINISHED
    # 순찰 정상 종료
    # ===========================
    PATROL_FINISHED = auto()

    # ===========================
    # PATROL → ANOMALY_CHECK
    # anomaly_monitor가 이상 감지
    # ===========================
    ANOMALY_DETECTED = auto()

    # ===========================
    # ANOMALY_CHECK → WAIT_ADMIN
    # 이상 상황이 최종 확인됨
    # ===========================
    ANOMALY_CONFIRMED = auto()

    # ===========================
    # PATROL -> NAVIGATION_FAILED
    # ===========================
    NAVIGATION_FAILED = auto()

    # ===========================
    # ANOMALY_CHECK → PATROL
    # 오탐으로 판정
    # ===========================
    FALSE_ALARM = auto()

    # ===========================
    # WAIT_ADMIN → REMOTE_CONTROL
    # 관리자가 원격 제어 선택
    # ===========================
    ADMIN_REMOTE = auto()

    # ===========================
    # WAIT_ADMIN → PATROL
    # 관리자가 순찰 재개 지시
    # ===========================
    ADMIN_RESUME = auto()

    # ===========================
    # WAIT_ADMIN / REMOTE_CONTROL
    # → RETURN_HOME
    # 관리자가 복귀 명령
    # ===========================
    ADMIN_RETURN_HOME = auto()

    # ===========================
    # ANY → RETURN_HOME
    # 배터리 부족
    # ===========================
    BATTERY_LOW = auto()

    # ===========================
    # RETURN_HOME → CHARGING
    # 홈(충전 위치) 도착
    # ===========================
    HOME_ARRIVED = auto()

    # ===========================
    # CHARGING → STANDBY
    # 충전 완료
    # ===========================
    CHARGING_COMPLETED = auto()

    # ===========================
    # ANY → EMERGENCY_STOP
    # 비상 정지 버튼
    # ===========================
    EMERGENCY = auto()

    # ===========================
    # ANY → ERROR
    # 시스템 오류
    # ===========================
    SYSTEM_ERROR = auto()

    # ===========================
    # ERROR → STANDBY
    # 오류 복구 완료
    # ===========================
    RECOVER = auto()

    REMOTE_FINISHED = auto()
    
    CONNECTION_LOST = auto()

    # ===========================
    # RETURN_START → STANDBY
    # 시작점 복귀 완료
    # ===========================
    START_ARRIVED = auto()
