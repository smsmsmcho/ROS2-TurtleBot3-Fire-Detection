from enum import Enum, auto

class RobotState(Enum):
    # STARTUP	시스템 시작, 장치와 노드 초기화
    STARTUP = auto()
    # STANDBY	홈 위치에서 임무 대기
    STANDBY = auto()
    # PATROL	지정된 순찰 경로를 반복 이동
    PATROL = auto()
    # ANOMALY_CHECK	감지된 이상 상황을 재확인
    ANOMALY_CHECK = auto()
    # WAIT_ADMIN	관리자 판단 결과 대기
    WAIT_ADMIN = auto()
    # REMOTE_CONTROL	관리자가 원격으로 로봇을 제어
    REMOTE_CONTROL = auto()
    # RETURN_HOME	대기 또는 충전 위치로 복귀
    RETURN_HOME = auto()
    # CHARGING	충전 대기 또는 충전 중
    CHARGING = auto()
    # EMERGENCY_STOP	비상정지 상태
    EMERGENCY_STOP = auto()
    # ERROR	복구가 필요한 시스템 오류 상태
    ERROR = auto()
    # CONNECTION_LOST	네트워크 통신 유실 상태
    CONNECTION_LOST = auto()
        
    RETURN_START = auto()











