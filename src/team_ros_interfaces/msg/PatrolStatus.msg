# PatrolStatus.msg
# 순찰 관리 노드(PatrolManager)의 상태 및 이벤트 통지 메시지

std_msgs/Header header

# ==========================================
# 1. PatrolState 상수 정의 (내부 미시 상태)
# ==========================================
uint8 STATE_IDLE           = 0    # 대기 중
uint8 STATE_MOVING         = 1    # 특정 Waypoint로 이동 중
uint8 STATE_EXECUTING_TASK = 2    # Waypoint 도착 후 태스크(촬영/대기 등) 수행 중
uint8 STATE_PAUSED         = 3    # 중단/일시정지 상태
uint8 STATE_COMPLETED      = 4    # 모든 Waypoint 순찰 완료
uint8 STATE_FAILED         = 5    # 이동 또는 태스크 실패로 순찰 중단됨

# 현재 PatrolManager의 내부 상태
uint8 state

# ==========================================
# 2. PatrolEvent 상수 정의 (StateManager 전달용)
# ==========================================
uint8 EVENT_NONE              = 0    # 이벤트 없음 (일반 상태 보정용)
uint8 EVENT_PATROL_FINISHED   = 1    # 순찰 완수
uint8 EVENT_NAVIGATION_FAILED = 2    # 이동 실패
uint8 EVENT_TASK_FAILED       = 3    # 지점 태스크(촬영 등) 실패
uint8 EVENT_PATROL_CANCELLED  = 4    # 순찰 취소됨
uint8 EVENT_HAZARD_DETECTED   = 5    # 화재/위험 감지로 인한 비상 안전 일시정지

# 순간적으로 발생한 이벤트 (평시에는 EVENT_NONE)
uint8 event

# ==========================================
# 3. 진행 정보 (Progress)
# ==========================================
string route_id                  # 현재 진행 중인 경로 ID
uint32 current_waypoint_index    # 현재 Target Waypoint 인덱스 (0부터 시작)
uint32 total_waypoints           # 전체 Waypoint 개수
string current_waypoint_id       # 현재 Target Waypoint의 고유 ID

# ==========================================
# 4. 진단 및 디버깅 메시지
# ==========================================
string detail_message            # 예: "Moving to WP 2", "Executing capture task"


#===========================================
# 5. 온습도 정보
#===========================================
float32 temperature
float32 humidity
