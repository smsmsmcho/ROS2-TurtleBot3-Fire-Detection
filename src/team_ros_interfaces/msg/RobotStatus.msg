# RobotStatus.msg
# 로봇 전체 통합 상태 및 하드웨어 헬스 체크 메시지

std_msgs/Header header

# 메인 FSM 상태 ("STARTUP", "STANDBY", "PATROL", "RETURN_HOME", "CHARGING", "EMERGENCY_STOP", "ERROR" 등)
string state
string detailed_reason

# 순찰/미션 진행 정보
string route_id
uint32 current_waypoint_index
uint32 total_waypoints

# 전원 및 배터리
float32 battery_percentage
bool is_battery_low

bool is_error
