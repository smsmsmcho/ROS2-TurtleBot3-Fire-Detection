
from .states import RobotState


STATE_PRIORITY = {
    RobotState.EMERGENCY_STOP: 1,
    RobotState.ERROR: 2,
    RobotState.REMOTE_CONTROL: 3,
    RobotState.ANOMALY_CHECK: 4,
    RobotState.WAIT_ADMIN: 5,
    RobotState.RETURN_HOME: 6,
    RobotState.PATROL: 7,
    RobotState.STANDBY: 8,
}
