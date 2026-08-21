from .transition_table import TRANSITIONS, GLOBAL_TRANSITIONS
from .states import RobotState
from .events import Event

"""
robot_state_manager/state_machine.py

RobotStateMachine
-----------------
로봇의 서비스 시나리오(State Machine)를 관리한다.

역할
- 현재 로봇 상태(Current State)를 관리한다.
- Event를 받아 상태 전이(Transition)를 수행한다.
- 상태 전이 가능 여부를 판단한다.

주의
- ROS2(Node, Topic, Service, Action)에 의존하지 않는다.
- 순수 Python 클래스이며 상태 전이만 담당한다.
- 실제 명령(순찰 시작, 복귀 등)은 robot_state_manager.py에서 수행한다.

상태 전이 흐름은 transition_table.py를 참조한다.

State Machine

          Event
            │
            ▼
+-------------------------+
| RobotStateMachine       |
|-------------------------|
| Current State           |
| Transition Table        |
+-------------------------+
            │
            ▼
 Previous State, Next State
            │
            ▼
robot_state_manager.on_enter_state()

※ 실제 ROS 명령(Service/Action 호출)은
   RobotStateMachine이 아닌
   robot_state_manager가 수행한다.
"""

class RobotStateMachine:
    """Robot Service State Machine"""

    def __init__(self):
        # -------------------------------------------------------
        # 현재 로봇 상태
        #
        # 시스템 시작 시 항상 STARTUP 상태에서 시작한다.
        # -------------------------------------------------------
        self.current_state = RobotState.STARTUP

    def get_next_state(self, event: Event):
        if (self.current_state, event) in TRANSITIONS:
            return TRANSITIONS[(self.current_state, event)]

        if event in GLOBAL_TRANSITIONS:
            return GLOBAL_TRANSITIONS[event]

        return None


    def dispatch(self, event: Event):
        """
        Event를 처리하여 상태를 변경한다.

        Parameters
        ----------
        event : Event
            상태 전이를 발생시키는 이벤트

        Returns
        -------
        tuple(previous_state, next_state)
            상태가 변경된 경우 이전 상태와 다음 상태 반환

        None
            전이 규칙이 없는 경우
        """

        # -------------------------------------------------------
        # 현재 상태 + 이벤트로 전이 규칙 조회
        #
        # 예)
        #
        # (PATROL, ANOMALY_DETECTED)
        #        ↓
        # ANOMALY_CHECK
        # -------------------------------------------------------
        next_state = self.get_next_state(event)

        # -------------------------------------------------------
        # 전이 가능한 규칙이 없으면 무시
        # -------------------------------------------------------
        if next_state is None:
            return None

        previous_state = self.current_state

        # -------------------------------------------------------
        # 상태 변경
        # -------------------------------------------------------
        self.current_state = next_state

        return previous_state, next_state

    @property
    def state(self) -> RobotState:
        return self.current_state

    @state.setter
    def state(self, new_state: RobotState):
        self.current_state = new_state

    def reset(self, state: RobotState = RobotState.STANDBY):
        self.current_state = state
