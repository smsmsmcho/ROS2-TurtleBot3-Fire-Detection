"""
patrol_route.py
순찰 경로(Waypoints) 데이터 및 순서/인덱스 제어를 담당하는 도메인 클래스.
ROS 2 의존성이 없으며 단위 테스트(Unit Test)가 매우 용이합니다.
"""

from typing import List, Optional

from .patrol_types import Waypoint, WaypointTaskType


class PatrolRoute:
    """순찰 경로 데이터 및 진행 위치 관리 클래스"""

    def __init__(self):
        self._waypoints: List[Waypoint] = []
        self._current_idx: int = 0
        self._route_id: str = ""

    def load_route(self, route_id: str) -> bool:
        """YAML 또는 외부 설정에서 경로 데이터를 로드"""
        self._route_id = route_id

        # TODO: 실제 구현 시 YAML 파싱 로직 작성
        self._waypoints = [
            Waypoint(
                id=1,
                x=1.0,
                y=0.5,
                yaw=0.0,
                task_type=WaypointTaskType.WAIT_DURATION,
                task_param=3.0,
            ),
            Waypoint(
                id=2,
                x=2.5,
                y=1.2,
                yaw=1.57,
                task_type=WaypointTaskType.CAPTURE_IMAGE,
                task_param=0.0,
            ),
            Waypoint(
                id=3,
                x=0.0,
                y=2.0,
                yaw=3.14,
                task_type=WaypointTaskType.WAIT_DURATION,
                task_param=2.0,
            ),
        ]
        self._current_idx = 0
        return len(self._waypoints) > 0

    def current_waypoint(self) -> Optional[Waypoint]:
        """현재 진행 중인 Target Waypoint 반환"""
        if 0 <= self._current_idx < len(self._waypoints):
            return self._waypoints[self._current_idx]
        return None

    def advance(self) -> bool:
        """다음 지점으로 전진 (마지막 지점이었으면 False 반환)"""
        if self.has_next():
            self._current_idx += 1
            return True
        return False

    def has_next(self) -> bool:
        """다음 지점이 남아있는지 여부"""
        return self._current_idx + 1 < len(self._waypoints)

    def reset(self):
        """인덱스 초기화"""
        self._current_idx = 0

    @property
    def current_index(self) -> int:
        return self._current_idx

    @property
    def total_count(self) -> int:
        return len(self._waypoints)

    @property
    def route_id(self) -> str:
        return self._route_id
