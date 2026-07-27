"""
patrol_route.py
순찰 경로(Waypoints) 데이터 및 순서/인덱스 제어를 담당하는 도메인 클래스.
"""

from typing import Optional

from .patrol_config import PatrolConfig, PoseConfig, load_patrol_config
from .patrol_types import Waypoint


class PatrolRoute:
    """순찰 경로 데이터 및 진행 위치 관리 클래스"""

    def __init__(self):
        self._waypoints: list[Waypoint] = []
        self._current_idx: int = 0
        self._route_id: str = ""
        self._frame_id: str = "map"
        self._initial_pose = None

    def load_from_config(self, route_id: str, config: PatrolConfig) -> bool:
        """
        PatrolConfig 객체로부터 특정 trajectory(route_id)에 해당하는
        웨이포인트들을 매핑하여 경로를 생성합니다.
        """
        if not config:
            print("ERROR: Provided PatrolConfig is None.")
            return False

        self._route_id = route_id
        self._waypoints = []
        self._current_idx = 0
        self._frame_id = config.frame_id
        self._initial_pose = config.initial_pose

        # 1. Waypoint Lookup Dict 생성 (O(1) 접근) - id 기준
        wp_lookup = {wp.id: wp for wp in config.waypoints}

        # 2. 대상 Trajectory 탐색
        target_traj = next((t for t in config.trajectories if t.name == route_id), None)

        if not target_traj:
            print(f"ERROR: Trajectory '{route_id}' not found in configuration.")
            return False

        # 3. Trajectory 내 이름에 맞춰 미리 생성된 Waypoint 객체를 그대로 수집
        for wp_id in target_traj.waypoints:
            if wp_id not in wp_lookup:
                print(f"WARNING: Waypoint '{wp_id}' not defined. Skipping.")
                continue

            self._waypoints.append(wp_lookup[wp_id])

        return len(self._waypoints) > 0

    def load_route(self, route_id: str, config_path = None) -> bool:
        """YAML 파일 경로로부터 직접 경로 데이터를 로드합니다."""
        config = load_patrol_config(config_path)
        if config is None:
            return False
        return self.load_from_config(route_id, config)

    def current_waypoint(self) -> Waypoint | None:
        if 0 <= self._current_idx < len(self._waypoints):
            return self._waypoints[self._current_idx]
        return None

    def advance(self) -> bool:
        if self.has_next():
            self._current_idx += 1
            return True
        return False

    def has_next(self) -> bool:
        return self._current_idx + 1 < len(self._waypoints)

    def reset(self):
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

    @property
    def frame_id(self) -> str:
        return self._frame_id

    @property
    def initial_pose(self) -> PoseConfig | None:
        return self._initial_pose
