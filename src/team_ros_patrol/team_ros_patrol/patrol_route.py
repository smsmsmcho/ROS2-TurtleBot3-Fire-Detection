"""
patrol_route.py
순찰 경로(Waypoints) 데이터 및 순서/인덱스 제어를 담당하는 도메인 클래스.
"""

import os
import yaml
from typing import List, Optional

from .patrol_types import Waypoint, WaypointTaskType


class PatrolRoute:
    """순찰 경로 데이터 및 진행 위치 관리 클래스"""

    def __init__(self):
        self._waypoints: List[Waypoint] = []
        self._current_idx: int = 0
        self._route_id: str = ""

    def load_route(self, route_id: str) -> bool:
        """YAML 파일에서 지정된 route_id의 경로 데이터를 로드합니다."""
        self._route_id = route_id
        self._waypoints = []
        self._current_idx = 0

        # 현재 파일의 디렉토리를 기준으로 config 폴더 경로 설정
        script_dir = os.path.dirname(__file__)
        config_path = os.path.join(script_dir, '..', 'config', 'patrol_routes.yaml')

        if not os.path.exists(config_path):
            print(f"ERROR: Patrol route config file not found at {config_path}")
            return False

        try:
            with open(config_path, 'r') as f:
                config = yaml.safe_load(f)

            if 'routes' not in config or route_id not in config['routes']:
                print(f"ERROR: Route '{route_id}' not found in {config_path}")
                return False

            for wp_data in config['routes'][route_id]:
                self._waypoints.append(
                    Waypoint(
                        id=wp_data['id'],
                        x=float(wp_data['x']),
                        y=float(wp_data['y']),
                        yaw=float(wp_data['yaw']),
                        task_type=WaypointTaskType[wp_data['task_type']],
                        task_param=float(wp_data['task_param'])
                    )
                )

        except Exception as e:
            print(f"ERROR: Failed to load patrol route '{route_id}' from YAML: {e}")
            return False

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
