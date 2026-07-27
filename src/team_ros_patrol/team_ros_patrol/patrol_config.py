"""
patrol_config.py
YAML 설정 파일 구조를 표현하는 Dataclass 및 설정 파일 로딩 함수.
"""

from dataclasses import dataclass, field
import os
import yaml
from typing import Optional

from .patrol_types import Waypoint, WaypointTaskType

# ROS 2 패키지 경로 탐색용 (Fallback 처리)
try:
    from ament_index_python.packages import get_package_share_directory

    HAS_AMENT = True
except ImportError:
    HAS_AMENT = False


@dataclass
class PoseConfig:
    x: float
    y: float
    yaw: float


@dataclass
class TrajectoryConfig:
    name: str
    waypoints: list[str] = field(default_factory=list)


@dataclass
class PatrolConfig:
    frame_id: str = "map"
    initial_pose: PoseConfig | None = None
    waypoints: list[Waypoint] = field(default_factory=list)  # Waypoint 직접 사용
    trajectories: list[TrajectoryConfig] = field(default_factory=list)


def load_patrol_config(config_path = None) -> PatrolConfig | None:
    """
    YAML 파일에서 전체 순찰 경로 설정 데이터를 읽어 PatrolConfig 객체로 반환합니다.
    """
    if config_path is None:
        if HAS_AMENT:
            try:
                pkg_share = get_package_share_directory("team_ros_patrol")
                config_path = os.path.join(
                    pkg_share, "waypoints", "ros_project_waypoints.yaml"
                )
            except Exception:
                config_path = None

        if not config_path or not os.path.exists(config_path):
            script_dir = os.path.dirname(__file__)
            config_path = os.path.join(
                script_dir, "..", "waypoints", "ros_project_waypoints.yaml"
            )

    if not config_path or not os.path.exists(config_path):
        print(f"ERROR: Patrol route config file not found at {config_path}")
        return None

    try:
        with open(config_path, "r", encoding="utf-8") as f:
            raw_data = yaml.safe_load(f)

        if not isinstance(raw_data, dict):
            return None

        # 1. Initial Pose 파싱
        init_pose_raw = raw_data.get("initial_pose")
        initial_pose = (
            PoseConfig(
                x=float(init_pose_raw.get("x", 0.0)),
                y=float(init_pose_raw.get("y", 0.0)),
                yaw=float(init_pose_raw.get("yaw", 0.0)),
            )
            if init_pose_raw
            else None
        )

        # 2. Waypoints 파싱 (바로 Waypoint 도메인 객체로 매핑)
        default_task = list(WaypointTaskType)[0] if WaypointTaskType else None
        waypoints = []

        for wp in raw_data.get("waypoints", []):
            task_str = str(wp.get("task_type", ""))
            # Enum 변환 (없을 경우 안전하게 첫 번째 기본값 사용)
            task_enum = WaypointTaskType.__members__.get(task_str, default_task)

            waypoints.append(
                Waypoint(
                    id=str(wp.get("name", "")),
                    x=float(wp.get("x", 0.0)),
                    y=float(wp.get("y", 0.0)),
                    yaw=float(wp.get("yaw", 0.0)),
                    task_type=task_enum or WaypointTaskType.WAIT,
                    task_param=float(wp.get("task_param", 1.0)),
                )
            )

        # 3. Trajectories 파싱
        trajectories = [
            TrajectoryConfig(
                name=str(traj.get("name", "")),
                waypoints=list(traj.get("waypoints", [])),
            )
            for traj in raw_data.get("trajectories", [])
        ]

        return PatrolConfig(
            frame_id=str(raw_data.get("frame_id", "map")),
            initial_pose=initial_pose,
            waypoints=waypoints,
            trajectories=trajectories,
        )

    except Exception as e:
        print(f"ERROR: Failed to read/parse YAML file at {config_path}: {e}")
        return None
