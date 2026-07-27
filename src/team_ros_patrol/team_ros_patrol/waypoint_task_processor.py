
"""
waypoint_task_processor.py
지점 도착 후 수행하는 작업(대기, 촬영 등) 전담 처리기.
ROS 2 Node 전체에 의존하지 않고, 외부 액션 함수만 콜백으로 받도록 약결합 설계되었습니다.
"""

import asyncio
from typing import Callable, Awaitable
from .patrol_types import Waypoint, WaypointTaskType


class WaypointTaskProcessor:
    """지점 태스크 실행기"""

    def __init__(
        self,
        capture_callback: Callable[[], Awaitable[bool]] | None = None,
        logger_callback: Callable[[str], None] | None = None,
    ):
        """
        :param capture_callback: 사진 촬영 액션이 필요한 경우 호출할 비동기 콜백 함수
        :param logger_callback: 로그 출력을 전달할 콜백 함수 (선택 사항)
        """
        self._capture_callback = capture_callback
        self._log = logger_callback if logger_callback else print

    async def process(self, wp: Waypoint) -> bool:
        """
        Waypoint에 지정된 태스크 수행
        """

        try:
            task_type = getattr(wp, 'task_type', WaypointTaskType.WAIT)
            if task_type == WaypointTaskType.WAIT:
                wait_sec = getattr(wp, 'task_param', 1.0)
                self._log(f"[TaskProcessor] Waypoint '{wp.id}' 도착: {wait_sec:.1f}초 동안 대기합니다.")
                await asyncio.sleep(wait_sec)

            elif task_type == WaypointTaskType.TASK:
                if self._capture_callback:
                    await self._capture_callback()
                await asyncio.sleep(1.0)

            self._log(f"[TaskProcessor] 태스크 성공적으로 완료 (WP ID: {wp.id})")
            return True

        except asyncio.CancelledError:
            self._log(f"[TaskProcessor] 태스크 중단됨 (WP ID: {wp.id})")
            raise  # 상위 시나리오 루프로 예외 전파

        except Exception as e:
            self._log(f"[TaskProcessor] 태스크 에러 발생: {e}")
            return False
