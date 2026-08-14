"""
fire_alignment_controller.py
team_ros_perception - Fire Alignment Motion Controller
======================================================================
team_ros_docking의 DockingController 스타일을 따른 모션 제어 도메인 클래스입니다.
탐지된 불꽃/객체 중심 X좌표(center_x)와 화면 중앙 간 오차를 기반으로
P제어 회전 속도(angular_z) 및 제어 상태를 계산합니다.
실물 터틀봇 바퀴 마찰력 보정(0.15 rad/s) 및 P게인 기법이 적용되어 있습니다.
"""

from geometry_msgs.msg import Twist


class FireAlignmentController:
    """불꽃 조준 정렬 모션 제어기"""

    def __init__(
        self,
        kp: float = 0.005,
        tolerance_px: float = 30.0,
        max_rot_speed: float = 0.40,
        min_rot_speed: float = 0.15,
        invert_rotation: bool = False,
    ):
        """
        :param kp: P제어 비례 게인 (team_ros_docking 기준 0.005)
        :param tolerance_px: 중앙 조준 허용 오차 (픽셀)
        :param max_rot_speed: 최대 회전 속도 (rad/s)
        :param min_rot_speed: 실물 터틀봇 바퀴 정지 마찰력 극복 최소 회전 속도 (0.15 rad/s)
        :param invert_rotation: 모터 회전 방향 반전 여부 (기본값 False)
        """
        self.kp = kp
        self.tolerance_px = tolerance_px
        self.max_rot_speed = max_rot_speed
        self.min_rot_speed = min_rot_speed
        self.invert_rotation = invert_rotation

    def compute_alignment_cmd(self, center_x: float, frame_width: float) -> tuple[bool, float, float, float]:
        """
        불꽃 중심 X좌표(center_x) 오차 기반 P제어 회전 속도 계산
        :return: (is_aligned, linear_x, angular_z, err_x)
        """
        frame_center_x = frame_width / 2.0
        err_x = frame_center_x - center_x  # (+)면 불꽃이 왼쪽에 있으므로 좌회전, (-)면 우회전

        if abs(err_x) <= self.tolerance_px:
            return True, 0.0, 0.0, err_x

        # team_ros_docking 동일 제어 법칙 적용
        raw_speed = self.kp * err_x
        sign = 1.0 if err_x > 0 else -1.0

        # 실물 터틀봇 바퀴 마찰력을 뚫기 위한 최소 제자리 회전 속도(0.15 rad/s) 강제 보장
        angular_z = sign * max(abs(raw_speed), self.min_rot_speed)
        angular_z = max(min(angular_z, self.max_rot_speed), -self.max_rot_speed)

        if self.invert_rotation:
            angular_z = -angular_z

        return False, 0.0, angular_z, err_x

    def get_search_rotation_cmd(self, speed: float = 0.20) -> tuple[float, float]:
        """미탐지 시 느린 회전 탐지 속도 반환"""
        return 0.0, speed

    def get_stop_cmd(self) -> tuple[float, float]:
        """정지 속도 반환"""
        return 0.0, 0.0

    def create_twist_msg(self, linear_x: float, angular_z: float) -> Twist:
        """geometry_msgs/Twist 메시지 생성 헬퍼"""
        twist = Twist()
        twist.linear.x = float(linear_x)
        twist.angular.z = float(angular_z)
        return twist
