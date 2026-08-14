"""
fire_alignment_controller.py
team_ros_perception - Fire Alignment Motion Controller
======================================================================
100% 정방향 이미지를 전제로 동작하는 표준 ROS 2 P제어 모션 제어기입니다.
- 불꽃이 왼쪽(cx < 320)에 있으면 err_x > 0 -> +angular_z (CCW / 좌회전) -> 불꽃이 화면 우측(320px)으로 이동
- 불꽃이 오른쪽(cx > 320)에 있으면 err_x < 0 -> -angular_z (CW / 우회전) -> 불꽃이 화면 좌측(320px)으로 이동
- 중앙 부근(40px 이내) 부드러운 감속으로 오버슛 및 좌우 진동 완전 방지
"""

from geometry_msgs.msg import Twist


class FireAlignmentController:
    """불꽃 조준 정렬 모션 제어기 (정방향 프레임 전제 & 부드러운 비례제어)"""

    def __init__(
        self,
        kp: float = 0.003,
        tolerance_px: float = 40.0,
        max_rot_speed: float = 0.35,
        min_rot_speed: float = 0.08,
    ):
        """
        :param kp: P제어 비례 게인 (0.003)
        :param tolerance_px: 중앙 조준 허용 오차 (40px)
        :param max_rot_speed: 최대 회전 속도 (0.35 rad/s)
        :param min_rot_speed: 바퀴 정지 마찰력 극복 최소 회전 속도 (0.08 rad/s)
        """
        self.kp = kp
        self.tolerance_px = tolerance_px
        self.max_rot_speed = max_rot_speed
        self.min_rot_speed = min_rot_speed

    def compute_alignment_cmd(self, center_x: float, frame_width: float) -> tuple[bool, float, float, float]:
        """
        정방향 프레임 기준 불꽃 중심 X좌표(center_x) 오차 기반 P제어 회전 속도 계산
        :return: (is_aligned, linear_x, angular_z, err_x)
        """
        frame_center_x = frame_width / 2.0
        err_x = frame_center_x - center_x  # (+)면 불꽃이 화면 좌측, (-)면 불꽃이 화면 우측

        # 중앙 오차 범위 내 도달 시 정지
        if abs(err_x) <= self.tolerance_px:
            return True, 0.0, 0.0, err_x

        # 부드러운 P비례 제어 연산
        raw_speed = self.kp * err_x
        sign = 1.0 if err_x > 0 else -1.0

        # 최소 속도 보장 (오버슛 없는 0.08 rad/s)
        angular_z = sign * max(abs(raw_speed), self.min_rot_speed)
        angular_z = max(min(angular_z, self.max_rot_speed), -self.max_rot_speed)

        return False, 0.0, angular_z, err_x

    def get_search_rotation_cmd(self, speed: float = 0.35) -> tuple[float, float]:
        """미탐지 시 회전 탐지 속도 반환 (0.35 rad/s)"""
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
