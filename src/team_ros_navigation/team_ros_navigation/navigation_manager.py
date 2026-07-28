"""
navigation_manager.py
team_ros_navigation - Navigation Manager Node
======================================================================
- 실제 Nav2 스택과 연동할 때 AMCL 초기 위치 보정 서비스(/set_initial_pose) 및
  지도/네비게이션 보조 기능을 제공하는 관리 노드입니다.
- 자율주행 ActionServer (/navigate_to_pose)는 Nav2의 bt_navigator가 전담하도록 위임합니다.
"""

import math
import time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped
from team_ros_interfaces.srv import SetInitialPose


def euler_to_quaternion(yaw, pitch=0.0, roll=0.0):
    """Yaw(라디안) 각도를 Quaternion(x,y,z,w)으로 변환"""
    cy = math.cos(yaw * 0.5)
    sy = math.sin(yaw * 0.5)
    cp = math.cos(pitch * 0.5)
    sp = math.sin(pitch * 0.5)
    cr = math.cos(roll * 0.5)
    sr = math.sin(roll * 0.5)

    qw = cr * cp * cy + sr * sp * sy
    qx = sr * cp * cy - cr * sp * sy
    qy = cr * sp * cy + sr * cp * sy
    qz = cr * cp * sy - sr * sp * cy

    return qx, qy, qz, qw


from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSReliabilityPolicy

# AMCL /initialpose 전용 QoS 설정 (TRANSIENT_LOCAL + RELIABLE - AMCL 수신 조건 100% 일치)
initial_pose_qos = QoSProfile(
    depth=10,
    reliability=QoSReliabilityPolicy.RELIABLE,
    durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
)


class NavigationManager(Node):
    """실제 Nav2 연동 내비게이션 관리 노드"""

    def __init__(self):
        super().__init__("navigation_manager")

        for name, default_val in [
            ("use_sim_time", False),
            ("autostart", True),
            ("global_frame", "map"),
            ("robot_base_frame", "base_link"),
        ]:
            if not self.has_parameter(name):
                self.declare_parameter(name, default_val)

        # 1. AMCL 초기 위치 발행용 Publisher 생성 (AMCL 호환 QoS 적용)
        self.initial_pose_pub = self.create_publisher(
            PoseWithCovarianceStamped, "/initialpose", initial_pose_qos
        )

        # 2. AMCL 초기 위치 설정 서비스 생성 (/set_initial_pose)
        self.set_initial_pose_srv = self.create_service(
            SetInitialPose, "/set_initial_pose", self.handle_set_initial_pose
        )

        self.get_logger().info(
            "NavigationManager 노드가 성공적으로 시작되었습니다. (/set_initial_pose 서비스 제공 중)"
        )

    def handle_set_initial_pose(self, request, response) -> SetInitialPose.Response:
        """'/set_initial_pose' 서비스 콜백: AMCL로 위치 보정 메시지를 퍼블리시합니다."""
        self.get_logger().warn(f"===============> [NAVIGATION_MANAGER] /set_initial_pose 서비스 요청 수신! (x={request.x:.3f}, y={request.y:.3f})")
        frame_id = request.frame_id or "map"
        qx, qy, qz, qw = euler_to_quaternion(request.yaw)

        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = frame_id
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.pose.pose.position.x = request.x
        msg.pose.pose.position.y = request.y
        msg.pose.pose.position.z = 0.0
        msg.pose.pose.orientation.x = qx
        msg.pose.pose.orientation.y = qy
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw

        # AMCL Covariance (위치 불확실도 기본 행렬 설정)
        msg.pose.covariance[0] = 0.25
        msg.pose.covariance[7] = 0.25
        msg.pose.covariance[35] = 0.0685

        # AMCL 수신을 보장하기 위해 5회 퍼블리시
        for i in range(5):
            self.initial_pose_pub.publish(msg)
            time.sleep(0.05)

        self.get_logger().warn(
            f"===============> [NAVIGATION_MANAGER] AMCL /initialpose 토픽 5회 퍼블리시 완료!"
        )

        response.success = True
        response.message = (
            f"AMCL Initial pose (x: {request.x}, y: {request.y}) published successfully"
        )
        return response


def main(args=None):
    rclpy.init(args=args)
    node = NavigationManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
