"""
docking_manager.py
team_ros_docking - Docking / Return Home Manager Node
======================================================================
- 도킹 대기점까지 자율주행 및 대기점 이후 파킹 동작 시뮬레이션을 전담하는 노드입니다.
"""

import rclpy
from rclpy.node import Node


class DockingManager(Node):

    def __init__(self):
        super().__init__('docking_manager')
        self.get_logger().info('DockingManager 노드가 준비되었습니다.')


def main(args=None):
    rclpy.init(args=args)
    node = DockingManager()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
